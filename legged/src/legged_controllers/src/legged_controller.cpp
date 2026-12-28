// =============================================================================
// 文件: legged_controller.cpp
// 模块: legged_controllers
// 功能: 12-DoF 并联四足闭环主控实现 (SRBD-MPC + WeightedWbc + 重力前馈保底)。
// 说明: 500 Hz 实时 update() 全路径零堆分配；坐标系为机身 FLU / 世界 ENU。
//       核心流程: 指令仲裁 -> 轨迹与航向积分 -> 逆运动学 -> 状态估计 -> 力控解算 -> 总线保护下发。
// =============================================================================

#include "legged_controllers/legged_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <Eigen/Geometry>

#include "legged_common/safety.hpp"
#include "legged_interface/model/kinematic_chain.hpp"

namespace legged {

namespace {

// 将角度规范化到 (-pi, pi]，用于航向角误差计算与抗饱和限幅
inline double wrap_pi(double x) {
    return std::atan2(std::sin(x), std::cos(x));
}

}  // namespace

LeggedController::LeggedController(ControllerConfig& cfg,
                                   LeggedHW& hw,
                                   std::atomic<bool>& stop_flag)
    : cfg_(cfg),
      hw_(hw),
      stop_flag_(stop_flag),
      estimator_(cfg.estimator),
      wbc_(cfg.wbc) {
    interface_.configure(cfg_.reduced_dyn, cfg_.srbd_mpc);
    stance_z_target_ = cfg_.gait.stance_z;

    const double fz_init = interface_.total_mass() * cfg_.reduced_dyn.gravity / N_LEGS;
    for (int i = 0; i < N_LEGS; ++i) {
        mpc_f_ref_world_[i] = Eigen::Vector3d(0.0, 0.0, fz_init);
        f_body_per_leg_[i].setZero();
        tau_ff_[i].setZero();
        raw_cmd_[i].setZero();
        body_tgt_[i].setZero();
        body_vel_tgt_[i].setZero();
        body_acc_tgt_[i].setZero();
    }
}

bool LeggedController::init() {
    interface_.configure(cfg_.reduced_dyn, cfg_.srbd_mpc);
    wbc_.set_config(cfg_.wbc);
    estimator_.reset();
    contact_est_.reset_all(true);
    td_latch_.reset();

    if (!cfg_.telem_log.empty()) {
        telem_ = std::make_unique<telem::TelemetryLogger>(cfg_.telem_log, cfg_.rate_hz);
        if (!telem_->ok()) {
            std::fprintf(stderr, "[LeggedController] 警告: 遥测文件创建失败: %s\n",
                         cfg_.telem_log.c_str());
            telem_.reset();
        }
    }
    if (cfg_.srbd_mpc.enabled && cfg_.srbd_mpc.async_worker) {
        async_mpc_ = std::make_unique<planning::AsyncSrbdMpc>(cfg_.srbd_mpc);
        async_mpc_->start();
    }
    return true;
}

void LeggedController::starting(double time_s) {
    // 1. 清空状态机、仲裁状态、降级计时与各类缓存
    start_time_s_    = time_s;
    reset_active_    = false;
    yaw0_latched_    = false;
    wbc_was_active_  = false;
    pitch_enabled_   = true;
    ch7_was_high_    = false;
    sbus_idle_logged_ = false;
    active_cmd_source_ = ActiveCmdSource::NONE;
    mpc_tick_cnt_    = 0;
    degraded_since_s_ = -1.0;
    estop_triggered_ = false;
    stance_z_target_ = cfg_.gait.stance_z;
    eff_step_x_ = eff_step_y_ = eff_step_h_ = eff_yaw_ = 0.0;

    // 2. 重置估计器、接触滤波、Raibert 锁存与 QP 热启动，避免上一次运行残余状态干扰
    estimator_.reset();
    contact_est_.reset_all(true);
    td_latch_.reset();
    wbc_.reset();
    interface_.srbd_mpc().reset();
    if (async_mpc_) {
        async_mpc_->request_reset();
        async_mpc_->reset_stats();
    }
    wbc_solve_cnt_  = 0;
    wbc_approx_cnt_ = 0;
    wbc_sum_us_     = 0.0;
    wbc_max_us_     = 0.0;

    // 3. 读取上电初始关节角做正运动学，记录各腿足端位置 body0 作为缓起立插值起点，
    //    并将 MPC 参考足端力初始化为四腿均分整机重力
    const double fz_init = interface_.total_mass() * cfg_.reduced_dyn.gravity / N_LEGS;
    for (int i = 0; i < N_LEGS; ++i) {
        fb_[i] = hw_.get_leg_feedback(i);
        const auto& cal = interface_.calibration(i);
        const Eigen::Vector3d raw0(fb_[i][0].pos, fb_[i][1].pos, fb_[i][2].pos);
        const Eigen::Vector3d math0 = cal.raw_to_math_angles(raw0[0], raw0[1], raw0[2]);
        const auto fk0 = interface_.kinematics().forward_kinematics(math0[0], math0[1], math0[2]);

        legs_[i].last_raw      = raw0;
        legs_[i].body0         = cal.local_to_body(Eigen::Vector3d(fk0.act_x, fk0.act_y, fk0.act_z));
        legs_[i].stance_center = Eigen::Vector3d(0.0, cal.stand_y_body, cfg_.gait.stance_z);
        legs_[i].prev_tgt_z    = legs_[i].body0.z();
        legs_[i].support_w     = 1.0;
        legs_[i].last_tau_ff.setZero();
        legs_[i].detector.reset_for_stance(legs_[i].body0.z());

        support_weight_[i]  = 1.0;
        is_stance_[i]       = true;
        is_contact_[i]      = true;
        mpc_f_ref_world_[i] = Eigen::Vector3d(0.0, 0.0, fz_init);
        f_body_per_leg_[i].setZero();
        tau_ff_[i].setZero();
    }

    // 4. 用首帧传感器以“强制全支撑”初始化姿态与高度估计
    update_sensors_and_estimation(1.0 / std::max(10.0, cfg_.rate_hz), true);
}

void LeggedController::trigger_reset(double time_s) {
    // 以当前实测足端相对髋坐标作为新起点 body0，平滑拉回标准站姿，避免复位瞬间跳变
    for (int i = 0; i < N_LEGS; ++i) {
        legs_[i].body0         = foot_meas_[i].p_body - interface_.hip_body(i);
        legs_[i].stance_center = Eigen::Vector3d(
            0.0, interface_.calibration(i).stand_y_body, cfg_.gait.stance_z);
        legs_[i].detector.reset_for_stance(foot_meas_[i].p_body.z());
        legs_[i].support_w = 1.0;
        support_weight_[i] = 1.0;
    }
    // 复位所有步态/求解器内部状态并立即清零步幅指令
    contact_est_.reset_all(true);
    td_latch_.reset();
    wbc_.reset();
    interface_.srbd_mpc().reset();
    if (async_mpc_) {
        async_mpc_->request_reset();
    }
    mpc_tick_cnt_  = 0;
    eff_step_x_    = eff_step_y_ = eff_step_h_ = eff_yaw_ = 0.0;
    cfg_.gait.step_x = cfg_.gait.step_y = cfg_.gait.step_h = 0.0;
    cfg_.yawrate_cmd = 0.0;
    reset_active_  = true;
    reset_start_s_ = time_s;
    wbc_was_active_ = false;  // 复位结束后重新进入 WBC 时会触发热启动重置
}

void LeggedController::update_command(double time_s, double dt_s) {
    // 1. 读取 SBUS 遥控帧: ch7 高档上升沿触发复位、中低档切换站高，ch6 控制俯仰权重开关
    //    上述安全与姿态开关在所有 SourceMode 下均生效，便于随时人工接管复位
    sbus::SbusCmd sb{};
    if (hw_.sbus_running()) {
        const SbusFrame snap = hw_.get_sbus();
        sb = sbus::parse_sbus_command(snap, time_s, cfg_.sbus, cfg_.gait.step_h);

        if (sb.fresh) {
            const int ch7_raw = snap.channels[cfg_.sbus.ch_height];
            const bool ch7_high = (ch7_raw > cfg_.sbus.reset_raw_min);
            // 仅在上升沿触发一次复位，防止拨在高档期间每拍重复复位
            if (ch7_high && !ch7_was_high_) {
                trigger_reset(time_s);
            }
            ch7_was_high_ = ch7_high;

            // 高档仅作复位键，不把站高目标改为 height_high
            if (!ch7_high) {
                stance_z_target_ = sb.stance_z;
            }
            pitch_enabled_ = (snap.channels[cfg_.sbus.ch_pitch] < 1750);
        }

        // 仅在状态切换边沿打印一次失联提示，避免实时循环刷屏
        if (!sb.fresh && !sbus_idle_logged_
            && cfg_.command.mode != CommandConfig::SourceMode::CMD_VEL_ONLY) {
            std::fprintf(stderr, "[LeggedController] SBUS 信号丢失 -> 若无 /cmd_vel 将平滑归零保持站立\n");
            sbus_idle_logged_ = true;
        } else if (sb.fresh) {
            sbus_idle_logged_ = false;
        }
    }

    // 站高变化率限幅，避免拨档时车身突然蹲起产生大惯性冲击
    const double max_dz = cfg_.sbus.height_slew_mps * dt_s;
    cfg_.gait.stance_z += std::clamp(stance_z_target_ - cfg_.gait.stance_z, -max_dz, max_dz);

    // 2. 读取上层导航 /cmd_vel (POSIX 共享内存 Seqlock 无锁快照)
    VelocityCommand cv{};
    if (cfg_.command.cmd_vel_enabled && hw_.cmd_vel_running()) {
        cv = hw_.get_cmd_vel();
    }

    // 3. 双指令源仲裁: 复位期间屏蔽运动指令；AUTO 模式下 SBUS 推杆优先人工接管，回中交还 /cmd_vel
    const bool sbus_active = sb.fresh && sb.gait_enabled && !reset_active_;
    const bool cmd_active  = cv.fresh && cv.gait_enabled && !reset_active_;

    bool use_sbus = false;
    bool use_cmd  = false;
    switch (cfg_.command.mode) {
        case CommandConfig::SourceMode::SBUS_ONLY:
            use_sbus = sbus_active;
            break;
        case CommandConfig::SourceMode::CMD_VEL_ONLY:
            use_cmd = cmd_active;
            break;
        case CommandConfig::SourceMode::AUTO_SBUS_PRIORITY:
            if (sbus_active)     use_sbus = true;
            else if (cmd_active) use_cmd  = true;
            break;
    }

    // 支撑相时长 t_stance 用于把线速度 (m/s) 与单步步幅 (m/支撑相) 相互换算
    const double t_stance = std::max(0.05, cfg_.gait.cycle_s * cfg_.gait.stance_frac);
    if (use_sbus) {
        active_cmd_source_ = ActiveCmdSource::SBUS;
        eff_step_x_ = sb.step_x;
        eff_step_y_ = sb.step_y;
        eff_step_h_ = cfg_.sbus.step_h_fixed;
        eff_yaw_    = sb.yawrate;
    } else if (use_cmd) {
        active_cmd_source_ = ActiveCmdSource::CMD_VEL;
        const double vx = std::clamp(cv.vx, -cfg_.command.max_vx, cfg_.command.max_vx);
        const double vy = std::clamp(cv.vy, -cfg_.command.max_vy, cfg_.command.max_vy);
        const double wz = std::clamp(cv.omega, -cfg_.command.max_yawrate, cfg_.command.max_yawrate);
        // 再用遥控步幅上限做二次硬限幅，确保导航指令不超机械工作空间
        eff_step_x_ = std::clamp(vx * t_stance, -cfg_.sbus.max_step_x, cfg_.sbus.max_step_x);
        eff_step_y_ = std::clamp(vy * t_stance, -cfg_.sbus.max_step_y, cfg_.sbus.max_step_y);
        eff_step_h_ = cfg_.command.step_h_cmd_vel;
        eff_yaw_    = wz;
    } else {
        // 无有效指令时立即清零，或按 home_s 时间常数线性减速收停以减小急停前倾
        active_cmd_source_ = ActiveCmdSource::NONE;
        if (!cfg_.command.smooth_stop) {
            eff_step_x_ = eff_step_y_ = eff_step_h_ = eff_yaw_ = 0.0;
        } else {
            const double k = dt_s / std::max(0.05, cfg_.command.home_s);
            auto slew0 = [](double cur, double maxstep) {
                if (cur >  maxstep) return cur - maxstep;
                if (cur < -maxstep) return cur + maxstep;
                return 0.0;
            };
            eff_step_x_ = slew0(eff_step_x_, cfg_.sbus.max_step_x * k);
            eff_step_y_ = slew0(eff_step_y_, cfg_.sbus.max_step_y * k);
            eff_step_h_ = slew0(eff_step_h_, cfg_.command.step_h_cmd_vel * k);
            eff_yaw_    = slew0(eff_yaw_,    cfg_.command.max_yawrate * k);
        }
    }

    // 4. 写回共享配置，供规划器与 MPC/WBC 读取当前步幅与等效体速度
    cfg_.gait.step_x = eff_step_x_;
    cfg_.gait.step_y = eff_step_y_;
    cfg_.gait.step_h = eff_step_h_;
    cfg_.yawrate_cmd = eff_yaw_;
    cfg_.vcmd_x_body = eff_step_x_ / t_stance;
    cfg_.vcmd_y_body = eff_step_y_ / t_stance;
}

void LeggedController::update_planning(double time_s, bool in_startup, bool in_reset) {
    const double t_rel = time_s - start_time_s_;
    for (int i = 0; i < N_LEGS; ++i) {
        body_vel_tgt_[i].setZero();
        body_acc_tgt_[i].setZero();
    }

    if (in_startup) {
        // 缓起立: 四腿强制支撑，从初始位置 body0 余弦插值到站姿 stance_center
        const double s = t_rel / std::max(0.05, cfg_.startup.duration_s);
        for (int i = 0; i < N_LEGS; ++i) {
            legs_[i].stance_center = Eigen::Vector3d(
                0.0, interface_.calibration(i).stand_y_body, cfg_.gait.stance_z);
            body_tgt_[i] = gait::cosine_lerp(legs_[i].body0, legs_[i].stance_center, s);
            is_stance_[i] = true;
        }
        // 等估计器稳定 20ms 后锁存上电初始航向作为参考 yaw_des
        if (t_rel >= 0.02 && !yaw0_latched_) {
            cfg_.yaw_des = estimator_.output().yaw;
            yaw0_latched_ = true;
        }
    } else if (in_reset) {
        // ch7 平滑复位: 四腿强制支撑，按 reset_duration_s 拉回站姿并在结束时重锁航向
        const double s = (time_s - reset_start_s_) / std::max(0.05, cfg_.startup.reset_duration_s);
        for (int i = 0; i < N_LEGS; ++i) {
            legs_[i].stance_center = Eigen::Vector3d(
                0.0, interface_.calibration(i).stand_y_body, cfg_.gait.stance_z);
            body_tgt_[i] = gait::cosine_lerp(legs_[i].body0, legs_[i].stance_center, s);
            is_stance_[i] = true;
        }
        if (s >= 1.0) {
            reset_active_ = false;
            cfg_.yaw_des  = estimator_.output().yaw;
        }
    } else {
        // 正常运控 (站立或 Trot)
        if (!yaw0_latched_) {
            cfg_.yaw_des = estimator_.output().yaw;
            yaw0_latched_ = true;
        }
        const double t_trot = t_rel - cfg_.startup.duration_s;
        const auto& gait_cfg = cfg_.gait;
        const bool is_stand = (std::fabs(gait_cfg.step_x) < 1e-4
                            && std::fabs(gait_cfg.step_y) < 1e-4
                            && std::fabs(gait_cfg.step_h) < 1e-4
                            && std::fabs(cfg_.yawrate_cmd) < 1e-4);

        // 基于机身速度误差与 roll 角速度计算二维 Raibert 捕获点落脚偏移
        const double t_stance = std::max(0.05, gait_cfg.cycle_s * gait_cfg.stance_frac);
        const Eigen::Vector3d v_cmd_body(gait_cfg.step_x / t_stance,
                                         gait_cfg.step_y / t_stance, 0.0);
        const auto rb_fresh = raibert::compute_touchdown(
            cfg_.raibert,
            estimator_.output().vel_body,
            v_cmd_body,
            estimator_.output().ang_vel_body.x());

        for (int i = 0; i < N_LEGS; ++i) {
            if (is_stand) {
                is_stance_[i] = true;
                body_tgt_[i] = Eigen::Vector3d(
                    0.0, interface_.calibration(i).stand_y_body, gait_cfg.stance_z);
                td_latch_.update(i, false, rb_fresh);
            } else {
                const bool stance_i = gait::is_stance(t_trot, gait_cfg, gait_cfg.phase[i]);
                is_stance_[i] = stance_i;
                // 在抬脚上升沿锁存本步落点偏移，避免高频传感器噪声引起摆动足抖动
                const auto rb = td_latch_.update(i, !stance_i, rb_fresh);

                // 按 yawrate_cmd x r_hip (叉积 (-y, x)) 叠加各髋自转差速步幅分量
                const double hip_x_i = robot::HIP_BODY_XY[i][0];
                const double hip_y_i = robot::HIP_BODY_XY[i][1];
                gait::GaitConfig leg_cfg = gait_cfg;
                const double yaw_k = gait_cfg.yaw_turn_scale * cfg_.yawrate_cmd * t_stance;
                leg_cfg.step_x += yaw_k * (-hip_y_i);
                leg_cfg.step_y += yaw_k * ( hip_x_i);

                body_tgt_[i] = gait::trot_body_target_d(
                    t_trot, leg_cfg, interface_.calibration(i).stand_y_body,
                    gait_cfg.phase[i], rb.x, rb.y,
                    body_vel_tgt_[i], body_acc_tgt_[i], hip_x_i);
            }
        }
    }

    // 站姿横向展宽补偿: 在缓起立期间线性展开并保持，扩大横向支撑裕度提升抗横滚能力
    if (cfg_.gait.stand_y_widen != 0.0) {
        const double w = cfg_.gait.stand_y_widen
                       * std::min(1.0, t_rel / std::max(0.05, cfg_.startup.duration_s));
        for (int i = 0; i < N_LEGS; ++i) {
            body_tgt_[i].y() += std::copysign(w, interface_.calibration(i).stand_y_body);
        }
    }
}

void LeggedController::update_sensors_and_estimation(double dt_s, bool force_all_stance) {
    std::array<Eigen::Vector3d, N_LEGS> foot_body_meas{};
    std::array<Eigen::Vector3d, N_LEGS> foot_vel_body_meas{};

    // 1. 读取四腿编码器/力矩反馈，正运动学解算足端位置与速度，并更新单腿接触置信度
    for (int i = 0; i < N_LEGS; ++i) {
        fb_[i] = hw_.get_leg_feedback(i);
        const auto& cal = interface_.calibration(i);
        dq_math_[i] = cal.raw_to_math_velocities(fb_[i][0].vel, fb_[i][1].vel, fb_[i][2].vel);
        foot_meas_[i] = kinematics::measure_foot(
            interface_.kinematics(), cal,
            Eigen::Vector3d(fb_[i][0].pos, fb_[i][1].pos, fb_[i][2].pos),
            Eigen::Vector3d(fb_[i][0].vel, fb_[i][1].vel, fb_[i][2].vel),
            Eigen::Vector2d(robot::HIP_BODY_XY[i][0], robot::HIP_BODY_XY[i][1]));

        foot_body_meas[i]     = foot_meas_[i].p_body;
        foot_vel_body_meas[i] = foot_meas_[i].v_body;

        contact::ContactInput cinp{};
        cinp.nominal_swing = !is_stance_[i];
        cinp.act_z_body    = foot_meas_[i].p_body.z();
        cinp.des_z_body    = body_tgt_[i].z();
        cinp.des_vz_body   = (body_tgt_[i].z() - legs_[i].prev_tgt_z) / dt_s;
        cinp.tau1_meas     = fb_[i][1].tor;
        cinp.tau2_meas     = fb_[i][2].tor;
        cinp.tau1_ff       = legs_[i].last_tau_ff[1];
        cinp.tau2_ff       = legs_[i].last_tau_ff[2];
        legs_[i].last_est  = legs_[i].detector.update(cinp);
        legs_[i].prev_tgt_z = body_tgt_[i].z();
        confidences_[i]    = legs_[i].last_est.confidence;
    }

    // 2. 多腿接触迟滞滤波输出布尔触地状态
    is_contact_ = contact_est_.update(confidences_, dt_s);

    // 3. 融合 IMU 与支撑腿足端运动学更新 18-DoF 线性卡尔曼滤波器
    if (hw_.imu_running()) {
        const ImuData imu_snap = hw_.get_imu();
        std::array<double, N_LEGS> kf_prob{};
        for (int i = 0; i < N_LEGS; ++i) {
            if (force_all_stance) {
                kf_prob[i] = 1.0;
            } else if (!is_stance_[i]) {
                // 计划摆动期立即切断速度锚定，避免接触滤波器 20ms 离地延迟拉低速度估计 vx_est
                kf_prob[i] = 0.0;
            } else {
                // 支撑期若暂未确认触地，仅保留弱权重 [0, 0.3] 过渡，防止打滑腿污染估计
                kf_prob[i] = is_contact_[i] ? 1.0
                                            : std::clamp(confidences_[i] * 0.3, 0.0, 0.3);
            }
        }
        estimator_.update(imu_snap, foot_body_meas, foot_vel_body_meas, kf_prob, dt_s);
    }
}

void LeggedController::compute_gravity_ff(double grav_scale,
                                          const std::array<double, N_LEGS>& weights,
                                          std::array<Eigen::Vector3d, N_LEGS>& tau_out) {
    // 1. 更新 18-DoF 闭链约化动力学状态 (用于获取偏置项 h_bar 与足端雅可比 J_foot_world)
    const auto& est = estimator_.output();
    Eigen::Quaterniond Q_wb(est.quat_wxyz[0], est.quat_wxyz[1], est.quat_wxyz[2], est.quat_wxyz[3]);
    Q_wb.normalize();
    const Eigen::Matrix3d R_wb = Q_wb.toRotationMatrix();
    const Eigen::Vector3d omega_b_world = R_wb * est.ang_vel_body;

    std::array<Eigen::Vector3d, N_LEGS> q_math_arr{};
    for (int i = 0; i < N_LEGS; ++i) q_math_arr[i] = foot_meas_[i].math;

    interface_.reduced_dynamics().compute(
        interface_.kinematics(), interface_.calibrations(),
        est.pos_world, est.quat_wxyz, est.vel_world, omega_b_world,
        q_math_arr, dq_math_, dyn_state_);

    double sum_w = 0.0;
    for (int i = 0; i < N_LEGS; ++i) sum_w += std::max(0.0, weights[i]);
    const double total_mg = dyn_state_.total_mass * cfg_.reduced_dyn.gravity;

    total_wrench_force_body_.setZero();
    total_wrench_moment_body_.setZero();

    // 2. 按支撑权重分配整机重力 mg，经静力平衡 tau = h_bar - J^T * f_w 映射为电机限幅力矩
    for (int i = 0; i < N_LEGS; ++i) {
        const double share = (sum_w > 1e-6) ? (std::max(0.0, weights[i]) / sum_w) : 0.0;
        const Eigen::Vector3d f_w(0.0, 0.0, total_mg * share * grav_scale);
        const Eigen::Matrix3d J_ia = dyn_state_.J_foot_world[i].block<3, 3>(0, 6 + 3 * i);
        const Eigen::Vector3d t_math =
            (dyn_state_.h_bar.segment<3>(6 + 3 * i) - J_ia.transpose() * f_w) * grav_scale;
        const Eigen::Vector3d t_mot = interface_.calibration(i).math_torque_to_motor(
            t_math[0], t_math[1], t_math[2]);
        tau_out[i] = safety::clamp_torque_vector(t_mot, cfg_.wbc.tau_max);
        f_body_per_leg_[i] = R_wb.transpose() * f_w;
        total_wrench_force_body_  += f_body_per_leg_[i];
        total_wrench_moment_body_ += dyn_state_.closed_chain.legs[i].p_foot_body.cross(f_body_per_leg_[i]);
    }
}

bool LeggedController::compute_wbc_step(double time_s,
                                        bool is_stand_mode,
                                        double dt_s,
                                        double grav_scale,
                                        bool use_analytic_ff) {
    const auto& est = estimator_.output();
    Eigen::Quaterniond Q_wb(est.quat_wxyz[0], est.quat_wxyz[1], est.quat_wxyz[2], est.quat_wxyz[3]);
    Q_wb.normalize();
    const Eigen::Matrix3d R_wb = Q_wb.toRotationMatrix();
    const Eigen::Vector3d omega_b_world = R_wb * est.ang_vel_body;

    std::array<Eigen::Vector3d, N_LEGS> q_math_arr{};
    for (int i = 0; i < N_LEGS; ++i) q_math_arr[i] = foot_meas_[i].math;

    // 1. 计算当前构型下的 18-DoF 闭链约化动力学 (质量矩阵、科氏/重力项与世界系雅可比)
    interface_.reduced_dynamics().compute(
        interface_.kinematics(), interface_.calibrations(),
        est.pos_world, est.quat_wxyz, est.vel_world, omega_b_world,
        q_math_arr, dq_math_, dyn_state_);

    // 2. 上游 SRBD-MPC 降频求解 (默认 500/12 ~ 41.7 Hz)，在周期内复用上一次最优参考力
    const double total_mg = dyn_state_.total_mass * cfg_.reduced_dyn.gravity;
    const double t_stance_ref = std::max(0.05, cfg_.gait.cycle_s * cfg_.gait.stance_frac);
    const Eigen::Vector3d v_cmd_body(cfg_.gait.step_x / t_stance_ref,
                                     cfg_.gait.step_y / t_stance_ref, 0.0);
    const Eigen::Vector3d v_des_world =
        Eigen::AngleAxisd(est.yaw, Eigen::Vector3d::UnitZ()) * v_cmd_body;
    const double z_des = std::max(0.12, -cfg_.gait.stance_z);

    if (cfg_.srbd_mpc.enabled) {
        const bool use_async = cfg_.srbd_mpc.async_worker && (async_mpc_ != nullptr);
        if (use_async) {
            planning::SrbdMpcOutput latest{};
            if (async_mpc_->try_get_latest(latest) && latest.success) {
                mpc_f_ref_world_ = latest.f_ref_world;
            }
        }
        const int div = std::max(1, cfg_.srbd_mpc.update_div);
        if ((mpc_tick_cnt_ % div) == 0) {
            planning::SrbdMpcInput minp{};
            minp.rpy         = Eigen::Vector3d(est.roll, est.pitch, est.yaw);
            minp.pos_world   = est.pos_world;
            minp.omega_world = omega_b_world;
            minp.vel_world   = est.vel_world;
            for (int i = 0; i < N_LEGS; ++i) {
                minp.foot_rel_world[i] = dyn_state_.p_foot_world[i] - est.pos_world;
            }
            minp.rpy_des       = Eigen::Vector3d(cfg_.roll_des, cfg_.pitch_des, cfg_.yaw_des);
            minp.z_des         = z_des;
            minp.vel_des_world = v_des_world;
            minp.yaw_rate_des  = cfg_.yawrate_cmd;
            const double t_trot = (time_s - start_time_s_) - cfg_.startup.duration_s;
            minp.contact_table = planning::SrbdMpc::build_gait_contact_table(
                t_trot, cfg_.gait.cycle_s, cfg_.gait.stance_frac, cfg_.gait.phase,
                cfg_.srbd_mpc.dt_mpc, is_stand_mode);
            if (use_async) {
                async_mpc_->submit(minp);
            } else {
                const auto mout = interface_.srbd_mpc().solve(minp);
                if (mout.success) {
                    mpc_f_ref_world_ = mout.f_ref_world;
                }
            }
        }
        ++mpc_tick_cnt_;
    }

    // 3. 构造 WeightedWbc 任务目标:
    //    支撑权重与步态接触表严格同步，进入摆动相瞬间归零防止拖腿产生约束冲突
    const auto& tr = cfg_.tracking;
    wbc::WbcTask wtask{};
    double sum_sw = 0.0;
    for (int i = 0; i < N_LEGS; ++i) {
        const double sw_i = (is_stand_mode || is_stance_[i]) ? support_weight_[i] : 0.0;
        wtask.support_weight[i] = sw_i;
        sum_sw += std::max(0.0, sw_i);
    }

    // 质心线加速度任务 (水平按速度反馈，垂向按高度与垂向速度 PD)
    wtask.a_body_des_world = Eigen::Vector3d(
        tr.kp_xy * (v_des_world.x() - est.vel_world.x()),
        tr.kp_xy * (v_des_world.y() - est.vel_world.y()),
        tr.kp_z  * (z_des - est.pos_world.z()) - tr.kd_z * est.vel_world.z());
    wtask.pos_weight_scale = Eigen::Vector3d(tr.pos_w_xy, tr.pos_w_xy, tr.pos_w_z);

    // 机身姿态角加速度任务 (SO(3) 轴角误差)
    const Eigen::Matrix3d R_des =
        (Eigen::AngleAxisd(cfg_.yaw_des,   Eigen::Vector3d::UnitZ())
       * Eigen::AngleAxisd(cfg_.pitch_des, Eigen::Vector3d::UnitY())
       * Eigen::AngleAxisd(cfg_.roll_des,  Eigen::Vector3d::UnitX())).toRotationMatrix();
    const Eigen::AngleAxisd aa_err(R_des * R_wb.transpose());
    const Eigen::Vector3d ori_err_w =
        (std::isfinite(aa_err.angle()) && aa_err.angle() > 1e-6)
            ? Eigen::Vector3d(aa_err.angle() * aa_err.axis())
            : Eigen::Vector3d::Zero();
    const Eigen::Vector3d w_des_w(0.0, 0.0, cfg_.yawrate_cmd);
    wtask.alpha_body_des_world = tr.kp_ori * ori_err_w + tr.kd_ori * (w_des_w - omega_b_world);
    // ch6 高档时置 pitch 权重为 0 顺应坡面起伏；行进转向时略降 yaw 权重保障姿态稳定
    wtask.ori_weight_scale = Eigen::Vector3d(
        1.0,
        pitch_enabled_ ? 1.0 : 0.0,
        (!is_stand_mode && std::fabs(cfg_.yawrate_cmd) > 1e-3) ? tr.yaw_turn_w_z : 1.0);

    // 摆动足操作空间加速度任务与接触力参考 (MPC 开启时取 MPC 解，否则按权重均分重力)
    for (int i = 0; i < N_LEGS; ++i) {
        const Eigen::Vector3d p_hip_body = interface_.hip_body(i) + body_tgt_[i];
        const Eigen::Vector3d p_des_w = est.pos_world + R_wb * p_hip_body;
        const Eigen::Vector3d v_des_w = est.vel_world
                                      + omega_b_world.cross(R_wb * p_hip_body)
                                      + R_wb * body_vel_tgt_[i];
        // 行走模式叠加摆动轨迹解析加速度前馈，纯站立模式关闭以免无谓噪声放大
        const Eigen::Vector3d a_ff_w = use_analytic_ff
            ? Eigen::Vector3d(R_wb * body_acc_tgt_[i])
            : Eigen::Vector3d::Zero();
        wtask.a_swing_des_world[i] = a_ff_w
                                   + tr.kp_swing * (p_des_w - dyn_state_.p_foot_world[i])
                                   + tr.kd_swing * (v_des_w - dyn_state_.v_foot_world[i]);

        if (cfg_.srbd_mpc.enabled) {
            wtask.f_ref_world[i] = mpc_f_ref_world_[i] * grav_scale;
        } else {
            const double fz_ref = (sum_sw > 1e-6) ? (total_mg * wtask.support_weight[i] / sum_sw) : 0.0;
            wtask.f_ref_world[i] = Eigen::Vector3d(0.0, 0.0, fz_ref * grav_scale);
        }
    }

    // 4. 求解 WeightedWbc (30x38 QP)，记录求解耗时并映射力矩至电机轴
    const auto t_wbc0 = std::chrono::steady_clock::now();
    const auto wout = wbc_.update(dyn_state_, R_wb, q_math_arr, dq_math_, wtask, dt_s);
    const double wbc_us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_wbc0).count();
    ++wbc_solve_cnt_;
    wbc_sum_us_ += wbc_us;
    if (wbc_us > wbc_max_us_) wbc_max_us_ = wbc_us;
    if (wout.used_approx) ++wbc_approx_cnt_;
    if (!wout.success) return false;

    total_wrench_force_body_.setZero();
    total_wrench_moment_body_.setZero();
    for (int i = 0; i < N_LEGS; ++i) {
        const Eigen::Vector3d t_mot = interface_.calibration(i).math_torque_to_motor(
            wout.tau_math[i][0], wout.tau_math[i][1], wout.tau_math[i][2]);
        tau_ff_[i]         = safety::clamp_torque_vector(t_mot * grav_scale, cfg_.wbc.tau_max);
        f_body_per_leg_[i] = wout.f_body[i] * grav_scale;
        total_wrench_force_body_  += f_body_per_leg_[i];
        total_wrench_moment_body_ += dyn_state_.closed_chain.legs[i].p_foot_body.cross(f_body_per_leg_[i]);
    }
    return true;
}

void LeggedController::apply_bus_safehold(double time_s) {
    if (!cfg_.safehold.enabled) return;

    // 汇总 4 条腿 CAN 总线的最差健康状态 (Unknown 按健康 Active 处理避免启动误触发)
    BusState worst = BusState::Active;
    for (int i = 0; i < N_LEGS; ++i) {
        const BusState bs = hw_.get_bus_state(i);
        const BusState eff = (bs == BusState::Unknown) ? BusState::Active : bs;
        if (static_cast<int>(eff) > static_cast<int>(worst)) worst = eff;
    }

    const bool degraded = (worst == BusState::Passive
                        || worst == BusState::BusOff
                        || worst == BusState::Down);
    if (degraded) {
        if (degraded_since_s_ < 0.0) degraded_since_s_ = time_s;
        // 降级持续超过去抖时间: 切断前馈力矩，用安全 PD 锁住最后已知关节位置
        if ((time_s - degraded_since_s_) >= cfg_.safehold.debounce_s) {
            for (int i = 0; i < N_LEGS; ++i) {
                leg_kp_[i]  = cfg_.safehold.kp;
                leg_kd_[i]  = cfg_.safehold.kd;
                raw_cmd_[i] = legs_[i].last_raw;
                tau_ff_[i].setZero();
            }
        }
        // 持续降级超时则触发整机紧急停机，交由主循环失能全部电机
        if (!estop_triggered_ && (time_s - degraded_since_s_) > cfg_.safehold.degraded_estop_s) {
            estop_triggered_ = true;
            std::fprintf(stderr, "[LeggedController] 紧急停机: CAN 降级超 %.1fs\n",
                         cfg_.safehold.degraded_estop_s);
            stop_flag_.store(true);
        }
    } else {
        degraded_since_s_ = -1.0;
    }
}

void LeggedController::write_commands() {
    // 统一打包下发四腿电机指令，并缓存本拍前馈力矩供下一拍接触检测器比对残差
    for (int i = 0; i < N_LEGS; ++i) {
        LegJointCommand cmd{};
        cmd.pos_des = raw_cmd_[i];
        cmd.vel_des.setZero();
        cmd.tau_ff  = tau_ff_[i];
        cmd.kp      = leg_kp_[i];
        cmd.kd      = leg_kd_[i];
        hw_.set_leg_command(i, cmd);
        legs_[i].last_tau_ff = tau_ff_[i];
    }
}

void LeggedController::log_telemetry(double time_s, ControlPhase phase) {
    if (!telem_) return;
    const auto& est = estimator_.output();
    telem::TelemRecord r{};
    r.t            = time_s;
    r.est_z        = static_cast<float>(est.pos_world.z());
    r.est_vz_world = static_cast<float>(est.vel_world.z());
    r.est_vx_body  = static_cast<float>(est.vel_body.x());
    r.est_vy_body  = static_cast<float>(est.vel_body.y());
    r.est_roll     = static_cast<float>(est.roll);
    r.est_pitch    = static_cast<float>(est.pitch);
    r.est_yaw      = static_cast<float>(std::remainder(est.yaw - cfg_.yaw_des, 2.0 * M_PI));
    r.wrench_fz    = static_cast<float>(total_wrench_force_body_.z());
    r.wrench_mx    = static_cast<float>(total_wrench_moment_body_.x());
    r.wrench_my    = static_cast<float>(total_wrench_moment_body_.y());
    r.wrench_mz    = static_cast<float>(total_wrench_moment_body_.z());

    float max_tau = 0.0f;
    for (int i = 0; i < N_LEGS; ++i) {
        r.support_w[i]   = static_cast<float>(support_weight_[i]);
        r.fbody_z[i]     = static_cast<float>(f_body_per_leg_[i].z());
        r.confidence[i]  = static_cast<float>(legs_[i].last_est.confidence);
        r.body_tgt_z[i]  = static_cast<float>(body_tgt_[i].z());
        r.foot_meas_z[i] = static_cast<float>(foot_meas_[i].p_body.z());
        r.bus_state[i]   = static_cast<uint8_t>(hw_.get_bus_state(i));

        const Eigen::Vector3d v_total = foot_meas_[i].v_body
                                      + est.ang_vel_body.cross(foot_meas_[i].p_body);
        r.foot_body_vel[i] = static_cast<float>(v_total.norm());
        max_tau = std::max(max_tau, static_cast<float>(tau_ff_[i].cwiseAbs().maxCoeff()));

        for (int j = 0; j < 3; ++j) {
            r.tau_leg[i][j]  = static_cast<float>(tau_ff_[i][j]);
            r.tau_meas[i][j] = static_cast<float>(fb_[i][j].tor);
        }
        if (is_contact_[i]) r.contact_bits |= static_cast<uint8_t>(1u << i);
    }
    r.max_tau_ff = max_tau;
    r.n_contacts = static_cast<uint8_t>(est.n_active_contacts);
    r.valid      = est.valid ? 1 : 0;
    r.phase      = static_cast<uint8_t>(phase);
    telem_->push(r);
}

void LeggedController::update(double time_s, double dt_s) {
    // 防止异常时间步长 (dt<=0) 导致微分与滤波除零
    if (dt_s <= 0.0) dt_s = 1.0 / std::max(10.0, cfg_.rate_hz);
    const double t_rel = time_s - start_time_s_;
    const bool in_startup = (t_rel < cfg_.startup.duration_s);

    // 1. 双指令源更新 (缓起立结束后才接收运动指令与 ch7 复位边沿)
    if (!in_startup) {
        update_command(time_s, dt_s);
    }
    const bool in_reset = (!in_startup && reset_active_);

    // 2. 轨迹规划与航向参考积分:
    //    主动转向时积分 yaw_des，并将误差钳位在 +-yaw_err_clamp_rad 内防打滑积分饱和
    if (!in_startup && !in_reset && std::fabs(cfg_.yawrate_cmd) > 1e-4) {
        if (!yaw0_latched_) {
            cfg_.yaw_des  = estimator_.output().yaw;
            yaw0_latched_ = true;
        }
        cfg_.yaw_des = wrap_pi(cfg_.yaw_des + cfg_.yawrate_cmd * dt_s);
        const double yaw_err = wrap_pi(cfg_.yaw_des - estimator_.output().yaw);
        const double lim = std::max(0.05, cfg_.tracking.yaw_err_clamp_rad);
        cfg_.yaw_des = wrap_pi(estimator_.output().yaw + std::clamp(yaw_err, -lim, lim));
    }
    update_planning(time_s, in_startup, in_reset);

    // 3. 逆运动学计算目标关节角 (供缓起立、复位、单腿调试与 WBC 兜底共用)
    for (int i = 0; i < N_LEGS; ++i) {
        Eigen::Vector3d raw_out, math_out;
        const bool ok = model::control_chain(
            interface_.calibration(i), interface_.kinematics(), interface_.limits(),
            body_tgt_[i], legs_[i].last_raw, raw_out, math_out, nullptr);
        raw_cmd_[i] = raw_out;
        if (ok) {
            // 仅在总线健康时持续跟踪最新有效关节角；一旦进入降级流程则冻结供 safehold 锁位
            if (degraded_since_s_ < 0.0) {
                legs_[i].last_raw = raw_out;
            }
        } else {
            ++legs_[i].ik_fail;
        }
    }

    // 4. 传感器读取、接触检测与 18-DoF 状态估计 (仅缓起立/复位/纯站立强制全支撑)
    const bool is_stand_mode = (!in_startup && !in_reset
                             && std::fabs(cfg_.gait.step_x) < 1e-4
                             && std::fabs(cfg_.gait.step_y) < 1e-4
                             && std::fabs(cfg_.gait.step_h) < 1e-4
                             && std::fabs(cfg_.yawrate_cmd) < 1e-4);
    update_sensors_and_estimation(dt_s, in_startup || in_reset || is_stand_mode);

    // 5. 支撑权重一阶低通滤波 (时间常数 15ms，平滑触地/离地切换时的力分配阶跃)
    const double sw_alpha = dt_s / (0.015 + dt_s);
    for (int i = 0; i < N_LEGS; ++i) {
        const double target = (in_startup || in_reset || is_stand_mode)
            ? 1.0
            : (is_stance_[i] ? std::clamp(confidences_[i], 0.0, 1.0) : 0.0);
        legs_[i].support_w = sw_alpha * target + (1.0 - sw_alpha) * legs_[i].support_w;
        support_weight_[i] = legs_[i].support_w;
    }

    // 6. 按运行阶段分发力控算法
    ControlPhase phase = ControlPhase::TROT;
    if (cfg_.only_leg >= 0) {
        // 分支 A: 单腿悬空调试模式 (关闭力前馈，仅运行纯关节 PD)
        phase = ControlPhase::STAND;
        for (int i = 0; i < N_LEGS; ++i) {
            tau_ff_[i].setZero();
            f_body_per_leg_[i].setZero();
            leg_kp_[i] = cfg_.startup.single_leg_kp;
            leg_kd_[i] = cfg_.startup.single_leg_kd;
        }
    } else if (in_startup || in_reset) {
        // 分支 B: 缓起立 / ch7 平滑复位 (闭链静力重力前馈 + 关节 PD)
        // 缓起立期在 grav_ramp_s 内按半余弦快速建立 100% 重力补偿，抑制起立初段下沉，
        // 同时将 kp 从 kp_start 线性渐入至 kp_end；复位期直接维持 100% 重力补偿与 kp_end。
        phase = in_startup ? ControlPhase::STARTUP : ControlPhase::RESET;
        const double s = in_startup
            ? std::clamp(t_rel / std::max(0.05, cfg_.startup.duration_s), 0.0, 1.0)
            : 1.0;
        const double grav_t = std::max(0.05, std::min(cfg_.startup.grav_ramp_s, cfg_.startup.duration_s));
        const double s_grav = in_startup ? std::clamp(t_rel / grav_t, 0.0, 1.0) : 1.0;
        const double grav_scale = 0.5 - 0.5 * std::cos(M_PI * s_grav);
        const std::array<double, N_LEGS> all_one{1.0, 1.0, 1.0, 1.0};
        compute_gravity_ff(grav_scale, all_one, tau_ff_);
        const double kp = cfg_.startup.kp_start + (cfg_.startup.kp_end - cfg_.startup.kp_start) * s;
        for (int i = 0; i < N_LEGS; ++i) {
            leg_kp_[i] = kp;
            leg_kd_[i] = cfg_.startup.kd;
        }
        wbc_was_active_ = false;
    } else {
        // 分支 C: 正常站立 / Trot 运控 (SRBD-MPC + WeightedWbc 主闭环)
        phase = is_stand_mode ? ControlPhase::STAND : ControlPhase::TROT;
        if (!wbc_was_active_) {
            // 刚从缓起立或复位切入 WBC，清空 QP 热启动避免历史对偶变量污染
            wbc_.reset();
            interface_.srbd_mpc().reset();
            if (async_mpc_) {
                async_mpc_->request_reset();
            }
            mpc_tick_cnt_ = 0;
            wbc_was_active_ = true;
        }

        const bool use_analytic_ff = !is_stand_mode;
        const bool ok_wbc = compute_wbc_step(time_s, is_stand_mode, dt_s, 1.0, use_analytic_ff);
        if (ok_wbc) {
            // WBC 求解正常: 关闭电机位置环 kp，由前馈力矩主导，仅留底层轻阻尼按支撑权重插值
            for (int i = 0; i < N_LEGS; ++i) {
                const double w_eff = (is_stand_mode || is_stance_[i]) ? support_weight_[i] : 0.0;
                leg_kp_[i] = 0.0;
                leg_kd_[i] = (1.0 - w_eff) * cfg_.tracking.kd_motor_swing
                           + w_eff * cfg_.tracking.kd_motor_stance;
            }
        } else {
            // 单拍 QP 求解异常保底: 切回闭链重力前馈 + 安全关节 PD 托住机身
            compute_gravity_ff(1.0, support_weight_, tau_ff_);
            for (int i = 0; i < N_LEGS; ++i) {
                leg_kp_[i] = cfg_.tracking.fallback_kp;
                leg_kd_[i] = cfg_.tracking.fallback_kd;
            }
        }
    }

    // 7. CAN 总线降级保护覆盖 -> 下发 12 轴指令 -> 写入异步遥测队列
    apply_bus_safehold(time_s);
    write_commands();
    log_telemetry(time_s, phase);
    ++frames_;
}

void LeggedController::stopping() {
    if (wbc_solve_cnt_ > 0) {
        const double wbc_mean = wbc_sum_us_ / static_cast<double>(wbc_solve_cnt_);
        if (async_mpc_) {
            const auto ms = async_mpc_->stats();
            std::printf("[LeggedController] QP 统计: wbc_n=%llu mean=%.1fus max=%.1fus approx=%llu; "
                        "mpc_async_n=%llu mean=%.1fus max=%.1fus fail=%llu\n",
                        static_cast<unsigned long long>(wbc_solve_cnt_),
                        wbc_mean, wbc_max_us_,
                        static_cast<unsigned long long>(wbc_approx_cnt_),
                        static_cast<unsigned long long>(ms.solve_count),
                        ms.mean_us, ms.max_us,
                        static_cast<unsigned long long>(ms.fail_count));
        } else {
            std::printf("[LeggedController] QP 统计: wbc_n=%llu mean=%.1fus max=%.1fus approx=%llu\n",
                        static_cast<unsigned long long>(wbc_solve_cnt_),
                        wbc_mean, wbc_max_us_,
                        static_cast<unsigned long long>(wbc_approx_cnt_));
        }
    }
    if (async_mpc_) {
        async_mpc_->stop();
        async_mpc_.reset();
    }
    if (telem_) {
        telem_->stop();
        telem_.reset();
    }
}

}  // namespace legged
