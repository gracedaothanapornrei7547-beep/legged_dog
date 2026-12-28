// =============================================================================
// 文件: wbc_verify_main.cpp
// 模块: legged_controllers
// 功能: 无硬件全链路自检与 500 Hz 均摊耗时基准测试工具。
// 说明: 依次校验 18-DoF KF 收敛、IMU/FLU 全链路符号、闭链解析雅可比数值差分、
//       约化动力学正定性、WeightedWbc/SRBD-MPC 求解与 4 套路面预设一致性；
//       用法: ros2 run legged_controllers wbc_verify
// =============================================================================

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include "legged_controllers/controller_config.hpp"
#include "legged_controllers/terrain_presets.hpp"
#include "legged_estimation/linear_kalman_filter.hpp"
#include "legged_interface/foot_planner/raibert_planner.hpp"
#include "legged_interface/legged_interface.hpp"
#include "legged_interface/model/closed_chain_map.hpp"
#include "legged_interface/mpc/async_srbd_mpc.hpp"
#include "legged_wbc/weighted_wbc.hpp"

int main() {
    using namespace legged;
    using Clock = std::chrono::steady_clock;

    LeggedInterface iface{};
    const auto& kin  = iface.kinematics();
    const auto& cals = iface.calibrations();

    std::printf("================================================================\n");
    std::printf("  12-DoF 并联四足运控全链路离线自检与耗时基准\n");
    std::printf("================================================================\n");

    int failures = 0;

    // ------------------------------------------------------------------
    // 1. 18-DoF 接触融合线性卡尔曼滤波器收敛校验
    // ------------------------------------------------------------------
    {
        estimator::EstimatorConfig ec{};
        ec.use_kalman_filter = true;
        estimator::LinearKalmanFilter est(ec);

        ImuData imu_s{};
        imu_s.valid = true;
        imu_s.quat  = {1.0, 0.0, 0.0, 0.0};
        imu_s.acc   = {0.0, 0.0, 1.0};
        std::array<Eigen::Vector3d, N_LEGS> feet_b{};
        std::array<Eigen::Vector3d, N_LEGS> vfeet_b{};
        for (int i = 0; i < N_LEGS; ++i) {
            feet_b[i]  = Eigen::Vector3d(robot::HIP_BODY_XY[i][0], robot::HIP_BODY_XY[i][1], -0.23);
            vfeet_b[i] = Eigen::Vector3d(-0.35, 0.0, 0.0);
        }
        const std::array<double, N_LEGS> prob{1.0, 0.0, 0.0, 1.0};
        for (int k = 0; k < 250; ++k) est.update(imu_s, feet_b, vfeet_b, prob, 0.002);
        const auto& out = est.output();
        const bool ok = (std::fabs(out.vel_world.x() - 0.35) < 0.02
                      && std::fabs(out.pos_world.z() - 0.23) < 0.01);
        std::printf("[1/10] 18-DoF 状态估计 KF: vx=%.3f (期望 0.350), z=%.3f (期望 0.230) -> %s\n",
                    out.vel_world.x(), out.pos_world.z(), ok ? "PASS" : "FAIL");
        if (!ok) ++failures;
    }

    // ------------------------------------------------------------------
    // 1b. IMU / FLU 全链路符号自检 (使用默认 EstimatorConfig)
    //     验证 LinearKalmanFilter -> WeightedWbc & RaibertPlanner 符号自洽
    // ------------------------------------------------------------------
    std::array<Eigen::Vector3d, N_LEGS> q_stand{};
    std::array<Eigen::Vector3d, N_LEGS> dq_zero{};
    for (int i = 0; i < N_LEGS; ++i) {
        const Eigen::Vector3d sc(0.0, cals[i]->stand_y_body, -0.23);
        const Eigen::Vector3d loc = cals[i]->body_to_local(sc);
        auto ik = kin.inverse_kinematics(loc.x(), loc.y(), loc.z());
        q_stand[i] = ik ? *ik : Eigen::Vector3d(0.0, 0.7, 2.2);
        dq_zero[i].setZero();
    }

    {
        constexpr double DEG2RAD = M_PI / 180.0;
        estimator::EstimatorConfig ec{};
        estimator::LinearKalmanFilter est(ec);
        raibert::RaibertConfig rcfg{};
        const std::array<Eigen::Vector3d, N_LEGS> zf{};
        const std::array<double, N_LEGS> nc{};

        // 水平静置: acc_body == (0, 0, +9.81)
        ImuData s_lvl{};
        s_lvl.valid = true;
        s_lvl.quat  = {1.0, 0.0, 0.0, 0.0};
        s_lvl.acc   = {0.0, 0.0, 1.0};
        est.update(s_lvl, zf, zf, nc, 0.002);
        const bool ok_lvl = (est.output().acc_body - Eigen::Vector3d(0.0, 0.0, 9.81)).norm() < 1e-6;

        // 抬头 (pitch = -15 deg, wy = -0.5 rad/s): grav_f.x > 0, pitch < -0.2, wy < -0.4
        const Eigen::Vector4d q_nu = estimator::LinearKalmanFilter::euler_to_quat(0.0, -15.0 * DEG2RAD, 0.0);
        const Eigen::Matrix3d R_nu = estimator::LinearKalmanFilter::quat_to_rotation(q_nu);
        const Eigen::Vector3d a_nu = R_nu.transpose() * Eigen::Vector3d(0.0, 0.0, 1.0);
        ImuData s_nu{};
        s_nu.valid = true;
        s_nu.quat  = {q_nu[0], q_nu[1], q_nu[2], q_nu[3]};
        s_nu.acc   = {a_nu.x(), a_nu.y(), a_nu.z()};
        s_nu.gyro  = {0.0, -0.5, 0.0};
        est.update(s_nu, zf, zf, nc, 0.002);
        const Eigen::Vector3d grav_nu = R_nu.transpose() * Eigen::Vector3d(0.0, 0.0, iface.total_mass() * 9.81);
        const bool ok_nu = (est.output().pitch < -0.2 && est.output().ang_vel_body.y() < -0.4 && grav_nu.x() > 0.0);

        // 右倒 (roll = +15 deg, wx = +0.5 rad/s): roll > 0.2, wx > 0.4, raibert.y < 0 (向右迈脚接住)
        const Eigen::Vector4d q_rd = estimator::LinearKalmanFilter::euler_to_quat(15.0 * DEG2RAD, 0.0, 0.0);
        const Eigen::Matrix3d R_rd = estimator::LinearKalmanFilter::quat_to_rotation(q_rd);
        const Eigen::Vector3d a_rd = R_rd.transpose() * Eigen::Vector3d(0.0, 0.0, 1.0);
        ImuData s_rd{};
        s_rd.valid = true;
        s_rd.quat  = {q_rd[0], q_rd[1], q_rd[2], q_rd[3]};
        s_rd.acc   = {a_rd.x(), a_rd.y(), a_rd.z()};
        s_rd.gyro  = {0.5, 0.0, 0.0};
        est.update(s_rd, zf, zf, nc, 0.002);
        const auto rb_rd = raibert::compute_touchdown(rcfg, est.output().ang_vel_body.x());
        const auto rb_v  = raibert::compute_touchdown(
            rcfg, Eigen::Vector3d(0.45, 0.25, 0.0), Eigen::Vector3d(0.30, 0.05, 0.0), 0.0);
        const bool ok_rd = (est.output().roll > 0.2 && est.output().ang_vel_body.x() > 0.4
                         && rb_rd.y < 0.0 && rb_v.x > 0.0 && rb_v.y > 0.0);

        // 验证 WeightedWbc 对右倒恢复力矩方向 (前左/后左减力, 前右/后右加力)
        dynamics::ReducedDynamicsState rstate_rd{};
        iface.reduced_dynamics().compute(kin, cals, Eigen::Vector3d(0, 0, 0.23), q_rd,
                                         Eigen::Vector3d::Zero(), R_rd * est.output().ang_vel_body,
                                         q_stand, dq_zero, rstate_rd);
        wbc::WeightedWbc wbc_chk{};
        wbc::WbcTask t_rd{};
        t_rd.support_weight = {1.0, 1.0, 1.0, 1.0};
        t_rd.alpha_body_des_world = R_rd * Eigen::Vector3d(-40.0, 0.0, 0.0);
        for (int i = 0; i < N_LEGS; ++i) {
            t_rd.f_ref_world[i] = Eigen::Vector3d(0.0, 0.0, iface.total_mass() * 9.81 / 4.0);
        }
        const auto wout_rd = wbc_chk.update(rstate_rd, R_rd, q_stand, dq_zero, t_rd, 0.002);
        const double fz_right_minus_left =
            (wout_rd.f_body[1].z() + wout_rd.f_body[3].z())
          - (wout_rd.f_body[0].z() + wout_rd.f_body[2].z());
        const bool ok_wbc_sign = wout_rd.success && (fz_right_minus_left > 0.0);

        const bool ok = (ec.imu_mount_yaw_deg == 0.0 && ok_lvl && ok_nu && ok_rd && ok_wbc_sign);
        std::printf("[2/10] IMU/FLU 全链路符号自检 (yaw=%.1f°): lvl=%d nu=%d rd=%d wbc_roll=%d (gx=%.1f rby=%.3f dFz_RL=%+.1fN) -> %s\n",
                    ec.imu_mount_yaw_deg, ok_lvl, ok_nu, ok_rd, ok_wbc_sign,
                    grav_nu.x(), rb_rd.y, fz_right_minus_left, ok ? "PASS" : "FAIL");
        if (!ok) ++failures;
    }

    // ------------------------------------------------------------------
    // 2. 闭链解析雅可比与漂移加速度中心差分数值校验
    // ------------------------------------------------------------------
    {
        const double eps = 1e-6;
        double max_jpa_err = 0.0, max_bp_err = 0.0, max_adr_err = 0.0;
        for (int leg_i = 0; leg_i < N_LEGS; ++leg_i) {
            const double th3 = 0.12 - 0.05 * leg_i, th1 = 0.65, th2 = 2.15;
            const double w3 = 0.7, w1 = -1.2, w2 = 1.5;
            const auto cc = kinematics::compute_leg_closed_chain(kin, *cals[leg_i], th3, th1, th2, w3, w1, w2);

            const auto p1p = kinematics::compute_leg_closed_chain(kin, *cals[leg_i], th3, th1 + eps, th2, 0, 0, 0);
            const auto p1m = kinematics::compute_leg_closed_chain(kin, *cals[leg_i], th3, th1 - eps, th2, 0, 0, 0);
            const auto p2p = kinematics::compute_leg_closed_chain(kin, *cals[leg_i], th3, th1, th2 + eps, 0, 0, 0);
            const auto p2m = kinematics::compute_leg_closed_chain(kin, *cals[leg_i], th3, th1, th2 - eps, 0, 0, 0);
            Eigen::Matrix2d J_pa_num;
            J_pa_num.col(0) = (p1p.q_p - p1m.q_p) / (2.0 * eps);
            J_pa_num.col(1) = (p2p.q_p - p2m.q_p) / (2.0 * eps);
            max_jpa_err = std::max(max_jpa_err, (cc.J_pa - J_pa_num).cwiseAbs().maxCoeff());

            const auto tp = kinematics::compute_leg_closed_chain(
                kin, *cals[leg_i], th3 + w3 * eps, th1 + w1 * eps, th2 + w2 * eps, w3, w1, w2);
            const auto tm = kinematics::compute_leg_closed_chain(
                kin, *cals[leg_i], th3 - w3 * eps, th1 - w1 * eps, th2 - w2 * eps, w3, w1, w2);
            max_bp_err  = std::max(max_bp_err,  (cc.b_p - (tp.dq_p - tm.dq_p) / (2.0 * eps)).cwiseAbs().maxCoeff());
            max_adr_err = std::max(max_adr_err, (cc.a_foot_drift_body - (tp.v_foot_body - tm.v_foot_body) / (2.0 * eps)).cwiseAbs().maxCoeff());
        }
        const bool ok = (max_jpa_err < 1e-6 && max_bp_err < 1e-5 && max_adr_err < 1e-5);
        std::printf("[3/10] 闭链解析雅可比数值校验: J_pa=%.2e  b_p=%.2e  a_drift=%.2e -> %s\n",
                    max_jpa_err, max_bp_err, max_adr_err, ok ? "PASS" : "FAIL");
        if (!ok) ++failures;
    }

    // ------------------------------------------------------------------
    // 3. 18-DoF 约化动力学正定性与 WeightedWbc 三工况 (4腿/2腿/腾空) 校验
    // ------------------------------------------------------------------
    dynamics::ReducedDynamicsState rstate{};
    const Eigen::Vector3d p_b(0.0, 0.0, 0.23);
    const Eigen::Vector4d q_wb(1.0, 0.0, 0.0, 0.0);
    const Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();

    const auto t_dyn0 = Clock::now();
    for (int k = 0; k < 100; ++k) {
        iface.reduced_dynamics().compute(kin, cals, p_b, q_wb, Eigen::Vector3d::Zero(),
                                         Eigen::Vector3d::Zero(), q_stand, dq_zero, rstate);
    }
    const double dyn_us = std::chrono::duration<double, std::micro>(Clock::now() - t_dyn0).count() / 100.0;

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 18, 18>> eig(rstate.M_bar);
    const double min_eig = eig.eigenvalues().minCoeff();
    const bool ok_com = (iface.reduced_dynamics().config().base_com_body.norm() < 1e-12);
    const bool ok_dyn = (min_eig > 0.0 && rstate.M_bar.allFinite() && rstate.h_bar.allFinite() && ok_com);
    std::printf("[4/10] 18-DoF 约化动力学: m=%.2fkg, com=(%.3f,%.3f,%.3f), min_eig(M_bar)=%.4e, 耗时=%.1f us -> %s\n",
                rstate.total_mass,
                iface.reduced_dynamics().config().base_com_body.x(),
                iface.reduced_dynamics().config().base_com_body.y(),
                iface.reduced_dynamics().config().base_com_body.z(),
                min_eig, dyn_us, ok_dyn ? "PASS" : "FAIL");
    if (!ok_dyn) ++failures;

    wbc::WeightedWbc wbc{};
    wbc::WbcOutput wout{};
    double wbc_us = 0.0;
    {
        wbc::WbcTask task4{};
        task4.support_weight = {1.0, 1.0, 1.0, 1.0};
        for (int i = 0; i < N_LEGS; ++i) {
            task4.f_ref_world[i] = Eigen::Vector3d(0.0, 0.0, rstate.total_mass * 9.81 / 4.0);
        }
        wout = wbc.update(rstate, R_wb, q_stand, dq_zero, task4, 0.002);
        const bool ok4 = wout.success && wout.max_tau_abs <= wbc.config().tau_max + 1e-3;
        std::printf("[5/10] WeightedWbc (4腿支撑): ok=%d approx=%d iter=%d pr=%.2e dr=%.2e max_tau=%.2fNm -> %s\n",
                    wout.success, wout.used_approx, wout.qp_status.iterations,
                    wout.qp_status.primal_res, wout.qp_status.dual_res,
                    wout.max_tau_abs, ok4 ? "PASS" : "FAIL");
        if (!ok4) ++failures;

        wbc::WbcTask task2{};
        task2.support_weight = {1.0, 0.0, 0.0, 1.0};
        task2.f_ref_world[0] = Eigen::Vector3d(0.0, 0.0, rstate.total_mass * 9.81 * 0.5);
        task2.f_ref_world[3] = Eigen::Vector3d(0.0, 0.0, rstate.total_mass * 9.81 * 0.5);
        task2.a_swing_des_world[1] = Eigen::Vector3d(0.0, 0.0, 2.0);
        task2.a_swing_des_world[2] = Eigen::Vector3d(0.0, 0.0, 2.0);

        const auto tw0 = Clock::now();
        for (int k = 0; k < 50; ++k) {
            wout = wbc.update(rstate, R_wb, q_stand, dq_zero, task2, 0.002);
        }
        wbc_us = std::chrono::duration<double, std::micro>(Clock::now() - tw0).count() / 50.0;
        const bool ok2 = wout.success && wout.max_tau_abs <= wbc.config().tau_max + 1e-3;
        std::printf("[6/10] WeightedWbc (2腿对角): ok=%d approx=%d iter=%d max_tau=%.2fNm, 耗时=%.1f us -> %s\n",
                    wout.success, wout.used_approx, wout.qp_status.iterations,
                    wout.max_tau_abs, wbc_us, ok2 ? "PASS" : "FAIL");
        if (!ok2) ++failures;

        wbc::WbcTask task0{};
        task0.support_weight = {0.0, 0.0, 0.0, 0.0};
        for (int i = 0; i < N_LEGS; ++i) task0.a_swing_des_world[i] = Eigen::Vector3d(0.0, 0.0, 3.0);
        wout = wbc.update(rstate, R_wb, q_stand, dq_zero, task0, 0.002);
        const bool ok0 = wout.success;
        std::printf("[7/10] WeightedWbc (全摆动/腾空): ok=%d approx=%d iter=%d max_tau=%.2fNm -> %s\n",
                    wout.success, wout.used_approx, wout.qp_status.iterations,
                    wout.max_tau_abs, ok0 ? "PASS" : "FAIL");
        if (!ok0) ++failures;
    }

    // ------------------------------------------------------------------
    // 4. SRBD Convex MPC 求解与耗时校验
    // ------------------------------------------------------------------
    double mpc_us = 0.0;
    {
        auto& mpc = iface.srbd_mpc();
        planning::SrbdMpcInput minp{};
        minp.pos_world     = p_b;
        minp.z_des         = 0.23;
        minp.vel_des_world = Eigen::Vector3d(0.3, 0.0, 0.0);
        for (int i = 0; i < N_LEGS; ++i) minp.foot_rel_world[i] = rstate.p_foot_world[i] - p_b;
        minp.contact_table = planning::SrbdMpc::build_gait_contact_table(
            0.0, 0.40, 0.60, {0.5, 0.0, 0.0, 0.5}, mpc.config().dt_mpc, false);

        planning::SrbdMpcOutput mout{};
        const auto tm0 = Clock::now();
        for (int k = 0; k < 20; ++k) mout = mpc.solve(minp);
        mpc_us = std::chrono::duration<double, std::micro>(Clock::now() - tm0).count() / 20.0;
        const bool ok_mpc = mout.success && std::isfinite(mout.f_ref_world[1].z());
        std::printf("[8/10] SRBD-MPC 凸优化: ok=%d iter=%d f_ref_z=[%.1f, %.1f, %.1f, %.1f]N, 耗时=%.1f us -> %s\n",
                    mout.success, mout.qp_status.iterations,
                    mout.f_ref_world[0].z(), mout.f_ref_world[1].z(),
                    mout.f_ref_world[2].z(), mout.f_ref_world[3].z(),
                    mpc_us, ok_mpc ? "PASS" : "FAIL");
        if (!ok_mpc) ++failures;
    }

    // ------------------------------------------------------------------
    // 5. 常见路面预设一致性校验 (MPC/WBC mu 同步与可解性)
    // ------------------------------------------------------------------
    {
        bool ok_all = true;
        const TerrainPreset presets[4] = {
            TerrainPreset::NORMAL_FLAT,
            TerrainPreset::SLIPPERY_TILE,
            TerrainPreset::GRASS_GRAVEL,
            TerrainPreset::SLOPE_RAMP
        };
        for (auto p : presets) {
            ControllerConfig tc{};
            apply_terrain_preset(tc, p);
            if (std::fabs(tc.srbd_mpc.mu - tc.wbc.mu) > 1e-12) ok_all = false;
            wbc::WeightedWbc pw(tc.wbc);
            wbc::WbcTask pt{};
            pt.support_weight = {1.0, 1.0, 1.0, 1.0};
            for (int i = 0; i < N_LEGS; ++i) {
                pt.f_ref_world[i] = Eigen::Vector3d(0.0, 0.0, rstate.total_mass * 9.81 / 4.0);
            }
            const auto po = pw.update(rstate, R_wb, q_stand, dq_zero, pt, 0.002);
            if (!po.success) ok_all = false;
        }
        std::printf("[9/10] 地面工况预设 (flat/slippery/grass/slope): -> %s\n",
                    ok_all ? "PASS" : "FAIL");
        if (!ok_all) ++failures;
    }

    // ------------------------------------------------------------------
    // 6. 块对角 MPC 等价性与无等待 AsyncSrbdMpc 代号隔离校验
    // ------------------------------------------------------------------
    {
        auto mpc_cfg = iface.srbd_mpc().config();
        mpc_cfg.qp_settings.warm_start = false;
        planning::SrbdMpc mpc_dense(mpc_cfg);
        planning::SrbdMpc mpc_blk(mpc_cfg);

        auto make_inp = [&](double t_phase) {
            planning::SrbdMpcInput minp{};
            minp.pos_world     = p_b;
            minp.z_des         = 0.23;
            minp.vel_des_world = Eigen::Vector3d(0.35, -0.08, 0.0);
            for (int i = 0; i < N_LEGS; ++i) {
                minp.foot_rel_world[i] = rstate.p_foot_world[i] - p_b;
            }
            minp.contact_table = planning::SrbdMpc::build_gait_contact_table(
                t_phase, 0.40, 0.60, {0.5, 0.0, 0.0, 0.5}, mpc_cfg.dt_mpc, false);
            return minp;
        };

        double max_blk_diff = 0.0;
        bool ok_eq = true;
        const double phases[2] = {0.0, 0.15};
        for (double ph : phases) {
            const auto inp = make_inp(ph);
            const auto od = mpc_dense.solve_dense(inp);
            const auto ob = mpc_blk.solve(inp);
            if (!od.success || !ob.success) {
                ok_eq = false;
                continue;
            }
            for (int i = 0; i < N_LEGS; ++i) {
                max_blk_diff = std::max(
                    max_blk_diff, (od.f_ref_world[i] - ob.f_ref_world[i]).cwiseAbs().maxCoeff());
            }
        }
        ok_eq = ok_eq && (max_blk_diff < 1e-8);

        planning::AsyncSrbdMpc async_mpc(mpc_cfg);
        async_mpc.start();

        auto poll_until = [&](planning::SrbdMpcOutput& out) {
            const auto t0 = Clock::now();
            while (std::chrono::duration<double, std::milli>(Clock::now() - t0).count() < 100.0) {
                if (async_mpc.try_get_latest(out)) return true;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            return false;
        };

        const auto inp0 = make_inp(0.0);
        const auto ref0 = mpc_blk.solve(inp0);
        async_mpc.submit(inp0);
        planning::SrbdMpcOutput aout0{};
        const bool got0 = poll_until(aout0);
        double async_diff0 = 1e9;
        if (got0 && aout0.success) {
            async_diff0 = 0.0;
            for (int i = 0; i < N_LEGS; ++i) {
                async_diff0 = std::max(
                    async_diff0, (aout0.f_ref_world[i] - ref0.f_ref_world[i]).cwiseAbs().maxCoeff());
            }
        }

        // 复位代号隔离: 先提交并等待完成，再递增代号但不重提，必须读不到旧解
        async_mpc.submit(inp0);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        async_mpc.request_reset();
        planning::SrbdMpcOutput stale{};
        const bool isolated = !async_mpc.try_get_latest(stale);

        // 复位后新请求必须正常收敛
        const auto inp1 = make_inp(0.15);
        const auto ref1 = mpc_blk.solve(inp1);
        async_mpc.submit(inp1);
        planning::SrbdMpcOutput aout1{};
        const bool got1 = poll_until(aout1);
        double async_diff1 = 1e9;
        if (got1 && aout1.success) {
            async_diff1 = 0.0;
            for (int i = 0; i < N_LEGS; ++i) {
                async_diff1 = std::max(
                    async_diff1, (aout1.f_ref_world[i] - ref1.f_ref_world[i]).cwiseAbs().maxCoeff());
            }
        }
        async_mpc.stop();

        const bool ok_async = got0 && got1 && isolated && (async_diff0 < 1e-8) && (async_diff1 < 1e-8);
        const bool ok10 = ok_eq && ok_async;
        std::printf("[10/10] 块对角 MPC & AsyncSrbdMpc: blk_diff=%.2eN async_diff=%.2eN/%.2eN isolated=%d -> %s\n",
                    max_blk_diff, async_diff0, async_diff1, isolated, ok10 ? "PASS" : "FAIL");
        if (!ok10) ++failures;
    }

    std::printf("----------------------------------------------------------------\n");
    std::printf("  500Hz 均摊预算: dyn=%.1f + wbc=%.1f + mpc/12=%.1f = %.1f us / 2000 us\n",
                dyn_us, wbc_us, mpc_us / 12.0, dyn_us + wbc_us + mpc_us / 12.0);
    std::printf("  总结果: %s (失败项=%d)\n", failures == 0 ? "ALL PASS" : "HAS FAILURES", failures);
    std::printf("================================================================\n");
    return failures == 0 ? 0 : 1;
}
