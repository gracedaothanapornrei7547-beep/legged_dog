// =============================================================================
// 文件: legged_controller.hpp
// 模块: legged_controllers
// 功能: 12-DoF 并联四足顶层主控制器接口声明 (SRBD-MPC + WeightedWbc)。
// 说明: 1. 纯 C++17，不依赖 OS 头文件；实时 update() 路径 500 Hz 零堆分配。
//       2. 统一使用标准右手 FLU 机身系 / ENU 世界系；涵盖缓起立、ch7 平滑复位、
//          站立/Trot 运控、单拍 QP 异常重力前馈兜底与 CAN 总线降级安全保持。
// =============================================================================

#pragma once

#include <array>
#include <atomic>
#include <memory>

#include <Eigen/Core>

#include "legged_common/controller_base.hpp"
#include "legged_common/telemetry_log.hpp"
#include "legged_common/types.hpp"
#include "legged_controllers/controller_config.hpp"
#include "legged_estimation/contact_detector.hpp"
#include "legged_estimation/contact_estimator.hpp"
#include "legged_estimation/linear_kalman_filter.hpp"
#include "legged_hw/legged_hw.hpp"
#include "legged_interface/legged_interface.hpp"
#include "legged_interface/model/foot_measure.hpp"
#include "legged_interface/mpc/async_srbd_mpc.hpp"
#include "legged_wbc/weighted_wbc.hpp"

namespace legged {

// 单腿运行时上下文缓存 (零堆分配复用)
struct LegRuntimeCtx {
    Eigen::Vector3d body0{0.0, 0.0, -0.23};          // 起立/复位插值起点足端位置 (相对髋, body FLU, m)
    Eigen::Vector3d stance_center{0.0, 0.0, -0.23};  // 站立中心目标足端位置 (相对髋, body FLU, m)
    Eigen::Vector3d last_raw{0.0, 0.0, 0.0};         // 上一拍电机原始位置 (rad, 用于 IK 初值与故障保持)
    Eigen::Vector3d last_tau_ff{0.0, 0.0, 0.0};      // 上一拍下发的前馈力矩 (Nm, 供接触检测参考)

    int    ik_fail      = 0;     // 逆运动学失败累计次数
    double prev_tgt_z   = 0.0;   // 上一拍目标足端 z (m, 差分估期望垂向速度)
    double support_w    = 1.0;   // 低通滤波后的支撑权重 [0, 1]

    contact::ContactDetector detector{};
    contact::ContactEstimate last_est{};
};

class LeggedController : public ControllerBase {
public:
    LeggedController(ControllerConfig& cfg,
                     LeggedHW& hw,
                     std::atomic<bool>& stop_flag);

    bool init() override;
    void starting(double time_s) override;
    void update(double time_s, double dt_s) override;
    void stopping() override;

    // 触发非阻塞平滑复位 (例如 SBUS ch7 高档上升沿)
    void trigger_reset(double time_s);

    // 当前仲裁生效的指令源 (供遥测与状态监控使用)
    enum class ActiveCmdSource : uint8_t {
        NONE    = 0,
        SBUS    = 1,
        CMD_VEL = 2
    };

    // 只读运行状态访问接口 (供诊断、遥测与离线校验)
    const estimator::EstimatorOutput& state_estimate() const { return estimator_.output(); }
    const std::array<bool, N_LEGS>& contacts() const { return is_contact_; }
    const std::array<Eigen::Vector3d, N_LEGS>& last_f_body() const { return f_body_per_leg_; }
    const std::array<Eigen::Vector3d, N_LEGS>& last_tau_ff() const { return tau_ff_; }
    ActiveCmdSource active_cmd_source() const { return active_cmd_source_; }

private:
    enum class ControlPhase : uint8_t {
        STARTUP = 0,
        TROT    = 1,
        RESET   = 2,
        STAND   = 3
    };

    void update_sensors_and_estimation(double dt_s, bool force_all_stance);
    void update_command(double time_s, double dt_s);
    void update_planning(double time_s, bool in_startup, bool in_reset);
    void compute_gravity_ff(double grav_scale,
                            const std::array<double, N_LEGS>& weights,
                            std::array<Eigen::Vector3d, N_LEGS>& tau_out);
    bool compute_wbc_step(double time_s,
                          bool is_stand_mode,
                          double dt_s,
                          double grav_scale,
                          bool use_analytic_ff);
    void apply_bus_safehold(double time_s);
    void write_commands();
    void log_telemetry(double time_s, ControlPhase phase);

    ControllerConfig&  cfg_;
    LeggedHW&          hw_;
    std::atomic<bool>& stop_flag_;

    LeggedInterface               interface_{};
    estimator::LinearKalmanFilter estimator_{};
    contact::ContactEstimator     contact_est_{};
    wbc::WeightedWbc              wbc_{};
    dynamics::ReducedDynamicsState dyn_state_{};

    std::unique_ptr<telem::TelemetryLogger> telem_;
    std::unique_ptr<planning::AsyncSrbdMpc> async_mpc_;

    std::array<LegRuntimeCtx, N_LEGS>             legs_{};
    std::array<std::array<MotorFeedback, 3>, N_LEGS> fb_{};
    std::array<kinematics::FootMeas, N_LEGS>      foot_meas_{};
    std::array<Eigen::Vector3d, N_LEGS>           dq_math_{};
    std::array<Eigen::Vector3d, N_LEGS>           body_tgt_{};
    std::array<Eigen::Vector3d, N_LEGS>           body_vel_tgt_{};
    std::array<Eigen::Vector3d, N_LEGS>           body_acc_tgt_{};
    std::array<Eigen::Vector3d, N_LEGS>           raw_cmd_{};
    std::array<double, N_LEGS>                    confidences_{};
    std::array<bool, N_LEGS>                      is_stance_{true, true, true, true};
    std::array<bool, N_LEGS>                      is_contact_{true, true, true, true};
    std::array<double, N_LEGS>                    support_weight_{1.0, 1.0, 1.0, 1.0};
    std::array<Eigen::Vector3d, N_LEGS>           mpc_f_ref_world_{};
    std::array<Eigen::Vector3d, N_LEGS>           f_body_per_leg_{};
    std::array<Eigen::Vector3d, N_LEGS>           tau_ff_{};
    std::array<double, N_LEGS>                    leg_kp_{};
    std::array<double, N_LEGS>                    leg_kd_{};

    Eigen::Vector3d total_wrench_force_body_{0.0, 0.0, 0.0};
    Eigen::Vector3d total_wrench_moment_body_{0.0, 0.0, 0.0};

    raibert::TouchdownLatch td_latch_{};

    // 状态机与平滑变量
    double start_time_s_    = 0.0;
    double reset_start_s_   = 0.0;
    bool   reset_active_    = false;
    bool   yaw0_latched_    = false;   // 是否已锁存初始航向作为 yaw_des
    bool   wbc_was_active_  = false;   // 切入 WBC 前用于重置 QP 热启动
    bool   pitch_enabled_   = true;    // SBUS ch6 控制的俯仰姿态权重使能
    bool   ch7_was_high_      = false; // ch7 高档边沿检测锁存
    bool   sbus_idle_logged_  = false; // 避免 SBUS 丢失期间刷屏打印
    ActiveCmdSource active_cmd_source_ = ActiveCmdSource::NONE;
    int    mpc_tick_cnt_      = 0;     // SRBD-MPC 降频分频计数器

    double stance_z_target_ = -0.23;   // 站高目标值 (限速斜坡前, m)
    double eff_step_x_      = 0.0;     // 仲裁/平滑后的实际前向步幅 (m)
    double eff_step_y_      = 0.0;     // 仲裁/平滑后的实际横向步幅 (m)
    double eff_step_h_      = 0.0;     // 仲裁/平滑后的实际抬腿高度 (m)
    double eff_yaw_         = 0.0;     // 仲裁/平滑后的实际偏航角速度 (rad/s)

    // CAN 总线降级监控与帧计数
    double degraded_since_s_ = -1.0;   // <0 表示总线健康，>=0 记录首次进入降级的时间戳 (s)
    bool   estop_triggered_  = false;  // 防止超时紧急停机重复打印
    std::uint64_t frames_    = 0;

    // 500 Hz WBC 求解耗时统计 (仅主线程写入)
    std::uint64_t wbc_solve_cnt_  = 0;
    std::uint64_t wbc_approx_cnt_ = 0;
    double        wbc_sum_us_     = 0.0;
    double        wbc_max_us_     = 0.0;
};

}  // namespace legged
