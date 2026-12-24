// =============================================================================
// 文件: wbc_base.hpp
// 模块: legged_wbc
// 功能: 定义全身控制器 (WBC) 统一任务输入、输出结构与抽象基类
// 说明: 任务加速度与参考反力均在 ENU 世界系表达；输出广义加速度、足端反力、
//       主动关节前馈力矩与一步积分参考角，面向 500Hz 实时控制环零堆分配设计。
// =============================================================================

#pragma once

#include <array>
#include <Eigen/Core>

#include "legged_common/admm_qp.hpp"
#include "legged_common/types.hpp"
#include "legged_interface/model/reduced_dynamics.hpp"

namespace legged {
namespace wbc {

// WBC 单帧任务输入 (世界系 ENU)
struct WbcTask {
    std::array<double, N_LEGS> support_weight{1.0, 1.0, 1.0, 1.0};  // 各腿支撑权重 [0, 1] (FL FR BL BR)

    Eigen::Vector3d a_body_des_world{0.0, 0.0, 0.0};      // 机身质心期望线加速度 (m/s^2)
    Eigen::Vector3d alpha_body_des_world{0.0, 0.0, 0.0};  // 机身期望角加速度 (rad/s^2)

    Eigen::Vector3d pos_weight_scale{1.0, 1.0, 1.0};      // 质心加速度权重倍率 (世界系 x/y/z)
    Eigen::Vector3d ori_weight_scale{1.0, 1.0, 1.0};      // 姿态加速度权重倍率 (机身系 roll/pitch/yaw)

    std::array<Eigen::Vector3d, N_LEGS> a_swing_des_world{};  // 摆动足期望操作空间加速度 (m/s^2)
    std::array<Eigen::Vector3d, N_LEGS> f_ref_world{};        // MPC 给出的参考地面反力 (N)
};

// WBC 单帧求解输出
struct WbcOutput {
    bool success     = false;  // true 表示解有效且可用于电机下发
    bool used_approx = false;  // true 表示未严格达容差但残差在工程容忍范围内
    qp::AdmmStatus qp_status{};

    Eigen::Matrix<double, WB_IND_DOF, 1> dv_18{Eigen::Matrix<double, WB_IND_DOF, 1>::Zero()};  // 广义加速度 [a_b^w, alpha_b^w, ddq_a]
    std::array<Eigen::Vector3d, N_LEGS> f_world{};      // 足端地面反力 (世界系 ENU, N)
    std::array<Eigen::Vector3d, N_LEGS> f_body{};       // 足端地面反力 (机身系 FLU, N)
    std::array<Eigen::Vector3d, N_LEGS> tau_math{};     // 主动关节前馈力矩 (Nm, 数学系顺序: th3, th1, th2)
    std::array<Eigen::Vector3d, N_LEGS> q_math_next{};  // 按 dt_int 一步积分后的期望关节角 (rad)
    double max_tau_abs = 0.0;                           // 12 轴前馈力矩最大绝对值 (Nm)
};

class WbcBase {
public:
    virtual ~WbcBase() = default;

    // 清除求解器热启动缓存，用于模式切换或异常恢复后重起
    virtual void reset() = 0;

    // 计算单帧 WBC 力矩与一步积分参考角，dt_int 为积分步长 (s, 默认 500Hz = 0.002 s)
    virtual WbcOutput update(const dynamics::ReducedDynamicsState& dyn,
                             const Eigen::Matrix3d& R_wb,
                             const std::array<Eigen::Vector3d, N_LEGS>& q_math,
                             const std::array<Eigen::Vector3d, N_LEGS>& dq_math,
                             const WbcTask& task,
                             double dt_int = 0.002) = 0;
};

}  // namespace wbc
}  // namespace legged
