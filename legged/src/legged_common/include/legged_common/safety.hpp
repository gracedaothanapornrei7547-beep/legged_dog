// =============================================================================
// 文件: safety.hpp
// 模块: legged_common
// 功能: 提供控制链路通用的数值限幅、非有限值清零与力矩安全保护工具
// 说明: 均为无状态内联函数，零堆分配，用于在 500Hz 指令下发前拦截 NaN/Inf 和超限力矩。
// =============================================================================

#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Core>

namespace legged {
namespace safety {

// 将标量钳位到闭区间 [low, high]
inline double clamp(double value, double low, double high) {
    return std::max(low, std::min(high, value));
}

// 拦截 NaN/Inf，异常值统一回落到 0.0 避免污染电机指令
inline double finite_or_zero(double value) {
    return std::isfinite(value) ? value : 0.0;
}

// 对单轴电机力矩 (Nm) 先过滤非有限值，再对称限幅至 [-max_nm, max_nm]
inline double clamp_torque(double torque, double max_nm) {
    return clamp(finite_or_zero(torque), -max_nm, max_nm);
}

// 对单腿三轴电机力矩向量 (Nm) 逐轴执行安全清零与对称限幅
inline Eigen::Vector3d clamp_torque_vector(const Eigen::Vector3d& tau, double max_nm) {
    return {clamp_torque(tau.x(), max_nm),
            clamp_torque(tau.y(), max_nm),
            clamp_torque(tau.z(), max_nm)};
}

}  // namespace safety
}  // namespace legged
