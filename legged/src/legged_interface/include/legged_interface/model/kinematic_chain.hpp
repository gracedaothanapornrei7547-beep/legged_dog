// =============================================================================
// 文件: kinematic_chain.hpp
// 模块: legged_interface/model
// 功能: 将机身系足端目标位置转换为电机 raw 关节角命令的纯运动学链路。
// 说明: 依次执行 body->local 翻号、工作空间裁剪、th2 软监督 + 限位感知 IK、
//       以及 math->raw 转换；500Hz 实时路径零堆分配。
// =============================================================================

#pragma once

#include <Eigen/Core>

#include "legged_interface/model/leg_calibration.hpp"
#include "legged_interface/model/leg_kinematics.hpp"

namespace legged {
namespace model {

struct ControlChainDebug {
    int    fail_step = 0;  // 0 = 成功, 1 = IK 无解
    double th3 = 0.0, th1 = 0.0, th2 = 0.0;  // 解算出的 math 关节角 (rad)
    double fk_err = 0.0, jump = 0.0;         // 调试误差与跳变记录 (m, rad)
    Eigen::Vector3d local_tgt{0.0, 0.0, 0.0}; // 裁剪/软监督后的 local 系目标 (m)
};

// 将 body_tgt (相对髋关节, body FLU 系, m) 转换为电机 raw_out 与 math_out (rad)。
// 成功返回 true 并更新 last_raw；IK 几何无解返回 false 并沿用 last_raw。
bool control_chain(const robot::LegCalibration& cal,
                   const kinematics::LegKinematics& kin,
                   const robot::JointLimits& limits,
                   const Eigen::Vector3d& body_tgt,
                   Eigen::Vector3d& last_raw,
                   Eigen::Vector3d& raw_out,
                   Eigen::Vector3d& math_out,
                   ControlChainDebug* dbg = nullptr);

}  // namespace model
}  // namespace legged
