// =============================================================================
// 文件: foot_measure.hpp
// 模块: legged_interface/model
// 功能: 将单腿实测电机角位置/角速度转换为 local 与 body 系下的足端位置与速度。
// 说明: 坐标系为单腿 local 系与机身 FLU 系 (p_body 含髋偏移 hip_xy)；零堆分配。
// =============================================================================

#pragma once

#include <Eigen/Core>

#include "legged_interface/model/leg_calibration.hpp"
#include "legged_interface/model/leg_kinematics.hpp"

namespace legged {
namespace kinematics {

struct FootMeas {
    Eigen::Vector3d math{0.0, 0.0, 0.0};     // 实测 math 关节角 (th3, th1, th2) [rad]
    Eigen::Vector3d p_local{0.0, 0.0, 0.0};  // 足端位置 (local 系) [m]
    Eigen::Vector3d v_local{0.0, 0.0, 0.0};  // 足端速度 (local 系) = J * dq [m/s]
    Eigen::Vector3d p_body{0.0, 0.0, 0.0};   // 足端位置 (body FLU 系，含 hip_xy 偏置) [m]
    Eigen::Vector3d v_body{0.0, 0.0, 0.0};   // 足端速度 (body FLU 系) [m/s]
};

inline FootMeas measure_foot(const LegKinematics& kin, const robot::LegCalibration& cal,
                             const Eigen::Vector3d& raw_pos, const Eigen::Vector3d& raw_vel,
                             const Eigen::Vector2d& hip_xy) {
    FootMeas m;
    // 步骤 1: raw 关节角转为 math 关节角
    m.math = cal.raw_to_math_angles(raw_pos[0], raw_pos[1], raw_pos[2]);
    // 步骤 2: 正运动学求解 local 系足端位置
    const FKResult fk = kin.forward_kinematics(m.math[0], m.math[1], m.math[2]);
    m.p_local = Eigen::Vector3d(fk.act_x, fk.act_y, fk.act_z);
    // 步骤 3: raw 关节速度转为 math 速度并经 Jacobian 计算足端线速度
    const Eigen::Vector3d dq = cal.raw_to_math_velocities(raw_vel[0], raw_vel[1], raw_vel[2]);
    Mat3x3 J;
    kin.jacobian(m.math[0], m.math[1], m.math[2], dq[0], dq[1], dq[2], fk, J, m.v_local);
    // 步骤 4: 转换到机身 FLU 系并加上髋关节安装偏置 hip_xy
    m.p_body = cal.local_to_body(m.p_local);
    m.p_body.x() += hip_xy[0];
    m.p_body.y() += hip_xy[1];
    m.v_body = cal.local_to_body(m.v_local);
    return m;
}

}  // namespace kinematics
}  // namespace legged
