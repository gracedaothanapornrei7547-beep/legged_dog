// =============================================================================
// 文件: closed_chain_map.hpp
// 模块: legged_interface/model
// 功能: 计算五连杆并联闭链（含 60 deg 斜轴）的一阶/二阶解析投影映射。
// 说明: 零堆分配（适合 500Hz）；定义被动角 q_p = [wrap(alpha1-th1), wrap(alpha2-th2)]^T、
//       dq_p = J_pa * [w1, w2]^T、ddq_p = J_pa * [ddth1, ddth2]^T + b_p，并组装整机
//       26 维树状坐标到 18 维独立坐标的切空间投影矩阵 T (26x18) 与偏置 b_t (26x1)。
// =============================================================================

#pragma once

#include <array>
#include <Eigen/Core>

#include "legged_common/types.hpp"
#include "legged_interface/model/leg_calibration.hpp"
#include "legged_interface/model/leg_kinematics.hpp"

namespace legged {
namespace kinematics {

using legged::WB_TREE_DOF;
using legged::WB_IND_DOF;

// 单腿闭链解析量
struct LegClosedChain {
    FKResult fk{};

    // 2D 闭链从动杆绝对倾角与相对被动关节角 (rad, rad/s)
    Eigen::Vector2d alpha{0.0, 0.0};    // [alpha1, alpha2] 从动杆 AB, CB 在平面内的绝对倾角
    Eigen::Vector2d dalpha{0.0, 0.0};   // [dalpha1, dalpha2] 对应角速度
    Eigen::Vector2d q_p{0.0, 0.0};      // [qp1, qp2] 相对被动关节角: wrap(alpha_i - th_i)
    Eigen::Vector2d dq_p{0.0, 0.0};     // [dqp1, dqp2] 相对被动关节角速度

    // 一阶/二阶闭链雅可比与偏置 (相对主动角 [th1, th2])
    Eigen::Matrix2d J_alpha{Eigen::Matrix2d::Zero()}; // d[alpha1, alpha2] / d[th1, th2]
    Eigen::Matrix2d J_pa{Eigen::Matrix2d::Zero()};    // d[qp1, qp2] / d[th1, th2] = J_alpha - I_2
    Eigen::Vector2d b_p{0.0, 0.0};                    // Jdot_pa * [w1, w2] (rad/s^2)
    double          det_M = 0.0;                      // AB x CB 闭链约束行列式 (奇异判定)
    bool            near_singular = false;

    // 3D Rodrigues 完整旋转矩阵 (local 2D -> local 3D)
    Eigen::Matrix3d R_th3{Eigen::Matrix3d::Identity()};

    // 足端运动学 (local 系与机身 FLU 系，单位: m, m/s, m/s^2)
    Eigen::Vector3d p_foot_local{0.0, 0.0, 0.0};
    Eigen::Vector3d v_foot_local{0.0, 0.0, 0.0};
    Eigen::Vector3d a_foot_drift_local{0.0, 0.0, 0.0};
    Mat3x3          J_foot_local{Mat3x3::Zero()};

    Eigen::Vector3d p_foot_body{0.0, 0.0, 0.0};        // 含髋关节偏移 HIP_BODY_XY
    Eigen::Vector3d v_foot_body{0.0, 0.0, 0.0};
    Eigen::Vector3d a_foot_drift_body{0.0, 0.0, 0.0};  // 固定机身时 Jdot_foot_body * dq_a
    Mat3x3          J_foot_body{Mat3x3::Zero()};       // S_i * J_foot_local
};

// 整机 26 -> 18 切空间投影结果
struct WholeBodyClosedChain {
    std::array<LegClosedChain, N_LEGS> legs{};
    Eigen::Matrix<double, 8, 1>  q_p{Eigen::Matrix<double, 8, 1>::Zero()};
    Eigen::Matrix<double, 8, 1>  dq_p{Eigen::Matrix<double, 8, 1>::Zero()};
    Eigen::Matrix<double, WB_TREE_DOF, WB_IND_DOF> T{Eigen::Matrix<double, WB_TREE_DOF, WB_IND_DOF>::Zero()};
    Eigen::Matrix<double, WB_TREE_DOF, 1> b_t{Eigen::Matrix<double, WB_TREE_DOF, 1>::Zero()};
};

// 计算单腿闭链一阶/二阶解析量 (输入顺序: math 角 th3/th1/th2 [rad], 角速度 w3/w1/w2 [rad/s])
LegClosedChain compute_leg_closed_chain(const LegKinematics& kin,
                                        const robot::LegCalibration& cal,
                                        double th3, double th1, double th2,
                                        double w3,  double w1,  double w2);

// 组装整机 26 -> 18 切空间投影矩阵 T 与加速度偏置 b_t
WholeBodyClosedChain compute_whole_body_closed_chain(
    const LegKinematics& kin,
    const std::array<const robot::LegCalibration*, N_LEGS>& cals,
    const std::array<Eigen::Vector3d, N_LEGS>& q_math,
    const std::array<Eigen::Vector3d, N_LEGS>& dq_math);

// 返回指定腿在机身 FLU 系下的斜轴单位向量 u_th3_body 与平面五连杆转轴 a_plane_body
void leg_urdf_axes_body(const robot::LegCalibration& cal,
                        double gamma_rad,
                        Eigen::Vector3d& u_th3_body,
                        Eigen::Vector3d& a_plane_body);

}  // namespace kinematics
}  // namespace legged
