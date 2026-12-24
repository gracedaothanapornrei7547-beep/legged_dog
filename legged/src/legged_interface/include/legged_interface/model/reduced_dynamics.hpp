// =============================================================================
// 文件: reduced_dynamics.hpp
// 模块: legged_interface/model
// 功能: 12-DoF 五连杆并联四足的 18-DoF 闭链约化全身动力学求解器。
// 说明: 500Hz 实时路径零堆分配；动力学方程 M_bar(18x18) * dv_18 + h_bar(18) =
//       [0_6; I_12] * tau_a + J_c^T * f_c，广义速度 v_18 = [v_b^w, omega_b^w, dq_a]；
//       机身 FLU / 世界 ENU，质量与惯量参数按 6061 铝实机称重与装配汇总（整机 11.52 kg）。
// =============================================================================

#pragma once

#include <array>
#include <Eigen/Core>

#include "legged_common/types.hpp"
#include "legged_interface/model/closed_chain_map.hpp"
#include "legged_interface/model/leg_calibration.hpp"
#include "legged_interface/model/leg_kinematics.hpp"

namespace legged {
namespace dynamics {

struct ReducedDynamicsConfig {
    // 机身质量与惯量 (6061 铝机身框架与整机装配实机称重汇总，整机总重 11.52 kg)
    // base_mass = 6061 铝机身框架 (~2.86 kg) + 12 台 RS02 及髋座 (~5.24 kg) + 电池/主机/PCB/IMU (~1.50 kg)
    double          base_mass = 9.60;                               // kg
    Eigen::Vector3d base_inertia_diag{0.085, 0.266, 0.338};         // kg*m^2 (body FLU 系主惯量)
    Eigen::Vector3d base_com_body{0.0, 0.0, 0.0};                   // m (机身质心位于几何中心)

    // 单腿 4 根 6061 铝镂空连杆实机称重质量 (含轴承、M6 螺栓与橡胶足端，kg)
    // 单腿合计: 0.095 + 0.175 + 0.095 + 0.115 = 0.480 kg (4 腿共 1.920 kg，整机 11.52 kg)
    double m_oa  = 0.095;   // 主动杆 OA: 6061 铝连杆 + 轴承/M6 螺栓实机称重 (kg)
    double m_abl = 0.175;   // 从动延长杆 ABL: 6061 铝桁架 + 55 mm 延长段 + 橡胶足端 + B 点轴承/螺栓 (kg)
    double m_oc  = 0.095;   // 主动杆 OC: 与 OA 对称，6061 铝连杆 + 轴承/M6 螺栓 (kg)
    double m_cb  = 0.115;   // 从动杆 CB: 6061 铝连杆 + 轴承/螺栓实机称重 (kg)
    // 各连杆绕自身质心的主惯量对角线 [Ixx, Iyy, Izz] (单位: kg*m^2)
    Eigen::Vector3d I_oa_diag {1.0e-5, 2.09e-4, 2.18e-4};
    Eigen::Vector3d I_abl_diag{2.0e-5, 6.80e-4, 6.95e-4};
    Eigen::Vector3d I_oc_diag {1.0e-5, 2.09e-4, 2.18e-4};
    Eigen::Vector3d I_cb_diag {1.3e-5, 3.94e-4, 4.06e-4};

    // 电机转子反射惯量 I_rotor * N^2 (累加到 M_bar 主动关节对角线索引 6..17)
    // 灵足 RobStride RS02 (7.75:1 行星减速器，峰值力矩 17 N*m，峰值电流 23 A) 折算值
    double rotor_reflected_inertia = 0.0060;                        // kg*m^2

    // 重力加速度 (ENU 世界系 z 轴朝上，单位: m/s^2)
    double gravity = 9.81;
};

struct ReducedDynamicsState {
    // 约化质量矩阵 M_bar (18x18) 与非线性偏置项 h_bar (科氏/离心/重力/闭链二阶偏置)
    Eigen::Matrix<double, kinematics::WB_IND_DOF, kinematics::WB_IND_DOF> M_bar{
        Eigen::Matrix<double, kinematics::WB_IND_DOF, kinematics::WB_IND_DOF>::Zero()};
    Eigen::Matrix<double, kinematics::WB_IND_DOF, 1> h_bar{
        Eigen::Matrix<double, kinematics::WB_IND_DOF, 1>::Zero()};

    // 各腿在 ENU 世界系下的足端运动学 (与广义速度 v_18 = [v_b^w, omega_b^w, dq_a] 对齐)
    std::array<Eigen::Vector3d, N_LEGS> p_foot_world{};
    std::array<Eigen::Vector3d, N_LEGS> v_foot_world{};
    std::array<Eigen::Matrix<double, 3, kinematics::WB_IND_DOF>, N_LEGS> J_foot_world{};
    std::array<Eigen::Vector3d, N_LEGS> Jdot_v_foot_world{};

    // 整机闭链映射结果 (含 T, b_t, q_p, dq_p)
    kinematics::WholeBodyClosedChain closed_chain{};
    double total_mass = 0.0;
};

class ReducedDynamics {
public:
    explicit ReducedDynamics(const ReducedDynamicsConfig& cfg = {});

    const ReducedDynamicsConfig& config() const { return cfg_; }
    void set_config(const ReducedDynamicsConfig& cfg) { cfg_ = cfg; }

    // 计算当前状态的 18-DoF 约化动力学 (500Hz 实时零堆分配)
    // 参数:
    //   p_b_world     : 机身世界位置 (ENU, m)
    //   q_wb_wxyz     : 机身姿态四元数 [w, x, y, z] (body FLU -> world ENU)
    //   v_b_world     : 机身世界线速度 (m/s)
    //   omega_b_world : 机身世界角速度 (rad/s)
    //   q_math        : 4 腿主动 math 关节角 (th3, th1, th2) [rad]
    //   dq_math       : 4 腿主动 math 关节角速度 (w3, w1, w2) [rad/s]
    void compute(const kinematics::LegKinematics& kin,
                 const std::array<const robot::LegCalibration*, N_LEGS>& cals,
                 const Eigen::Vector3d& p_b_world,
                 const Eigen::Vector4d& q_wb_wxyz,
                 const Eigen::Vector3d& v_b_world,
                 const Eigen::Vector3d& omega_b_world,
                 const std::array<Eigen::Vector3d, N_LEGS>& q_math,
                 const std::array<Eigen::Vector3d, N_LEGS>& dq_math,
                 ReducedDynamicsState& out) const;

    static double compute_total_mass(const ReducedDynamicsConfig& cfg) {
        return cfg.base_mass
             + static_cast<double>(N_LEGS) * (cfg.m_oa + cfg.m_abl + cfg.m_oc + cfg.m_cb);
    }

private:
    ReducedDynamicsConfig cfg_;
};

}  // namespace dynamics
}  // namespace legged
