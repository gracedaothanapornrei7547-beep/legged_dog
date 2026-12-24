// =============================================================================
// 文件: reduced_dynamics.cpp
// 模块: legged_interface/model
// 功能: 实现纯 Eigen 的 18-DoF 闭链多刚体约化动力学计算（机身 + 4x4 连杆 + 转子）。
// 说明: 500Hz 实时路径零堆分配；坐标系为机身 FLU / 世界 ENU，依次累加机身、
//       各腿四根闭链连杆（OA/ABL/OC/CB）的惯量/科氏/重力/闭链偏置与电机转子反射惯量。
// =============================================================================

#include "legged_interface/model/reduced_dynamics.hpp"

#include <cmath>
#include <Eigen/Geometry>

namespace legged {
namespace dynamics {

namespace {

inline Eigen::Matrix3d skew3(const Eigen::Vector3d& v) {
    Eigen::Matrix3d S;
    S <<    0.0, -v.z(),  v.y(),
         v.z(),    0.0, -v.x(),
        -v.y(),  v.x(),    0.0;
    return S;
}

inline Eigen::Matrix3d rot_y(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    Eigen::Matrix3d R;
    R <<  c, 0.0,  s,
         0.0, 1.0, 0.0,
         -s, 0.0,  c;
    return R;
}

inline Eigen::Matrix3d quat_wxyz_to_R(const Eigen::Vector4d& q) {
    const double n = q.norm();
    if (n < 1e-12 || !std::isfinite(n)) return Eigen::Matrix3d::Identity();
    Eigen::Quaterniond Q(q[0] / n, q[1] / n, q[2] / n, q[3] / n);
    return Q.toRotationMatrix();
}

using Mat18 = Eigen::Matrix<double, kinematics::WB_IND_DOF, kinematics::WB_IND_DOF>;
using Vec18 = Eigen::Matrix<double, kinematics::WB_IND_DOF, 1>;
using Jac3x18 = Eigen::Matrix<double, 3, kinematics::WB_IND_DOF>;

// 将单个刚体在世界系下的平动/转动惯量、偏置加速度与重力贡献累加到 (M_bar, h_bar)
inline void accumulate_link(double mass,
                            const Eigen::Matrix3d& I_world,
                            const Jac3x18& Jv_w,
                            const Jac3x18& Jw_w,
                            const Eigen::Vector3d& a_drift_w,
                            const Eigen::Vector3d& alpha_drift_w,
                            const Eigen::Vector3d& omega_w,
                            const Eigen::Vector3d& g_world,
                            Mat18& M_bar,
                            Vec18& h_bar) {
    M_bar.noalias() += mass * (Jv_w.transpose() * Jv_w);
    M_bar.noalias() += Jw_w.transpose() * (I_world * Jw_w);
    h_bar.noalias() += Jv_w.transpose() * (mass * (a_drift_w - g_world));
    const Eigen::Vector3d tau_rot = I_world * alpha_drift_w + omega_w.cross(I_world * omega_w);
    h_bar.noalias() += Jw_w.transpose() * tau_rot;
}

// 累加单腿内一根平面连杆 (在局部 2D 平面 x,z 中描述, 经 R_th3 和 S_i 映射到世界系)
inline void accumulate_planar_link(
    double mass,
    const Eigen::Vector3d& I_diag,
    double link_com_dist,
    const Eigen::Vector2d& p0_2d,
    const Eigen::Matrix<double, 2, 2>& J_p0_2d,   // dp0 / d[w1, w2]
    const Eigen::Vector2d& v_p0_2d,
    const Eigen::Vector2d& a_p0_drift_2d,
    double phi,
    double dphi,
    const Eigen::RowVector2d& j_phi,              // dphi / d[w1, w2]
    double b_phi,
    const Eigen::Vector3d& u3_loc,
    const Eigen::Vector3d& omega3_loc,
    const Eigen::Matrix3d& R_th3,
    const Eigen::Vector3d& s_vec,
    double det_S,
    const Eigen::Vector3d& hip_body,
    const Eigen::Matrix3d& R_wb,
    const Eigen::Vector3d& omega_b_w,
    const Eigen::Vector3d& g_world,
    int leg_col_offset,
    Mat18& M_bar,
    Vec18& h_bar) {

    const double cp = std::cos(phi);
    const double sp = std::sin(phi);
    const Eigen::Vector2d d_2d(cp, sp);
    const Eigen::Vector2d d_perp_2d(-sp, cp);

    // 步骤 1: 计算连杆质心在局部 2D 平面 (x, z) 内的位置、速度、雅可比与漂移加速度
    const Eigen::Vector2d r_c_2d = p0_2d + link_com_dist * d_2d;
    const Eigen::Vector2d v_c_2d = v_p0_2d + (link_com_dist * dphi) * d_perp_2d;
    const Eigen::Matrix<double, 2, 2> J_c_2d =
        J_p0_2d + (link_com_dist * d_perp_2d) * j_phi;
    const Eigen::Vector2d a_c_drift_2d =
        a_p0_drift_2d + link_com_dist * (b_phi * d_perp_2d - (dphi * dphi) * d_2d);

    // 步骤 2: 经斜轴 Rodrigues 旋转 R_th3 升至单腿局部 3D 系
    const Eigen::Vector3d r_c_loc = R_th3 * Eigen::Vector3d(r_c_2d.x(), 0.0, r_c_2d.y());
    const Eigen::Vector3d v_c_2d_3d(v_c_2d.x(), 0.0, v_c_2d.y());
    const Eigen::Vector3d a_c_2d_3d(a_c_drift_2d.x(), 0.0, a_c_drift_2d.y());
    const Eigen::Vector3d rot_v_c = R_th3 * v_c_2d_3d;
    const Eigen::Vector3d rot_a_c = R_th3 * a_c_2d_3d;

    // 局部 3D 线速度雅可比 (对 [w3, w1, w2]) 与漂移加速度
    Eigen::Matrix3d Jv_loc;
    Jv_loc.col(0) = u3_loc.cross(r_c_loc);
    const Eigen::Vector3d col_a1 = R_th3 * Eigen::Vector3d(J_c_2d(0, 0), 0.0, J_c_2d(1, 0));
    const Eigen::Vector3d col_a2 = R_th3 * Eigen::Vector3d(J_c_2d(0, 1), 0.0, J_c_2d(1, 1));
    Jv_loc.col(1) = col_a1;
    Jv_loc.col(2) = col_a2;

    const Eigen::Vector3d v_c_loc = omega3_loc.cross(r_c_loc) + rot_v_c;
    const Eigen::Vector3d a_drift_loc =
        omega3_loc.cross(omega3_loc.cross(r_c_loc))
      + 2.0 * omega3_loc.cross(rot_v_c)
      + rot_a_c;

    // 局部 3D 角速度、角雅可比与角漂移 (平面角 +phi 对应绕局部 -Y 轴旋转)
    const Eigen::Vector3d e_plane_loc = R_th3 * Eigen::Vector3d(0.0, -1.0, 0.0);
    Eigen::Matrix3d Jw_loc;
    Jw_loc.col(0) = u3_loc;
    Jw_loc.col(1) = j_phi(0) * e_plane_loc;
    Jw_loc.col(2) = j_phi(1) * e_plane_loc;

    const Eigen::Vector3d omega_c_loc = omega3_loc + dphi * e_plane_loc;
    const Eigen::Vector3d alpha_drift_loc =
        b_phi * e_plane_loc + omega3_loc.cross(dphi * e_plane_loc);

    // 步骤 3: 从单腿 local 系转到机身 FLU 系 (极向量乘 S_i，伪向量乘 det(S_i) * S_i)
    const Eigen::Vector3d p_c_body = hip_body + s_vec.cwiseProduct(r_c_loc);
    const Eigen::Vector3d v_c_body = s_vec.cwiseProduct(v_c_loc);
    const Eigen::Vector3d a_drift_body = s_vec.cwiseProduct(a_drift_loc);
    const Eigen::Matrix3d Jv_body = s_vec.asDiagonal() * Jv_loc;

    const Eigen::Vector3d s_pseudo = det_S * s_vec;
    const Eigen::Vector3d omega_c_body = s_pseudo.cwiseProduct(omega_c_loc);
    const Eigen::Vector3d alpha_drift_body = s_pseudo.cwiseProduct(alpha_drift_loc);
    const Eigen::Matrix3d Jw_body = s_pseudo.asDiagonal() * Jw_loc;

    // 将连杆惯量张量旋转到世界系 (local 平面角 phi 绕 -Y 轴旋转对应 rot_y(-phi))
    const Eigen::Matrix3d R_link_loc = R_th3 * rot_y(-phi);
    const Eigen::Matrix3d S_diag = s_vec.asDiagonal();
    const Eigen::Matrix3d R_w_link = R_wb * (S_diag * R_link_loc * S_diag);
    const Eigen::Matrix3d I_world = R_w_link * I_diag.asDiagonal() * R_w_link.transpose();

    // 步骤 4: 从机身系转到世界 ENU 系并叠加浮动基速度 [v_b^w, omega_b^w]
    const Eigen::Vector3d r_w = R_wb * p_c_body;
    const Eigen::Vector3d v_rel_w = R_wb * v_c_body;
    const Eigen::Vector3d w_rel_w = R_wb * omega_c_body;

    Jac3x18 Jv_w;
    Jv_w.setZero();
    Jv_w.block<3, 3>(0, 0).setIdentity();
    Jv_w.block<3, 3>(0, 3) = -skew3(r_w);
    Jv_w.block<3, 3>(0, leg_col_offset) = R_wb * Jv_body;

    Jac3x18 Jw_w;
    Jw_w.setZero();
    Jw_w.block<3, 3>(0, 3).setIdentity();
    Jw_w.block<3, 3>(0, leg_col_offset) = R_wb * Jw_body;

    const Eigen::Vector3d a_drift_w =
        omega_b_w.cross(omega_b_w.cross(r_w))
      + 2.0 * omega_b_w.cross(v_rel_w)
      + R_wb * a_drift_body;
    const Eigen::Vector3d alpha_drift_w =
        omega_b_w.cross(w_rel_w)
      + R_wb * alpha_drift_body;
    const Eigen::Vector3d omega_w = omega_b_w + w_rel_w;

    accumulate_link(mass, I_world, Jv_w, Jw_w, a_drift_w, alpha_drift_w, omega_w,
                    g_world, M_bar, h_bar);
}

}  // namespace

ReducedDynamics::ReducedDynamics(const ReducedDynamicsConfig& cfg) : cfg_(cfg) {}

void ReducedDynamics::compute(const kinematics::LegKinematics& kin,
                              const std::array<const robot::LegCalibration*, N_LEGS>& cals,
                              const Eigen::Vector3d& p_b_world,
                              const Eigen::Vector4d& q_wb_wxyz,
                              const Eigen::Vector3d& v_b_world,
                              const Eigen::Vector3d& omega_b_world,
                              const std::array<Eigen::Vector3d, N_LEGS>& q_math,
                              const std::array<Eigen::Vector3d, N_LEGS>& dq_math,
                              ReducedDynamicsState& out) const {

    out.M_bar.setZero();
    out.h_bar.setZero();
    out.total_mass = compute_total_mass(cfg_);

    const Eigen::Matrix3d R_wb = quat_wxyz_to_R(q_wb_wxyz);
    const Eigen::Vector3d g_world(0.0, 0.0, -cfg_.gravity);

    // 步骤 1: 累加浮动机身 (base) 的平动/转动惯量、向心项与重力项
    {
        const Eigen::Vector3d r_com_w = R_wb * cfg_.base_com_body;
        const Eigen::Matrix3d I_base_w =
            R_wb * cfg_.base_inertia_diag.asDiagonal() * R_wb.transpose();

        Jac3x18 Jv_w;
        Jv_w.setZero();
        Jv_w.block<3, 3>(0, 0).setIdentity();
        Jv_w.block<3, 3>(0, 3) = -skew3(r_com_w);

        Jac3x18 Jw_w;
        Jw_w.setZero();
        Jw_w.block<3, 3>(0, 3).setIdentity();

        const Eigen::Vector3d a_drift_w =
            omega_b_world.cross(omega_b_world.cross(r_com_w));
        accumulate_link(cfg_.base_mass, I_base_w, Jv_w, Jw_w,
                        a_drift_w, Eigen::Vector3d::Zero(), omega_b_world,
                        g_world, out.M_bar, out.h_bar);
    }

    // 步骤 2: 计算整机 4 条腿的闭链投影关系 (26 维树状坐标 -> 18 维独立坐标)
    out.closed_chain = kinematics::compute_whole_body_closed_chain(kin, cals, q_math, dq_math);

    const double l1 = kin.l1();
    const double l2 = kin.l2();
    const double l3 = kin.l3();
    const Eigen::Vector3d u3_loc(kin.kx(), 0.0, kin.kz());

    const Eigen::Vector2d zero_v2 = Eigen::Vector2d::Zero();
    const Eigen::Matrix2d zero_m2 = Eigen::Matrix2d::Zero();
    const Eigen::RowVector2d e1(1.0, 0.0);
    const Eigen::RowVector2d e2(0.0, 1.0);

    // 步骤 3: 逐腿累加 4 根闭链连杆 (OA, ABL, OC, CB) 并计算世界系足端运动学
    for (int i = 0; i < N_LEGS; ++i) {
        const auto& cal = *cals[i];
        const auto& leg = out.closed_chain.legs[i];
        const auto& fk  = leg.fk;
        const double th1 = q_math[i][1];
        const double th2 = q_math[i][2];
        const double w3  = dq_math[i][0];
        const double w1  = dq_math[i][1];
        const double w2  = dq_math[i][2];
        const int leg_col = 6 + 3 * i;

        const Eigen::Vector3d s_vec(cal.x_sign, cal.y_sign, cal.z_sign);
        const double det_S = cal.x_sign * cal.y_sign * cal.z_sign;
        const Eigen::Vector3d hip_body(robot::HIP_BODY_XY[i][0],
                                       robot::HIP_BODY_XY[i][1], 0.0);
        const Eigen::Vector3d omega3_loc = w3 * u3_loc;

        // 步骤 3.1: 支链 1 主动杆 OA (起点 O，倾角 th1，质心距离 l1/2)
        accumulate_planar_link(
            cfg_.m_oa, cfg_.I_oa_diag, 0.5 * l1,
            zero_v2, zero_m2, zero_v2, zero_v2,
            th1, w1, e1, 0.0,
            u3_loc, omega3_loc, leg.R_th3, s_vec, det_S, hip_body,
            R_wb, omega_b_world, g_world, leg_col, out.M_bar, out.h_bar);

        // 计算 A 点 2D 位置、速度、雅可比与向心漂移 (作为 ABL 起点)
        const Eigen::Vector2d r_OA(fk.xa, fk.ya);
        const Eigen::Vector2d r_OA_p(-fk.ya, fk.xa);
        const Eigen::Vector2d v_A = w1 * r_OA_p;
        const Eigen::Vector2d a_A_drift = -(w1 * w1) * r_OA;
        Eigen::Matrix2d J_A;
        J_A.col(0) = r_OA_p;
        J_A.col(1).setZero();

        // 步骤 3.2: 支链 1 从动延长杆 ABL (起点 A，倾角 alpha1，质心距离 (l2+l3)/2)
        accumulate_planar_link(
            cfg_.m_abl, cfg_.I_abl_diag, 0.5 * (l2 + l3),
            r_OA, J_A, v_A, a_A_drift,
            leg.alpha.x(), leg.dalpha.x(), leg.J_alpha.row(0), leg.b_p.x(),
            u3_loc, omega3_loc, leg.R_th3, s_vec, det_S, hip_body,
            R_wb, omega_b_world, g_world, leg_col, out.M_bar, out.h_bar);

        // 步骤 3.3: 支链 2 主动杆 OC (起点 O，倾角 th2，质心距离 l1/2)
        accumulate_planar_link(
            cfg_.m_oc, cfg_.I_oc_diag, 0.5 * l1,
            zero_v2, zero_m2, zero_v2, zero_v2,
            th2, w2, e2, 0.0,
            u3_loc, omega3_loc, leg.R_th3, s_vec, det_S, hip_body,
            R_wb, omega_b_world, g_world, leg_col, out.M_bar, out.h_bar);

        // 计算 C 点 2D 位置、速度、雅可比与向心漂移 (作为 CB 起点)
        const Eigen::Vector2d r_OC(fk.xc, fk.yc);
        const Eigen::Vector2d r_OC_p(-fk.yc, fk.xc);
        const Eigen::Vector2d v_C = w2 * r_OC_p;
        const Eigen::Vector2d a_C_drift = -(w2 * w2) * r_OC;
        Eigen::Matrix2d J_C;
        J_C.col(0).setZero();
        J_C.col(1) = r_OC_p;

        // 步骤 3.4: 支链 2 从动杆 CB (起点 C，倾角 alpha2，质心距离 l2/2)
        accumulate_planar_link(
            cfg_.m_cb, cfg_.I_cb_diag, 0.5 * l2,
            r_OC, J_C, v_C, a_C_drift,
            leg.alpha.y(), leg.dalpha.y(), leg.J_alpha.row(1), leg.b_p.y(),
            u3_loc, omega3_loc, leg.R_th3, s_vec, det_S, hip_body,
            R_wb, omega_b_world, g_world, leg_col, out.M_bar, out.h_bar);

        // 步骤 3.5: 计算该腿世界系足端位置、速度、雅可比与漂移加速度
        const Eigen::Vector3d r_f_w = R_wb * leg.p_foot_body;
        const Eigen::Vector3d v_f_rel_w = R_wb * leg.v_foot_body;
        out.p_foot_world[i] = p_b_world + r_f_w;
        out.v_foot_world[i] = v_b_world + omega_b_world.cross(r_f_w) + v_f_rel_w;

        out.J_foot_world[i].setZero();
        out.J_foot_world[i].block<3, 3>(0, 0).setIdentity();
        out.J_foot_world[i].block<3, 3>(0, 3) = -skew3(r_f_w);
        out.J_foot_world[i].block<3, 3>(0, leg_col) = R_wb * leg.J_foot_body;

        out.Jdot_v_foot_world[i] =
            omega_b_world.cross(omega_b_world.cross(r_f_w))
          + 2.0 * omega_b_world.cross(v_f_rel_w)
          + R_wb * leg.a_foot_drift_body;
    }

    // 步骤 4: 在 12 个主动关节对角线 (索引 6..17) 叠加电机转子反射惯量 I_rotor * N^2
    for (int k = 6; k < kinematics::WB_IND_DOF; ++k) {
        out.M_bar(k, k) += cfg_.rotor_reflected_inertia;
    }

    // 步骤 5: 严格对称化 M_bar，消除浮点累加产生的微小不对称
    out.M_bar = 0.5 * (out.M_bar + out.M_bar.transpose());
}

}  // namespace dynamics
}  // namespace legged
