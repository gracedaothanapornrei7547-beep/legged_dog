// =============================================================================
// 文件: closed_chain_map.cpp
// 模块: legged_interface/model
// 功能: 实现五连杆并联闭链一阶/二阶解析投影及整机 26->18 切空间映射。
// 说明: 500Hz 实时路径零堆分配；平面矢量沿用 (.x(), .y()) 表示 local (x, z) 分量，
//       并复用 leg_kinematics::jacobian 保证足端运动学口径一致。
// =============================================================================

#include "legged_interface/model/closed_chain_map.hpp"

#include <cmath>
#include <Eigen/Geometry>

namespace legged {
namespace kinematics {

namespace {

inline double wrap_to_pi(double x) {
    return std::atan2(std::sin(x), std::cos(x));
}

inline Eigen::Matrix3d full_rodrigues(double kx, double kz, double th3) {
    const double c = std::cos(th3);
    const double s = std::sin(th3);
    const double v = 1.0 - c;
    Eigen::Matrix3d R;
    R << c + kx * kx * v,  -kz * s,  kx * kz * v,
         kz * s,            c,      -kx * s,
         kx * kz * v,       kx * s,  c + kz * kz * v;
    return R;
}

}  // namespace

LegClosedChain compute_leg_closed_chain(const LegKinematics& kin,
                                        const robot::LegCalibration& cal,
                                        double th3, double th1, double th2,
                                        double w3,  double w1,  double w2) {
    LegClosedChain out{};
    out.fk = kin.forward_kinematics(th3, th1, th2);
    const FKResult& fk = out.fk;

    // 步骤 1: 构造 2D 闭链矢量 (约定: .y() 分量对应 local z 方向，单位: m)
    const Eigen::Vector2d r_OA(fk.xa, fk.ya);
    const Eigen::Vector2d r_OC(fk.xc, fk.yc);
    const Eigen::Vector2d r_AB(fk.xb - fk.xa, fk.yb - fk.ya);
    const Eigen::Vector2d r_CB(fk.xb - fk.xc, fk.yb - fk.yc);

    // 逆时针旋转 90 deg 的垂直向量 v_perp = (-v_z, v_x)
    const Eigen::Vector2d r_OA_p(-r_OA.y(), r_OA.x());
    const Eigen::Vector2d r_OC_p(-r_OC.y(), r_OC.x());
    const Eigen::Vector2d r_AB_p(-r_AB.y(), r_AB.x());

    // 步骤 2: 计算从动杆绝对倾角与相对被动关节角 (qp1 = alpha1 - th1, qp2 = alpha2 - th2)
    const double alpha1 = std::atan2(r_AB.y(), r_AB.x());
    const double alpha2 = std::atan2(r_CB.y(), r_CB.x());
    out.alpha = {alpha1, alpha2};
    out.q_p   = {wrap_to_pi(alpha1 - th1), wrap_to_pi(alpha2 - th2)};

    // 步骤 3: 计算闭链约束行列式 det_M = AB x CB (接近 0 时钳位防除零并置位奇异标志)
    double det_M = r_AB.x() * r_CB.y() - r_AB.y() * r_CB.x();
    if (std::fabs(det_M) < 1e-6) {
        out.near_singular = true;
        det_M = (det_M >= 0.0) ? 1e-6 : -1e-6;
    }
    out.det_M = det_M;
    const double inv_det = 1.0 / det_M;

    // 步骤 4: 一阶速度映射 (由闭链速度约束分别与 r_CB、r_AB 点乘消元)
    //   r_OA_p * w1 + r_AB_p * dalpha1 = r_OC_p * w2 + r_CB_p * dalpha2
    out.J_alpha(0, 0) = -r_CB.dot(r_OA_p) * inv_det;
    out.J_alpha(0, 1) =  r_CB.dot(r_OC_p) * inv_det;
    out.J_alpha(1, 0) = -r_AB.dot(r_OA_p) * inv_det;
    out.J_alpha(1, 1) =  r_AB.dot(r_OC_p) * inv_det;

    out.J_pa = out.J_alpha - Eigen::Matrix2d::Identity();

    const Eigen::Vector2d w12(w1, w2);
    out.dalpha = out.J_alpha * w12;
    out.dq_p   = out.J_pa * w12;

    // 步骤 5: 二阶加速度偏置 (主动角加速度为 0 时的向心残差)
    //   c_loop = r_OA * w1^2 + r_AB * dalpha1^2 - r_OC * w2^2 - r_CB * dalpha2^2
    //   ddalpha = J_alpha * ddth + b_p, ddq_p = J_pa * ddth + b_p
    const double da1 = out.dalpha.x();
    const double da2 = out.dalpha.y();
    const Eigen::Vector2d c_loop =
        r_OA * (w1 * w1) + r_AB * (da1 * da1)
      - r_OC * (w2 * w2) - r_CB * (da2 * da2);
    out.b_p.x() = r_CB.dot(c_loop) * inv_det;
    out.b_p.y() = r_AB.dot(c_loop) * inv_det;

    // 步骤 6: 足端位置、雅可比与速度 (复用 leg_kinematics::jacobian)
    out.R_th3 = full_rodrigues(kin.kx(), kin.kz(), th3);
    out.p_foot_local = Eigen::Vector3d(fk.act_x, fk.act_y, fk.act_z);
    kin.jacobian(th3, th1, th2, w3, w1, w2, fk, out.J_foot_local, out.v_foot_local);

    // 步骤 7: 3D 足端漂移加速度 (local 系，固定机身且主动角加速度 ddq_a = 0)
    // 由 L = r_OA + k * r_AB 求导得 v_L 与 a_L_drift，再叠加绕斜轴的科氏与向心项
    const double k = kin.k_ratio();
    const Eigen::Vector2d v_L_2d = w1 * r_OA_p + k * da1 * r_AB_p;
    const Eigen::Vector2d a_L_2d =
        -(w1 * w1) * r_OA
        + k * (out.b_p.x() * r_AB_p - (da1 * da1) * r_AB);

    const Eigen::Vector3d v_L_3d(v_L_2d.x(), 0.0, v_L_2d.y());
    const Eigen::Vector3d a_L_3d(a_L_2d.x(), 0.0, a_L_2d.y());
    const Eigen::Vector3d omega3(w3 * kin.kx(), 0.0, w3 * kin.kz());

    const Eigen::Vector3d rot_v = out.R_th3 * v_L_3d;
    const Eigen::Vector3d rot_a = out.R_th3 * a_L_3d;
    out.a_foot_drift_local =
        omega3.cross(omega3.cross(out.p_foot_local))
      + 2.0 * omega3.cross(rot_v)
      + rot_a;

    // 步骤 8: 转换到机身 FLU 系 (对角符号阵 S_i = diag(x_sign, y_sign, z_sign))
    const Eigen::Vector3d s_vec(cal.x_sign, cal.y_sign, cal.z_sign);
    const auto& hip_xy = robot::HIP_BODY_XY[cal.leg_idx];
    out.p_foot_body = s_vec.cwiseProduct(out.p_foot_local);
    out.p_foot_body.x() += hip_xy[0];
    out.p_foot_body.y() += hip_xy[1];
    out.v_foot_body = s_vec.cwiseProduct(out.v_foot_local);
    out.a_foot_drift_body = s_vec.cwiseProduct(out.a_foot_drift_local);
    out.J_foot_body = s_vec.asDiagonal() * out.J_foot_local;

    return out;
}

WholeBodyClosedChain compute_whole_body_closed_chain(
    const LegKinematics& kin,
    const std::array<const robot::LegCalibration*, N_LEGS>& cals,
    const std::array<Eigen::Vector3d, N_LEGS>& q_math,
    const std::array<Eigen::Vector3d, N_LEGS>& dq_math) {
    WholeBodyClosedChain wb{};
    wb.T.setZero();
    wb.T.block<18, 18>(0, 0).setIdentity();
    wb.b_t.setZero();

    for (int i = 0; i < N_LEGS; ++i) {
        const auto& q  = q_math[i];
        const auto& dq = dq_math[i];
        wb.legs[i] = compute_leg_closed_chain(
            kin, *cals[i], q[0], q[1], q[2], dq[0], dq[1], dq[2]);

        const int p_row = 18 + 2 * i;
        const int a_col = 6  + 3 * i;
        // th3 列对平面闭链无耦合，恒为 0；[th1, th2] 两列填入 J_pa
        wb.T.block<2, 2>(p_row, a_col + 1) = wb.legs[i].J_pa;
        wb.b_t.segment<2>(p_row) = wb.legs[i].b_p;
        wb.q_p.segment<2>(2 * i)  = wb.legs[i].q_p;
        wb.dq_p.segment<2>(2 * i) = wb.legs[i].dq_p;
    }
    return wb;
}

void leg_urdf_axes_body(const robot::LegCalibration& cal,
                        double gamma_rad,
                        Eigen::Vector3d& u_th3_body,
                        Eigen::Vector3d& a_plane_body) {
    const double sx = cal.x_sign;
    const double sy = cal.y_sign;
    const double sz = cal.z_sign;
    // 伪向量按 det(S) * S 变换:
    // det(S) * S * (sin(gamma), 0, cos(gamma)) = (sy*sz*sin(gamma), 0, sx*sy*cos(gamma))
    u_th3_body = Eigen::Vector3d(sy * sz * std::sin(gamma_rad),
                                 0.0,
                                 sx * sy * std::cos(gamma_rad));
    // det(S) * S * (0, -1, 0) = (0, -sx*sz, 0)
    a_plane_body = Eigen::Vector3d(0.0, -sx * sz, 0.0);
}

}  // namespace kinematics
}  // namespace legged
