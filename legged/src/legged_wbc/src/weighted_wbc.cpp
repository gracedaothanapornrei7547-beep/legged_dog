// =============================================================================
// 文件: weighted_wbc.cpp
// 模块: legged_wbc
// 功能: 构建并求解 12-DoF 并联五连杆全身动力学 QP (30x38)，反解主动电机前馈力矩
// 说明: 500Hz 实时环零堆分配；5 项最小二乘目标依次为机身线加速度、机身角加速度、
//       足端零滑移/摆动加速度、地面反力跟踪与广义加速度正则；约束覆盖动力学、摩擦锥与力矩限幅。
// =============================================================================

#include "legged_wbc/weighted_wbc.hpp"

#include <algorithm>
#include <cmath>

namespace legged {
namespace wbc {

namespace {

constexpr int IND = WB_IND_DOF;  // 闭链约化独立自由度 18

// 累加加权最小二乘项 w * ||J * x - b||^2；略去不改变最优解的全局因子 2:
// P += J^T * diag(w) * J,  q -= J^T * diag(w) * b
template <int Rows>
inline void add_ls_task(const Eigen::Matrix<double, Rows, WeightedWbc::NX>& J,
                        const Eigen::Matrix<double, Rows, 1>& b,
                        const Eigen::Matrix<double, Rows, 1>& w,
                        Eigen::Matrix<double, WeightedWbc::NX, WeightedWbc::NX>& P,
                        Eigen::Matrix<double, WeightedWbc::NX, 1>& q) {
    const Eigen::Matrix<double, Rows, WeightedWbc::NX> wJ = w.asDiagonal() * J;
    P.noalias() += J.transpose() * wJ;
    q.noalias() -= wJ.transpose() * b;
}

}  // namespace

WbcOutput WeightedWbc::update(const dynamics::ReducedDynamicsState& dyn,
                               const Eigen::Matrix3d& R_wb,
                               const std::array<Eigen::Vector3d, N_LEGS>& q_math,
                               const std::array<Eigen::Vector3d, N_LEGS>& dq_math,
                               const WbcTask& task,
                               double dt_int) {
    WbcOutput out{};

    Eigen::Matrix<double, NX, NX> P;
    Eigen::Matrix<double, NX, 1>  q;
    Eigen::Matrix<double, NC, NX> A;
    Eigen::Matrix<double, NC, 1>  l, u;

    P.setZero();
    q.setZero();
    A.setZero();
    l.setZero();
    u.setZero();

    // 步骤 1: 拼接整机接触雅可比 J_c (12 x 18)，与决策变量 x[18..29] = f_c_world 一一对应
    Eigen::Matrix<double, 3 * N_LEGS, IND> J_c;
    J_c.setZero();
    for (int i = 0; i < N_LEGS; ++i) {
        J_c.block<3, IND>(3 * i, 0) = dyn.J_foot_world[i];
    }

    // 步骤 2: 累加 5 项加权最小二乘 QP 目标
    // 2.1 机身质心线加速度任务 (世界系 ENU): dv_18[0..2] 跟踪 a_body_des_world
    {
        Eigen::Matrix<double, 3, NX> J;
        J.setZero();
        J.block<3, 3>(0, 0).setIdentity();
        Eigen::Vector3d w = cfg_.w_body_pos * task.pos_weight_scale;
        add_ls_task<3>(J, task.a_body_des_world, w, P, q);
    }

    // 2.2 机身姿态角加速度任务: 旋到机身系加权，保证 ori_weight_scale 在任意 yaw 下严格对应 roll/pitch/yaw
    {
        const Eigen::Matrix3d R_bw = R_wb.transpose();
        Eigen::Matrix<double, 3, NX> J;
        J.setZero();
        J.block<3, 3>(0, 3) = R_bw;
        const Eigen::Vector3d b = R_bw * task.alpha_body_des_world;
        const Eigen::Vector3d w = cfg_.w_body_ori * task.ori_weight_scale;
        add_ls_task<3>(J, b, w, P, q);
    }

    // 2.3 足端任务: 支撑腿抑制滑移 (按 support_weight 缩放)，摆动腿追踪操作空间期望加速度
    for (int i = 0; i < N_LEGS; ++i) {
        const double sw = std::clamp(task.support_weight[i], 0.0, 1.0);
        const bool is_stance = (sw > cfg_.swing_threshold);

        Eigen::Matrix<double, 3, NX> J;
        J.setZero();
        J.block<3, IND>(0, 0) = dyn.J_foot_world[i];

        if (is_stance) {
            // 支撑足零滑移约束目标: J_i * dv_18 + Jdot_v_i = -kd_stance_foot * v_foot_i
            const Eigen::Vector3d b =
                -dyn.Jdot_v_foot_world[i] - cfg_.kd_stance_foot * dyn.v_foot_world[i];
            const Eigen::Vector3d w = Eigen::Vector3d::Constant(cfg_.w_stance_no_slip * sw);
            add_ls_task<3>(J, b, w, P, q);
        } else {
            // 摆动足追踪目标: J_i * dv_18 + Jdot_v_i = a_swing_des_i
            const Eigen::Vector3d b = task.a_swing_des_world[i] - dyn.Jdot_v_foot_world[i];
            const Eigen::Vector3d w = Eigen::Vector3d::Constant(cfg_.w_swing_foot);
            add_ls_task<3>(J, b, w, P, q);
        }
    }

    // 2.4 接触力跟踪 MPC 参考反力 f_ref_world，并单独加重水平分量以抑制打滑与内力
    for (int i = 0; i < N_LEGS; ++i) {
        const int f_col = IND + 3 * i;
        const double w_xy = cfg_.w_force_xy;
        const double w_z  = cfg_.w_force_z;
        P(f_col + 0, f_col + 0) += w_xy;
        P(f_col + 1, f_col + 1) += w_xy;
        P(f_col + 2, f_col + 2) += w_z;
        q(f_col + 0) -= w_xy * task.f_ref_world[i].x();
        q(f_col + 1) -= w_xy * task.f_ref_world[i].y();
        q(f_col + 2) -= w_z  * task.f_ref_world[i].z();
    }

    // 2.5 广义加速度正则项，保证全摆动或无接触瞬间的 Hessian 矩阵正定可逆
    for (int k = 0; k < IND; ++k) {
        P(k, k) += cfg_.w_ddq_reg;
    }

    // 步骤 3: 装配 38 行线性硬约束
    // 3.1 [0..5] 浮动基前 6 行闭链约化动力学等式: M_f * dv_18 - J_cf^T * f_c = -h_f
    A.block<6, IND>(0, 0) = dyn.M_bar.block<6, IND>(0, 0);
    A.block<6, 3 * N_LEGS>(0, IND) = -J_c.block<3 * N_LEGS, 6>(0, 0).transpose();
    l.segment<6>(0) = -dyn.h_bar.segment<6>(0);
    u.segment<6>(0) = -dyn.h_bar.segment<6>(0);

    // 3.2 [6..25] 4 腿单边法向力与四棱摩擦锥 (每腿 5 行；摆动腿强制地面反力为 0)
    constexpr double INF_BND = 1.0e6;
    const double mu = std::max(0.0, cfg_.mu);
    for (int i = 0; i < N_LEGS; ++i) {
        const int r0 = 6 + 5 * i;
        const int fc = IND + 3 * i;
        const double sw = std::clamp(task.support_weight[i], 0.0, 1.0);
        const bool is_stance = (sw > cfg_.swing_threshold);

        if (is_stance) {
            // 法向推力边界: fz_min <= fz <= fz_max (地面只推不拉)
            A(r0 + 0, fc + 2) = 1.0;
            l(r0 + 0) = cfg_.fz_min;
            u(r0 + 0) = cfg_.fz_max;

            // 四棱摩擦锥近似: |fx| <= mu * fz, |fy| <= mu * fz
            A(r0 + 1, fc + 0) =  1.0;  A(r0 + 1, fc + 2) = -mu;
            l(r0 + 1) = -INF_BND;      u(r0 + 1) = 0.0;
            A(r0 + 2, fc + 0) = -1.0;  A(r0 + 2, fc + 2) = -mu;
            l(r0 + 2) = -INF_BND;      u(r0 + 2) = 0.0;
            A(r0 + 3, fc + 1) =  1.0;  A(r0 + 3, fc + 2) = -mu;
            l(r0 + 3) = -INF_BND;      u(r0 + 3) = 0.0;
            A(r0 + 4, fc + 1) = -1.0;  A(r0 + 4, fc + 2) = -mu;
            l(r0 + 4) = -INF_BND;      u(r0 + 4) = 0.0;
        } else {
            // 摆动腿锁定 fx = fy = fz = 0 (其余 2 行保持 [-1, 1] 无效松弛，避免破坏等式行判定)
            A(r0 + 0, fc + 0) = 1.0;  l(r0 + 0) = 0.0;  u(r0 + 0) = 0.0;
            A(r0 + 1, fc + 1) = 1.0;  l(r0 + 1) = 0.0;  u(r0 + 1) = 0.0;
            A(r0 + 2, fc + 2) = 1.0;  l(r0 + 2) = 0.0;  u(r0 + 2) = 0.0;
            l(r0 + 3) = -1.0;         u(r0 + 3) = 1.0;
            l(r0 + 4) = -1.0;         u(r0 + 4) = 1.0;
        }
    }

    // 3.3 [26..37] 12 轴主动电机力矩硬限幅: -tau_max - h_a <= M_a*dv_18 - J_ca^T*f_c <= tau_max - h_a
    const Eigen::Matrix<double, 12, IND> M_a = dyn.M_bar.block<12, IND>(6, 0);
    const Eigen::Matrix<double, 12, 3 * N_LEGS> neg_Jca_t = -J_c.block<3 * N_LEGS, 12>(0, 6).transpose();
    const Eigen::Matrix<double, 12, 1> h_a = dyn.h_bar.segment<12>(6);

    A.block<12, IND>(26, 0) = M_a;
    A.block<12, 3 * N_LEGS>(26, IND) = neg_Jca_t;
    l.segment<12>(26) = -Eigen::Matrix<double, 12, 1>::Constant(cfg_.tau_max) - h_a;
    u.segment<12>(26) =  Eigen::Matrix<double, 12, 1>::Constant(cfg_.tau_max) - h_a;

    // 步骤 4: 调用 ADMM 求解 QP，并对未严格达 tol 但残差很小的有限解做工程容忍放行
    const bool converged = solver_.solve(P, q, A, l, u, cfg_.qp_settings);
    out.qp_status = solver_.status();

    const auto& x = solver_.solution();
    if (!x.allFinite()) {
        out.success = false;
        return out;
    }
    if (!converged) {
        // 原始残差 < 0.05 且对偶残差 < 1.0 时仍视为物理可用，避免瞬态抖动引发控制断流
        if (out.qp_status.primal_res < 0.05 && out.qp_status.dual_res < 1.0) {
            out.success = true;
            out.used_approx = true;
        } else {
            out.success = false;
            return out;
        }
    } else {
        out.success = true;
    }

    // 步骤 5: 逆动力学反算 12 轴主动电机前馈力矩 tau_a = M_a*dv_18 + h_a - J_ca^T*f_c，
    //         按 tau_max 兜底限幅，并以 dt_int 一步积分生成关节期望位置 q_math_next
    out.dv_18 = x.segment<IND>(0);
    const Eigen::Matrix<double, 12, 1> f_vec = x.segment<3 * N_LEGS>(IND);
    const Eigen::Matrix<double, 12, 1> tau_all = M_a * out.dv_18 + h_a + neg_Jca_t * f_vec;

    const Eigen::Matrix3d R_bw = R_wb.transpose();
    double max_tau = 0.0;
    for (int i = 0; i < N_LEGS; ++i) {
        out.f_world[i] = f_vec.segment<3>(3 * i);
        out.f_body[i]  = R_bw * out.f_world[i];

        const Eigen::Vector3d ddq_i = out.dv_18.segment<3>(6 + 3 * i);
        for (int j = 0; j < 3; ++j) {
            const double t_ij = std::clamp(tau_all(3 * i + j), -cfg_.tau_max, cfg_.tau_max);
            out.tau_math[i][j] = t_ij;
            out.q_math_next[i][j] = q_math[i][j] + dq_math[i][j] * dt_int
                                  + 0.5 * ddq_i[j] * (dt_int * dt_int);
            max_tau = std::max(max_tau, std::fabs(t_ij));
        }
    }
    out.max_tau_abs = max_tau;
    return out;
}

}  // namespace wbc
}  // namespace legged
