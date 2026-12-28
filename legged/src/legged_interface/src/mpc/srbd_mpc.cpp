// =============================================================================
// 文件: srbd_mpc.cpp
// 模块: legged_interface/mpc
// 功能: 13 态单刚体动力学 (SRBD) 线性凸 MPC 凝聚 QP 构建与求解实现
// 说明: 1. 在当前 yaw 下做小角度线性化并凝聚为 U in R^96 的稠密 QP，全程零堆分配。
//       2. 每步每腿施加 5 条线性约束: 支撑腿为法向力界+四棱锥摩擦锥，摆动腿力锁零。
//       3. 使用带热启动的 ADMM 求解器，输出第 0 步最优世界系 (ENU) 足端反力。
// =============================================================================

#include "legged_interface/mpc/srbd_mpc.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/LU>

namespace legged {
namespace planning {

namespace {

inline Eigen::Matrix3d skew3(const Eigen::Vector3d& v) {
    Eigen::Matrix3d S;
    S <<    0.0, -v.z(),  v.y(),
         v.z(),    0.0, -v.x(),
        -v.y(),  v.x(),    0.0;
    return S;
}

inline Eigen::Matrix3d rot_z(double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    Eigen::Matrix3d R;
    R << c, -s, 0.0,
         s,  c, 0.0,
         0.0, 0.0, 1.0;
    return R;
}

inline double wrap_to_pi(double x) {
    return std::atan2(std::sin(x), std::cos(x));
}

}  // namespace

std::array<std::array<bool, N_LEGS>, SrbdMpc::HORIZON>
SrbdMpc::build_gait_contact_table(double t_trot,
                                  double cycle_s,
                                  double stance_frac,
                                  const std::array<double, N_LEGS>& phase_offsets,
                                  double dt_mpc,
                                  bool all_stance) {
    std::array<std::array<bool, N_LEGS>, HORIZON> table{};
    const double cyc = std::max(0.05, cycle_s);
    for (int k = 0; k < HORIZON; ++k) {
        const double tk = t_trot + static_cast<double>(k) * dt_mpc;
        for (int i = 0; i < N_LEGS; ++i) {
            if (all_stance) {
                table[k][i] = true;
            } else {
                double ph = std::fmod(tk / cyc + phase_offsets[i], 1.0);
                if (ph < 0.0) ph += 1.0;
                table[k][i] = (ph < stance_frac);
            }
        }
    }
    return table;
}

SrbdMpcOutput SrbdMpc::solve_dense(const SrbdMpcInput& inp) {
    SrbdMpcOutput out{};

    const double dt = std::max(0.005, cfg_.dt_mpc);
    const double m  = std::max(0.1, cfg_.mass_kg);
    const double yaw_ref = inp.rpy.z();
    const Eigen::Matrix3d Rz = rot_z(yaw_ref);
    const Eigen::Matrix3d Rz_t = Rz.transpose();

    // 步骤 1: 计算当前 yaw 下的世界系等效单刚体惯量矩阵及其逆
    const Eigen::Matrix3d I_w = Rz * cfg_.inertia_body_diag.asDiagonal() * Rz_t;
    const Eigen::Matrix3d I_w_inv = I_w.inverse();

    // 步骤 2: 构建离散 13 态线性化模型 x_{k+1} = Ad * x_k + Bd * u_k (前向欧拉)
    Eigen::Matrix<double, NX_STATE, NX_STATE> Ad = Eigen::Matrix<double, NX_STATE, NX_STATE>::Identity();
    Ad.block<3, 3>(0, 6) = Rz_t * dt;                         // d(rpy)/dt ≈ Rz^T * omega_w
    Ad.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity() * dt;  // d(p)/dt = v_w
    Ad(11, 12) = dt;                                          // d(vz)/dt = g (= -9.81)

    Eigen::Matrix<double, NX_STATE, 3 * N_LEGS> Bd;
    Bd.setZero();
    const Eigen::Matrix3d inv_m_I = Eigen::Matrix3d::Identity() * (dt / m);
    for (int i = 0; i < N_LEGS; ++i) {
        Bd.block<3, 3>(6, 3 * i) = I_w_inv * skew3(inp.foot_rel_world[i]) * dt;
        Bd.block<3, 3>(9, 3 * i) = inv_m_I;
    }

    // 步骤 3: 组装当前状态 x0 与未来 HORIZON 步常速度参考轨迹 X_ref
    Eigen::Matrix<double, NX_STATE, 1> x0;
    x0 << inp.rpy.x(), inp.rpy.y(), inp.rpy.z(),
          inp.pos_world.x(), inp.pos_world.y(), inp.pos_world.z(),
          inp.omega_world.x(), inp.omega_world.y(), inp.omega_world.z(),
          inp.vel_world.x(), inp.vel_world.y(), inp.vel_world.z(),
          -cfg_.gravity;

    Eigen::Matrix<double, NY, 1> X_ref;
    for (int k = 0; k < HORIZON; ++k) {
        const double t_ahead = static_cast<double>(k + 1) * dt;
        // 将目标 yaw 展开到当前 yaw 附近，避免跨越 +-pi 时出现 2*pi 跳变
        const double yaw_des_k = inp.rpy.z()
                               + wrap_to_pi(inp.rpy_des.z() - inp.rpy.z())
                               + inp.yaw_rate_des * t_ahead;
        Eigen::Matrix<double, NX_STATE, 1> xr;
        xr << inp.rpy_des.x(), inp.rpy_des.y(), yaw_des_k,
              inp.pos_world.x() + inp.vel_des_world.x() * t_ahead,
              inp.pos_world.y() + inp.vel_des_world.y() * t_ahead,
              inp.z_des,
              0.0, 0.0, inp.yaw_rate_des,
              inp.vel_des_world.x(), inp.vel_des_world.y(), 0.0,
              -cfg_.gravity;
        X_ref.segment<NX_STATE>(k * NX_STATE) = xr;
    }

    // 步骤 4: 凝聚预测矩阵 X = A_qp * x0 + B_qp * U，消去中间状态变量
    Eigen::Matrix<double, NY, NX_STATE> A_qp;
    Eigen::Matrix<double, NY, NU> B_qp;
    A_qp.setZero();
    B_qp.setZero();

    Eigen::Matrix<double, NX_STATE, NX_STATE> A_pow = Eigen::Matrix<double, NX_STATE, NX_STATE>::Identity();
    for (int k = 0; k < HORIZON; ++k) {
        A_pow = Ad * A_pow;
        A_qp.block<NX_STATE, NX_STATE>(k * NX_STATE, 0) = A_pow;
        for (int j = 0; j <= k; ++j) {
            if (j == k) {
                B_qp.block<NX_STATE, 3 * N_LEGS>(k * NX_STATE, j * 3 * N_LEGS) = Bd;
            } else {
                B_qp.block<NX_STATE, 3 * N_LEGS>(k * NX_STATE, j * 3 * N_LEGS) =
                    Ad * B_qp.block<NX_STATE, 3 * N_LEGS>((k - 1) * NX_STATE, j * 3 * N_LEGS);
            }
        }
    }

    // 步骤 5: 构造二次代价矩阵 P = B_qp^T * Q_big * B_qp + R_big, q = B_qp^T * Q_big * (A_qp * x0 - X_ref)
    Eigen::Matrix<double, NY, 1> Q_diag;
    for (int k = 0; k < HORIZON; ++k) {
        Q_diag.segment<NX_STATE>(k * NX_STATE) = cfg_.q_weights;
    }
    const Eigen::Matrix<double, NY, NU> QB = Q_diag.asDiagonal() * B_qp;
    Eigen::Matrix<double, NU, NU> P = B_qp.transpose() * QB;
    for (int k = 0; k < HORIZON; ++k) {
        for (int i = 0; i < N_LEGS; ++i) {
            const int c0 = (k * N_LEGS + i) * 3;
            P(c0 + 0, c0 + 0) += cfg_.r_force_xy;
            P(c0 + 1, c0 + 1) += cfg_.r_force_xy;
            P(c0 + 2, c0 + 2) += cfg_.r_force_z;
        }
    }
    const Eigen::Matrix<double, NY, 1> err = A_qp * x0 - X_ref;
    const Eigen::Matrix<double, NU, 1> q = QB.transpose() * err;

    // 步骤 6: 构造线性不等式/等式约束 l <= A * U <= u (每步每腿 5 行)
    // 支撑腿: [fz_min, fz_max] 与四棱锥摩擦锥 |fx|, |fy| <= mu * fz；摆动腿: fx = fy = fz = 0
    Eigen::Matrix<double, NC, NU> A;
    Eigen::Matrix<double, NC, 1>  l, u;
    A.setZero();
    l.setZero();
    u.setZero();

    constexpr double INF_BND = 1.0e5;
    const double mu = std::max(0.0, cfg_.mu);

    for (int k = 0; k < HORIZON; ++k) {
        for (int i = 0; i < N_LEGS; ++i) {
            const int r0 = (k * N_LEGS + i) * 5;
            const int c0 = (k * N_LEGS + i) * 3;
            if (inp.contact_table[k][i]) {
                A(r0 + 0, c0 + 2) = 1.0;
                l(r0 + 0) = cfg_.fz_min;
                u(r0 + 0) = cfg_.fz_max;

                A(r0 + 1, c0 + 0) =  1.0;  A(r0 + 1, c0 + 2) = -mu;
                l(r0 + 1) = -INF_BND;      u(r0 + 1) = 0.0;

                A(r0 + 2, c0 + 0) = -1.0;  A(r0 + 2, c0 + 2) = -mu;
                l(r0 + 2) = -INF_BND;      u(r0 + 2) = 0.0;

                A(r0 + 3, c0 + 1) =  1.0;  A(r0 + 3, c0 + 2) = -mu;
                l(r0 + 3) = -INF_BND;      u(r0 + 3) = 0.0;

                A(r0 + 4, c0 + 1) = -1.0;  A(r0 + 4, c0 + 2) = -mu;
                l(r0 + 4) = -INF_BND;      u(r0 + 4) = 0.0;
            } else {
                // 摆动腿前三行锁零反力，后两行设为永真松弛行 (0 in [-1, 1]) 占位
                A(r0 + 0, c0 + 0) = 1.0;  l(r0 + 0) = 0.0;  u(r0 + 0) = 0.0;
                A(r0 + 1, c0 + 1) = 1.0;  l(r0 + 1) = 0.0;  u(r0 + 1) = 0.0;
                A(r0 + 2, c0 + 2) = 1.0;  l(r0 + 2) = 0.0;  u(r0 + 2) = 0.0;
                l(r0 + 3) = -1.0;         u(r0 + 3) = 1.0;
                l(r0 + 4) = -1.0;         u(r0 + 4) = 1.0;
            }
        }
    }

    // 步骤 7: ADMM 求解 QP，并提取第 0 步四腿最优地面反力
    const bool ok = solver_.solve(P, q, A, l, u, cfg_.qp_settings);
    out.qp_status = solver_.status();
    const auto& U = solver_.solution();

    if (!U.allFinite()) {
        out.success = false;
        return out;
    }
    // 实时控制允许接近收敛的解 (primal_res < 0.2 且 dual_res < 5.0)，避免因微差残差丢帧
    out.success = ok || (out.qp_status.primal_res < 0.2 && out.qp_status.dual_res < 5.0);
    for (int i = 0; i < N_LEGS; ++i) {
        out.f_ref_world[i] = U.segment<3>(3 * i);
    }
    return out;
}

SrbdMpcOutput SrbdMpc::solve(const SrbdMpcInput& inp) {
    SrbdMpcOutput out{};
    constexpr int NU_STEP = 3 * N_LEGS;

    const double dt = std::max(0.005, cfg_.dt_mpc);
    const double m  = std::max(0.1, cfg_.mass_kg);
    const double yaw_ref = inp.rpy.z();
    const Eigen::Matrix3d Rz = rot_z(yaw_ref);
    const Eigen::Matrix3d Rz_t = Rz.transpose();

    // 步骤 1: 当前 yaw 下的世界系等效单刚体惯量矩阵及其逆
    const Eigen::Matrix3d I_w = Rz * cfg_.inertia_body_diag.asDiagonal() * Rz_t;
    const Eigen::Matrix3d I_w_inv = I_w.inverse();

    // 步骤 2: 离散 13 态线性化模型 x_{k+1} = Ad * x_k + Bd * u_k (前向欧拉)
    Eigen::Matrix<double, NX_STATE, NX_STATE> Ad = Eigen::Matrix<double, NX_STATE, NX_STATE>::Identity();
    Ad.block<3, 3>(0, 6) = Rz_t * dt;
    Ad.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity() * dt;
    Ad(11, 12) = dt;

    Eigen::Matrix<double, NX_STATE, NU_STEP> Bd;
    Bd.setZero();
    const Eigen::Matrix3d inv_m_I = Eigen::Matrix3d::Identity() * (dt / m);
    for (int i = 0; i < N_LEGS; ++i) {
        Bd.block<3, 3>(6, 3 * i) = I_w_inv * skew3(inp.foot_rel_world[i]) * dt;
        Bd.block<3, 3>(9, 3 * i) = inv_m_I;
    }

    // 步骤 3: 当前状态 x0、自由响应误差 err[k] 与块 Toeplitz 冲激响应 B_pow[d] = Ad^d * Bd
    Eigen::Matrix<double, NX_STATE, 1> x0;
    x0 << inp.rpy.x(), inp.rpy.y(), inp.rpy.z(),
          inp.pos_world.x(), inp.pos_world.y(), inp.pos_world.z(),
          inp.omega_world.x(), inp.omega_world.y(), inp.omega_world.z(),
          inp.vel_world.x(), inp.vel_world.y(), inp.vel_world.z(),
          -cfg_.gravity;

    std::array<Eigen::Matrix<double, NX_STATE, 1>, HORIZON> err{};
    Eigen::Matrix<double, NX_STATE, 1> x_free = x0;
    const double yaw_err_wrapped = wrap_to_pi(inp.rpy_des.z() - inp.rpy.z());
    for (int k = 0; k < HORIZON; ++k) {
        x_free = Ad * x_free;
        const double t_ahead = static_cast<double>(k + 1) * dt;
        const double yaw_des_k = inp.rpy.z() + yaw_err_wrapped + inp.yaw_rate_des * t_ahead;
        Eigen::Matrix<double, NX_STATE, 1> xr;
        xr << inp.rpy_des.x(), inp.rpy_des.y(), yaw_des_k,
              inp.pos_world.x() + inp.vel_des_world.x() * t_ahead,
              inp.pos_world.y() + inp.vel_des_world.y() * t_ahead,
              inp.z_des,
              0.0, 0.0, inp.yaw_rate_des,
              inp.vel_des_world.x(), inp.vel_des_world.y(), 0.0,
              -cfg_.gravity;
        err[k] = x_free - xr;
    }

    std::array<Eigen::Matrix<double, NX_STATE, NU_STEP>, HORIZON> B_pow{};
    std::array<Eigen::Matrix<double, NX_STATE, NU_STEP>, HORIZON> QB_pow{};
    B_pow[0] = Bd;
    QB_pow[0] = cfg_.q_weights.asDiagonal() * B_pow[0];
    for (int d = 1; d < HORIZON; ++d) {
        B_pow[d].noalias() = Ad * B_pow[d - 1];
        QB_pow[d] = cfg_.q_weights.asDiagonal() * B_pow[d];
    }

    // 步骤 4: 沿副对角线反向递推凝聚 P (仅 36 次 12x13x12 块乘，等价于 B_qp^T * Q_big * B_qp)
    Eigen::Matrix<double, NU, NU> P;
    P.setZero();
    for (int gap = 0; gap < HORIZON; ++gap) {
        Eigen::Matrix<double, NU_STEP, NU_STEP> acc;
        acc.setZero();
        for (int m = 0; m < HORIZON - gap; ++m) {
            acc.noalias() += QB_pow[m].transpose() * B_pow[m + gap];
            const int i = HORIZON - 1 - m;
            const int j = i - gap;
            P.block<NU_STEP, NU_STEP>(i * NU_STEP, j * NU_STEP) = acc;
            if (gap > 0) {
                P.block<NU_STEP, NU_STEP>(j * NU_STEP, i * NU_STEP) = acc.transpose();
            }
        }
    }
    for (int k = 0; k < HORIZON; ++k) {
        for (int i = 0; i < N_LEGS; ++i) {
            const int c0 = (k * N_LEGS + i) * 3;
            P(c0 + 0, c0 + 0) += cfg_.r_force_xy;
            P(c0 + 1, c0 + 1) += cfg_.r_force_xy;
            P(c0 + 2, c0 + 2) += cfg_.r_force_z;
        }
    }

    Eigen::Matrix<double, NU, 1> q;
    q.setZero();
    for (int i = 0; i < HORIZON; ++i) {
        Eigen::Matrix<double, NU_STEP, 1> qi;
        qi.setZero();
        for (int k = i; k < HORIZON; ++k) {
            qi.noalias() += QB_pow[k - i].transpose() * err[k];
        }
        q.segment<NU_STEP>(i * NU_STEP) = qi;
    }

    // 步骤 5: 组装 32 块独立的 5x3 块对角约束 (每步每腿 5 行)
    std::array<Eigen::Matrix<double, 5, 3>, HORIZON * N_LEGS> A_blocks{};
    Eigen::Matrix<double, NC, 1> l, u;
    l.setZero();
    u.setZero();

    constexpr double INF_BND = 1.0e5;
    const double mu = std::max(0.0, cfg_.mu);

    for (int k = 0; k < HORIZON; ++k) {
        for (int i = 0; i < N_LEGS; ++i) {
            const int blk = k * N_LEGS + i;
            const int r0 = blk * 5;
            auto& Ab = A_blocks[blk];
            Ab.setZero();
            if (inp.contact_table[k][i]) {
                Ab(0, 2) = 1.0;
                l(r0 + 0) = cfg_.fz_min;
                u(r0 + 0) = cfg_.fz_max;

                Ab(1, 0) =  1.0;  Ab(1, 2) = -mu;
                l(r0 + 1) = -INF_BND;  u(r0 + 1) = 0.0;

                Ab(2, 0) = -1.0;  Ab(2, 2) = -mu;
                l(r0 + 2) = -INF_BND;  u(r0 + 2) = 0.0;

                Ab(3, 1) =  1.0;  Ab(3, 2) = -mu;
                l(r0 + 3) = -INF_BND;  u(r0 + 3) = 0.0;

                Ab(4, 1) = -1.0;  Ab(4, 2) = -mu;
                l(r0 + 4) = -INF_BND;  u(r0 + 4) = 0.0;
            } else {
                Ab(0, 0) = 1.0;  l(r0 + 0) = 0.0;  u(r0 + 0) = 0.0;
                Ab(1, 1) = 1.0;  l(r0 + 1) = 0.0;  u(r0 + 1) = 0.0;
                Ab(2, 2) = 1.0;  l(r0 + 2) = 0.0;  u(r0 + 2) = 0.0;
                l(r0 + 3) = -1.0;  u(r0 + 3) = 1.0;
                l(r0 + 4) = -1.0;  u(r0 + 4) = 1.0;
            }
        }
    }

    // 步骤 6: 块对角 ADMM 求解 QP，提取第 0 步四腿最优地面反力
    const bool ok = solver_.solve_block_diag<5, 3>(P, q, A_blocks, l, u, cfg_.qp_settings);
    out.qp_status = solver_.status();
    const auto& U = solver_.solution();

    if (!U.allFinite()) {
        out.success = false;
        return out;
    }
    out.success = ok || (out.qp_status.primal_res < 0.2 && out.qp_status.dual_res < 5.0);
    for (int i = 0; i < N_LEGS; ++i) {
        out.f_ref_world[i] = U.segment<3>(3 * i);
    }
    return out;
}

}  // namespace planning
}  // namespace legged
