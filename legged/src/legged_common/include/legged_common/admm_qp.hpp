// =============================================================================
// 文件: admm_qp.hpp
// 模块: legged_common
// 功能: 纯 Eigen3 编译期定长 ADMM 凸二次规划 (QP) 求解器，支持热启动
// 说明: 求解 min 0.5*x^T*P*x + q^T*x, s.t. l <= A*x <= u；500Hz 实时环零堆分配，
//       线程间不共享状态 (每实例独立缓存热启动向量)；自动识别等式约束并赋更高惩罚 rho_eq。
// =============================================================================

#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace legged {
namespace qp {

// ADMM 求解参数 (常用规模: WeightedWbc 30x38, SRBD-MPC 96x160)
struct AdmmSettings {
    int    max_iter   = 200;   // 最大迭代次数；调大提升收敛率但增加最坏耗时
    double sigma      = 1e-6;  // 主变量近端正则；调大改善病态 Hessian 数值稳定性，过大会拖慢收敛
    double rho_ineq   = 1.0;   // 不等式约束惩罚因子
    double rho_eq     = 100.0; // 等式约束惩罚因子；调大让动力学等式更紧，过大降低迭代收敛速度
    double alpha      = 1.6;   // 过松弛因子 (通常取 1.5~1.8)，加速收敛
    double eps_abs    = 1e-4;  // 原始/对偶残差绝对容差
    double eps_rel    = 1e-4;  // 原始/对偶残差相对容差
    bool   warm_start = true;  // 启用上帧热启动，显著降低 500Hz 稳态迭代次数
};

struct AdmmStatus {
    bool   solved      = false;  // 是否在 max_iter 内满足收敛判据
    int    iterations  = 0;      // 实际执行迭代步数
    double primal_res  = 0.0;    // 原始残差 ||Ax - z||_inf
    double dual_res    = 0.0;    // 对偶残差 ||Px + q + A^T*y||_inf
};

// N: 决策变量维度 (编译期常量); M: 线性约束行数 (编译期常量)
template <int N, int M>
class AdmmQpSolver {
public:
    using MatP = Eigen::Matrix<double, N, N>;
    using VecN = Eigen::Matrix<double, N, 1>;
    using MatA = Eigen::Matrix<double, M, N>;
    using VecM = Eigen::Matrix<double, M, 1>;

    AdmmQpSolver() { reset_warm_start(); }

    void reset_warm_start() {
        x_.setZero();
        z_.setZero();
        y_.setZero();
        has_warm_ = false;
    }

    const VecN& solution() const { return x_; }
    const AdmmStatus& status() const { return status_; }

    bool solve(const MatP& P,
               const VecN& q,
               const MatA& A,
               const VecM& l,
               const VecM& u,
               const AdmmSettings& cfg = AdmmSettings{}) {
        status_ = AdmmStatus{};

        if (!P.allFinite() || !q.allFinite() || !A.allFinite() ||
            !l.allFinite() || !u.allFinite()) {
            return false;
        }

        // 步骤 1: 按等式 (|u_i - l_i| < 1e-9) 与不等式分别赋予惩罚系数 rho_i
        VecM rho;
        for (int i = 0; i < M; ++i) {
            rho[i] = (std::fabs(u[i] - l[i]) < 1e-9) ? cfg.rho_eq : cfg.rho_ineq;
        }

        // 步骤 2: 构造并对称化 KKT 正规矩阵 H = P + sigma*I + A^T * diag(rho) * A，只需分解一次
        MatP H = 0.5 * (P + P.transpose());
        H.diagonal().array() += cfg.sigma;
        const MatA rhoA = rho.asDiagonal() * A;
        H.noalias() += A.transpose() * rhoA;
        H = 0.5 * (H + H.transpose());

        Eigen::LDLT<MatP> ldlt(H);
        if (ldlt.info() != Eigen::Success) {
            return false;
        }

        // 若禁用热启动或尚无历史解，则从零向量冷启动
        if (!cfg.warm_start || !has_warm_) {
            x_.setZero();
            z_.setZero();
            y_.setZero();
        }

        VecN rhs;
        VecM Ax, z_tilde, y_new;
        const double alpha = cfg.alpha;
        const double one_minus_alpha = 1.0 - alpha;

        // 步骤 3: ADMM 主循环 (单次 LDLT 回代 + 过松弛投影 + 对偶更新)
        for (int iter = 1; iter <= cfg.max_iter; ++iter) {
            // 3.1 求解主变量子问题: H * x_tilde = sigma*x - q + A^T*(rho*z - y)
            rhs = cfg.sigma * x_ - q;
            rhs.noalias() += A.transpose() * (rho.cwiseProduct(z_) - y_);
            const VecN x_tilde = ldlt.solve(rhs);
            if (!x_tilde.allFinite()) {
                return false;
            }

            // 3.2 对 A*x_tilde 做过松弛并投影到约束箱 [l, u]，满足物理硬边界
            Ax.noalias() = A * x_tilde;
            z_tilde = alpha * Ax + one_minus_alpha * z_;

            for (int i = 0; i < M; ++i) {
                const double v = z_tilde[i] + y_[i] / rho[i];
                z_[i] = std::clamp(v, l[i], u[i]);
            }

            // 3.3 更新拉格朗日乘子 (累积约束偏差) 与主变量
            y_new = y_ + rho.cwiseProduct(z_tilde - z_);
            x_ = x_tilde;
            y_ = y_new;

            // 3.4 首步、末步及每 10 步检查原始/对偶无穷范数残差，减少实时环计算开销
            if (iter == 1 || (iter % 10) == 0 || iter == cfg.max_iter) {
                const VecM r_prim = Ax - z_;
                const VecN r_dual = P * x_ + q + A.transpose() * y_;
                const double rp = r_prim.cwiseAbs().maxCoeff();
                const double rd = r_dual.cwiseAbs().maxCoeff();

                const double prim_scale = std::max({
                    Ax.cwiseAbs().maxCoeff(),
                    z_.cwiseAbs().maxCoeff(),
                    1.0});
                const double dual_scale = std::max({
                    (P * x_).cwiseAbs().maxCoeff(),
                    q.cwiseAbs().maxCoeff(),
                    (A.transpose() * y_).cwiseAbs().maxCoeff(),
                    1.0});

                status_.iterations = iter;
                status_.primal_res = rp;
                status_.dual_res   = rd;

                if (rp <= cfg.eps_abs + cfg.eps_rel * prim_scale &&
                    rd <= cfg.eps_abs + cfg.eps_rel * dual_scale) {
                    status_.solved = true;
                    has_warm_ = true;
                    return true;
                }
            }
        }

        // 步骤 4: 达到迭代上限；若解仍有限则保留供热启动，并交由上层按残差判断是否可用
        has_warm_ = x_.allFinite() && z_.allFinite() && y_.allFinite();
        return status_.solved;
    }

private:
    VecN x_{VecN::Zero()};
    VecM z_{VecM::Zero()};
    VecM y_{VecM::Zero()};
    bool has_warm_ = false;
    AdmmStatus status_{};
};

}  // namespace qp
}  // namespace legged
