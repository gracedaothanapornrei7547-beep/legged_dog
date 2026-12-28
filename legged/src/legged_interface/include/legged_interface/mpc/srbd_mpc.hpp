// =============================================================================
// 文件: srbd_mpc.hpp
// 模块: legged_interface/mpc
// 功能: 13 态单刚体动力学 (SRBD) 线性凸 MPC 接口 (零堆分配)
// 说明: 1. 状态 x = [roll, pitch, yaw, px, py, pz, wx, wy, wz, vx, vy, vz, g]^T in R^13 (world ENU 系)。
//       2. 预测时域 H=8、步长 dt=0.03 s (前瞻 0.24 s)，决策变量 U in R^96，摩擦锥/锁零约束 NC=160。
//       3. 建议 30~50 Hz 降频求解，将第 0 步最优地面反力 f_ref_world 送入 WeightedWbc。
// =============================================================================

#pragma once

#include <array>
#include <Eigen/Core>

#include "legged_common/types.hpp"
#include "legged_common/admm_qp.hpp"

namespace legged {
namespace planning {

struct SrbdMpcConfig {
    bool   enabled       = true;
    bool   async_worker  = true;        // true 时通过无等待 TripleBuffer 异步求解，消除 500 Hz 主环尖峰
    int    update_div    = 12;          // 降频分频系数 (500 Hz / 12 ≈ 41.7 Hz)；调小响应更快但 CPU 负载升高
    double dt_mpc        = 0.03;        // 单步预测步长 (s)；H=8 时前瞻 0.24 s
    double mass_kg       = 11.52;       // 整机总质量 (kg，须与实机称重及动力学模型一致)
    Eigen::Vector3d inertia_body_diag{0.145, 0.373, 0.450};  // 机身系等效单刚体主惯量 [Ixx, Iyy, Izz] (kg*m^2, FLU)
    double gravity       = 9.81;        // 重力加速度幅值 (m/s^2)

    double mu            = 0.7;         // 地面静摩擦系数；调小更保守防打滑，调大允许更大侧向推力
    double fz_min        = 0.0;         // 单腿法向支持力下限 (N，非拉力约束)
    double fz_max        = 200.0;       // 单腿法向支持力上限 (N，受电机峰值力矩限制)

    // 13 态跟踪权重 Q = diag(q_roll, q_pitch, q_yaw, q_px, q_py, q_pz, q_wx, q_wy, q_wz, q_vx, q_vy, q_vz, q_g)
    // 调大姿态/速度权重可抑制前倾与超调，过大易引起高频力抖动；px/py 置 0 表示不追踪绝对水平位置
    Eigen::Matrix<double, 13, 1> q_weights = (Eigen::Matrix<double, 13, 1>() <<
        65.0, 65.0, 25.0,   // roll, pitch, yaw
         0.0,  0.0, 500.0,  // px, py (不闭环), pz
         3.0,  3.0,  3.0,   // wx, wy, wz
        20.0, 20.0, 20.0,   // vx, vy, vz
         0.0).finished();

    double r_force_xy    = 1.0e-5;      // 水平力正则权重 (高于 fz 以抑制打滑和切向抖动)
    double r_force_z     = 2.0e-6;      // 垂向力正则权重 (调大使四腿受力分配更均匀，过大会软化高度刚度)

    qp::AdmmSettings qp_settings = []() {
        qp::AdmmSettings s;
        s.max_iter   = 200;
        s.sigma      = 1e-6;
        s.rho_ineq   = 1e-2;            // 不等式罚参数，量级匹配 diag(P) ~ [2e-3, 1.7e-1]
        s.rho_eq     = 0.5;
        s.alpha      = 1.6;
        s.eps_abs    = 1e-2;
        s.eps_rel    = 1e-2;
        s.warm_start = true;
        return s;
    }();
};

struct SrbdMpcInput {
    Eigen::Vector3d rpy{0.0, 0.0, 0.0};               // 当前 FLU 欧拉角 [roll, pitch, yaw] (rad)
    Eigen::Vector3d pos_world{0.0, 0.0, 0.23};        // 当前机身质心世界位置 (ENU, m)
    Eigen::Vector3d omega_world{0.0, 0.0, 0.0};       // 当前机身世界角速度 (ENU, rad/s)
    Eigen::Vector3d vel_world{0.0, 0.0, 0.0};         // 当前机身世界线速度 (ENU, m/s)
    std::array<Eigen::Vector3d, N_LEGS> foot_rel_world{};  // 各足端相对质心矢量 (ENU, m)

    // 期望轨迹 (按常速度、目标高度、目标姿态向前外推 HORIZON 步)
    Eigen::Vector3d rpy_des{0.0, 0.0, 0.0};
    double          z_des = 0.23;
    Eigen::Vector3d vel_des_world{0.0, 0.0, 0.0};
    double          yaw_rate_des = 0.0;

    // 预测时域内各步各腿接触表 (contact_table[k][leg] = true 表示该步该腿支撑)
    std::array<std::array<bool, N_LEGS>, 8> contact_table{};
};

struct SrbdMpcOutput {
    bool success = false;
    qp::AdmmStatus qp_status{};
    std::array<Eigen::Vector3d, N_LEGS> f_ref_world{};  // 第 0 步最优世界系地面反力 (ENU, N)
};

class SrbdMpc {
public:
    static constexpr int NX_STATE = 13;                 // 状态维度
    static constexpr int HORIZON  = 8;                  // 预测步数
    static constexpr int NU       = 3 * N_LEGS * HORIZON;   // 96: 全部时域四腿三分力
    static constexpr int NY       = NX_STATE * HORIZON;     // 104: 全部时域堆叠状态
    static constexpr int NC       = 5 * N_LEGS * HORIZON;   // 160: 每步每腿 5 条约束

    explicit SrbdMpc(const SrbdMpcConfig& cfg = {}) : cfg_(cfg) {}

    const SrbdMpcConfig& config() const { return cfg_; }
    void set_config(const SrbdMpcConfig& cfg) { cfg_ = cfg; }
    void reset() { solver_.reset_warm_start(); }

    // 依据当前 trot 相位生成未来 HORIZON 步接触表 (四足站立模式传 all_stance = true)
    static std::array<std::array<bool, N_LEGS>, HORIZON> build_gait_contact_table(
        double t_trot,
        double cycle_s,
        double stance_frac,
        const std::array<double, N_LEGS>& phase_offsets,
        double dt_mpc,
        bool all_stance);

    SrbdMpcOutput solve(const SrbdMpcInput& inp);
    // 稠密凝聚 + 稠密 ADMM 参考实现 (用于与块对角优化版做数值等价性与加速比基准)
    SrbdMpcOutput solve_dense(const SrbdMpcInput& inp);

private:
    SrbdMpcConfig cfg_;
    qp::AdmmQpSolver<NU, NC> solver_{};
};

}  // namespace planning
}  // namespace legged
