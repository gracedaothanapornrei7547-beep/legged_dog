// =============================================================================
// 文件: weighted_wbc.hpp
// 模块: legged_wbc
// 功能: 12-DoF 并联五连杆四足加权全身动力学 QP 控制器 (30 变量 x 38 约束)
// 说明: 500Hz 实时环零堆分配；决策变量 x = [dv_18; f_c_world]，v_18 = [v_b^w, omega_b^w, dq_a]；
//       姿态权重 ori_weight_scale 在机身系施加，保证任意 yaw 下严格对应 roll/pitch/yaw 轴。
// =============================================================================

#pragma once

#include "legged_wbc/wbc_base.hpp"

namespace legged {
namespace wbc {

// 加权 WBC 权重、物理约束与求解器配置
struct WeightedWbcConfig {
    // ---- 任务权重 (相对大小决定任务优先级) ----
    double w_stance_no_slip = 1.0e4;  // 支撑足零滑移权重；调大钉地更紧，过大压缩姿态调整裕度
    double w_body_ori       = 2.0e3;  // 机身姿态角加速度权重；调大抗倾覆更硬，过大易引发高频抖动
    double w_body_pos       = 8.0e2;  // 机身质心线加速度权重；调大提高高度/平动跟踪，过大会挤占姿态权重
    double w_swing_foot     = 5.0e2;  // 摆动足操作空间加速度权重；调大落脚更准，过大易扰动支撑机身平衡
    double w_force_z        = 1.0;    // 垂向支撑力跟踪 MPC 参考值权重；调大更贴合 MPC 力分配
    double w_force_xy       = 4.0;    // 水平切向力正则权重；调大抑制多余水平内力并降低打滑倾向
    double w_ddq_reg        = 1.0e-2; // 广义加速度正则权重；保证全摆动期 Hessian 正定，过大拖慢动态响应

    double kd_stance_foot   = 20.0;   // 支撑足残余速度阻尼 (1/s)；调大加快抑制足端滑移，过大会放大速度噪声

    // ---- 物理摩擦锥与电机力矩硬限幅 ----
    double mu      = 0.7;    // 静摩擦系数 (四棱锥 |fx|, |fy| <= mu * fz)；按地面材质偏保守取值防打滑
    double fz_min  = 0.0;    // 支撑腿法向力下限 (N)，>= 0 保证地面只推不拉
    double fz_max  = 300.0;  // 支撑腿法向力上限 (N)
    double tau_max = 17.0;   // 单轴主动电机力矩硬限幅 (Nm)，与实机电机安全峰值对齐

    double swing_threshold = 0.05;  // support_weight <= 该值判为摆动腿并锁定足端力为 0

    // ADMM 求解器参数 (热启动适合 500Hz 连续帧，rho_eq 较高以压紧浮动基动力学等式)
    qp::AdmmSettings qp_settings = []() {
        qp::AdmmSettings s;
        s.max_iter   = 250;
        s.sigma      = 1e-5;
        s.rho_ineq   = 10.0;
        s.rho_eq     = 200.0;
        s.alpha      = 1.6;
        s.eps_abs    = 1e-3;
        s.eps_rel    = 1e-3;
        s.warm_start = true;
        return s;
    }();
};

// 硬约束 38 行布局:
//   行 [0..5]:   浮动基闭链约化动力学等式 M_f * dv_18 - J_cf^T * f_c = -h_f
//   行 [6..25]:  4 腿单边法向力与四棱摩擦锥 (摆动腿锁定 f = 0)
//   行 [26..37]: 12 轴主动电机力矩硬限幅 |tau_a| <= tau_max
// 求解后通过逆动力学反算电机前馈力矩: tau_a = M_a * dv_18 + h_a - J_ca^T * f_c
class WeightedWbc : public WbcBase {
public:
    static constexpr int NX = WB_IND_DOF + 3 * N_LEGS;  // 决策变量维数 30 = 18 + 12
    static constexpr int NC = 6 + 5 * N_LEGS + 12;      // 硬约束行数 38 = 6 + 20 + 12

    explicit WeightedWbc(const WeightedWbcConfig& cfg = {}) : cfg_(cfg) {}

    const WeightedWbcConfig& config() const { return cfg_; }
    void set_config(const WeightedWbcConfig& cfg) { cfg_ = cfg; }
    void reset() override { solver_.reset_warm_start(); }

    WbcOutput update(const dynamics::ReducedDynamicsState& dyn,
                     const Eigen::Matrix3d& R_wb,
                     const std::array<Eigen::Vector3d, N_LEGS>& q_math,
                     const std::array<Eigen::Vector3d, N_LEGS>& dq_math,
                     const WbcTask& task,
                     double dt_int = 0.002) override;

private:
    WeightedWbcConfig cfg_;
    qp::AdmmQpSolver<NX, NC> solver_{};
};

}  // namespace wbc
}  // namespace legged
