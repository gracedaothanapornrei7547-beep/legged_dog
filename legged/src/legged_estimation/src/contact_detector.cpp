// =============================================================================
// 文件: contact_detector.cpp
// 模块: legged_estimation
// 功能: 单腿足端触地检测实现 (力矩残差 + 高度跟踪误差双判据)
// 说明: 1. 主判据为剥离前馈与摆动空载基线后的外力残差: tau_ext = tau_meas - tau_ff。
//       2. 辅判据为 FLU 高度误差 z_error = act_z_body - des_z_body (负值坐标下 >0 表示被地面托高)。
//       3. 通过 armed 状态机抑制刚抬脚瞬间的误触发，并输出 confidence in [0, 1] 供迟滞滤波消费。
// =============================================================================

#include "legged_estimation/contact_detector.hpp"

#include <algorithm>
#include <cmath>

namespace legged {
namespace contact {

namespace {
// 将输入限幅到 [0, 1]，用于置信度归一化
inline double clamp01(double x) { return std::max(0.0, std::min(1.0, x)); }
}  // namespace

// 进入摆动相上升沿时重置检测状态并记录离地瞬间高度 swing_entry_z_
void ContactDetector::enter_swing(double act_z_body) {
    z_contact_count_  = 0;
    armed_            = false;
    swing_hold_count_ = 0;
    swing_entry_z_    = act_z_body;
}

// 摆动相期间更新 armed 使能状态: 须同时满足最短等待帧数，且已明显抬脚或处于空载
void ContactDetector::update_arm(const ContactInput& inp, double tau_residual) {
    ++swing_hold_count_;
    const bool hold_ok  = swing_hold_count_ >= cfg_.arm_hold_frames;
    const bool lifted   = (inp.act_z_body - swing_entry_z_) > cfg_.lift_arm_threshold_m;
    const bool unloaded = tau_residual < cfg_.unloaded_tau_nm;
    if (hold_ok && (lifted || unloaded)) {
        armed_ = true;
    }
}

// 单腿接触检测主入口 (每拍调用一次，典型周期 2 ms / 500 Hz)
ContactEstimate ContactDetector::update(const ContactInput& inp) {

    // 步骤 1: 检测名义摆动上升沿，重置计数器与 armed 状态
    if (inp.nominal_swing && !was_nominal_swing_) {
        enter_swing(inp.act_z_body);
    }
    was_nominal_swing_ = inp.nominal_swing;

    // 步骤 2: 计算剥离前馈后的外力矩残差 tau_ext = tau_meas - tau_ff (Nm)
    // 剩余项近似为地面反力、摩擦及电机内部 PD 跟踪误差之和
    const double tau1_ext = inp.tau1_meas - inp.tau1_ff;
    const double tau2_ext = inp.tau2_meas - inp.tau2_ff;

    // 步骤 3: 仅在名义摆动且未超力矩阈值时，用 EMA 更新空载基线 (默认 alpha=0.1，约 20 ms@500Hz)
    if (inp.nominal_swing) {
        if (std::fabs(tau1_ext) < cfg_.tau_threshold_nm) 
        {
            tau_baseline_1_ = (1.0 - cfg_.tau_baseline_alpha) * tau_baseline_1_
                             + cfg_.tau_baseline_alpha * std::fabs(tau1_ext);
        }
        if (std::fabs(tau2_ext) < cfg_.tau_threshold_nm) 
        {
            tau_baseline_2_ = (1.0 - cfg_.tau_baseline_alpha) * tau_baseline_2_
                             + cfg_.tau_baseline_alpha * std::fabs(tau2_ext);
        }
    }

    // 步骤 4: 扣除空载基线并取 th1/th2 两轴较大值作为力矩接触特征
    const double tau_residual = std::max(
        std::fabs(tau1_ext) - tau_baseline_1_,
        std::fabs(tau2_ext) - tau_baseline_2_);

    // 步骤 5: 更新 armed 状态 (摆动期等待抬离/空载确认；支撑期直接使能)
    if (inp.nominal_swing) {
        update_arm(inp, tau_residual);
    } else {
        armed_ = true;
    }

    // 步骤 6: 垂向高度误差累计 (FLU +Z 上，足端 z 为负值；act_z > des_z 表示脚被地面托高未落到位)
    const double z_error = inp.act_z_body - inp.des_z_body;
    bool z_hit;
    if (inp.des_vz_body > 0.02) {
        // 摆动上升段忽略高度误差，避免跟踪滞后误报触地
        z_contact_count_ = 0;
        z_hit = false;
    } else {
        // 摆动下降段与支撑期: 超标递增，正常时逐帧衰减以要求持续异常才触发
        if (z_error > cfg_.z_error_threshold_m) 
        {
            ++z_contact_count_;
        } 
        else {
            z_contact_count_ = std::max(0, z_contact_count_ - 1);
        }
        // 默认连续 3 帧 (6 ms @ 500 Hz) 超标判为高度命中
        z_hit = z_contact_count_ >= cfg_.z_contact_frames;
    }

    // 步骤 7: 综合力矩与高度判据合成 touchdown 与软置信度 [0, 1]
    // 权重: 50% 力矩比例 + 30% 力矩超阈值加分 + 20% 高度计数比例
    const bool tau_hit  = tau_residual > cfg_.tau_threshold_nm;
    const bool touchdown = (armed_ && (tau_hit || z_hit));

    const double z_score   = clamp01(static_cast<double>(z_contact_count_) / cfg_.z_contact_frames);
    const double tau_score = tau_hit ? 1.0
                                      : clamp01(tau_residual / std::max(cfg_.tau_threshold_nm, 1e-6));
    double confidence = clamp01(0.5 * tau_score + 0.3 * (tau_hit ? 1.0 : 0.0) + 0.2 * z_score);

    // 步骤 8: 名义支撑腿悬空下沉修正
    // 若名义支撑腿实际悬空，下蹬力会把脚压低到期望下方 (z_error < -sag_air_m，默认 -1.2 cm):
    //   悬空时压低置信度至 <= 0.45 以防噪声误触发；未下沉则保底 >= 0.75 以稳住估计器锚点
    bool sag_air = false;   // 仅名义支撑腿有意义，true 表示诊断为悬空
    if (!inp.nominal_swing)
    {
        sag_air = (z_error < -cfg_.sag_air_m);
        if (!sag_air) confidence = std::max(confidence, 0.75);
        else          confidence = std::min(confidence, 0.45);
    }

    return ContactEstimate{confidence, touchdown, armed_, tau_residual, z_error, sag_air};
}

}  // namespace contact
}  // namespace legged
