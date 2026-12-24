// =============================================================================
// 文件: contact_detector.hpp
// 模块: legged_estimation
// 功能: 单腿足端触地检测器接口 (力矩残差 + 垂向高度误差双判据)
// 说明: 1. 每拍输出瞬时接触置信度 [0, 1]、触地标志 touchdown 与悬空下沉标志 sag_air。
//       2. 外力残差 tau_ext = tau_meas - tau_ff，叠加摆动空载基线与 arm 迟滞防刚抬脚误判。
//       3. 坐标系为标准右手 FLU (+Z 上，足端 z 为负)；全值类型零堆分配 (500 Hz)。
// =============================================================================

#pragma once

namespace legged {
namespace contact {

// 单腿接触检测阈值与滤波参数
// 调参: 阈值调大抗误触发但触地识别变慢；tau_baseline_alpha 调大基线跟随更快但易受扰动
struct ContactConfig {
    // 力矩残差判据
    double tau_threshold_nm = 1.0;       // 力矩残差触地阈值 (Nm)
    double unloaded_tau_nm  = 0.4;       // 空载判定阈值 (Nm，用于确认腿已脱离地面承重)
    // 高度误差判据
    double z_error_threshold_m = 0.005;  // 高度跟踪误差触地阈值 (m)
    double lift_arm_threshold_m = 0.003; // 相对离地瞬间的最小抬脚 arm 阈值 (m)
    // 时序门控
    int    arm_hold_frames  = 10;        // 抬脚后最短等待帧数 (10 帧 = 20 ms @ 500 Hz)
    int    z_contact_frames = 3;         // 高度误差连续超标确认帧数 (3 帧 = 6 ms @ 500 Hz)
    // 平滑系数
    double tau_baseline_alpha = 0.1;     // 空载力矩基线 EMA 系数 [0, 1] (时间常数约 10 帧)
    // 悬空下沉感知: 名义支撑腿若悬空被下蹬力压低，会产生负向误差 z_error < -sag_air_m
    double sag_air_m = 0.012;            // 名义支撑腿悬空下沉判定阈值 (m)
};

// 单腿接触检测输入 (body FLU 系，电机力矩顺序为 th1/th2)
struct ContactInput {
    bool   nominal_swing = false;  // 规划层名义摆动标志
    double act_z_body    = 0.0;    // 实测足端 Z 坐标 (m，FLU 下为负)
    double des_z_body    = 0.0;    // 期望足端 Z 坐标 (m，FLU 下为负)
    double des_vz_body   = 0.0;    // 期望足端垂向速度 (m/s，>0 表示上抬)
    double tau1_meas     = 0.0;    // th1 电机实测力矩 (Nm，含前馈+地面反力+摩擦+PD)
    double tau2_meas     = 0.0;    // th2 电机实测力矩 (Nm)
    double tau1_ff       = 0.0;    // th1 上一拍下发的前馈力矩 (Nm，用于剥离外力残差)
    double tau2_ff       = 0.0;    // th2 上一拍下发的前馈力矩 (Nm)
};

struct ContactEstimate {
    double confidence   = 0.0;     // 瞬时接触置信度 [0, 1]
    bool   touchdown    = false;   // 是否检测到有效触地 (armed && (tau_hit || z_hit))
    bool   armed        = false;   // 是否已解除刚抬脚防误判锁存
    double tau_residual = 0.0;     // 扣除基线后的两轴最大力矩残差 (Nm)
    double z_error      = 0.0;     // 高度误差 act_z_body - des_z_body (m)
    bool   sag_air      = false;   // 名义支撑腿悬空下沉标志 (z_error < -sag_air_m，仅诊断)
};

// 有状态单腿触地检测器

class ContactDetector {
public:
    ContactDetector() = default;
    explicit ContactDetector(const ContactConfig& cfg) : cfg_(cfg) {}

    void reset_for_stance(double act_z_body) {
        z_contact_count_  = 0;
        armed_            = false;
        swing_hold_count_ = 0;
        swing_entry_z_    = act_z_body;
        was_nominal_swing_ = false;
    }

    ContactEstimate update(const ContactInput& inp);

    // 调试与单元测试只读访问内部状态
    const ContactConfig& cfg() const { return cfg_; }
    double tau_baseline_1() const { return tau_baseline_1_; }
    double tau_baseline_2() const { return tau_baseline_2_; }
    bool   armed() const { return armed_; }
    int    z_contact_count() const { return z_contact_count_; }

private:
    void enter_swing(double act_z_body);
    void update_arm(const ContactInput& inp, double tau_residual);

    ContactConfig cfg_{};

    int    z_contact_count_  = 0;
    double tau_baseline_1_   = 0.0;
    double tau_baseline_2_   = 0.0;
    bool   armed_            = false;
    int    swing_hold_count_ = 0;
    double swing_entry_z_    = 0.0;
    bool   was_nominal_swing_ = false;
};

}  // namespace contact
}  // namespace legged
