// =============================================================================
// 文件: gait_schedule.cpp
// 模块: legged_interface/gait
// 功能: 对角 Trot 步态相位调度与单腿足端轨迹解析生成实现 (body FLU 系)
// 说明: 1. 支撑相足端在机身系下匀速反扫，摆动相沿 sin^2(pi * sp) 曲线前摆抬落。
//       2. 位置、速度、加速度均出自同一套解析表达式，确保 WBC 摆动前馈与轨迹严格一致。
//       3. Raibert 偏移 (raibert_x/y) 对支撑段与摆动段同步平移，不改变单步步幅长度。
// =============================================================================

#include "legged_interface/gait/gait_schedule.hpp"

#include <cmath>

namespace legged {
namespace gait {

// 单腿足端目标位置 (body FLU 系, m)：复用 trot_body_target_d，保持单一计算来源
Eigen::Vector3d trot_body_target(double t,
                                  const GaitConfig& cfg,
                                  double leg_y_offset,
                                  double phase_offset,
                                  double raibert_x,
                                  double raibert_y,
                                  double hip_x) {
    Eigen::Vector3d vel_unused, acc_unused;
    return trot_body_target_d(t, cfg, leg_y_offset, phase_offset,
                              raibert_x, raibert_y, vel_unused, acc_unused, hip_x);
}

// 单腿足端目标位置及解析速度/加速度 (body FLU 系, m, m/s, m/s^2)
// v/a 供 WeightedWbc 摆动足任务前馈使用；raibert_x/y 整体平移步态行程以调节落脚点
Eigen::Vector3d trot_body_target_d(double t,
                                   const GaitConfig& cfg,
                                   double leg_y_offset,
                                   double phase_offset,
                                   double raibert_x,
                                   double raibert_y,
                                   Eigen::Vector3d& vel_body,
                                   Eigen::Vector3d& acc_body,
                                   double hip_x) {
    // 步骤 1: 计算归一化步态相位 phase in [0, 1)
    // 对角 trot 默认 FL=BR=0.5, FR=BL=0.0，使对角两腿同步抬落
    const double phase = std::fmod(t / cfg.cycle_s + phase_offset, 1.0);

    double bx, by, bz;
    double vx, vy, vz;
    double ax, ay, az;

    // 步骤 2: 按支撑相 / 摆动相计算位置、速度与加速度
    if (phase < cfg.stance_frac) {

        // 支撑相: 足端踩地不动、机身移动，相对机身系表现为从 +step/2 匀速反扫到 -step/2
        const double sp     = phase / cfg.stance_frac;
        const double sp_dot = 1.0 / (cfg.stance_frac * cfg.cycle_s);

        // x/y 叠加 Raibert 偏移整体平移，保持单步行程长度不变
        bx = (0.5 - sp) * cfg.step_x          + raibert_x;
        by = leg_y_offset + (0.5 - sp) * cfg.step_y + raibert_y;

        // z 保持站立高度 (FLU 下为负值)
        bz = cfg.stance_z;

        // 支撑相解析导数: 水平匀速反扫，垂向速度与加速度为 0
        vx = -cfg.step_x * sp_dot;
        vy = -cfg.step_y * sp_dot;
        vz = 0.0;
        ax = 0.0; ay = 0.0; az = 0.0;

    } else {

        // 摆动相: sp 归一化到 [0, 1)，足端从 -step/2(离地) 前摆到 +step/2(落脚)
        const double sp     = (phase - cfg.stance_frac) / (1.0 - cfg.stance_frac);
        const double sp_dot = 1.0 / ((1.0 - cfg.stance_frac) * cfg.cycle_s);

        bx = (-0.5 + sp) * cfg.step_x         + raibert_x;
        by = leg_y_offset + (-0.5 + sp) * cfg.step_y + raibert_y;
        vx = cfg.step_x * sp_dot;
        vy = cfg.step_y * sp_dot;
        ax = 0.0; ay = 0.0;

        // 步骤 3: 领头腿抬升补偿 (见 gait_schedule.hpp 中的 lead_lift_scale)
        // 行进方向同侧腿 (hip_x * step_x > 0，前进为前腿/后退为后腿) 适当放大 step_h，
        // 补回五连杆前后几何不对称压低的离地高度；原地踏步时 (step_x 接近 0) 不触发
        double step_h_eff = cfg.step_h;
        if (cfg.lead_lift_scale != 1.0 && hip_x * cfg.step_x > 1e-6)
            step_h_eff = cfg.step_h * cfg.lead_lift_scale;

        // 步骤 4: 垂向 sin^2(pi * sp) 软着陆抛物线及其解析一/二阶导数
        // sp=0.5 时达到最高点 stance_z + step_h_eff，两端 sp=0/1 时 vz=0 以减轻离地与触地冲击
        const double s = std::sin(M_PI * sp);
        const double c = std::cos(M_PI * sp);
        bz = cfg.stance_z + step_h_eff * (s * s);                                   // sin^2(pi * sp)
        vz = step_h_eff * M_PI * (2.0 * s * c) * sp_dot;                            // pi * sin(2 * pi * sp) * sp_dot
        az = step_h_eff * 2.0 * (M_PI * M_PI) * (c * c - s * s) * (sp_dot * sp_dot); // 2 * pi^2 * cos(2 * pi * sp) * sp_dot^2
    }

    vel_body = {vx, vy, vz};
    acc_body = {ax, ay, az};
    return {bx, by, bz};
}

// 判断当前时刻是否处于名义支撑相 (基于步态相位)
// 用途: 供控制器切换摆动/支撑控制意图，并与 SRBD-MPC 接触表对齐；
//       实测触地判断由 ContactDetector + ContactEstimator 的双阈值迟滞结果负责
bool is_stance(double t, const GaitConfig& cfg, double phase_offset) {
    const double phase = std::fmod(t / cfg.cycle_s + phase_offset, 1.0);
    return phase < cfg.stance_frac;
}

}  // namespace gait
}  // namespace legged
