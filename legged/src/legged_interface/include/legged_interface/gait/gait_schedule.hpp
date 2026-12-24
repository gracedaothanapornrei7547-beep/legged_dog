// =============================================================================
// 文件: gait_schedule.hpp
// 模块: legged_interface/gait
// 功能: 对角 Trot 步态相位调度与单腿足端轨迹规划接口 (body FLU 系)
// 说明: 1. 支撑相匀速反扫、摆动相采用 sin^2(pi * s) 软着陆抛物线并输出位置/速度/加速度。
//       2. 坐标系为标准右手 FLU (+X 前, +Y 左, +Z 上)，足端高度 z 为负值。
//       3. 全值类型实现，无堆分配，适合 500 Hz 主控制循环调用。
// =============================================================================

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <Eigen/Core>

#include "legged_common/types.hpp"

namespace legged {
namespace gait {

// 步态规划参数 (body FLU 系，长度单位 m，时间单位 s)
struct GaitConfig {
    double cycle_s       = 0.40;  // 完整步态周期 (s)；调小步频加快，但电机摆动速度需求增大
    double stance_frac   = 0.60;  // 支撑相占空比 (0~1)；调大接地更稳，但摆动时间缩短、抬腿更快
    double stand_y_widen = 0.03;  // 站立相对默认髋宽的横向外扩量 (m)；调大横向抗倾更稳
    double stance_z      = -0.23; // 支撑相默认足端高度 (m，负值表示在机身下方)

    // 运行时步态指令工作值 (由遥控器或上层规划每拍写入)
    double step_h = 0.0;          // 摆动抬脚高度 (m)；调大越障更好，但冲击与摆动速度增大
    double step_x = 0.0;          // 单步前后步幅 (m)；正值为向前迈步
    double step_y = 0.0;          // 单步左右步幅 (m)；正值为向左横移

    // 领头腿抬升补偿系数 (1.0 为不补偿；用于抵消五连杆前后几何不对称导致的抬高不足)
    double lead_lift_scale = 1.0;

    // 转向角速度映射符号 (FLU +yaw 为俯视逆时针左转: z_hat x r_hip = (-hip_y, hip_x))
    double yaw_turn_scale = +1.0;

    // 各腿相位偏置 [0, 1)，对角 trot 默认: FL=BR=0.5, FR=BL=0.0
    std::array<double, N_LEGS> phase{0.5, 0.0, 0.0, 0.5};
};

// 余弦平滑插值 (s 自动限幅到 [0, 1]，起止速度为 0，用于站立起身/缓启动过渡)
inline Eigen::Vector3d cosine_lerp(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double s) {
    s = std::max(0.0, std::min(1.0, s));
    return a + (b - a) * (0.5 - 0.5 * std::cos(M_PI * s));
}

// 计算单腿当前时刻的足端目标位置 (body FLU 系, m)
Eigen::Vector3d trot_body_target(double t,
                                 const GaitConfig& cfg,
                                 double leg_y_offset,
                                 double phase_offset,
                                 double raibert_x = 0.0,
                                 double raibert_y = 0.0,
                                 double hip_x     = 0.0);

// 计算单腿足端目标位置及解析速度/加速度 (body FLU 系, m, m/s, m/s^2)
Eigen::Vector3d trot_body_target_d(double t,
                                   const GaitConfig& cfg,
                                   double leg_y_offset,
                                   double phase_offset,
                                   double raibert_x,
                                   double raibert_y,
                                   Eigen::Vector3d& vel_body,
                                   Eigen::Vector3d& acc_body,
                                   double hip_x = 0.0);

// 根据步态相位判断当前时刻是否处于名义支撑相
bool is_stance(double t, const GaitConfig& cfg, double phase_offset);

}  // namespace gait
}  // namespace legged
