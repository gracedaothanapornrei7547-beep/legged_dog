// =============================================================================
// 文件: raibert_planner.hpp
// 模块: legged_interface/foot_planner
// 功能: 二维 Raibert 捕获点落脚偏移规划器与每步锁存器 (body FLU 系)
// 说明: 1. 坐标系为标准右手 FLU (+X 前, +Y 左, +Z 上)，方向直觉例子：
//          - 前倾加速/前冲过快 (v_x > v_x_cmd): dx > 0，落脚往前 (+X) 移接住机身
//          - 右倾翻倒 (omega_x > 0): dy < 0，落脚往右 (-Y) 移撑住机身
//          - 左横移过快 (v_y > v_y_cmd): dy > 0，落脚往左 (+Y) 移顶住侧移
//       2. 在抬脚上升沿锁存偏移，防止高频噪声导致摆动足目标抖动；全值类型零堆分配。
//       3. max_offset_x/y 须控制在五连杆工作空间与 theta2 死区安全余量以内。
// =============================================================================

#pragma once

#include <algorithm>
#include <array>
#include <Eigen/Core>

#include "legged_common/types.hpp"

namespace legged {
namespace raibert {

// 二维 Raibert 捕获点规划参数 (body FLU 系)
// 调参: 增益越大抗倾倒/纠偏越积极，过大易来回画龙或触及工作空间限幅
struct RaibertConfig {
    bool   enabled        = true;   // 捕获点补偿总开关
    double capture_k_roll = +0.03;  // Roll 角速度侧向捕获增益 (m*s/rad)；dy_roll = -k_roll * omega_x
    double capture_k_vx   = +0.08;  // 纵向速度误差捕获增益 (s)；dx = k_vx * (v_x - v_x_cmd)
    double capture_k_vy   = +0.06;  // 横向速度误差捕获增益 (s)；dy_vy = k_vy * (v_y - v_y_cmd)
    double max_offset_x   = 0.035;  // 前后落脚偏移硬限幅 (m)，防挤压前后运动余量
    double max_offset_y   = 0.040;  // 左右落脚偏移硬限幅 (m)，防侧向大跨步蹭腿或超限
};

// 单腿落脚点偏移量 (body FLU 系, m)
struct RaibertOffset {
    double x = 0.0;
    double y = 0.0;
};

// 计算二维捕获点落脚偏移 (body FLU 系)
// cfg: 规划增益与幅值限幅
// v_body: 估计机身线速度 (m/s)
// v_cmd_body: 指令机身线速度 (m/s)
// roll_rate: 机身 Roll 角速度 omega_x (rad/s；>0 表示向右倾倒)
inline RaibertOffset compute_touchdown(const RaibertConfig& cfg,
                                       const Eigen::Vector3d& v_body,
                                       const Eigen::Vector3d& v_cmd_body,
                                       double roll_rate) {
    RaibertOffset out;
    if (!cfg.enabled) return out;
    const double dx = cfg.capture_k_vx * (v_body.x() - v_cmd_body.x());
    const double dy = -cfg.capture_k_roll * roll_rate
                    + cfg.capture_k_vy * (v_body.y() - v_cmd_body.y());
    out.x = std::clamp(dx, -cfg.max_offset_x, cfg.max_offset_x);
    out.y = std::clamp(dy, -cfg.max_offset_y, cfg.max_offset_y);
    return out;
}

// 仅考虑 Roll 角速度侧向补偿的简化接口 (等价于水平速度误差为零)
inline RaibertOffset compute_touchdown(const RaibertConfig& cfg, double roll_rate) {
    return compute_touchdown(cfg, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), roll_rate);
}

// 四腿独立落点锁存器: 在 stance -> swing 上升沿采样并保持本步偏移，直到下次抬脚才刷新
class TouchdownLatch {
public:
    RaibertOffset update(int leg, bool in_swing, const RaibertOffset& fresh) {
        if (in_swing && !prev_swing_[leg]) latched_[leg] = fresh;
        prev_swing_[leg] = in_swing;
        return latched_[leg];
    }

    void reset() {
        latched_.fill(RaibertOffset{});
        prev_swing_.fill(false);
    }

private:
    std::array<RaibertOffset, N_LEGS> latched_{};
    std::array<bool, N_LEGS>          prev_swing_{};
};

}  // namespace raibert
}  // namespace legged
