// =============================================================================
// 文件: kinematic_chain.cpp
// 模块: legged_interface/model
// 功能: 实现单腿纯运动学控制链（body_tgt -> raw_cmd），不含力矩闭环。
// 说明: 步骤为 body->local、clamp_workspace、th2 软监督 + 限位感知 IK、math->raw；
//       仅当几何无解时沿用 last_raw，下游仅需保留 NaN 清洗与力矩硬限幅。
// =============================================================================

#include "legged_interface/model/kinematic_chain.hpp"

#include <algorithm>
#include <cmath>

namespace legged {
namespace model {


// =============================================================================
// control_chain - 单腿足端目标 (body_tgt) 转换为电机目标角 (raw_out)
// 参数:
//   cal      : 单腿实测标定 (电机 ID、转向符号、坐标轴翻号)
//   kin      : 单腿运动学引擎 (FK/IK/Jacobian)
//   limits   : 关节限位与工作空间约束
//   body_tgt : body FLU 系下相对髋关节的足端目标位置 (m)
//   last_raw : 上一周期 raw 目标角 (输入/输出，IK 无解时用于保持保护)
//   raw_out  : 输出给电机的 raw 关节角 (th3, th1, th2) [rad]
//   math_out : 输出钳位后的 math 关节角 (th3, th1, th2) [rad]
// 返回: true 表示求解成功并已更新 last_raw；false 表示无解并沿用 last_raw。
// =============================================================================

// th2 软监督保护: 若 IK 解的 th2 超过软边界 th2_soft (152.0 deg)，将目标沿 +x_local
// 每次前移 4 mm (最多 8 步)，以减小后伸深度、给 th2_max (154.49 deg 实测死区) 留出
// 约 2.5 deg 余量；body_to_local 已处理前后腿 x_sign，故 +x_local 对所有腿均表示前移。
// 绝大多数周期一次即可满足 th2 <= th2_soft；通过引用回写调整后的 tgt。
static std::optional<Eigen::Vector3d> solve_th2_supervised(
        const kinematics::LegKinematics& kin,
        const robot::JointLimits& lim,
        Eigen::Vector3d& tgt) {
    std::optional<Eigen::Vector3d> ik;
    for (int it = 0; it < 8; ++it) {
        ik = kin.inverse_kinematics(tgt.x(), tgt.y(), tgt.z(),
                                    lim.th1_min, lim.th1_max,
                                    lim.th2_min, lim.th2_max,
                                    lim.th3_min, lim.th3_max);
        if (!ik) return std::nullopt;
        if ((*ik)[2] <= lim.th2_soft) break;   // th2 落在软边界内，直接采用
        tgt.x() += 0.004;                       // th2 偏大，前移 4 mm 降低后伸角
    }
    return ik;
}

bool control_chain(const robot::LegCalibration& cal,
                   const kinematics::LegKinematics& kin,
                   const robot::JointLimits& limits,
                   const Eigen::Vector3d& body_tgt,
                   Eigen::Vector3d& last_raw,
                   Eigen::Vector3d& raw_out,
                   Eigen::Vector3d& math_out,
                   ControlChainDebug* dbg) {

    // 步骤 1: body FLU 系 -> 单腿 local 系 (按 cal.x_sign/y_sign/z_sign 翻号)
    Eigen::Vector3d local_tgt = cal.body_to_local(body_tgt);

    // 步骤 2: 工作空间裁剪 (限制 |y|、z 最小深度 0.16 m 及 xz 径向可达范围)
    local_tgt = limits.clamp_workspace(local_tgt);

    // 步骤 3: th2 软监督 + 限位感知 IK (几何无解时沿用上一周期 last_raw)
    auto ik = solve_th2_supervised(kin, limits, local_tgt);
    if (dbg) dbg->local_tgt = local_tgt;
    if (!ik.has_value()) {
        raw_out = last_raw;
        if (dbg) dbg->fail_step = 1;
        return false;
    }
    const double th3_d = (*ik)[0], th1_d = (*ik)[1], th2_d = (*ik)[2];
    // 最终硬钳位: 确保 th2 绝不越过 [th2_min, th2_max] 实测死区边界
    const double th2_safe = std::clamp(th2_d, limits.th2_min, limits.th2_max);
    if (dbg) { dbg->th3 = th3_d; dbg->th1 = th1_d; dbg->th2 = th2_safe; }

    // 步骤 4: math 关节角 -> 电机 raw 角度 (按 dir_th* 翻向并扣除 deadzone)
    Eigen::Vector3d new_raw = cal.math_to_raw_angles(th3_d, th1_d, th2_safe);

    last_raw = new_raw;
    raw_out  = new_raw;
    math_out = {th3_d, th1_d, th2_safe};
    if (dbg) dbg->fail_step = 0;
    return true;
}

// 关节力矩由 legged_wbc::WeightedWbc 统一闭环求解

}  // namespace model
}  // namespace legged
