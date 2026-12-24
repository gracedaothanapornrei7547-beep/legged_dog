// =============================================================================
// 文件: legged_interface.cpp
// 模块: legged_interface
// 功能: 实现 LeggedInterface 的默认硬件模型初始化与运行期参数配置。
// 说明: 构造时绑定四腿实测标定表、连杆几何与关节限位；configure() 更新动力学与 MPC 参数。
// =============================================================================

#include "legged_interface/legged_interface.hpp"

namespace legged {

LeggedInterface::LeggedInterface()
    : kin_(robot::LEG_L1, robot::LEG_L2, robot::LEG_L3,
           robot::LEG_GAMMA_RAD, robot::LEG_BRANCH),
      limits_(robot::STANDARD_JOINT_LIMITS) {
    // 绑定四腿只读实测标定表指针 (FL, FR, BL, BR)
    for (int i = 0; i < N_LEGS; ++i) {
        cals_[i] = &robot::get_calibration(i);
    }
}

void LeggedInterface::configure(const dynamics::ReducedDynamicsConfig& dyn_cfg,
                                const planning::SrbdMpcConfig& mpc_cfg) {
    // 分别写入 18-DoF 约化动力学参数与 SRBD MPC 求解参数
    reduced_dyn_.set_config(dyn_cfg);
    srbd_mpc_.set_config(mpc_cfg);
}

}  // namespace legged
