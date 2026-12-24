// =============================================================================
// 文件: legged_interface.hpp
// 模块: legged_interface
// 功能: 机器人模型与规划统一门面（LeggedInterface），供估计、控制和自检模块共用。
// 说明: 集中持有五连杆单腿运动学、关节限位、四腿实测标定表、18-DoF 闭链约化动力学
//       与 13 态 SRBD Convex MPC；配置完成后所有 const 读取可并发，srbd_mpc() 仅在
//       单控制线程内求解（坐标系: 机身 FLU，世界 ENU）。
// =============================================================================

#pragma once

#include <array>

#include "legged_common/types.hpp"
#include "legged_interface/foot_planner/raibert_planner.hpp"
#include "legged_interface/gait/gait_schedule.hpp"
#include "legged_interface/model/leg_calibration.hpp"
#include "legged_interface/model/leg_kinematics.hpp"
#include "legged_interface/model/reduced_dynamics.hpp"
#include "legged_interface/mpc/srbd_mpc.hpp"

namespace legged {

class LeggedInterface {
public:
    LeggedInterface();

    void configure(const dynamics::ReducedDynamicsConfig& dyn_cfg,
                   const planning::SrbdMpcConfig& mpc_cfg);

    const kinematics::LegKinematics& kinematics() const { return kin_; }
    const robot::JointLimits& limits() const { return limits_; }
    const std::array<const robot::LegCalibration*, N_LEGS>& calibrations() const { return cals_; }
    const robot::LegCalibration& calibration(int leg) const { return *cals_[leg]; }

    dynamics::ReducedDynamics& reduced_dynamics() { return reduced_dyn_; }
    const dynamics::ReducedDynamics& reduced_dynamics() const { return reduced_dyn_; }

    planning::SrbdMpc& srbd_mpc() { return srbd_mpc_; }
    const planning::SrbdMpc& srbd_mpc() const { return srbd_mpc_; }

    double total_mass() const {
        return dynamics::ReducedDynamics::compute_total_mass(reduced_dyn_.config());
    }

    Eigen::Vector3d hip_body(int leg) const {
        return Eigen::Vector3d(robot::HIP_BODY_XY[leg][0],
                               robot::HIP_BODY_XY[leg][1], 0.0);
    }

private:
    kinematics::LegKinematics kin_;
    robot::JointLimits        limits_{};
    std::array<const robot::LegCalibration*, N_LEGS> cals_{};
    dynamics::ReducedDynamics reduced_dyn_{};
    planning::SrbdMpc         srbd_mpc_{};
};

}  // namespace legged
