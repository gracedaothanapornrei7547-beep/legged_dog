// =============================================================================
// 文件: terrain_presets.cpp
// 模块: legged_controllers
// 功能: 实现 4 套常见地面工况的步态、摩擦锥、MPC/WBC 权重与跟踪增益预设。
// 说明: 调参核心是让 MPC 与 WBC 共用同一摩擦系数 mu，并同步匹配步幅/占空比/水平力惩罚；
//       现场打滑先降 mu 并加大 w_force_xy/r_force_xy，易绊脚优先加 step_h 与 kp_swing。
// =============================================================================

#include "legged_controllers/terrain_presets.hpp"

#include <algorithm>
#include <cctype>

#include "legged_controllers/controller_config.hpp"

namespace legged {

const char* terrain_preset_name(TerrainPreset preset) {
    switch (preset) {
        case TerrainPreset::NORMAL_FLAT:   return "normal_flat";
        case TerrainPreset::SLIPPERY_TILE: return "slippery_tile";
        case TerrainPreset::GRASS_GRAVEL:  return "grass_gravel";
        case TerrainPreset::SLOPE_RAMP:    return "slope_ramp";
    }
    return "unknown";
}

bool parse_terrain_preset(const std::string& name, TerrainPreset& out) {
    std::string s = name;
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (s == "flat" || s == "normal" || s == "normal_flat") {
        out = TerrainPreset::NORMAL_FLAT;
        return true;
    }
    if (s == "slippery" || s == "tile" || s == "slippery_tile") {
        out = TerrainPreset::SLIPPERY_TILE;
        return true;
    }
    if (s == "grass" || s == "gravel" || s == "grass_gravel") {
        out = TerrainPreset::GRASS_GRAVEL;
        return true;
    }
    if (s == "slope" || s == "ramp" || s == "slope_ramp") {
        out = TerrainPreset::SLOPE_RAMP;
        return true;
    }
    return false;
}

void apply_terrain_preset(ControllerConfig& cfg, TerrainPreset preset) {
    cfg.terrain_preset = preset;

    // 同步设置 MPC 与 WBC 摩擦系数，避免上下游摩擦锥不一致导致可行解跳变
    auto set_mu = [&](double mu) {
        cfg.srbd_mpc.mu = mu;
        cfg.wbc.mu      = mu;
    };

    switch (preset) {
        case TerrainPreset::NORMAL_FLAT:
            // [1] 普通硬地 (水泥/塑胶/室内平整地面):
            // 抓地充裕，作为整机默认基准参数：步频较快 (0.40s)、占空比 0.60、站高 23cm，
            // 开放较高速度与转向限幅，水平力正则取适中值兼顾加速敏捷度与力矩平稳。
            // 现场微调: 若轻度前后俯仰波动可略增 q_weights[0,1] 或 kp_ori；若加速偏软可略增 kp_xy。
            set_mu(0.70);
            cfg.gait.cycle_s            = 0.40;
            cfg.gait.stance_frac        = 0.60;
            cfg.gait.stance_z           = -0.23;
            cfg.gait.stand_y_widen      = 0.03;
            cfg.sbus.step_h_fixed       = 0.06;
            cfg.sbus.max_step_x         = 0.25;
            cfg.sbus.max_step_y         = 0.15;
            cfg.sbus.max_yawrate        = 2.0;
            cfg.command.step_h_cmd_vel  = 0.06;
            cfg.command.max_vx          = 0.75;
            cfg.command.max_vy          = 0.40;
            cfg.command.max_yawrate     = 2.0;
            cfg.wbc.w_force_xy          = 4.0;
            cfg.srbd_mpc.r_force_xy     = 1.0e-5;
            cfg.srbd_mpc.q_weights[0]   = 65.0;
            cfg.srbd_mpc.q_weights[1]   = 65.0;
            cfg.srbd_mpc.q_weights[2]   = 25.0;
            cfg.srbd_mpc.q_weights[9]   = 20.0;
            cfg.srbd_mpc.q_weights[10]  = 20.0;
            cfg.tracking.kp_xy          = 14.0;
            cfg.tracking.pos_w_xy       = 0.7;
            cfg.tracking.kp_ori         = 200.0;
            cfg.tracking.kd_ori         = 24.0;
            cfg.tracking.kp_swing       = 350.0;
            cfg.tracking.kd_swing       = 28.0;
            cfg.raibert.capture_k_roll  = 0.03;
            cfg.raibert.capture_k_vx    = 0.08;
            cfg.raibert.capture_k_vy    = 0.06;
            break;

        case TerrainPreset::SLIPPERY_TILE:
            // [2] 光滑低摩擦路面 (瓷砖/环氧地坪/湿滑地面):
            // 重点防侧滑与蹬地打滑：mu 收紧至 0.38，放慢步频 (0.44s) 并提高支撑占空比 (0.65)
            // 以增加双腿/四腿接触时间；大幅提高 w_force_xy (10.0) 和 r_force_xy (3e-5) 惩罚切向力，
            // 同时压低最大步幅、抬腿高度、线速度与角速度上限，柔化水平跟踪 (kp_xy=12.0)。
            // 现场微调: 若仍打滑优先进一步降 mu (如 0.32) 并增大 w_force_xy。
            set_mu(0.38);
            cfg.gait.cycle_s            = 0.44;
            cfg.gait.stance_frac        = 0.65;
            cfg.gait.stance_z           = -0.225;
            cfg.gait.stand_y_widen      = 0.035;
            cfg.sbus.step_h_fixed       = 0.05;
            cfg.sbus.max_step_x         = 0.16;
            cfg.sbus.max_step_y         = 0.10;
            cfg.sbus.max_yawrate        = 1.2;
            cfg.command.step_h_cmd_vel  = 0.05;
            cfg.command.max_vx          = 0.45;
            cfg.command.max_vy          = 0.25;
            cfg.command.max_yawrate     = 1.2;
            cfg.wbc.w_force_xy          = 10.0;
            cfg.srbd_mpc.r_force_xy     = 3.0e-5;
            cfg.srbd_mpc.q_weights[0]   = 70.0;
            cfg.srbd_mpc.q_weights[1]   = 70.0;
            cfg.srbd_mpc.q_weights[2]   = 25.0;
            cfg.srbd_mpc.q_weights[9]   = 22.0;
            cfg.srbd_mpc.q_weights[10]  = 22.0;
            cfg.tracking.kp_xy          = 12.0;
            cfg.tracking.pos_w_xy       = 0.6;
            cfg.tracking.kp_ori         = 190.0;
            cfg.tracking.kd_ori         = 24.0;
            cfg.tracking.kp_swing       = 320.0;
            cfg.tracking.kd_swing       = 26.0;
            cfg.raibert.capture_k_roll  = 0.03;
            cfg.raibert.capture_k_vx    = 0.07;
            cfg.raibert.capture_k_vy    = 0.05;
            break;

        case TerrainPreset::GRASS_GRAVEL:
            // [3] 户外草地/碎石/不平土路:
            // 重点防绊脚、抗侧向扰动：抬高摆动高度至 8cm 并强化摆动 PD (kp_swing=420, kd_swing=32)
            // 保证越障跟踪；机身略微压低至 22cm 并展宽横向站距 (0.04m) 提高静态稳定裕度；
            // 提高侧向 Raibert 捕获增益 (capture_k_roll=0.04) 抑制不平地面引起的横滚摇摆。
            // 现场微调: 若草丛拖拽明显可继续加大 step_h；若落脚震荡则略降 kp_swing 或加 kd_swing。
            set_mu(0.60);
            cfg.gait.cycle_s            = 0.42;
            cfg.gait.stance_frac        = 0.62;
            cfg.gait.stance_z           = -0.22;
            cfg.gait.stand_y_widen      = 0.04;
            cfg.sbus.step_h_fixed       = 0.08;
            cfg.sbus.max_step_x         = 0.19;
            cfg.sbus.max_step_y         = 0.12;
            cfg.sbus.max_yawrate        = 1.5;
            cfg.command.step_h_cmd_vel  = 0.08;
            cfg.command.max_vx          = 0.55;
            cfg.command.max_vy          = 0.30;
            cfg.command.max_yawrate     = 1.5;
            cfg.wbc.w_force_xy          = 5.0;
            cfg.srbd_mpc.r_force_xy     = 1.2e-5;
            cfg.srbd_mpc.q_weights[0]   = 70.0;
            cfg.srbd_mpc.q_weights[1]   = 70.0;
            cfg.srbd_mpc.q_weights[2]   = 25.0;
            cfg.srbd_mpc.q_weights[9]   = 18.0;
            cfg.srbd_mpc.q_weights[10]  = 18.0;
            cfg.tracking.kp_xy          = 13.0;
            cfg.tracking.pos_w_xy       = 0.65;
            cfg.tracking.kp_ori         = 200.0;
            cfg.tracking.kd_ori         = 25.0;
            cfg.tracking.kp_swing       = 420.0;
            cfg.tracking.kd_swing       = 32.0;
            cfg.raibert.capture_k_roll  = 0.04;
            cfg.raibert.capture_k_vx    = 0.08;
            cfg.raibert.capture_k_vy    = 0.06;
            break;

        case TerrainPreset::SLOPE_RAMP:
            // [4] 斜坡/坡道路面:
            // 重点稳重心、抗俯仰/横滚倾覆：压低站高至 21cm 并展宽站距 (0.04m)，
            // 提高支撑占空比 (0.65) 增大摩擦接触时间；显著提高 MPC 姿态权重 (q_weights[0,1]=85, [2]=30)
            // 与 WBC 姿态刚度 (kp_ori=220, kd_ori=26)，限制步幅与转向角速度防止斜坡侧倾甩尾。
            // 现场微调: 上下坡俯仰拖滞时可保持 ch6 在默认档 (<1750) 启用 pitch 控制，或微调 kp_ori。
            set_mu(0.65);
            cfg.gait.cycle_s            = 0.42;
            cfg.gait.stance_frac        = 0.65;
            cfg.gait.stance_z           = -0.21;
            cfg.gait.stand_y_widen      = 0.04;
            cfg.sbus.step_h_fixed       = 0.065;
            cfg.sbus.max_step_x         = 0.18;
            cfg.sbus.max_step_y         = 0.10;
            cfg.sbus.max_yawrate        = 1.2;
            cfg.command.step_h_cmd_vel  = 0.065;
            cfg.command.max_vx          = 0.50;
            cfg.command.max_vy          = 0.25;
            cfg.command.max_yawrate     = 1.2;
            cfg.wbc.w_force_xy          = 5.0;
            cfg.srbd_mpc.r_force_xy     = 1.2e-5;
            cfg.srbd_mpc.q_weights[0]   = 85.0;
            cfg.srbd_mpc.q_weights[1]   = 85.0;
            cfg.srbd_mpc.q_weights[2]   = 30.0;
            cfg.srbd_mpc.q_weights[9]   = 20.0;
            cfg.srbd_mpc.q_weights[10]  = 20.0;
            cfg.tracking.kp_xy          = 14.0;
            cfg.tracking.pos_w_xy       = 0.7;
            cfg.tracking.kp_ori         = 220.0;
            cfg.tracking.kd_ori         = 26.0;
            cfg.tracking.kp_swing       = 380.0;
            cfg.tracking.kd_swing       = 30.0;
            cfg.raibert.capture_k_roll  = 0.035;
            cfg.raibert.capture_k_vx    = 0.08;
            cfg.raibert.capture_k_vy    = 0.06;
            break;
    }
}

}  // namespace legged
