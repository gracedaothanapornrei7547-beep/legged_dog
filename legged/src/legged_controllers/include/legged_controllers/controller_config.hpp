// =============================================================================
// 文件: controller_config.hpp
// 模块: legged_controllers
// 功能: 整机控制器的集中参数配置结构体 (SRBD-MPC + WeightedWbc 主控)。
// 说明: 统一采用标准右手 FLU 机身系 / ENU 世界系；默认值面向常见硬地实机工况，
//       启动时 apply_terrain_preset() 会按路面预设覆盖步态、摩擦与跟踪增益。
// =============================================================================

#pragma once

#include <string>

#include "legged_controllers/command/sbus_command.hpp"
#include "legged_controllers/terrain_presets.hpp"
#include "legged_estimation/state_estimate_base.hpp"
#include "legged_interface/foot_planner/raibert_planner.hpp"
#include "legged_interface/gait/gait_schedule.hpp"
#include "legged_interface/model/reduced_dynamics.hpp"
#include "legged_interface/mpc/srbd_mpc.hpp"
#include "legged_wbc/weighted_wbc.hpp"

namespace legged {

// 缓起立、平滑复位与单腿悬空调试参数
struct StartupConfig {
    double duration_s       = 3.0;   // 缓起立足端余弦插值时长 (s)；调大起立更柔顺，调小更利落
    double grav_ramp_s      = 0.35;  // 重力前馈半余弦快速建立时长 (s)；调小可更快托住机身减少初段下沉
    double reset_duration_s = 0.5;   // ch7 非阻塞平滑复位时长 (s)
    double kp_start         = 25.0;  // 缓起立初始关节比例增益 (Nm/rad)；过大会在着地瞬间冲击电机
    double kp_end           = 45.0;  // 缓起立末段及复位关节比例增益 (Nm/rad)
    double kd               = 1.8;   // 缓起立与复位关节阻尼 (Nm*s/rad)；过小易晃动，过大发闷
    double single_leg_kp    = 30.0;  // 单腿悬空调试比例增益 (Nm/rad)
    double single_leg_kd    = 1.0;   // 单腿悬空调试阻尼 (Nm*s/rad)
};

// WeightedWbc 任务空间跟踪增益与单拍 QP 异常保底参数
struct WbcTrackingConfig {
    // 机身质心与姿态加速度 PD 增益 (世界系 ENU 位置/速度，SO(3) 姿态误差)
    double kp_xy             = 14.0;  // 水平速度跟踪增益 (1/s)；调大响应更快，过大易超调或打滑
    double kp_z              = 120.0; // 机身高度刚度 (1/s^2)；调大抗下沉更强，过大易垂向抖动
    double kd_z              = 20.0;  // 机身垂向阻尼 (1/s)；调大抑制上下弹跳
    double kp_ori            = 200.0; // 机身姿态角误差刚度 (1/s^2)；调大抗倾覆更硬，过大易高频震荡
    double kd_ori            = 24.0;  // 机身角速度阻尼 (1/s)；需与 kp_ori 配套调整
    double pos_w_xy          = 0.7;   // 水平加速度任务轴权重倍率 (相对 w_body_pos)
    double pos_w_z           = 1.0;   // 垂向加速度任务轴权重倍率 (相对 w_body_pos)
    double yaw_turn_w_z      = 0.8;   // 主动转向时偏航角加速度任务权重倍率 (释放部分约束以保稳定)
    double yaw_err_clamp_rad = 0.35;  // 航向目标积分抗饱和上限 |wrap(yaw_des - yaw)| (rad)，防止打滑后猛甩

    // 摆动足世界系操作空间 PD 增益
    double kp_swing         = 350.0; // 摆动足位置刚度 (1/s^2)；调大抬腿贴合更紧，过大增加电机峰力矩
    double kd_swing         = 28.0;  // 摆动足速度阻尼 (1/s)；调大抑制落脚回弹

    // WeightedWbc 生效时电机底层轻阻尼 (此时 leg_kp=0，力矩完全由前馈主导)
    double kd_motor_swing   = 0.15;  // 摆动相底层阻尼 (Nm*s/rad)；仅用于抑制编码器微振
    double kd_motor_stance  = 0.30;  // 支撑相底层阻尼 (Nm*s/rad)；略高于摆动相提升着地稳健性

    // 单拍 QP 求解异常时的重力前馈 + 安全关节 PD 兜底增益
    double fallback_kp      = 20.0;  // 兜底比例增益 (Nm/rad)
    double fallback_kd      = 1.5;   // 兜底阻尼 (Nm*s/rad)
};

// CAN 总线降级保护参数 (Passive / BusOff / Down)
struct SafeHoldConfig {
    bool   enabled          = true;  // 总线降级保护总开关
    double debounce_s       = 0.10;  // 故障去抖确认时长 (s)，避免瞬时误报触发保底
    double degraded_estop_s = 3.0;   // 持续降级超时停机阈值 (s)，超时置位 stop_flag_
    double kp               = 20.0;  // 安全保持姿态关节比例增益 (Nm/rad)
    double kd               = 1.5;   // 安全保持姿态关节阻尼 (Nm*s/rad)
};

// 遥控 (SBUS) 与上层导航 (/cmd_vel SHM) 双指令源仲裁配置
struct CommandConfig {
    enum class SourceMode : uint8_t {
        AUTO_SBUS_PRIORITY = 0,  // 默认: SBUS 推杆时人工优先接管，回中后自动跟随 /cmd_vel
        SBUS_ONLY          = 1,  // 仅接收 SBUS 遥控指令
        CMD_VEL_ONLY       = 2   // 仅接收 /cmd_vel SHM 指令 (仍保留 SBUS ch7 复位与 ch6 开关)
    };

    SourceMode mode              = SourceMode::AUTO_SBUS_PRIORITY;
    bool       cmd_vel_enabled   = true;   // 是否挂载 /dev/shm/legged_nav_cmd 共享内存
    double     cmd_vel_timeout_s = 0.30;   // /cmd_vel 看门狗超时 (s)，超时视为无指令
    double     max_vx            = 0.75;   // /cmd_vel 前向速度硬限幅 (m/s)
    double     max_vy            = 0.40;   // /cmd_vel 横向速度硬限幅 (m/s)
    double     max_yawrate       = 2.0;    // /cmd_vel 偏航角速度硬限幅 (rad/s)
    double     step_h_cmd_vel    = 0.06;   // /cmd_vel 行走默认抬腿高度 (m)
    bool       smooth_stop       = true;   // 失活或回中时按 home_s 平滑减速收停
    double     home_s            = 0.35;   // 平滑收停时长 (s)；调大刹车更缓，调小停得更急
};

struct ControllerConfig {
    // 路面参数预设 (启动时通过 apply_terrain_preset 同步覆盖)
    TerrainPreset terrain_preset = TerrainPreset::NORMAL_FLAT;

    // 子系统配置
    gait::GaitConfig                gait{};
    raibert::RaibertConfig          raibert{};
    estimator::EstimatorConfig      estimator{};
    dynamics::ReducedDynamicsConfig reduced_dyn{};
    wbc::WeightedWbcConfig          wbc{};
    planning::SrbdMpcConfig         srbd_mpc{};
    sbus::SbusMap                   sbus{};
    CommandConfig                   command{};

    StartupConfig     startup{};
    WbcTrackingConfig tracking{};
    SafeHoldConfig    safehold{};

    // 目标姿态参考 (标准右手 FLU 系, rad)
    double roll_des  = 0.0;
    double pitch_des = 0.0;
    double yaw_des   = 0.0;

    // 运行时实时速度指令 (机身 FLU 系; 控制循环每拍按仲裁结果刷新)
    double vcmd_x_body = 0.0;
    double vcmd_y_body = 0.0;
    double yawrate_cmd = 0.0;

    // 主循环与调试参数
    double rate_hz            = 500.0;  // 主控制环目标频率 (Hz)
    int    only_leg           = -1;     // -1=四腿正常闭环; 0..3=单腿悬空纯 PD 调试
    bool   can_reset_on_start = true;   // 启动时是否先复位 CAN 控制器状态

    // 运行日志与二进制遥测输出
    std::string telem_log;
    std::string log_file;
    bool        print_to_terminal = false;  // false 时 stdout 重定向至 log_file
};

}  // namespace legged
