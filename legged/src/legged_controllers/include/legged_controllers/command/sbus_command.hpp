// =============================================================================
// 文件: sbus_command.hpp
// 模块: legged_controllers/command
// 功能: 定义 SBUS 遥控通道映射表及无状态解析函数接口。
// 说明: 通道分配如下 (默认中心 992，范围约 172~1811):
//       ch0 自转 (rad/s)、ch2 前后步幅 (m)、ch3 横移步幅 (m)、
//       ch6 2段开关 (>=1750 释放 pitch 权重)、ch7 3段开关 (低 20cm/中 23cm/高 >1750 触发复位)、
//       ch8/ch9 VRA/VRB 旋钮 (步幅连续缩放 [0.3, 1.0])。
// =============================================================================

#pragma once

#include <string>

#include "legged_common/types.hpp"

namespace legged {
namespace sbus {

// SBUS 串口与通道映射参数
struct SbusMap {
    bool        enabled   = true;
    std::string port      = "auto";
    bool        invert    = false;   // 是否启用信号反相 (取决于接收机硬件电路)
    double      timeout_s = 0.3;     // 帧超时阈值 (s)，超时后视作遥控失联
    double      deadzone  = 0.5;     // 开关量归一化判定参考值

    // 摇杆通道编号、方向符号与满杆物理上限 (step_x/y 单位 m/支撑相，yawrate 单位 rad/s)
    int    ch_turn      = 0;  double sign_turn    = +1.0;  double max_yawrate = 2.0;
    int    ch_forward   = 2;  double sign_forward = +1.0;  double max_step_x  = 0.25;
    int    ch_lateral   = 3;  double sign_lateral = -1.0;  double max_step_y  = 0.15;

    // 推杆中心死区 (raw 计数) 与死区外线性映射比例区间
    int    stick_deadzone_raw = 100;
    double stick_scale_min    = 0.1;  // 刚出死区的最小比例，避免起步突跳
    double stick_scale_max    = 1.0;  // 满杆最大比例

    int    ch_pitch     = 6;     // pitch 姿态权重释放开关通道
    double step_h_fixed = 0.06;  // 遥控行走固定抬腿高度 (m)

    // ch7 三段开关站高与平滑复位阈值 (机身 FLU 系 z 为负，单位 m)
    int    ch_height       = 7;
    double height_low      = -0.20;
    double height_mid      = -0.23;
    double height_high     = -0.26;   // raw > reset_raw_min 时触发平滑复位，不更新站高
    double height_slew_mps = 0.12;    // 站高切换最大变化率 (m/s)，避免机身突然蹲起
    int    reset_raw_min   = 1750;    // 复位档 raw 触发下限

    // VRA/VRB 旋钮通道，用于在线连续调节前后/横向步幅上限
    int    ch_scale_x = 8;
    int    ch_scale_y = 9;

    bool   smooth_stop = true;
    double home_s      = 0.35;
};

// 单帧 SBUS 解析后的高层步态指令
struct SbusCmd {
    bool   fresh        = false;  // 帧是否在 timeout_s 内新鲜有效
    bool   gait_enabled = false;  // 任一推杆超出死区时置 true
    double step_x       = 0.0;    // 前向步幅指令 (m/支撑相)
    double step_y       = 0.0;    // 横向步幅指令 (m/支撑相)
    double yawrate      = 0.0;    // 偏航角速度指令 (rad/s)
    double step_h       = 0.0;    // 抬腿高度指令 (m)
    double stance_z     = -0.23;  // 目标站高 (m, 负值向下)
};

// 将原始 SBUS 帧解析为高层指令 (纯函数，无副作用)
SbusCmd parse_sbus_command(const SbusFrame& f, double now_s,
                           const SbusMap& map, double default_step_h);

// 生成启动日志用的 SBUS 通道配置摘要字符串
std::string sbus_banner(const SbusMap& map);

}  // namespace sbus
}  // namespace legged
