// =============================================================================
// 文件: usb_can.hpp
// 模块: legged_hw/driver
// 功能: 定义四足支链 USB-CAN 物理口绑定表，并提供 /sys/class/net/can* 拓扑扫描接口。
// 说明: 1. 通过 USB 物理口路径（如 "3-1.4"）识别各通道，避免内核 canN 编号漂移引发串控。
//       2. SocketCAN 接口拉起、波特率与 restart-ms 由外部脚本管理，本模块仅做只读扫描。
//       3. LEG_BINDINGS 顺序须与 Leg 枚举值 (0..3) 一一对应，由 usb_can.cpp static_assert 校验。
// =============================================================================

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace legged {
namespace usb_can {

// ----------------------------------------------------------------------------
// Leg 枚举: 下标 0..3, 与 LegCalibration::leg_idx (LEG_FL/FR/BL/BR) 完全一致,
// 方便直接当 std::array 下标用。改这个枚举值必须同步改 LEG_BINDINGS 顺序。
// ----------------------------------------------------------------------------
enum class Leg : int {
    FL = 0,
    FR = 1,
    BL = 2,
    BR = 3,
};

inline constexpr int N_MOTOR_LEGS = 4;

// 名字 (打 log 用)。
inline const char* leg_name(Leg l) {
    switch (l) {
        case Leg::FL: return "FL";
        case Leg::FR: return "FR";
        case Leg::BL: return "BL";
        case Leg::BR: return "BR";
    }
    return "??";
}

// 每条腿对应的 USB 物理口与电机 ID 三元组（硬件层常量，改此表须同步硬件接线）
struct LegBinding {
    Leg         leg;
    const char* usb_port;       // 如 "3-1.4", 对应 /sys 路径里的 KERNELS=
    const char* label;          // 日志友好名
    int         motor_id_th3;   // hip-z   (绕 z 的髋转)
    int         motor_id_th1;   // hip-y   (大腿摆)
    int         motor_id_th2;   // knee
};

// 4 条腿的物理 USB 口与电机 ID 绑定表；顺序须与 Leg 枚举值 (0..3) 一一对应，
// 由 usb_can.cpp 中的 static_assert 在编译期强制校验。
inline constexpr std::array<LegBinding, N_MOTOR_LEGS> LEG_BINDINGS = {{
    // leg,        usb,       label, th3, th1, th2
    { Leg::FL,    "3-1.4",    "FL",   4,   5,   6 },
    { Leg::FR,    "3-1.3",    "FR",   1,   2,   3 },
    { Leg::BL,    "3-2.4",    "BL",   7,   8,   9 },
    { Leg::BR,    "3-2.3",    "BR",  11,  10,  12 },
}};

// ----------------------------------------------------------------------------
// 扫描 /sys/class/net/can*，返回 USB 物理口与接口名的映射列表。
// 供启动自检（如 ParallelHW::preflight()）与单元测试/诊断工具直接调用；
// 读取 /sys 失败时静默返回空 vector，由调用方决定日志输出。
// ----------------------------------------------------------------------------
struct UsbCanIf {
    std::string usb_port;       // "3-1.1"
    std::string ifname;         // "can0"
};
std::vector<UsbCanIf> scan_usb_can_interfaces();

}  // namespace usb_can
}  // namespace legged
