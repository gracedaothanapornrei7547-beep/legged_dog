// =============================================================================
// 文件: nav_cmd_shm.hpp
// 模块: legged_common
// 功能: 定义自主导航速度指令的 POSIX 共享内存布局 (48 B) 与运行时快照结构
// 说明: 用 Seqlock 无锁读写隔离 ROS 2 DDS 与 500Hz 实时控制环 (写前 seq 变奇、写后变偶，
//       读端仅在前后 seq 相等且为偶时接收)；结构体严格锁定 48 B，兼容 dog_auto/cmd_bridge。
// =============================================================================

#pragma once

#include <cstdint>

namespace legged {

// POSIX 共享内存对象名称 (对应 /dev/shm/legged_nav_cmd)
inline constexpr const char* NAV_CMD_SHM_NAME = "/legged_nav_cmd";

// 跨进程速度指令报文 (48 B，严禁调整字段顺序或类型以保持二进制 ABI 兼容)
struct NavCmdShm {
    volatile uint32_t seq          = 0;    // Seqlock 序号 (奇数=写入中, 偶数=数据稳定)
    uint32_t          _pad         = 0;    // 8 字节对齐填充
    double            write_t_s    = 0.0;  // 写端 CLOCK_MONOTONIC 时间戳 (s)
    double            vx           = 0.0;  // 机身 X 向期望线速度 (m/s, FLU +X 前)
    double            vy           = 0.0;  // 机身 Y 向期望线速度 (m/s, FLU +Y 左)
    double            omega        = 0.0;  // 机身 Z 向期望偏航角速度 (rad/s, FLU +Z 左转)
    uint32_t          gait_enabled = 0;    // 步态使能标志 (1=行走, 0=站立)
    uint32_t          _pad2        = 0;    // 末尾对齐填充 (凑足 48 B)
};
static_assert(sizeof(NavCmdShm) == 48, "NavCmdShm ABI 必须保持 48 字节以兼容 dog_auto/cmd_bridge");

// 经 Seqlock 一致性与看门狗超时校验后的速度指令快照 (机身 FLU 系)
struct VelocityCommand {
    bool   fresh        = false;  // true 表示读锁一致且未超看门狗阈值
    bool   gait_enabled = false;  // true 表示允许进入/保持行走步态
    double vx           = 0.0;    // 期望前向速度 (m/s)
    double vy           = 0.0;    // 期望侧向速度 (m/s)
    double omega        = 0.0;    // 期望偏航角速度 (rad/s)
    double t_rx_s       = 0.0;    // 写端写入时刻 (单调时钟 s)
};

}  // namespace legged
