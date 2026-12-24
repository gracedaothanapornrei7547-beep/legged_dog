// =============================================================================
// 文件: legged_hw.hpp
// 模块: legged_hw
// 功能: 跨平台纯 C++17 四足硬件抽象基类，统一传感器、关节反馈/指令与总线安全接口。
// 说明: 1. 屏蔽 Linux SocketCAN 与串口细节，仅依赖标准库与公共头文件，无 POSIX 依赖。
//       2. 提供 3-Slot 分片交错发送接口 (write_slot)，降低 USB-CAN 总线瞬态峰值负载。
//       3. 关节索引顺序统一为 (th3, th1, th2)，涵盖急停/失能 (disable_all) 契约。
// =============================================================================

#pragma once

#include <array>
#include <cstdint>

#include "legged_common/nav_cmd_shm.hpp"
#include "legged_common/types.hpp"

namespace legged {

class LeggedHW {
public:
    virtual ~LeggedHW() = default;

    virtual bool init() = 0;
    virtual void read(double time_s, double dt_s) = 0;
    virtual void write(double time_s, double dt_s) = 0;

    // 3-Slot 分片交错发送支持 (用于降低 USB-CAN 总线瞬态峰值负载)
    virtual bool supports_slotted_write() const { return false; }
    virtual void write_slot(int slot) { (void)slot; }

    // 传感器与上层速度指令读取
    virtual bool            imu_running() const = 0;
    virtual ImuData         get_imu() const = 0;
    virtual bool            sbus_running() const = 0;
    virtual SbusFrame       get_sbus() const = 0;
    virtual bool            cmd_vel_running() const { return false; }
    virtual VelocityCommand get_cmd_vel() const { return {}; }

    // 关节反馈与指令 (顺序: th3, th1, th2)
    virtual std::array<MotorFeedback, 3> get_leg_feedback(int leg) const = 0;
    virtual void set_leg_command(int leg, const LegJointCommand& cmd) = 0;

    // 总线健康与安全
    virtual BusState      get_bus_state(int leg) const = 0;
    virtual std::uint64_t get_err_frame_count(int leg) const = 0;
    virtual void          set_leg_current_limit(int leg, float amps) { (void)leg; (void)amps; }
    virtual void          disable_all() = 0;
};

}  // namespace legged
