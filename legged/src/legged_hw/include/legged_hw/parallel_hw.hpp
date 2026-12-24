// =============================================================================
// 文件: parallel_hw.hpp
// 模块: legged_hw
// 功能: 12-DoF 并联四足实机硬件抽象实现，整合 4 路 SocketCAN、H30 IMU、SBUS 与共享内存速度指令。
// 说明: 1. init() 按顺序执行 CAN 硬件复位、外设启动、总线状态与 USB 物理口拓扑自检及 3 次重试使能标定。
//       2. write_slot() 按 Slot 0(th3)/1(th1)/2(th2) 分片并发下发，disable_all() 执行 3 轮安全失能。
//       3. LEG_CAN_CHANNEL 与 LEG_USB_PORT 绑定实机物理 USB 口，修改须同步 udev 规则。
// =============================================================================

#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include "legged_common/types.hpp"
#include "legged_hw/driver/can_bridge.hpp"
#include "legged_hw/driver/imu_reader.hpp"
#include "legged_hw/driver/sbus_reader.hpp"
#include "legged_hw/driver/shm_cmd_vel_reader.hpp"
#include "legged_hw/legged_hw.hpp"
#include "legged_interface/model/leg_calibration.hpp"
#include "legged_interface/model/leg_kinematics.hpp"

namespace legged {

// 四足各支链 CAN 设备名与物理 USB 端口拓扑绑定: FL(0), FR(1), BL(2), BR(3)（改动须同步 udev 规则）
inline constexpr std::array<const char*, N_LEGS> LEG_CAN_CHANNEL =
    {"can5", "can3", "can7", "can6"};
inline constexpr std::array<const char*, N_LEGS> LEG_USB_PORT =
    {"3-1.4", "3-1.3", "3-2.4", "3-2.3"};

struct ParallelHWConfig {
    std::string imu_port           = "/dev/wheeltec_IMU";
    int         imu_baudrate       = 460800;
    bool        sbus_enabled       = true;
    std::string sbus_port          = "auto";
    bool        sbus_invert        = false;
    bool        cmd_vel_enabled    = true;
    double      cmd_vel_timeout_s  = 0.30;
    bool        can_reset_on_start = true;
    int         only_leg           = -1;       // -1=全部4腿; 0..3=单腿调试
    double      init_stance_z      = -0.23;
};

class ParallelHW : public LeggedHW {
public:
    explicit ParallelHW(const ParallelHWConfig& cfg = {});
    ~ParallelHW() override;

    bool init() override;
    void read(double time_s, double dt_s) override;
    void write(double time_s, double dt_s) override;
    bool supports_slotted_write() const override { return true; }
    void write_slot(int slot) override;

    bool      imu_running() const override { return imu_.is_running(); }
    ImuData   get_imu() const override { return imu_cache_; }
    bool            sbus_running() const override { return sbus_ != nullptr; }
    SbusFrame       get_sbus() const override { return sbus_cache_; }
    bool            cmd_vel_running() const override { return cmd_vel_ != nullptr; }
    VelocityCommand get_cmd_vel() const override { return cmd_vel_cache_; }

    std::array<MotorFeedback, 3> get_leg_feedback(int leg) const override { return feedback_[leg]; }
    void set_leg_command(int leg, const LegJointCommand& cmd) override { commands_[leg] = cmd; }

    BusState      get_bus_state(int leg) const override;
    std::uint64_t get_err_frame_count(int leg) const override;
    void          set_leg_current_limit(int leg, float amps) override;
    void          disable_all() override;

    const std::array<Vec3, N_LEGS>& initial_body_pos() const { return init_body0_; }
    const ParallelHWConfig& config() const { return cfg_; }

private:
    void reset_can_interfaces_if_configured();
    int  preflight();
    bool arm_and_calibrate();
    bool read_leg_raw(int leg, double& r3, double& r1, double& r2) const;

    ParallelHWConfig cfg_;
    imu::ImuReader   imu_;
    std::unique_ptr<sbus::SbusReader> sbus_;
    std::unique_ptr<ShmCmdVelReader>  cmd_vel_;
    std::array<std::unique_ptr<can_bridge::CanBridge>, N_LEGS> can_;
    std::array<const robot::LegCalibration*, N_LEGS> cals_{};

    ImuData         imu_cache_{};
    SbusFrame       sbus_cache_{};
    VelocityCommand cmd_vel_cache_{};
    std::array<std::array<MotorFeedback, 3>, N_LEGS> feedback_{};
    std::array<LegJointCommand, N_LEGS> commands_{};
    std::array<Vec3, N_LEGS> init_body0_{};
    bool initialized_ = false;
};

}  // namespace legged
