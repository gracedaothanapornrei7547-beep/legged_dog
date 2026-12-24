// =============================================================================
// 文件: can_bridge.hpp
// 模块: legged_hw/driver
// 功能: 单通道 SocketCAN 桥接驱动，负责非阻塞发送电机控制帧与后台接收解析反馈帧。
// 说明: 1. 后台 rx 线程通过 poll + MSG_DONTWAIT 批量排空接收缓冲，state_mtx_ 保护电机状态表。
//       2. 开启 CAN_RAW_ERR_FILTER 实时接收内核错误帧，维护 Active/Warning/Passive/BusOff 状态机。
//       3. 生命周期函数与发送接口须由单管理线程按序调用，状态查询接口可跨线程安全调用。
// =============================================================================

#pragma once

#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>   // std::pair (arm_private_vmc_batch)
#include <vector>    // std::vector (arm_private_vmc_batch)

#include "legged_common/types.hpp"

// 前置声明 SocketCAN 帧（避免头文件引入 <linux/can.h> 内核头，仅在 .cpp 中包含完整定义）
struct can_frame;

namespace legged {
namespace can_bridge {

// ============================================================================
// CAN 总线状态（从内核错误帧实时推导）
// ============================================================================
//
// 来源：开启 CAN_RAW_ERR_FILTER 后，rx_loop 会收到带 CAN_ERR_FLAG 的错误帧。
// 解析其中 CAN_ERR_CRTL 子类的 controller-state 位 -> 推出当前总线状态。
//
// 状态机：
//   Active   (TEC<128 且 REC<128)  <- 总线健康
//   Warning  (TEC>=96 或 REC>=96)  <- 接近 Passive，已开始累积错误
//   Passive  (TEC>=128 或 REC>=128) <- 受罚状态，TX 被插入延时，带宽明显下降
//   BusOff   (TEC>=256)            <- 总线脱机，必须 restart 才能恢复
//   Down                           <- 接口未拉起或已关闭
//   Unknown                        <- 尚未收到状态指示（启动初期）
//
// 上层控制器对异常状态的响应：
//   - Passive -> 切换安全保持，降低发送强度，等待错误计数衰减回 Active
//   - BusOff  -> 等待内核 restart-ms 自动恢复；若超时未恢复则触发急停/失能
using legged::BusState;
using legged::bus_state_name;

// ============================================================================
// 单电机最新反馈状态缓存
// ============================================================================

struct MotorState {
    int      motor_id = 0;
    std::string protocol = "unknown";  // "private" / "mit" / "unknown"
    double   pos = 0.0;
    double   vel = 0.0;
    double   tor = 0.0;
    double   temp = 0.0;
    std::optional<int> pattern;
    std::optional<int> error_code;
    std::optional<int> run_mode;
    std::optional<uint32_t> raw_id;
    double   last_rx_time = 0.0;       // monotonic seconds
    bool     last_tx_ok = true;
    int      tx_fail_count = 0;
    int      rx_count = 0;
    std::string note;
};

// ============================================================================
// CanBridge —— 单通道
// ============================================================================

class CanBridge {
public:
    explicit CanBridge(const std::string& channel = "can0",
                       uint8_t master_id = 0xFD,
                       bool debug = false);
    ~CanBridge();

    // 不可复制（持有 socket fd + thread）
    CanBridge(const CanBridge&) = delete;
    CanBridge& operator=(const CanBridge&) = delete;

    // ---- 生命周期 ----
    bool connect();
    void disconnect();

    bool is_connected() const { return socket_fd_ >= 0; }
    const std::string& channel() const { return channel_; }

    // ---- 状态查询（线程安全）----
    MotorState get_motor_state(int motor_id) const;

    // ---- 发送：私有扩展帧 ----
    bool private_enable(int motor_id);
    bool private_disable(int motor_id, uint8_t clear_error = 0);
    bool set_motor_mode(int motor_id, uint8_t mode);
    bool set_current_limit(int motor_id, float limit_a);
    bool set_proactive_report(int motor_id, bool enable = true);
    // 私有协议运控帧：torque 编码进扩展 ID 中段，pos/vel/kp/kd 各 16-bit 大端进 data。
    // pos/vel/kp/kd/torque 5 参数采用 MIT 运控语义，字节布局见 can_protocol.hpp。
    bool private_motion_control(int motor_id, double pos, double vel,
                                double kp, double kd, double torque);

    // ---- 使能序列 ----
    // 私有协议运控模式使能 (6 步握手 + 开启主动上报)，阻塞约 1.7 s。
    void arm_private_vmc(int motor_id, float current_limit = 20.0f);

    // ---- 诊断 ----
    uint64_t tx_raw_count() const { return tx_raw_count_.load(); }
    uint64_t rx_raw_count() const { return rx_raw_count_.load(); }

    // ---- 总线状态（实时，来自内核错误帧）----
    // 供上层控制环或监控线程读取，检测到 Passive/BusOff 时切换安全保持或急停。
    BusState bus_state() const {
        return static_cast<BusState>(bus_state_.load(std::memory_order_acquire));
    }
    // 累计错误帧个数（每收到一条错误帧 +1），便于跑后诊断
    uint64_t err_frame_count() const { return err_frame_count_.load(); }

private:
    // 帧发送底层
    bool send_frame(uint32_t arb_id, bool extended,
                    const uint8_t data[8], int dlc, int motor_id_for_tag);

    // rx 线程主循环
    void rx_loop();
    void parse_private_frame(uint32_t arb_id, const uint8_t data[8], int dlc);
    void parse_mit_frame(uint32_t arb_id, const uint8_t data[8], int dlc);
    // 错误帧（CAN_ERR_FLAG 置位）-> 更新 bus_state_。
    // 使用全局 ::can_frame 避免在 namespace 内引入未定义的同名 struct；
    // 完整定义在 can_bridge.cpp 的 <linux/can.h> 中提供。
    void handle_error_frame(const ::can_frame& f);

    // 确保状态表里有该 motor_id
    MotorState& ensure_state(int motor_id);  // 必须在持锁时调用

    std::string channel_;
    uint8_t     master_id_;
    bool        debug_;

    int                socket_fd_ = -1;
    std::atomic<bool>  running_{false};
    std::thread        rx_thread_;

    mutable std::mutex state_mtx_;
    std::map<int, MotorState> motor_states_;

    std::atomic<uint64_t> tx_raw_count_{0};
    std::atomic<uint64_t> rx_raw_count_{0};

    // 总线状态（rx_loop 解析错误帧时更新；外部只读）。
    // 初值 Unknown：未收到错误帧前不假设健康，启动阶段由 ParallelHW::preflight() 直接查询控制器状态。
    std::atomic<uint8_t>  bus_state_{static_cast<uint8_t>(BusState::Unknown)};
    std::atomic<uint64_t> err_frame_count_{0};
};

// ============================================================================
// arm_private_vmc_batch —— 多电机流水线使能（总耗时从逐个串行 ~21s 降至 ~2s）
// ============================================================================
// 对每个电机执行与 arm_private_vmc 相同的 6 步握手，所有电机同步推进每一步并共用 sleep，
// 单电机步间时序、电流限制（重发 3 次）与重试策略完全一致。
// motors: (CanBridge*, motor_id) 列表，支持跨多条 CAN 通道并发下发。
// ============================================================================
void arm_private_vmc_batch(const std::vector<std::pair<CanBridge*, int>>& motors,
                           float current_limit = 15.0f);

}  // namespace can_bridge
}  // namespace legged
