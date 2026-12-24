// =============================================================================
// 文件: can_bridge.cpp
// 模块: legged_hw/driver
// 功能: 基于 Linux PF_CAN raw socket 实现单通道 CAN 收发、错误帧状态机与电机批量使能。
// 说明: 1. 线程边界：connect/disconnect/析构及 send_* 须由单管理线程按序调用，get_motor_state()
//          由 state_mtx_ 保护可跨线程读取；rx 线程仅在内部运行（SCHED_FIFO prio=70，绑定 CPU1-2）。
//       2. 实时发送：send_frame() 使用 MSG_DONTWAIT 非阻塞发送，TX 队列满时记 tx_full 并丢帧，
//          避免阻塞卡死控制主循环。
//       3. 错误状态机：开启 CAN_RAW_ERR_FILTER 后按内核错误帧实时更新 Active/Warning/Passive/BusOff。
// =============================================================================

#include "legged_hw/driver/can_bridge.hpp"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <cmath>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/error.h>     // CAN_ERR_FLAG / CAN_ERR_CRTL / CAN_ERR_BUSOFF...
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include "legged_hw/driver/can_protocol.hpp"

namespace legged {
namespace can_bridge {

namespace cp = legged::can_proto;

namespace {
inline double monotonic_seconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}
}  // namespace

CanBridge::CanBridge(const std::string& channel, uint8_t master_id, bool debug)
    : channel_(channel), master_id_(master_id), debug_(debug) {}

CanBridge::~CanBridge() {
    disconnect();
}

bool CanBridge::connect() {
    if (socket_fd_ >= 0) return true;

    int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        if (debug_) std::fprintf(stderr, "[CAN:%s] socket() failed: %s\n",
                                  channel_.c_str(), std::strerror(errno));
        return false;
    }

    // 找接口 ifindex
    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, channel_.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        if (debug_) std::fprintf(stderr, "[CAN:%s] SIOCGIFINDEX failed: %s\n",
                                  channel_.c_str(), std::strerror(errno));
        ::close(fd);
        return false;
    }

    struct sockaddr_can addr {};
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        if (debug_) std::fprintf(stderr, "[CAN:%s] bind() failed: %s\n",
                                  channel_.c_str(), std::strerror(errno));
        ::close(fd);
        return false;
    }

    // 加大 socket 接收缓冲，应对 1kHz * N 电机的突发接收；
    // 优先 SO_RCVBUFFORCE（需 CAP_NET_ADMIN，可绕过 rmem_max），无权限时回退 SO_RCVBUF
    {
        int rcvbuf_bytes = 4 * 1024 * 1024;  // 4MB (约 250k 帧缓冲)
        if (::setsockopt(fd, SOL_SOCKET, SO_RCVBUFFORCE,
                          &rcvbuf_bytes, sizeof(rcvbuf_bytes)) < 0) {
            // 非 root 回退到 SO_RCVBUF（受限于 rmem_max）
            ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF,
                          &rcvbuf_bytes, sizeof(rcvbuf_bytes));
        }
        if (debug_) {
            int actual = 0; socklen_t sz = sizeof(actual);
            ::getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &actual, &sz);
            std::fprintf(stderr, "[CAN:%s] SO_RCVBUF=%d bytes (kernel doubled)\n",
                          channel_.c_str(), actual);
        }
    }

    // 开启 CAN 错误帧上报（CAN_RAW_ERR_FILTER）：
    // 内核在控制器状态变化（Warning/Passive/BusOff/RX overflow 等）时推送带 CAN_ERR_FLAG 的错误帧，
    // rx_loop 解析后实时更新 bus_state_，供上层控制器检测异常并切换安全保持。
    {
        can_err_mask_t err_mask = CAN_ERR_MASK;   // 接收所有类别错误
        if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER,
                          &err_mask, sizeof(err_mask)) < 0) {
            std::fprintf(stderr, "[CAN:%s] CAN_RAW_ERR_FILTER 失败: %s (继续，但 bus_state 拿不到实时更新)\n",
                          channel_.c_str(), std::strerror(errno));
        }
    }

    socket_fd_ = fd;
    running_ = true;
    rx_thread_ = std::thread(&CanBridge::rx_loop, this);

    // rx 线程 RT 优先级与 CPU 亲和性：
    //   prio 70（低于主控制环 80，高于普通线程）：保证错误帧与电机反馈及时处理且不抢占主循环。
    //   affinity CPU1-2：与控制主线程（CPU3）和系统默认核（CPU0）隔离，避免同核争用。
    {
        struct sched_param sp{};
        sp.sched_priority = 70;
        int rc = ::pthread_setschedparam(rx_thread_.native_handle(),
                                          SCHED_FIFO, &sp);
        if (rc != 0 && debug_) {
            std::fprintf(stderr, "[CAN:%s] rx 线程 SCHED_FIFO 失败: %s (继续，普通调度)\n",
                          channel_.c_str(), std::strerror(rc));
        }
        cpu_set_t cs;
        CPU_ZERO(&cs);
        // rx 线程亲和 CPU1-2（main 控制线程在 CPU3，CPU0 留给系统/sshd）
        CPU_SET(1, &cs); CPU_SET(2, &cs);
        rc = ::pthread_setaffinity_np(rx_thread_.native_handle(),
                                       sizeof(cs), &cs);
        if (rc != 0 && debug_) {
            std::fprintf(stderr, "[CAN:%s] rx 线程 affinity 失败: %s (继续)\n",
                          channel_.c_str(), std::strerror(rc));
        }
    }

    return true;
}

void CanBridge::disconnect() {
    if (!running_.exchange(false)) {
        // 还没启动过；关 fd 但不 join
        if (socket_fd_ >= 0) { ::close(socket_fd_); socket_fd_ = -1; }
        return;
    }
    if (rx_thread_.joinable()) rx_thread_.join();
    if (socket_fd_ >= 0) {
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
}

// ============================================================================
// 状态查询
// ============================================================================

MotorState CanBridge::get_motor_state(int motor_id) const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    auto it = motor_states_.find(motor_id);
    if (it == motor_states_.end()) {
        MotorState s;
        s.motor_id = motor_id;
        return s;
    }
    return it->second;
}

MotorState& CanBridge::ensure_state(int motor_id) {
    auto it = motor_states_.find(motor_id);
    if (it == motor_states_.end()) {
        MotorState s;
        s.motor_id = motor_id;
        auto [iter, _] = motor_states_.emplace(motor_id, std::move(s));
        return iter->second;
    }
    return it->second;
}

// ============================================================================
// 底层帧发送
// ============================================================================

bool CanBridge::send_frame(uint32_t arb_id, bool extended,
                            const uint8_t data[8], int dlc, int motor_id_for_tag) {
    if (socket_fd_ < 0) return false;
    struct can_frame frame {};
    frame.can_id = arb_id;
    if (extended) frame.can_id |= CAN_EFF_FLAG;
    frame.can_dlc = static_cast<__u8>(std::min(dlc, 8));
    std::memcpy(frame.data, data, frame.can_dlc);

    // 非阻塞发送 (MSG_DONTWAIT): 总线降级或 TX 队列满时立即返回 EAGAIN/ENOBUFS 而不阻塞。
    // 本帧丢失计 tx_fail 并继续下一帧，避免单通道拥塞卡死整个控制主循环。
    ssize_t n = ::send(socket_fd_, &frame, sizeof(frame), MSG_DONTWAIT);
    if (n != static_cast<ssize_t>(sizeof(frame))) {
        // -1 且 errno 为 EAGAIN/EWOULDBLOCK/ENOBUFS 表示 TX 队列满；其余错误统一计 tx_fail
        std::lock_guard<std::mutex> lk(state_mtx_);
        auto& st = ensure_state(motor_id_for_tag);
        st.last_tx_ok = false;
        ++st.tx_fail_count;
        // note 区分原因，方便诊断
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS)) {
            st.note = "tx_full";   // CAN 总线节流（PASSIVE 等）
        } else {
            st.note = "send_fail"; // 其它写失败
        }
        return false;
    }
    ++tx_raw_count_;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        auto& st = ensure_state(motor_id_for_tag);
        st.last_tx_ok = true;
    }
    return true;
}

// ============================================================================
// rx 线程
// ============================================================================

void CanBridge::rx_loop() {
    while (running_.load()) {
        struct pollfd pfd { socket_fd_, POLLIN, 0 };
        int pr = ::poll(&pfd, 1, /*timeout_ms=*/10);
        if (pr <= 0) continue;
        if (!(pfd.revents & POLLIN)) continue;

        // 批量排空：1kHz * 3 电机短时间内可能堆积多帧；一次 poll 唤醒后用 MSG_DONTWAIT
        // 读空内核缓冲区再返回 poll，避免反馈帧排队导致 last_rx_time 滞后。
        while (running_.load()) {
            struct can_frame frame {};
            ssize_t n = ::recv(socket_fd_, &frame, sizeof(frame), MSG_DONTWAIT);
            if (n < 0) {
                // EAGAIN / EWOULDBLOCK 表示接收缓冲区已读空，回到 poll
                break;
            }
            if (n != sizeof(frame)) break;
            ++rx_raw_count_;

            // 错误帧分流：CAN_ERR_FLAG 置位表示内核上报的控制器状态/错误帧，仅更新 bus_state_
            if (frame.can_id & CAN_ERR_FLAG) {
                handle_error_frame(frame);
                continue;
            }

            const bool is_ext = (frame.can_id & CAN_EFF_FLAG) != 0;
            const uint32_t arb = is_ext
                ? (frame.can_id & CAN_EFF_MASK)
                : (frame.can_id & CAN_SFF_MASK);

            if (is_ext) parse_private_frame(arb, frame.data, frame.can_dlc);
            else        parse_mit_frame(arb, frame.data, frame.can_dlc);
        }
    }
}

// ============================================================================
// 错误帧解析：内核 -> BusState
//   错误类别位于 frame.can_id（CAN_ERR_BUSOFF / CAN_ERR_CRTL / CAN_ERR_RESTARTED 等）
//   控制器状态位（Warning/Passive/Active）位于 frame.data[1]
// ============================================================================
void CanBridge::handle_error_frame(const struct can_frame& f) {
    err_frame_count_.fetch_add(1, std::memory_order_relaxed);
    const uint32_t cls = f.can_id;   // 错误帧 ID 字段编码错误类别

    BusState new_state = bus_state();   // 保留当前状态，仅在命中状态转换位时更新

    if (cls & CAN_ERR_BUSOFF) {
        new_state = BusState::BusOff;
    } else if (cls & CAN_ERR_RESTARTED) {
        // 内核按 restart-ms 自动重启完成 -> 恢复 Active
        new_state = BusState::Active;
    } else if (cls & CAN_ERR_CRTL) {
        // 控制器状态变化：解析 data[1] 位标志
        const uint8_t s = f.data[1];
        if (s & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE)) {
            new_state = BusState::Passive;
        } else if (s & (CAN_ERR_CRTL_RX_WARNING | CAN_ERR_CRTL_TX_WARNING)) {
            new_state = BusState::Warning;
        } else if (s == CAN_ERR_CRTL_ACTIVE || s == 0) {
            // 显式 ACTIVE 或错误位清零 -> 恢复 Active
            new_state = BusState::Active;
        }
        // 其它位（如 RX/TX overflow）不切换状态，仅计入 err_frame_count_
    }
    // 单帧协议/ACK/仲裁错误不直接改状态，累积达阈值后内核会推送 CAN_ERR_CRTL 状态帧。

    bus_state_.store(static_cast<uint8_t>(new_state), std::memory_order_release);

    if (debug_) {
        std::fprintf(stderr, "[CAN:%s] ★error frame cls=0x%x data[1]=0x%02x → state=%s\n",
                      channel_.c_str(), cls, f.data[1], bus_state_name(new_state));
    }
}

void CanBridge::parse_private_frame(uint32_t arb_id, const uint8_t data[8], int dlc) {
    const uint8_t comm_type = (arb_id >> 24) & 0x3F;
    if (comm_type == cp::COMM_MOTOR_REQUEST) {
        if (dlc != 8) return;
        std::array<uint8_t, 8> d;
        for (int i = 0; i < 8; ++i) d[i] = data[i];
        auto fb = cp::private_decode(arb_id, d);

        std::lock_guard<std::mutex> lk(state_mtx_);
        auto& st = ensure_state(fb.motor_id);
        st.protocol = "private";
        st.pos      = fb.pos;
        st.vel      = fb.vel;
        st.tor      = fb.tor;
        st.temp     = fb.temp;
        st.pattern  = fb.pattern;
        st.error_code = fb.error_code;
        st.raw_id   = arb_id;
        st.last_rx_time = monotonic_seconds();
        ++st.rx_count;
        if (fb.error_code != 0) st.note = "private_error=" + std::to_string(fb.error_code);
        else if (fb.pattern != 2) st.note = "private_pattern=" + std::to_string(fb.pattern);
        else st.note.clear();
        return;
    }

    // COMM_ERROR_FEEDBACK：故障反馈帧
    // 故障信息全部编码在扩展 ID 高位（data 字段保留未解析）：
    //   bit[28:24] = comm_type (= 0x15)
    //   bit[23:22] = pattern
    //   bit[21:16] = error_code (6-bit)
    //   bit[15:8]  = motor_id
    // 上层通过 get_motor_state(motor_id).error_code / pattern 读取诊断。
    if (comm_type == cp::COMM_ERROR_FEEDBACK) {
        const uint8_t motor_id   = (arb_id >> 8) & 0xFF;
        const uint8_t pattern    = (arb_id >> 22) & 0x03;
        const uint8_t error_code = (arb_id >> 16) & 0x3F;
        std::lock_guard<std::mutex> lk(state_mtx_);
        auto& st = ensure_state(motor_id);
        st.protocol = "private";
        st.pattern  = pattern;
        st.error_code = error_code;
        st.raw_id   = arb_id;
        st.last_rx_time = monotonic_seconds();
        ++st.rx_count;
        st.note = "fault_feedback code=" + std::to_string(error_code);
    }
}

// ----------------------------------------------------------------------------
// MIT 协议有两种应答帧布局（StdId 区分）：
//
//   应答 1（正常运动反馈）：
//     StdId      = master_id (0xFD)
//     data[0]    = motor_id
//     data[1..7] = pos/vel/tor/temp 编码
//     故障变体：data[3..7] 全 0 -> data[1..2] 为 16-bit 故障码
//
//   应答 2（ACK2，特殊命令回复）：
//     StdId      = motor_id
//     data[0..7] = 64-bit MCU UID（设零位 / 改 CAN ID / 切协议后的确认）
//
// 本桥为全局 rx 监听器，共用一个 socket 接收全部标准帧：
//   - ACK1 以 StdId == master_id 过滤，唯一确定；
//   - ACK2 以 StdId == motor_id 且 motor_id 已存在于 motor_states_ 中过滤，丢弃未知 ID 帧。
// ----------------------------------------------------------------------------
void CanBridge::parse_mit_frame(uint32_t arb_id, const uint8_t data[8], int dlc) {
    if (dlc != 8) return;
    const uint16_t std_id = arb_id & 0x7FF;

    // 应答 1: StdId == master_id（0xFD）-> 数据帧或故障帧
    if ((std_id & 0xFF) == master_id_) {
        std::array<uint8_t, 8> d;
        for (int i = 0; i < 8; ++i) d[i] = data[i];
        auto fb = cp::mit_decode(d);

        std::lock_guard<std::mutex> lk(state_mtx_);
        auto& st = ensure_state(fb.motor_id);
        st.protocol = "mit";
        st.raw_id = arb_id;
        st.last_rx_time = monotonic_seconds();
        ++st.rx_count;
        if (fb.is_fault) {
            st.error_code = fb.fault_code;
            char buf[64];
            std::snprintf(buf, sizeof(buf), "mit_fault=0x%04x", fb.fault_code);
            st.note = buf;
        } else {
            st.pos  = fb.pos;
            st.vel  = fb.vel;
            st.tor  = fb.tor;
            st.temp = fb.temp;
            st.error_code = 0;
            st.note.clear();
        }
        return;
    }

    // 应答 2: StdId == motor_id（ACK2），仅更新已知 motor_id 以防无关帧污染状态表
    const uint8_t motor_id = std_id & 0xFF;
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (motor_states_.find(motor_id) == motor_states_.end()) return;
    auto& st = motor_states_[motor_id];
    st.protocol = "mit";
    st.raw_id   = arb_id;
    st.last_rx_time = monotonic_seconds();
    ++st.rx_count;
    st.note = "mit_ack2";
    // 注：ACK2 的 data[0..7] 是 MCU UID，可解析记录但当前无人消费
}

// ============================================================================
// 私有协议 API
// ============================================================================

bool CanBridge::private_enable(int motor_id) {
    const uint32_t id = cp::private_ext_id(cp::COMM_MOTOR_ENABLE,
                                            static_cast<uint8_t>(motor_id),
                                            master_id_);
    uint8_t d[8] = {0};
    return send_frame(id, /*ext=*/true, d, 8, motor_id);
}

bool CanBridge::private_disable(int motor_id, uint8_t clear_error) {
    const uint32_t id = cp::private_ext_id(cp::COMM_MOTOR_STOP,
                                            static_cast<uint8_t>(motor_id),
                                            master_id_);
    uint8_t d[8] = {clear_error, 0, 0, 0, 0, 0, 0, 0};
    return send_frame(id, true, d, 8, motor_id);
}

// 私有协议 "SET_SINGLE_PARAM"（COMM 类型 0x12）的 8 字节 data 布局：
//   d[0..1] = 寄存器地址 (16-bit little-endian)
//   d[2..3] = 保留 (0)
//   d[4..7] = 参数值（类型按寄存器定）
//
// REG_RUN_MODE = 0x7005 -> d[0]=0x05, d[1]=0x70；mode 为 uint8 -> d[4]
bool CanBridge::set_motor_mode(int motor_id, uint8_t mode) {
    const uint32_t id = cp::private_ext_id(cp::COMM_SET_SINGLE_PARAM,
                                            static_cast<uint8_t>(motor_id),
                                            master_id_);
    uint8_t d[8] = {0x05, 0x70, 0x00, 0x00, mode, 0x00, 0x00, 0x00};
    bool ok = send_frame(id, true, d, 8, motor_id);
    if (ok) {
        // 发送成功仅代表帧已提交内核队列，实际模式切换以 rx 反馈 COMM_MOTOR_REQUEST 的 pattern 为准；
        // 此处更新 run_mode 缓存仅作诊断参考。
        std::lock_guard<std::mutex> lk(state_mtx_);
        auto& st = ensure_state(motor_id);
        st.run_mode = mode;
    }
    return ok;
}

// REG_CURRENT_LIMIT = 0x7018 -> d[0]=0x18, d[1]=0x70；参数为 float32 -> d[4..7]
// 注意：直接 memcpy 假定主机为小端序（x86_64 / aarch64）。
bool CanBridge::set_current_limit(int motor_id, float limit_a) {
    limit_a = std::max(0.0f, std::min(limit_a, 23.0f));  // 硬件相电流硬限 23A
    const uint32_t id = cp::private_ext_id(cp::COMM_SET_SINGLE_PARAM,
                                            static_cast<uint8_t>(motor_id),
                                            master_id_);
    uint8_t d[8] = {0x18, 0x70, 0x00, 0x00, 0, 0, 0, 0};
    std::memcpy(&d[4], &limit_a, 4);
    return send_frame(id, true, d, 8, motor_id);
}

// COMM_PROACTIVE_REPORT = 0x18：开/关电机主动上报状态。
//   data = {0x01,0x02,0x03,0x04,0x05,0x06, enable?1:0, 0x08}。
//   私有运控下电机据此持续回 COMM_MOTOR_REQUEST 反馈帧，rx 线程异步接入 motor_states_。
bool CanBridge::set_proactive_report(int motor_id, bool enable) {
    const uint32_t id = cp::private_ext_id(cp::COMM_PROACTIVE_REPORT,
                                            static_cast<uint8_t>(motor_id),
                                            master_id_);
    uint8_t d[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
                    static_cast<uint8_t>(enable ? 0x01 : 0x00), 0x08};
    return send_frame(id, /*ext=*/true, d, 8, motor_id);
}

// 私有协议运控帧：torque 编码进扩展 ID 中段 16-bit，pos/vel/kp/kd 各 16-bit 大端进 data。
bool CanBridge::private_motion_control(int motor_id, double pos, double vel,
                                        double kp, double kd, double torque) {
    // 清洗 NaN/Inf，防止 float_to_uint 产生未定义行为并编出异常指令帧
    auto sanitize = [](double x) { return std::isfinite(x) ? x : 0.0; };
    pos = sanitize(pos); vel = sanitize(vel);
    kp  = sanitize(kp);  kd  = sanitize(kd);
    torque = sanitize(torque);

    const uint32_t id = cp::private_motion_id(static_cast<uint8_t>(motor_id), torque);
    const auto d = cp::private_motion_data(pos, vel, kp, kd);
    return send_frame(id, /*ext=*/true, d.data(), 8, motor_id);
}

// ============================================================================
// 使能序列
// ============================================================================
//
// arm_private_vmc：私有协议进入运控模式 6 步握手，步间休眠等待电机状态机切换：
//   1) 失能 + 清错  2) 设运控模式(0x7005=MODE_MOTION)  3) 设电流限制(0x7018)
//   4) 再次确认运控模式  5) 使能  6) 开主动上报并检查 pattern==2
// 全程阻塞约 1.7s，仅在初始化阶段调用，严禁在实时控制环内调用。
void CanBridge::arm_private_vmc(int motor_id, float current_limit) {
    using std::chrono::milliseconds;
    // Step 1: 失能 + 清错
    private_disable(motor_id, /*clear_error=*/1);
    std::this_thread::sleep_for(milliseconds(300));
    // Step 2: 设运控模式
    set_motor_mode(motor_id, cp::MODE_MOTION);
    std::this_thread::sleep_for(milliseconds(300));
    // Step 3: 设电流限制（安全关键）：非阻塞发送在 TX 队列满时可能丢帧，因此幂等重发 3 次，
    // 若全部失败则告警，提示检查总线后重试使能。
    bool cl_sent = false;
    for (int k = 0; k < 3; ++k) {
        if (set_current_limit(motor_id, current_limit)) cl_sent = true;
        std::this_thread::sleep_for(milliseconds(20));
    }
    if (!cl_sent) {
        std::fprintf(stderr, "[CAN:%s] ⚠⚠ arm_private_vmc motor %d: 限流帧 3 次都没发出(TX满)! "
                      "电机可能无电流限制，请检查总线/重试 arm！\n", channel_.c_str(), motor_id);
    }
    std::this_thread::sleep_for(milliseconds(260));   // 补齐约 300ms 步间间隔（3*20 + 260 ~= 320ms）
    // Step 4: 再确认一次运控模式
    set_motor_mode(motor_id, cp::MODE_MOTION);
    std::this_thread::sleep_for(milliseconds(300));
    // Step 5: 使能
    private_enable(motor_id);
    std::this_thread::sleep_for(milliseconds(500));
    // Step 6: 开主动上报（私有运控靠它持续回反馈），再查 pattern
    set_proactive_report(motor_id, true);
    std::this_thread::sleep_for(milliseconds(50));

    MotorState st = get_motor_state(motor_id);
    if (st.rx_count == 0) {
        std::fprintf(stderr, "[CAN:%s] ⚠ arm_private_vmc motor %d: 无回复! 查接线/ID/通道/上电\n",
                      channel_.c_str(), motor_id);
    } else if (st.pattern.value_or(-1) == 2) {
        if (debug_) std::fprintf(stderr, "[CAN:%s] arm_private_vmc motor %d: 使能成功 pattern=2\n",
                                  channel_.c_str(), motor_id);
    } else {
        std::fprintf(stderr, "[CAN:%s] arm_private_vmc motor %d: pattern=%d (期望2)，重试使能...\n",
                      channel_.c_str(), motor_id, st.pattern.value_or(-1));
        private_enable(motor_id);
        std::this_thread::sleep_for(milliseconds(300));
    }
}

// arm_private_vmc_batch：多电机流水线私有使能。每步对全部电机发帧后共用一次 sleep，
// 总耗时约 2s（而非 12*1.7s 约 21s），单电机步间时序与 arm_private_vmc 一致。
void arm_private_vmc_batch(const std::vector<std::pair<CanBridge*, int>>& motors,
                           float current_limit) {
    using std::chrono::milliseconds;
    if (motors.empty()) return;
    auto nap = [](int ms) { std::this_thread::sleep_for(milliseconds(ms)); };

    // Step 1: 失能 + 清错（all）
    for (const auto& pm : motors) pm.first->private_disable(pm.second, /*clear_error=*/1);
    nap(300);
    // Step 2: 设运控模式（all）
    for (const auto& pm : motors) pm.first->set_motor_mode(pm.second, cp::MODE_MOTION);
    nap(300);
    // Step 3: 设电流限制（安全关键）—— 幂等重发 3 次，逐电机校验至少成功提交一帧
    std::vector<bool> cl_sent(motors.size(), false);
    for (int k = 0; k < 3; ++k) {
        for (std::size_t i = 0; i < motors.size(); ++i)
            if (motors[i].first->set_current_limit(motors[i].second, current_limit)) cl_sent[i] = true;
        nap(20);
    }
    for (std::size_t i = 0; i < motors.size(); ++i)
        if (!cl_sent[i])
            std::fprintf(stderr, "[CAN] ⚠⚠ arm_batch motor %d: 限流帧 3 次都没发出(TX满)! 电机可能无限流!\n",
                          motors[i].second);
    nap(260);
    // Step 4: 再确认运控模式（all）
    for (const auto& pm : motors) pm.first->set_motor_mode(pm.second, cp::MODE_MOTION);
    nap(300);
    // Step 5: 使能（all）
    for (const auto& pm : motors) pm.first->private_enable(pm.second);
    nap(500);
    // Step 6: 开主动上报（all）
    for (const auto& pm : motors) pm.first->set_proactive_report(pm.second, true);
    nap(50);

    // 逐电机检查 pattern==2，未就绪则重试使能并等待稳定
    for (const auto& pm : motors) {
        MotorState st = pm.first->get_motor_state(pm.second);
        if (st.rx_count == 0) {
            std::fprintf(stderr, "[CAN] ⚠ arm_batch motor %d: 无回复! 查接线/ID/通道/上电\n", pm.second);
        } else if (st.pattern.value_or(-1) != 2) {
            std::fprintf(stderr, "[CAN] arm_batch motor %d: pattern=%d (期望2)，重试使能...\n",
                          pm.second, st.pattern.value_or(-1));
            pm.first->private_enable(pm.second);
        }
    }
    nap(300);   // 给重试的电机稳定下来
}

}  // namespace can_bridge
}  // namespace legged
