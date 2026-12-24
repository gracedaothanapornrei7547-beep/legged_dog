// =============================================================================
// 文件: sbus_reader.cpp
// 模块: legged_hw/driver
// 功能: 实现 SBUS 后台串口读取、滑动缓冲 25 字节帧解析、自动扫描与断线重连。
// 说明: 1. 100000 baud、8E2、可选软件按位取反；载荷 22B 按 11-bit 小端位流拆为 16 通道。
//       2. 后台线程持锁 frame_mtx_ 更新 latest_，主控环经 snapshot() 获取快照并判超时。
//       3. 串口打开调用 sbus_serial_linux.cpp 的 sbus_open_100k_8e2()，隔离 <asm/termbits.h>。
// =============================================================================

#include "legged_hw/driver/sbus_reader.hpp"


#include <algorithm>  // std::sort (find_sbus_port)
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

#include <dirent.h>   // opendir/readdir (find_sbus_port)
#include <unistd.h>

extern "C" int sbus_open_100k_8e2(const char* port);

namespace legged {
namespace sbus {

namespace {

inline double monotonic_seconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// 将 22 字节负载按 11-bit 小端位流拆解为 16 通道原始值。
// 朴素位流：维护一个 32-bit 寄存器，不够 11 位就吃下一个字节，够了就读出来。
inline std::array<int, SBUS_NUM_CHANNELS> decode_channels_simple(const uint8_t* p) {
    std::array<int, SBUS_NUM_CHANNELS> ch{};
    uint32_t reg = 0;
    int      reg_bits = 0;
    int      byte_idx = 0;
    for (int i = 0; i < SBUS_NUM_CHANNELS; ++i) {
        while (reg_bits < 11) {
            reg |= static_cast<uint32_t>(p[byte_idx++]) << reg_bits;
            reg_bits += 8;
        }
        ch[i] = static_cast<int>(reg & 0x7FF);
        reg >>= 11;
        reg_bits -= 11;
    }
    return ch;
}

inline FailsafeStatus decode_flags(uint8_t flag_byte) {
    if (flag_byte & (1u << 2)) return FailsafeStatus::LOST;
    if (flag_byte & (1u << 3)) return FailsafeStatus::FAILSAFE;
    return FailsafeStatus::OK;
}

// 列 /dev/ttyUSB* (按字典序),用于扫描候选端口。
inline std::vector<std::string> list_ttyusb() {
    std::vector<std::string> out;
    DIR* d = ::opendir("/dev");
    if (!d) return out;
    while (struct dirent* de = ::readdir(d)) {
        const std::string name = de->d_name;
        if (name.rfind("ttyUSB", 0) == 0) out.push_back("/dev/" + name);
    }
    ::closedir(d);
    std::sort(out.begin(), out.end());
    return out;
}

// 在已打开的 fd 上嗅探 timeout_ms,尝试找一帧合法 SBUS(头 0x0F + 尾 0x00,25 字节)。
// invert=true 时按位取反(兼容反相接收机)。找到返回 true。
inline bool probe_sbus_on_fd(int fd, bool invert, int timeout_ms) {
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    std::vector<uint8_t> buf;
    buf.reserve(4 * SBUS_FRAME_LEN);
    while (true) {
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            clock::now() - t0).count();
        if (elapsed >= timeout_ms) return false;
        uint8_t chunk[64];
        ssize_t n = ::read(fd, chunk, sizeof(chunk));
        if (n > 0) {
            if (invert) for (ssize_t i = 0; i < n; ++i) chunk[i] = ~chunk[i];
            buf.insert(buf.end(), chunk, chunk + n);
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        // 滑窗找一帧
        while (static_cast<int>(buf.size()) >= SBUS_FRAME_LEN) {
            size_t idx = 0;
            for (; idx < buf.size(); ++idx) if (buf[idx] == SBUS_HEADER) break;
            if (idx > 0) buf.erase(buf.begin(), buf.begin() + idx);
            if (static_cast<int>(buf.size()) < SBUS_FRAME_LEN) break;
            if (buf[SBUS_FRAME_LEN - 1] == SBUS_FOOTER) return true;
            buf.erase(buf.begin());                       // 伪帧头,跳一字节继续
        }
    }
}

}  // namespace

// ============================================================================
// 自动扫描 /dev/ttyUSB* 找 SBUS 端口(同时探非反相/反相两种极性)。
std::string find_sbus_port(bool* out_invert, int per_port_timeout_ms) {
    const auto cands = list_ttyusb();
    if (cands.empty()) {
        std::fprintf(stderr, "[sbus-auto] 没找到任何 /dev/ttyUSB*,检查接收机是否插好\n");
        return "";
    }
    std::fprintf(stderr, "[sbus-auto] 扫描:");
    for (const auto& p : cands) std::fprintf(stderr, " %s", p.c_str());
    std::fprintf(stderr, "\n");
    const int half = per_port_timeout_ms / 2;
    for (const auto& port : cands) {
        const int fd = ::sbus_open_100k_8e2(port.c_str());
        if (fd < 0) {
            std::fprintf(stderr, "[sbus-auto]   %s 打开失败,跳过\n", port.c_str());
            continue;
        }
        for (bool inv : {false, true}) {
            if (probe_sbus_on_fd(fd, inv, half)) {
                ::close(fd);
                if (out_invert) *out_invert = inv;
                std::fprintf(stderr, "[sbus-auto] ✓ 命中 %s (invert=%d)\n",
                             port.c_str(), inv ? 1 : 0);
                return port;
            }
        }
        ::close(fd);
        std::fprintf(stderr, "[sbus-auto]   %s 无 SBUS 帧\n", port.c_str());
    }
    std::fprintf(stderr, "[sbus-auto] ✗ 所有端口都没收到 SBUS 信号("
                          "检查遥控器是否开机/接收机 LED 是否常亮)\n");
    return "";
}

// ============================================================================
SbusReader::SbusReader(const std::string& port, bool invert, double reconnect_interval_s)
    : port_(port), invert_(invert), reconnect_interval_s_(reconnect_interval_s),
      auto_detect_(port == "auto" || port.empty()) {}

SbusReader::~SbusReader() { stop(); }

bool SbusReader::start() {
    if (running_.load()) return true;
    running_.store(true);
    thread_ = std::thread(&SbusReader::read_loop_, this);
    return true;
}

void SbusReader::stop() {
    if (!running_.exchange(false)) return;
    if (thread_.joinable()) thread_.join();
    close_serial_();
}

FrameSnapshot SbusReader::snapshot() const {
    std::lock_guard<std::mutex> lk(frame_mtx_);
    return latest_;
}

bool SbusReader::open_serial_() {
    // 自动模式:每次(重)连都重新扫一遍,USB 拔插换号也能跟上
    if (auto_detect_) {
        bool inv = invert_;
        const std::string p = find_sbus_port(&inv);
        if (p.empty()) return false;                        // 让 read_loop_ 走重连退避
        invert_ = inv;
        serial_fd_ = ::sbus_open_100k_8e2(p.c_str());
        if (serial_fd_ < 0) return false;
        std::fprintf(stderr, "[sbus] 打开串口 %s 成功 (100000 8E2, invert=%d)\n",
                     p.c_str(), inv ? 1 : 0);
        return true;
    }
    serial_fd_ = ::sbus_open_100k_8e2(port_.c_str());
    if (serial_fd_ < 0) return false;
    std::fprintf(stderr, "[sbus] 打开串口 %s 成功 (100000 8E2)\n", port_.c_str());
    return true;
}

void SbusReader::close_serial_() {
    if (serial_fd_ >= 0) { ::close(serial_fd_); serial_fd_ = -1; }
}

bool SbusReader::try_parse_one_frame_(std::vector<uint8_t>& buf, FrameSnapshot& out) {
    while (static_cast<int>(buf.size()) >= SBUS_FRAME_LEN) {
        // 找帧头
        size_t idx = 0;
        for (; idx < buf.size(); ++idx) {
            if (buf[idx] == SBUS_HEADER) break;
        }
        if (idx > 0) {
            buf.erase(buf.begin(), buf.begin() + idx);
        }
        if (static_cast<int>(buf.size()) < SBUS_FRAME_LEN) return false;

        if (buf[SBUS_FRAME_LEN - 1] != SBUS_FOOTER) {
            // 伪帧头，跳过 1 字节
            buf.erase(buf.begin());
            bad_count_.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        out.channels = decode_channels_simple(&buf[1]);
        out.status   = decode_flags(buf[SBUS_FRAME_LEN - 2]);
        out.valid    = (out.status == FailsafeStatus::OK);
        out.t_rx_s   = monotonic_seconds();

        buf.erase(buf.begin(), buf.begin() + SBUS_FRAME_LEN);
        good_count_.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    return false;
}

void SbusReader::read_loop_() {
    std::vector<uint8_t> buf;
    buf.reserve(4 * SBUS_FRAME_LEN);

    while (running_.load()) {
        if (serial_fd_ < 0) {
            if (!open_serial_()) {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(
                        static_cast<int>(reconnect_interval_s_ * 1000)));
                continue;
            }
        }

        uint8_t chunk[256];
        ssize_t n = ::read(serial_fd_, chunk, sizeof(chunk));
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            close_serial_();
            std::this_thread::sleep_for(
                std::chrono::milliseconds(
                    static_cast<int>(reconnect_interval_s_ * 1000)));
            continue;
        }
        if (n == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }

        if (invert_) {
            for (ssize_t i = 0; i < n; ++i) chunk[i] = ~chunk[i];
        }
        buf.insert(buf.end(), chunk, chunk + n);

        FrameSnapshot parsed{};
        bool got_any = false;
        while (try_parse_one_frame_(buf, parsed)) got_any = true;

        if (got_any) {
            std::lock_guard<std::mutex> lk(frame_mtx_);
            latest_ = parsed;
        }

        if (buf.size() > 4 * SBUS_FRAME_LEN) {
            buf.erase(buf.begin(), buf.end() - SBUS_FRAME_LEN);
        }
    }
}

}  // namespace sbus
}  // namespace legged
