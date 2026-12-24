// =============================================================================
// 文件: sbus_reader.hpp
// 模块: legged_hw/driver
// 功能: SBUS 遥控接收器驱动声明，支持后台串口读帧、端口自动探测与失控状态检测。
// 说明: 1. 串口参数 100000 baud、8E2、可选反相；每帧 25 字节（0x0F 头 + 22B 载荷 + 标志 + 0x00 尾）。
//       2. 后台线程循环读帧与断线重连，frame_mtx_ 保护最新帧快照，主控环通过 snapshot() 读取。
//       3. 高层遥控通道到运动指令的映射位于 legged_controllers/command/sbus_command.hpp。
// =============================================================================

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "legged_common/types.hpp"

namespace legged {
namespace sbus {

using legged::SBUS_FRAME_LEN;
using legged::SBUS_HEADER;
using legged::SBUS_FOOTER;
using legged::SBUS_NUM_CHANNELS;
using legged::SBUS_MIN;
using legged::SBUS_MAX;
using legged::SBUS_CENTER;
using legged::FailsafeStatus;
using FrameSnapshot = legged::SbusFrame;

// 自动扫描 /dev/ttyUSB*,找出第一个能输出合法 SBUS 帧的端口。
// 同时尝试 invert=false 和 invert=true 两种极性,命中后写入 *out_invert。
// 找到返回端口路径(如 "/dev/ttyUSB1");全部失败返回空字符串。
// per_port_timeout_ms 是每个候选端口的最长嗅探时间(双极性平分)。
std::string find_sbus_port(bool* out_invert = nullptr,
                           int per_port_timeout_ms = 400);

class SbusReader {
public:
    // port = "auto" 或 "" → 启动时调 find_sbus_port() 自动扫描;每次断开重连也会重扫,
    //                       USB 拔插换 ttyUSB 号也能自适应。
    explicit SbusReader(const std::string& port = "auto",
                        bool invert = true,
                        double reconnect_interval_s = 3.0);
    ~SbusReader();

    SbusReader(const SbusReader&) = delete;
    SbusReader& operator=(const SbusReader&) = delete;

    // 启动后台线程；返回 true 表示线程已启动（串口打开失败也算"已启动"，
    // 后台会循环重试）
    bool start();
    void stop();

    // 主控环每拍调；返回当前帧快照（如果从来没收到过，返回 valid=false）
    FrameSnapshot snapshot() const;

    uint64_t good_count() const { return good_count_.load(); }
    uint64_t bad_count()  const { return bad_count_.load(); }

private:
    // 后台主循环：打开串口 + 批量 read + 滑动缓冲解析
    void read_loop_();
    bool open_serial_();
    void close_serial_();

    // 缓冲区中尝试找一帧（消费首帧后返回 true）
    bool try_parse_one_frame_(std::vector<uint8_t>& buf, FrameSnapshot& out);

    std::string port_;
    bool        invert_;
    double      reconnect_interval_s_;
    bool        auto_detect_ = false;   // port_ == "auto"/"" 时为 true,open_serial_ 走扫描分支

    int                serial_fd_ = -1;
    std::atomic<bool>  running_{false};
    std::thread        thread_;

    mutable std::mutex frame_mtx_;
    FrameSnapshot      latest_;   // valid 仅在第一帧成功后置 true

    std::atomic<uint64_t> good_count_{0};
    std::atomic<uint64_t> bad_count_{0};
};

}  // namespace sbus
}  // namespace legged
