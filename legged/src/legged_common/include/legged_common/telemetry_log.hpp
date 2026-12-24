// =============================================================================
// 文件: telemetry_log.hpp
// 模块: legged_common
// 功能: 面向 500Hz 控制环的无锁帧同步二进制遥测记录器 (零格式化、零阻塞)
// 说明: 无锁 SPSC 环形缓冲解耦 RT 线程 (每帧 memcpy，满则丢弃计数) 与后台落盘线程；
//       head 仅生产者写、tail 仅消费者写，靠 release/acquire 保证数据可见性；
//       文件格式: TelemHeader (32 B) + N * TelemRecord (256 B)，须与离线遥测解析脚本同步。
// =============================================================================

#pragma once

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <thread>
#include <vector>

namespace legged {
namespace telem {

// ============================================================================
// 单帧遥测记录 (定长 POD，256 B)；字段顺序与类型必须与离线遥测解析脚本严格同步
// ============================================================================
struct TelemRecord {
    double  t;              // 运行时刻 (s)

    // ---- 状态估计 ----
    float   est_z;          // 世界系机身估计高度 pos_world.z (m)
    float   est_vz_world;   // 世界系垂向速度 vel_world.z (m/s)，用于监测下沉速率
    float   est_vx_body;    // 机身系前向速度 vel_body.x (m/s)
    float   est_vy_body;    // 机身系侧向速度 vel_body.y (m/s)
    float   est_roll;       // 机身横滚角 roll (rad)
    float   est_pitch;      // 机身俯仰角 pitch (rad)
    float   est_yaw;        // 机身偏航角 yaw (rad)

    // ---- 合力/力矩诊断 (机身 FLU 系) ----
    float   wrench_fz;      // 垂向总支撑力 (N)，用于诊断是否触顶或饱和
    float   wrench_mx;      // 横滚合力矩 (Nm)
    float   wrench_my;      // 俯仰合力矩 (Nm)
    float   wrench_mz;      // 偏航合力矩 (Nm)

    // ---- 单腿状态与力 (顺序: FL FR BL BR) ----
    float   support_w[4];   // 支撑权重 [0, 1]
    float   fbody_z[4];     // 每腿支撑反力 fz (机身系, N)
    float   confidence[4];  // 接触置信度 [0, 1]
    float   body_tgt_z[4];  // 期望足端高度 z (机身系, m)
    float   foot_meas_z[4]; // 实测足端高度 z (机身系, m)

    float   max_tau_ff;     // 4 腿前馈力矩 tau_ff 最大绝对值 (Nm)

    // ---- 状态标志位 ----
    uint8_t n_contacts;     // 有效接触腿数，0 表示处于换相无接触盲区
    uint8_t valid;          // 状态估计是否有效
    uint8_t phase;          // 控制阶段: 0=startup 1=trot 2=reset 3=stand
    uint8_t contact_bits;   // 接触掩码: bit0=FL bit1=FR bit2=BL bit3=BR

    // [v2] 4 路 CAN 总线实时状态 (FL FR BL BR)，用于定位总线降级时序
    //   0=ACTIVE 1=WARNING 2=PASSIVE 3=BUS-OFF 4=DOWN 5=UNKNOWN
    uint8_t bus_state[4];

    // [v3] 4 腿机身系足端速度模长 (m/s)，用于排查滑动检测误触发 (阈值 > 0.6 m/s)
    float foot_body_vel[4];     // 顺序 FL FR BL BR

    // [v4] 4 腿 × 3 电机前馈力矩指令 tau_ff (Nm)，腿序 FL FR BL BR，每腿 (tau3, tau1, tau2)
    float tau_leg[4][3];

    // [v5] 4 腿 × 3 电机实测回报力矩 (Nm)，顺序与 tau_leg 相同，可与指令配对诊断电机真实饱和值
    float tau_meas[4][3];
};
static_assert(sizeof(TelemRecord) == 256, "TelemRecord 必须保持 256B(v5)，修改字段须同步离线遥测解析脚本");

// 文件头 (32 B): magic + 版本号 + 单条记录字节数，供解析脚本校验兼容版本
struct TelemHeader {
    char     magic[4];      // 固定标识 "MTTL"
    uint32_t version;       // 格式版本，当前 5 (v5 新增 tau_meas)
    uint32_t record_size;   // sizeof(TelemRecord) = 256，供解析器按尺寸兼容老版本
    uint32_t rate_hz_x100;  // 控制频率 * 100，解析时除以 100 得 Hz
    double   t0_unix;       // 记录起始 UNIX 时间戳 (s)，用于对齐墙钟
    uint32_t _pad[2];       // 末尾对齐填充
};
static_assert(sizeof(TelemHeader) == 32, "TelemHeader 必须 32B");

// ============================================================================
// 记录器（header-only）
// ============================================================================
class TelemetryLogger {
public:
    // capacity_pow2 须为 2 的幂；默认 65536 * 256 B = 16 MB，可吸收盘 I/O 抖动
    explicit TelemetryLogger(const std::string& path,
                             double rate_hz = 500.0,
                             size_t capacity_pow2 = (1u << 16))
        : cap_(capacity_pow2), mask_(capacity_pow2 - 1), buf_(capacity_pow2) {

        fp_ = std::fopen(path.c_str(), "wb");
        if (!fp_) return;
        // 开启 1 MB 全缓冲，降低系统 write 调用频率
        std::setvbuf(fp_, nullptr, _IOFBF, 1u << 20);

        TelemHeader h{};
        std::memcpy(h.magic, "MTTL", 4);
        h.version     = 5;  // v5 新增 tau_meas[4][3]，单条记录从 208 B 扩至 256 B
        h.record_size = sizeof(TelemRecord);
        h.rate_hz_x100 = static_cast<uint32_t>(rate_hz * 100.0 + 0.5);
        h.t0_unix     = static_cast<double>(std::time(nullptr));
        std::fwrite(&h, sizeof(h), 1, fp_);

        running_.store(true);
        writer_ = std::thread([this] { writer_loop(); });
    }

    ~TelemetryLogger() { stop(); }

    bool ok() const { return fp_ != nullptr; }

    // 生产者接口 (RT 线程每帧调用): 非阻塞拷贝入队，缓冲满则直接丢弃并累加计数
    inline void push(const TelemRecord& r) {
        const uint64_t h = head_.load(std::memory_order_relaxed);
        const uint64_t t = tail_.load(std::memory_order_acquire);
        if (h - t >= cap_) {                      // 环形缓冲已满，优先保实时性不等待
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        buf_[h & mask_] = r;
        head_.store(h + 1, std::memory_order_release);
    }

    // 停止后台落盘线程: 清运行标志 -> 等待写完剩余帧并 join -> flush -> close (幂等)
    void stop() {
        if (!running_.exchange(false)) {
            if (writer_.joinable()) writer_.join();
            return;
        }
        if (writer_.joinable()) writer_.join();
        if (fp_) { std::fflush(fp_); std::fclose(fp_); fp_ = nullptr; }
    }

    uint64_t written() const { return written_.load(std::memory_order_relaxed); }
    uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

private:
    void writer_loop() {
        // 运行中或缓冲区尚有未落盘数据时持续排空
        while (running_.load(std::memory_order_relaxed) ||
               head_.load(std::memory_order_acquire) != tail_.load(std::memory_order_relaxed)) {

            const uint64_t h = head_.load(std::memory_order_acquire);
            uint64_t t       = tail_.load(std::memory_order_relaxed);
            if (t == h) {                          // 缓冲为空，休眠 2 ms 避开空转
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            // 分段批量落盘: 遇到环形回绕时拆成至多两段连续内存 fwrite
            while (t < h) {
                const size_t idx       = static_cast<size_t>(t & mask_);
                const uint64_t to_end   = cap_ - idx;            // 距数组末尾的连续槽数
                const uint64_t avail     = h - t;
                const size_t n          = static_cast<size_t>(avail < to_end ? avail : to_end);
                if (fp_) std::fwrite(&buf_[idx], sizeof(TelemRecord), n, fp_);
                written_.fetch_add(n, std::memory_order_relaxed);
                t += n;
            }
            tail_.store(t, std::memory_order_release);
        }
        if (fp_) std::fflush(fp_);
    }

    std::FILE*  fp_ = nullptr;
    const size_t cap_;
    const size_t mask_;
    std::vector<TelemRecord> buf_;

    std::atomic<uint64_t> head_{0};     // 生产者独占写入游标
    std::atomic<uint64_t> tail_{0};     // 消费者独占写入游标
    std::atomic<uint64_t> written_{0};
    std::atomic<uint64_t> dropped_{0};
    std::atomic<bool>     running_{false};
    std::thread           writer_;
};

}  // namespace telem
}  // namespace legged
