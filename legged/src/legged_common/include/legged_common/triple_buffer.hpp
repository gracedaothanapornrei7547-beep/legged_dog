// =============================================================================
// 文件: triple_buffer.hpp
// 模块: legged_common
// 功能: 纯 C++17 无锁/无等待 (wait-free) SPSC 三缓冲交换器
// 说明: 1. 严格遵循 C++17 内存模型，无数据竞争、零动态内存分配、零 OS 锁依赖。
//       2. 生产者 publish() 与消费者 consume() 均仅执行一次原子 exchange，
//          适用于 500 Hz 实时线程与异步 MPC 工作线程之间的最新帧传递。
// =============================================================================

#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace legged {

template <typename T>
class TripleBuffer {
public:
    TripleBuffer() = default;

    // 仅在生产者与消费者均停止时调用
    void reset() {
        write_idx_ = 0;
        read_idx_  = 1;
        shared_state_.store(static_cast<uint8_t>(2u << 1), std::memory_order_relaxed);
    }

    // 生产者 (wait-free): 写入私有槽位并原子交换为最新已发布槽位
    void publish(const T& val) {
        slots_[write_idx_] = val;
        const uint8_t next_state = static_cast<uint8_t>((write_idx_ << 1) | 1u);
        const uint8_t prev_state = shared_state_.exchange(next_state, std::memory_order_acq_rel);
        write_idx_ = static_cast<uint8_t>(prev_state >> 1);
    }

    // 消费者 (wait-free): 若存在新帧则交换并拷贝到 out，返回 true；否则返回 false
    bool consume(T& out) {
        const uint8_t st = shared_state_.load(std::memory_order_relaxed);
        if ((st & 1u) == 0u) {
            return false;
        }
        const uint8_t next_state = static_cast<uint8_t>(read_idx_ << 1);
        const uint8_t prev_state = shared_state_.exchange(next_state, std::memory_order_acq_rel);
        read_idx_ = static_cast<uint8_t>(prev_state >> 1);
        out = slots_[read_idx_];
        return true;
    }

private:
    std::array<T, 3> slots_{};
    // 高位存共享槽索引 (0/1/2)，最低位存 dirty 标志 (1=有新数据)
    std::atomic<uint8_t> shared_state_{static_cast<uint8_t>(2u << 1)};
    uint8_t write_idx_{0};
    uint8_t read_idx_{1};
};

}  // namespace legged
