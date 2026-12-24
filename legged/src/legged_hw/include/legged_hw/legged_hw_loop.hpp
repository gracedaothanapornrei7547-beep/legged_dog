// =============================================================================
// 文件: legged_hw_loop.hpp
// 模块: legged_hw
// 功能: PREEMPT_RT 实时调度主循环声明，默认以 500 Hz 驱动读-算-写闭环。
// 说明: 1. 通过 mlockall + SCHED_FIFO + CPU 亲和性隔离控制主线程，降低调度抖动。
//       2. 基于 CLOCK_MONOTONIC 绝对时间休眠 (TIMER_ABSTIME)，避免周期累积漂移。
//       3. 硬件支持分片写入时，在 0 / dt/3 / 2*dt/3 时刻依次下发 Slot 0(th3)/1(th1)/2(th2)。
// =============================================================================

#pragma once

#include <atomic>
#include <cstdint>
#include <ctime>

#include "legged_common/controller_base.hpp"
#include "legged_hw/legged_hw.hpp"

namespace legged {

struct HWLoopConfig {
    double rate_hz       = 500.0;
    int    rt_priority   = 80;
    int    cpu_affinity  = 3;
    bool   enable_rt     = true;
};

struct HWLoopStats {
    std::uint64_t frames      = 0;
    double        comp_sum_ms = 0.0;
    double        comp_max_ms = 0.0;
    std::uint64_t comp_over_1 = 0;
    std::uint64_t comp_over_2 = 0;
};

class LeggedHWLoop {
public:
    LeggedHWLoop(LeggedHW& hw,
                 ControllerBase& controller,
                 std::atomic<bool>& stop_flag,
                 const HWLoopConfig& cfg = {});

    void run();
    const HWLoopStats& stats() const { return stats_; }

private:
    static void setup_realtime(int prio);
    static void setup_affinity(int cpu_core);

    LeggedHW&          hw_;
    ControllerBase&    controller_;
    std::atomic<bool>& stop_flag_;
    HWLoopConfig       cfg_;
    HWLoopStats        stats_{};
};

}  // namespace legged
