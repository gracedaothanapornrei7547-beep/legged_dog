// =============================================================================
// 文件: legged_hw_loop.cpp
// 模块: legged_hw
// 功能: 实现 PREEMPT_RT 实时主循环，负责线程实时化、节拍休眠与 3-Slot 分片发包。
// 说明: 1. 控制主线程默认申请 SCHED_FIFO(80)、mlockall 并绑定 CPU3（避开 CAN 接收线程）。
//       2. 主循环使用 CLOCK_MONOTONIC + TIMER_ABSTIME 绝对定时，统计每拍计算耗时超限次数。
//       3. 支持分片写入时，一拍内依次发送 Slot 0/1/2 并各间隔 dt/3，平摊 CAN 瞬态峰值。
// =============================================================================

#include "legged_hw/legged_hw_loop.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>

#include <sched.h>
#include <sys/mman.h>
#include <time.h>

namespace legged {

namespace {

inline void add_ns(timespec& ts, long ns) {
    ts.tv_nsec += ns;
    while (ts.tv_nsec >= 1'000'000'000L) {
        ts.tv_sec += 1;
        ts.tv_nsec -= 1'000'000'000L;
    }
}

inline void sleep_until(const timespec& ts) {
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr);
}

inline double diff_s(const timespec& now, const timespec& start) {
    return static_cast<double>(now.tv_sec - start.tv_sec)
         + static_cast<double>(now.tv_nsec - start.tv_nsec) * 1e-9;
}

}  // namespace

LeggedHWLoop::LeggedHWLoop(LeggedHW& hw,
                           ControllerBase& controller,
                           std::atomic<bool>& stop_flag,
                           const HWLoopConfig& cfg)
    : hw_(hw), controller_(controller), stop_flag_(stop_flag), cfg_(cfg) {}

void LeggedHWLoop::setup_realtime(int prio) {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        std::fprintf(stderr, "[rt] mlockall 失败: %s (继续运行)\n", std::strerror(errno));
    }
    struct sched_param sp{};
    sp.sched_priority = prio;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
        std::fprintf(stderr, "[rt] SCHED_FIFO 设置失败: %s (降级为普通调度)\n", std::strerror(errno));
        return;
    }
    std::printf("[rt] SCHED_FIFO (prio=%d) + mlockall 已生效\n", prio);
}

void LeggedHWLoop::setup_affinity(int cpu_core) {
    cpu_set_t cs;
    CPU_ZERO(&cs);
    CPU_SET(cpu_core, &cs);
    if (sched_setaffinity(0, sizeof(cs), &cs) != 0) {
        std::fprintf(stderr, "[rt] CPU 亲和性绑定失败: %s (继续运行)\n", std::strerror(errno));
        return;
    }
    std::printf("[rt] 控制主线程已绑定 CPU%d\n", cpu_core);
}

void LeggedHWLoop::run() {
    if (cfg_.enable_rt) {
        setup_realtime(cfg_.rt_priority);
        setup_affinity(cfg_.cpu_affinity);
    }

    const double rate = std::max(10.0, cfg_.rate_hz);
    const double dt_s = 1.0 / rate;
    const long   dt_ns = static_cast<long>(1e9 / rate);
    const long   step_ns = dt_ns / 3;

    timespec t_start{}, next_tick{};
    clock_gettime(CLOCK_MONOTONIC, &t_start);
    next_tick = t_start;

    controller_.starting(0.0);

    while (!stop_flag_.load()) {
        timespec t_now{};
        clock_gettime(CLOCK_MONOTONIC, &t_now);
        const double t_rel = diff_s(t_now, t_start);

        hw_.read(t_rel, dt_s);
        controller_.update(t_rel, dt_s);

        // 统计从本拍起点到控制器 update 完成的计算耗时，用于监控是否挤占分片窗口
        timespec t_comp{};
        clock_gettime(CLOCK_MONOTONIC, &t_comp);
        const double c_ms = diff_s(t_comp, next_tick) * 1e3;
        stats_.comp_sum_ms += c_ms;
        stats_.comp_max_ms = std::max(stats_.comp_max_ms, c_ms);
        if (c_ms > step_ns * 1e-6)       ++stats_.comp_over_1;
        if (c_ms > 2.0 * step_ns * 1e-6) ++stats_.comp_over_2;

        if (hw_.supports_slotted_write()) {
            timespec sub = next_tick;
            hw_.write_slot(0);
            add_ns(sub, step_ns);
            sleep_until(sub);

            hw_.write_slot(1);
            add_ns(sub, step_ns);
            sleep_until(sub);

            hw_.write_slot(2);
        } else {
            hw_.write(t_rel, dt_s);
        }

        ++stats_.frames;
        add_ns(next_tick, dt_ns);
        sleep_until(next_tick);
    }

    controller_.stopping();

    if (stats_.frames > 0) {
        std::printf("[rt] 循环统计: frames=%llu mean=%.3fms max=%.3fms over_slot=%llu over_2slot=%llu\n",
                    static_cast<unsigned long long>(stats_.frames),
                    stats_.comp_sum_ms / static_cast<double>(stats_.frames),
                    stats_.comp_max_ms,
                    static_cast<unsigned long long>(stats_.comp_over_1),
                    static_cast<unsigned long long>(stats_.comp_over_2));
    }
}

}  // namespace legged
