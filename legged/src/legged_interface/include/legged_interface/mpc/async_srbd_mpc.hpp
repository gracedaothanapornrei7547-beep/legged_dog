// =============================================================================
// 文件: async_srbd_mpc.hpp
// 模块: legged_interface/mpc
// 功能: 基于无等待 TripleBuffer 的异步 SRBD-MPC 工作线程封装
// 说明: 1. 500 Hz 实时线程仅执行 O(1) submit()/try_get_latest()，零互斥锁、零阻塞。
//       2. 以原子代号 reset_epoch_ 隔离跨复位/切换状态的陈旧 QP 解。
//       3. 内置 C++17 无锁原子统计 (solve_count/mean_us/max_us/last_us/fail_count)。
// =============================================================================

#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>

#include "legged_common/triple_buffer.hpp"
#include "legged_interface/mpc/srbd_mpc.hpp"

namespace legged {
namespace planning {

struct AsyncMpcStats {
    uint64_t solve_count = 0;
    uint64_t fail_count  = 0;
    double   mean_us     = 0.0;
    double   max_us      = 0.0;
    double   last_us     = 0.0;
};

class AsyncSrbdMpc {
public:
    explicit AsyncSrbdMpc(const SrbdMpcConfig& cfg = {}) : mpc_(cfg) {}
    ~AsyncSrbdMpc() { stop(); }

    AsyncSrbdMpc(const AsyncSrbdMpc&) = delete;
    AsyncSrbdMpc& operator=(const AsyncSrbdMpc&) = delete;

    void start() {
        if (running_.load(std::memory_order_acquire)) {
            return;
        }
        if (worker_.joinable()) {
            worker_.join();
        }
        running_.store(true, std::memory_order_release);
        worker_ = std::thread([this] { worker_loop(); });
    }

    void stop() {
        running_.store(false, std::memory_order_release);
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    void set_config(const SrbdMpcConfig& cfg) {
        const bool was_running = running_.load(std::memory_order_acquire);
        stop();
        mpc_.set_config(cfg);
        if (was_running) {
            start();
        }
    }

    // 非阻塞请求复位：递增代号，使在途/已缓冲旧解立即失效并在工作线程清空热启动
    void request_reset() {
        reset_epoch_.fetch_add(1, std::memory_order_acq_rel);
    }

    void reset_stats() {
        solve_count_.store(0, std::memory_order_relaxed);
        fail_count_.store(0, std::memory_order_relaxed);
        sum_ns_.store(0, std::memory_order_relaxed);
        max_ns_.store(0, std::memory_order_relaxed);
        last_ns_.store(0, std::memory_order_relaxed);
    }

    // 实时线程调用 (wait-free): 提交最新 MPC 输入快照
    void submit(const SrbdMpcInput& inp) {
        Request req{};
        req.input = inp;
        req.epoch = reset_epoch_.load(std::memory_order_acquire);
        req_buf_.publish(req);
    }

    // 实时线程调用 (wait-free): 若存在当前代号下的新解则输出并返回 true
    bool try_get_latest(SrbdMpcOutput& out, double* solve_us = nullptr) {
        Response res{};
        if (!res_buf_.consume(res)) {
            return false;
        }
        if (res.epoch != reset_epoch_.load(std::memory_order_acquire)) {
            return false;
        }
        out = res.output;
        if (solve_us) {
            *solve_us = res.solve_us;
        }
        return true;
    }

    AsyncMpcStats stats() const {
        AsyncMpcStats s{};
        s.solve_count = solve_count_.load(std::memory_order_relaxed);
        s.fail_count  = fail_count_.load(std::memory_order_relaxed);
        const uint64_t sum_ns  = sum_ns_.load(std::memory_order_relaxed);
        const uint64_t max_ns  = max_ns_.load(std::memory_order_relaxed);
        const uint64_t last_ns = last_ns_.load(std::memory_order_relaxed);
        s.mean_us = (s.solve_count > 0)
            ? (static_cast<double>(sum_ns) * 1e-3 / static_cast<double>(s.solve_count))
            : 0.0;
        s.max_us  = static_cast<double>(max_ns) * 1e-3;
        s.last_us = static_cast<double>(last_ns) * 1e-3;
        return s;
    }

private:
    struct Request {
        SrbdMpcInput input{};
        uint64_t     epoch = 0;
    };

    struct Response {
        SrbdMpcOutput output{};
        uint64_t      epoch    = 0;
        double        solve_us = 0.0;
    };

    void update_max_ns(uint64_t ns) {
        uint64_t cur = max_ns_.load(std::memory_order_relaxed);
        while (ns > cur && !max_ns_.compare_exchange_weak(cur, ns, std::memory_order_relaxed)) {
        }
    }

    void worker_loop() {
        uint64_t last_worker_epoch = 0;
        Request req{};
        while (running_.load(std::memory_order_acquire)) {
            if (!req_buf_.consume(req)) {
                std::this_thread::sleep_for(std::chrono::microseconds(300));
                continue;
            }
            const uint64_t cur_epoch = reset_epoch_.load(std::memory_order_acquire);
            if (req.epoch != cur_epoch) {
                continue;
            }
            if (req.epoch != last_worker_epoch) {
                mpc_.reset();
                last_worker_epoch = req.epoch;
            }

            const auto t0 = std::chrono::steady_clock::now();
            const SrbdMpcOutput out = mpc_.solve(req.input);
            const auto ns = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - t0).count());

            solve_count_.fetch_add(1, std::memory_order_relaxed);
            sum_ns_.fetch_add(ns, std::memory_order_relaxed);
            last_ns_.store(ns, std::memory_order_relaxed);
            update_max_ns(ns);
            if (!out.success) {
                fail_count_.fetch_add(1, std::memory_order_relaxed);
            }

            if (req.epoch == reset_epoch_.load(std::memory_order_acquire)) {
                Response res{};
                res.output   = out;
                res.epoch    = req.epoch;
                res.solve_us = static_cast<double>(ns) * 1e-3;
                res_buf_.publish(res);
            }
        }
    }

    SrbdMpc                mpc_{};
    TripleBuffer<Request>  req_buf_{};
    TripleBuffer<Response> res_buf_{};
    std::thread            worker_{};
    std::atomic<bool>      running_{false};
    std::atomic<uint64_t>  reset_epoch_{1};

    std::atomic<uint64_t> solve_count_{0};
    std::atomic<uint64_t> fail_count_{0};
    std::atomic<uint64_t> sum_ns_{0};
    std::atomic<uint64_t> max_ns_{0};
    std::atomic<uint64_t> last_ns_{0};
};

}  // namespace planning
}  // namespace legged
