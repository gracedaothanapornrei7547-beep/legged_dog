// =============================================================================
// 文件: qp_benchmark_main.cpp
// 模块: legged_controllers
// 功能: ADMM QP 与 500 Hz 实时环路严谨基准测试工具
// 说明: 1. 先校验 SRBD-MPC 稠密参考版与块对角优化版的数值等价性 (< 1e-8 N)。
//       2. 分别测量冷启动、稳态微扰热启动、步态换相突变下的 Mean/P50/P95/P99/Max 与迭代步数。
//       3. 在真实 500 Hz 节拍下对比同步 MPC 与异步 TripleBuffer MPC 的单拍最坏耗时与超窗计数。
//       用法: ros2 run legged_controllers qp_benchmark
// =============================================================================

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <thread>
#include <vector>

#include <Eigen/Core>

#include "legged_controllers/controller_config.hpp"
#include "legged_estimation/linear_kalman_filter.hpp"
#include "legged_interface/legged_interface.hpp"
#include "legged_interface/mpc/async_srbd_mpc.hpp"
#include "legged_wbc/weighted_wbc.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

struct BenchStats {
    double mean_us    = 0.0;
    double p50_us     = 0.0;
    double p95_us     = 0.0;
    double p99_us     = 0.0;
    double max_us     = 0.0;
    double avg_iter   = 0.0;
    int    max_iter   = 0;
    double solved_pct = 0.0;
};

double percentile(const std::vector<double>& sorted, double q) {
    if (sorted.empty()) return 0.0;
    const double idx_d = std::ceil(q * static_cast<double>(sorted.size())) - 1.0;
    const auto idx = static_cast<size_t>(
        std::clamp(idx_d, 0.0, static_cast<double>(sorted.size() - 1)));
    return sorted[idx];
}

BenchStats summarize(const std::vector<double>& times_us,
                     const std::vector<int>& iters = {},
                     int solved_count = -1) {
    BenchStats s{};
    if (times_us.empty()) return s;
    std::vector<double> sorted = times_us;
    std::sort(sorted.begin(), sorted.end());
    s.mean_us = std::accumulate(sorted.begin(), sorted.end(), 0.0)
              / static_cast<double>(sorted.size());
    s.p50_us = percentile(sorted, 0.50);
    s.p95_us = percentile(sorted, 0.95);
    s.p99_us = percentile(sorted, 0.99);
    s.max_us = sorted.back();
    if (!iters.empty()) {
        s.avg_iter = std::accumulate(iters.begin(), iters.end(), 0.0)
                   / static_cast<double>(iters.size());
        s.max_iter = *std::max_element(iters.begin(), iters.end());
    }
    if (solved_count >= 0) {
        s.solved_pct = 100.0 * static_cast<double>(solved_count)
                     / static_cast<double>(times_us.size());
    }
    return s;
}

void print_qp_row(const char* label, const BenchStats& s) {
    std::printf("%-30s | %7.1f | %7.1f | %7.1f | %7.1f | %7.1f | %5.1f / %3d | %5.1f%%\n",
                label, s.mean_us, s.p50_us, s.p95_us, s.p99_us, s.max_us,
                s.avg_iter, s.max_iter, s.solved_pct);
}

void print_loop_row(const char* label, const BenchStats& s, int over_slot, int over_period, int n) {
    std::printf("%-26s | %7.1f | %7.1f | %7.1f | %7.1f | %4d/%-3d | %4d/%-3d\n",
                label, s.mean_us, s.p95_us, s.p99_us, s.max_us,
                over_slot, n, over_period, n);
}

}  // namespace

int main() {
    using namespace legged;
    using Clock = std::chrono::steady_clock;

    LeggedInterface iface{};
    const auto& kin  = iface.kinematics();
    const auto& cals = iface.calibrations();

    std::array<Eigen::Vector3d, N_LEGS> q_stand{};
    std::array<Eigen::Vector3d, N_LEGS> dq_zero{};
    for (int i = 0; i < N_LEGS; ++i) {
        const Eigen::Vector3d sc(0.0, cals[i]->stand_y_body, -0.23);
        const Eigen::Vector3d loc = cals[i]->body_to_local(sc);
        auto ik = kin.inverse_kinematics(loc.x(), loc.y(), loc.z());
        q_stand[i] = ik ? *ik : Eigen::Vector3d(0.0, 0.7, 2.2);
        dq_zero[i].setZero();
    }

    const Eigen::Vector3d p_b0(0.0, 0.0, 0.23);
    const Eigen::Vector4d q_wb0(1.0, 0.0, 0.0, 0.0);
    const Eigen::Matrix3d R_wb0 = Eigen::Matrix3d::Identity();
    dynamics::ReducedDynamicsState rstate0{};
    iface.reduced_dynamics().compute(kin, cals, p_b0, q_wb0, Eigen::Vector3d::Zero(),
                                     Eigen::Vector3d::Zero(), q_stand, dq_zero, rstate0);

    std::printf("==================================================================================\n");
    std::printf("  legged_dog ADMM QP & 500 Hz Real-Time Loop Benchmark\n");
    std::printf("==================================================================================\n");

    // ------------------------------------------------------------------
    // 1. Correctness Gate: Dense vs Block-Diagonal Toeplitz SRBD-MPC
    // ------------------------------------------------------------------
    auto mpc_cfg = iface.srbd_mpc().config();
    double max_equiv_diff = 0.0;
    bool equiv_ok = true;
    {
        planning::SrbdMpc mpc_d(mpc_cfg);
        planning::SrbdMpc mpc_b(mpc_cfg);
        const double phases[4] = {0.0, 0.1, 0.2, 0.3};
        for (double ph : phases) {
            mpc_d.reset();
            mpc_b.reset();
            planning::SrbdMpcInput minp{};
            minp.rpy           = Eigen::Vector3d(0.03, -0.02, 0.15);
            minp.pos_world     = p_b0;
            minp.vel_world     = Eigen::Vector3d(0.25, -0.04, 0.01);
            minp.z_des         = 0.23;
            minp.vel_des_world = Eigen::Vector3d(0.40, 0.05, 0.0);
            minp.yaw_rate_des  = 0.2;
            for (int i = 0; i < N_LEGS; ++i) {
                minp.foot_rel_world[i] = rstate0.p_foot_world[i] - p_b0;
            }
            minp.contact_table = planning::SrbdMpc::build_gait_contact_table(
                ph, 0.40, 0.60, {0.5, 0.0, 0.0, 0.5}, mpc_cfg.dt_mpc, false);

            const auto od = mpc_d.solve_dense(minp);
            const auto ob = mpc_b.solve(minp);
            if (!od.success || !ob.success) {
                equiv_ok = false;
                continue;
            }
            for (int i = 0; i < N_LEGS; ++i) {
                max_equiv_diff = std::max(
                    max_equiv_diff, (od.f_ref_world[i] - ob.f_ref_world[i]).cwiseAbs().maxCoeff());
            }
        }
        equiv_ok = equiv_ok && (max_equiv_diff < 1e-8);
        std::printf("\n[Gate] Dense vs Block-Diag SRBD-MPC (4 phases): max_diff = %.3e N -> %s\n",
                    max_equiv_diff, equiv_ok ? "PASS" : "FAIL");
        if (!equiv_ok) {
            return 1;
        }
    }

    // Helper: build perturbed WBC dynamics state & task
    auto build_wbc_case = [&](int step, int mode,
                              dynamics::ReducedDynamicsState& rstate,
                              Eigen::Matrix3d& R_wb,
                              std::array<Eigen::Vector3d, N_LEGS>& q_cur,
                              std::array<Eigen::Vector3d, N_LEGS>& dq_cur,
                              wbc::WbcTask& task) {
        const double t = static_cast<double>(step) * 0.002;
        const double roll  = 0.03 * std::sin(2.0 * kPi * 1.3 * t);
        const double pitch = 0.02 * std::cos(2.0 * kPi * 1.1 * t);
        const Eigen::Vector4d quat = estimator::LinearKalmanFilter::euler_to_quat(roll, pitch, 0.1 * t);
        R_wb = estimator::LinearKalmanFilter::quat_to_rotation(quat);
        const Eigen::Vector3d pos(0.35 * t, 0.02 * std::sin(3.0 * t), 0.23 + 0.008 * std::sin(5.0 * t));
        const Eigen::Vector3d vel(0.35 + 0.05 * std::cos(4.0 * t), 0.02 * std::cos(3.0 * t), 0.04 * std::cos(5.0 * t));
        const Eigen::Vector3d omega(0.15 * std::cos(2.0 * kPi * 1.3 * t), -0.1 * std::sin(2.0 * kPi * 1.1 * t), 0.1);
        for (int i = 0; i < N_LEGS; ++i) {
            const double d = 0.04 * std::sin(2.0 * kPi * 2.5 * t + i * 0.7);
            q_cur[i]  = q_stand[i] + Eigen::Vector3d(0.0, d, -0.5 * d);
            dq_cur[i] = Eigen::Vector3d(0.0, 0.4 * std::cos(2.0 * kPi * 2.5 * t + i * 0.7), 0.0);
        }
        iface.reduced_dynamics().compute(kin, cals, pos, quat, vel, omega, q_cur, dq_cur, rstate);

        task = wbc::WbcTask{};
        const double mg = rstate.total_mass * 9.81;
        if (mode == 0) {
            task.support_weight = {1.0, 1.0, 1.0, 1.0};
            for (int i = 0; i < N_LEGS; ++i) {
                task.f_ref_world[i] = Eigen::Vector3d(0.0, 0.0, mg * 0.25);
            }
        } else if (mode == 1) {
            task.support_weight = {1.0, 0.0, 0.0, 1.0};
            task.f_ref_world[0] = Eigen::Vector3d(2.0 * std::sin(t), 0.0, mg * 0.50);
            task.f_ref_world[3] = Eigen::Vector3d(2.0 * std::cos(t), 0.0, mg * 0.50);
            task.a_swing_des_world[1] = Eigen::Vector3d(0.5, 0.0, 2.0 + 0.5 * std::sin(10.0 * t));
            task.a_swing_des_world[2] = Eigen::Vector3d(0.5, 0.0, 2.0 + 0.5 * std::cos(10.0 * t));
        } else {
            task.support_weight = {0.0, 1.0, 1.0, 0.0};
            task.f_ref_world[1] = Eigen::Vector3d(2.0 * std::sin(t), 0.0, mg * 0.50);
            task.f_ref_world[2] = Eigen::Vector3d(2.0 * std::cos(t), 0.0, mg * 0.50);
            task.a_swing_des_world[0] = Eigen::Vector3d(0.5, 0.0, 2.0 + 0.5 * std::sin(10.0 * t));
            task.a_swing_des_world[3] = Eigen::Vector3d(0.5, 0.0, 2.0 + 0.5 * std::cos(10.0 * t));
        }
        task.alpha_body_des_world = R_wb * Eigen::Vector3d(-12.0 * roll, -12.0 * pitch, 0.0);
        task.a_body_des_world = Eigen::Vector3d(0.2 * std::sin(3.0 * t), 0.0, 1.0 * (0.23 - pos.z()));
    };

    std::printf("\n%-30s | %7s | %7s | %7s | %7s | %7s | %11s | %6s\n",
                "Scenario", "Mean", "P50", "P95", "P99", "Max", "Iter Avg/Mx", "Solved");
    std::printf("------------------------------------------------------------------------------------------\n");

    // ------------------------------------------------------------------
    // 2. WeightedWbc 30x38 (200 trials each)
    // ------------------------------------------------------------------
    constexpr int kWbcTrials = 200;
    {
        wbc::WeightedWbc wbc{};
        dynamics::ReducedDynamicsState rs{};
        Eigen::Matrix3d R{};
        std::array<Eigen::Vector3d, N_LEGS> qc{}, dqc{};
        wbc::WbcTask task{};

        // 2a. Cold start
        std::vector<double> t_us; t_us.reserve(kWbcTrials);
        std::vector<int> iters; iters.reserve(kWbcTrials);
        int solved = 0;
        for (int k = 0; k < kWbcTrials; ++k) {
            build_wbc_case(k, 1, rs, R, qc, dqc, task);
            wbc.reset();
            const auto t0 = Clock::now();
            const auto out = wbc.update(rs, R, qc, dqc, task, 0.002);
            t_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
            iters.push_back(out.qp_status.iterations);
            if (out.success) ++solved;
        }
        print_qp_row("WBC 30x38 Cold Start", summarize(t_us, iters, solved));

        // 2b. Steady tracking warm start
        t_us.clear(); iters.clear(); solved = 0;
        wbc.reset();
        build_wbc_case(0, 1, rs, R, qc, dqc, task);
        (void)wbc.update(rs, R, qc, dqc, task, 0.002);
        for (int k = 1; k <= kWbcTrials; ++k) {
            build_wbc_case(k, 1, rs, R, qc, dqc, task);
            const auto t0 = Clock::now();
            const auto out = wbc.update(rs, R, qc, dqc, task, 0.002);
            t_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
            iters.push_back(out.qp_status.iterations);
            if (out.success) ++solved;
        }
        print_qp_row("WBC 30x38 Warm (steady)", summarize(t_us, iters, solved));

        // 2c. Contact phase switch warm start
        t_us.clear(); iters.clear(); solved = 0;
        wbc.reset();
        const int modes[3] = {0, 1, 2};
        for (int k = 0; k < kWbcTrials; ++k) {
            build_wbc_case(k, modes[(k / 10) % 3], rs, R, qc, dqc, task);
            const auto t0 = Clock::now();
            const auto out = wbc.update(rs, R, qc, dqc, task, 0.002);
            t_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
            iters.push_back(out.qp_status.iterations);
            if (out.success) ++solved;
        }
        print_qp_row("WBC 30x38 Warm (phase switch)", summarize(t_us, iters, solved));
    }

    // ------------------------------------------------------------------
    // 3. SRBD-MPC 96x160 (100 trials each)
    // ------------------------------------------------------------------
    constexpr int kMpcTrials = 100;
    auto build_mpc_inp = [&](int k, double t_phase, const Eigen::Vector3d& v_des) {
        planning::SrbdMpcInput minp{};
        const double t = static_cast<double>(k) * 0.024;
        minp.rpy           = Eigen::Vector3d(0.02 * std::sin(2.0 * t), -0.02 * std::cos(1.7 * t), 0.1 * t);
        minp.pos_world     = Eigen::Vector3d(0.35 * t, 0.02 * std::sin(t), 0.23 + 0.006 * std::sin(4.0 * t));
        minp.omega_world   = Eigen::Vector3d(0.08 * std::cos(2.0 * t), 0.06 * std::sin(1.7 * t), 0.1);
        minp.vel_world     = Eigen::Vector3d(0.32 + 0.04 * std::sin(3.0 * t), 0.03 * std::cos(2.0 * t), 0.01 * std::cos(4.0 * t));
        minp.z_des         = 0.23;
        minp.vel_des_world = v_des;
        for (int i = 0; i < N_LEGS; ++i) {
            minp.foot_rel_world[i] = rstate0.p_foot_world[i] - p_b0;
        }
        minp.contact_table = planning::SrbdMpc::build_gait_contact_table(
            t_phase, 0.40, 0.60, {0.5, 0.0, 0.0, 0.5}, mpc_cfg.dt_mpc, false);
        return minp;
    };

    double mpc_dense_cold_mean = 0.0, mpc_opt_cold_mean = 0.0;
    double mpc_dense_warm_mean = 0.0, mpc_opt_warm_mean = 0.0;
    {
        planning::SrbdMpc mpc_d(mpc_cfg);
        planning::SrbdMpc mpc_b(mpc_cfg);
        const Eigen::Vector3d v_steady(0.35, 0.0, 0.0);

        auto run_mpc = [&](const char* label, planning::SrbdMpc& mpc, bool use_dense, bool cold, bool jump) {
            std::vector<double> t_us; t_us.reserve(kMpcTrials);
            std::vector<int> iters; iters.reserve(kMpcTrials);
            int solved = 0;
            mpc.reset();
            if (!cold) {
                const auto warm_inp = build_mpc_inp(0, 0.0, v_steady);
                (void)(use_dense ? mpc.solve_dense(warm_inp) : mpc.solve(warm_inp));
            }
            const Eigen::Vector3d v_steps[3] = {
                {0.50, 0.00, 0.0}, {0.00, 0.30, 0.0}, {-0.40, 0.00, 0.0}
            };
            for (int k = 1; k <= kMpcTrials; ++k) {
                if (cold) mpc.reset();
                const double t_ph = jump ? (k * 0.05) : (k * 0.024);
                const auto v_des = jump ? v_steps[k % 3] : v_steady;
                const auto minp = build_mpc_inp(k, t_ph, v_des);
                const auto t0 = Clock::now();
                const auto out = use_dense ? mpc.solve_dense(minp) : mpc.solve(minp);
                t_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
                iters.push_back(out.qp_status.iterations);
                if (out.success) ++solved;
            }
            const auto st = summarize(t_us, iters, solved);
            print_qp_row(label, st);
            return st.mean_us;
        };

        mpc_dense_cold_mean = run_mpc("MPC 96x160 Dense Cold",         mpc_d, true,  true,  false);
        mpc_opt_cold_mean   = run_mpc("MPC 96x160 BlockDiag Cold",     mpc_b, false, true,  false);
        mpc_dense_warm_mean = run_mpc("MPC 96x160 Dense Warm (24ms)",  mpc_d, true,  false, false);
        mpc_opt_warm_mean   = run_mpc("MPC 96x160 BlockDiag Warm",     mpc_b, false, false, false);
        (void)run_mpc("MPC 96x160 BlockDiag Jump", mpc_b, false, false, true);
    }
    std::printf("\nSpeedup (BlockDiag vs Dense): Cold = %.2fx | Warm = %.2fx\n",
                mpc_dense_cold_mean / std::max(1e-6, mpc_opt_cold_mean),
                mpc_dense_warm_mean / std::max(1e-6, mpc_opt_warm_mean));

    // ------------------------------------------------------------------
    // 4. 500 Hz Real-Time Loop Comparison (600 ticks = 1.2 s Trot)
    // ------------------------------------------------------------------
    constexpr int kLoopTicks = 600;
    constexpr double kSlotUs = 2000.0 / 3.0;
    std::printf("\n%-26s | %7s | %7s | %7s | %7s | %8s | %8s\n",
                "500 Hz RT Loop (600 ticks)", "Mean", "P95", "P99", "Max", ">667 us", ">2000 us");
    std::printf("------------------------------------------------------------------------------------------\n");

    auto run_loop = [&](const char* label, bool use_async) {
        planning::SrbdMpc sync_mpc(mpc_cfg);
        planning::AsyncSrbdMpc async_mpc(mpc_cfg);
        wbc::WeightedWbc wbc{};
        dynamics::ReducedDynamicsState rs{};
        Eigen::Matrix3d R{};
        std::array<Eigen::Vector3d, N_LEGS> qc{}, dqc{};
        wbc::WbcTask task{};
        std::array<Eigen::Vector3d, N_LEGS> f_ref{};
        for (int i = 0; i < N_LEGS; ++i) f_ref[i] = Eigen::Vector3d(0.0, 0.0, 11.52 * 9.81 * 0.25);

        if (use_async) async_mpc.start();

        std::vector<double> t_us;
        t_us.reserve(kLoopTicks);
        int over_slot = 0, over_period = 0;
        auto next_tick = Clock::now();
        for (int k = 0; k < kLoopTicks; ++k) {
            const auto t0 = Clock::now();
            const double t_trot = static_cast<double>(k) * 0.002;
            const int mode = ((k / 100) % 2 == 0) ? 1 : 2;
            build_wbc_case(k, mode, rs, R, qc, dqc, task);

            if (use_async) {
                planning::SrbdMpcOutput latest{};
                if (async_mpc.try_get_latest(latest) && latest.success) {
                    f_ref = latest.f_ref_world;
                }
            }
            if ((k % mpc_cfg.update_div) == 0) {
                const auto minp = build_mpc_inp(k / mpc_cfg.update_div, t_trot, Eigen::Vector3d(0.35, 0.0, 0.0));
                if (use_async) {
                    async_mpc.submit(minp);
                } else {
                    const auto mout = sync_mpc.solve(minp);
                    if (mout.success) f_ref = mout.f_ref_world;
                }
            }
            task.f_ref_world = f_ref;
            (void)wbc.update(rs, R, qc, dqc, task, 0.002);

            const double us = std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
            t_us.push_back(us);
            if (us > kSlotUs) ++over_slot;
            if (us > 2000.0) ++over_period;

            next_tick += std::chrono::microseconds(2000);
            std::this_thread::sleep_until(next_tick);
        }

        const auto st = summarize(t_us);
        print_loop_row(label, st, over_slot, over_period, kLoopTicks);
        if (use_async) {
            const auto ms = async_mpc.stats();
            async_mpc.stop();
            std::printf("  Async MPC worker stats: solves=%llu mean=%.1f us max=%.1f us fail=%llu\n",
                        static_cast<unsigned long long>(ms.solve_count),
                        ms.mean_us, ms.max_us,
                        static_cast<unsigned long long>(ms.fail_count));
        }
    };

    run_loop("Sync MPC + WBC (main)",  false);
    run_loop("Async MPC + WBC (main)", true);
    std::printf("==================================================================================\n");
    return 0;
}
