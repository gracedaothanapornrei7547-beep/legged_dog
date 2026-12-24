// =============================================================================
// 文件: imu_test_main.cpp
// 模块: legged_controllers
// 功能: 免 CAN、免使能电机的 IMU 串口手掰方向与安装外参校验工具 (10 Hz 打印)。
// 说明: 连接 /dev/wheeltec_IMU @ 460800，经 LinearKalmanFilter 旋转至标准右手 FLU 系；
//       用法: ros2 run legged_controllers imu_test [yaw_deg] [pitch_deg] [roll_deg]
//       未传参时使用 EstimatorConfig 默认安装外参 (0, 0, 0)。
// =============================================================================

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "legged_estimation/linear_kalman_filter.hpp"
#include "legged_hw/driver/imu_reader.hpp"
#include "legged_interface/model/reduced_dynamics.hpp"

namespace {

std::atomic<bool> g_stop{false};
void on_sigint(int) { g_stop.store(true); }

double parse_arg_double(const char* s, double fallback) {
    if (!s || !*s) return fallback;
    char* end = nullptr;
    const double v = std::strtod(s, &end);
    return (end != s && *end == '\0' && std::isfinite(v)) ? v : fallback;
}

double wrap_pi(double x) {
    return std::atan2(std::sin(x), std::cos(x));
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, on_sigint);
    std::signal(SIGTERM, on_sigint);

    legged::estimator::EstimatorConfig est_cfg{};
    if (argc >= 2) est_cfg.imu_mount_yaw_deg   = parse_arg_double(argv[1], est_cfg.imu_mount_yaw_deg);
    if (argc >= 3) est_cfg.imu_mount_pitch_deg = parse_arg_double(argv[2], est_cfg.imu_mount_pitch_deg);
    if (argc >= 4) est_cfg.imu_mount_roll_deg  = parse_arg_double(argv[3], est_cfg.imu_mount_roll_deg);

    legged::dynamics::ReducedDynamicsConfig dyn_cfg{};
    const double mg = legged::dynamics::ReducedDynamics::compute_total_mass(dyn_cfg) * dyn_cfg.gravity;

    legged::imu::ImuReader imu("/dev/wheeltec_IMU", 460800, true);
    if (!imu.start()) {
        std::fprintf(stderr, "[imu_test] 错误: 无法打开 IMU 串口 %s @ 460800\n", imu.port().c_str());
        return 1;
    }

    // 无足端运动学时传入零向量与全 false 接触，仅检验 IMU 外参旋转与姿态/角速度方向
    legged::estimator::LinearKalmanFilter estimator(est_cfg);
    const std::array<Eigen::Vector3d, legged::N_LEGS> zero_feet{};
    const std::array<bool, legged::N_LEGS> no_contact{};

    constexpr double RAD2DEG = 180.0 / M_PI;
    std::printf("===================================================================\n");
    std::printf("  IMU 方向与外参校验 (不开 CAN / 不使能电机) — Ctrl+C 退出\n");
    std::printf("  当前外参 (deg): yaw=%.1f  pitch=%.1f  roll=%.1f\n",
                est_cfg.imu_mount_yaw_deg, est_cfg.imu_mount_pitch_deg, est_cfg.imu_mount_roll_deg);
    std::printf("  用法覆盖: ros2 run legged_controllers imu_test [yaw_deg] [pitch_deg] [roll_deg]\n");
    std::printf("-------------------------------------------------------------------\n");
    std::printf("  标准右手 FLU 手掰校验标准:\n");
    std::printf("    1. 抬头 (机头上翘): pitch < 0,  wy < 0,  d(pitch)/dt < 0,  grav_f.x > 0\n");
    std::printf("    2. 左抬右低 (右倒): roll  > 0,  wx > 0,  d(roll)/dt  > 0,  grav_f.y > 0\n");
    std::printf("    3. 俯视逆时针(左转): yaw  递增, wz > 0,  d(yaw)/dt   > 0\n");
    std::printf("    4. 静置水平:        acc_b ≈ (0, 0, +9.81),  |a_motion| ≈ 0\n");
    std::printf("  若 1/2 方向与手掰相反, 改用 yaw_deg=180 重跑本工具对比确认。\n");
    std::printf("===================================================================\n\n");

    // 最多等待 1s 接收首帧有效 IMU 数据
    for (int wait_i = 0; wait_i < 100 && !g_stop.load(); ++wait_i) {
        if (imu.rx_frame_count() > 0) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    auto prev_t = std::chrono::steady_clock::now();
    bool has_prev = false;
    Eigen::Vector3d prev_rpy  = Eigen::Vector3d::Zero();
    Eigen::Vector3d drpy_filt = Eigen::Vector3d::Zero();

    while (!g_stop.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const auto now = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now - prev_t).count();
        prev_t = now;
        if (dt <= 1e-4) continue;

        const auto raw = imu.get_state();
        if (!raw.valid) {
            std::printf("[imu_test] 等待有效帧 (rx=%llu crc_err=%llu no_hdr=%llu)...\n",
                        static_cast<unsigned long long>(imu.rx_frame_count()),
                        static_cast<unsigned long long>(imu.crc_err_count()),
                        static_cast<unsigned long long>(imu.no_header_count()));
            std::fflush(stdout);
            continue;
        }

        estimator.update(raw, zero_feet, zero_feet, no_contact, dt);
        const auto& est = estimator.output();

        // 保留原始四元数 (异常时退回欧拉角构造)，便于与 FLU 旋转后结果对照
        Eigen::Vector4d q_raw_v(raw.quat.q0, raw.quat.q1, raw.quat.q2, raw.quat.q3);
        const double qn2 = q_raw_v.squaredNorm();
        if (qn2 < 1e-6 || !std::isfinite(qn2)) {
            q_raw_v = legged::estimator::LinearKalmanFilter::euler_to_quat(
                raw.euler.roll, raw.euler.pitch, raw.euler.yaw);
        }
        const Eigen::Vector3d raw_rpy = legged::estimator::LinearKalmanFilter::rpy_from_rotation(
            legged::estimator::LinearKalmanFilter::quat_to_rotation(
                legged::estimator::LinearKalmanFilter::normalize_quat(q_raw_v)));

        // 一阶低通滤波欧拉角差分速率，用于核对 drpy 与陀螺仪 w 符号是否一致
        const Eigen::Vector3d rpy_cur(est.roll, est.pitch, est.yaw);
        if (has_prev) {
            const Eigen::Vector3d drpy(
                wrap_pi(rpy_cur.x() - prev_rpy.x()) / dt,
                wrap_pi(rpy_cur.y() - prev_rpy.y()) / dt,
                wrap_pi(rpy_cur.z() - prev_rpy.z()) / dt);
            drpy_filt = 0.4 * drpy + 0.6 * drpy_filt;
        }
        prev_rpy = rpy_cur;
        has_prev = true;

        // grav_f 为机身系下重力分力 (检查抬头 gx>0、右倒 gy>0)；a_motion 为扣除重力后的线性加速度
        const Eigen::Vector4d& q = est.quat_wxyz;
        Eigen::Quaterniond Q(q[0], q[1], q[2], q[3]);
        Q.normalize();
        const Eigen::Vector3d grav_f = Q.conjugate() * Eigen::Vector3d(0.0, 0.0, mg);
        const Eigen::Vector3d a_motion = (Q * est.acc_body) - Eigen::Vector3d(0.0, 0.0, 9.81);

        std::printf(
            "RAW rpy=(%+6.1f,%+6.1f,%+6.1f)° w=(%+5.2f,%+5.2f,%+5.2f) | "
            "FLU rpy=(%+6.1f,%+6.1f,%+6.1f)° w=(%+5.2f,%+5.2f,%+5.2f) drpy=(%+5.2f,%+5.2f,%+5.2f) | "
            "acc_b=(%+5.2f,%+5.2f,%+5.2f) |a_m|=%.2f | grav_f=(%+5.1f,%+5.1f,%+5.1f)N | rx=%llu crc=%llu\n",
            raw_rpy.x() * RAD2DEG, raw_rpy.y() * RAD2DEG, raw_rpy.z() * RAD2DEG,
            raw.gyro.x, raw.gyro.y, raw.gyro.z,
            est.roll * RAD2DEG, est.pitch * RAD2DEG, est.yaw * RAD2DEG,
            est.ang_vel_body.x(), est.ang_vel_body.y(), est.ang_vel_body.z(),
            drpy_filt.x(), drpy_filt.y(), drpy_filt.z(),
            est.acc_body.x(), est.acc_body.y(), est.acc_body.z(),
            a_motion.norm(),
            grav_f.x(), grav_f.y(), grav_f.z(),
            static_cast<unsigned long long>(imu.rx_frame_count()),
            static_cast<unsigned long long>(imu.crc_err_count()));
        std::fflush(stdout);
    }

    imu.stop();
    std::printf("\n[imu_test] 已退出。\n");
    return 0;
}
