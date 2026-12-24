// =============================================================================
// 文件: linear_kalman_filter.cpp
// 模块: legged_estimation
// 功能: 机身姿态外参统一、18 维接触融合线性卡尔曼滤波与互补滤波兜底实现
// 说明: 1. 姿态直接取 IMU 融合四元数并经安装外参转到标准右手 FLU (body -> world ENU)。
//       2. 主估计算法为 18 维 KF (零堆分配，500 Hz)，按腿顺序做 7x7 Joseph 更新保持半正定。
//       3. use_kalman_filter = false 时切换至互补滤波兜底，输出供 SRBD-MPC 与 WBC 消费。
// =============================================================================

#include "legged_estimation/linear_kalman_filter.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>

namespace legged {
namespace estimator {

// 预计算 IMU -> Body(FLU) 安装外参四元数与旋转矩阵
// R_body_imu = Rz(yaw) * Ry(pitch) * Rx(roll)，满足 v_body = R_body_imu * v_imu
LinearKalmanFilter::LinearKalmanFilter(const EstimatorConfig& cfg) : cfg_(cfg) {
    constexpr double DEG2RAD = M_PI / 180.0;
    q_body_imu_ = normalize_quat(euler_to_quat(cfg_.imu_mount_roll_deg  * DEG2RAD,
                                               cfg_.imu_mount_pitch_deg * DEG2RAD,
                                               cfg_.imu_mount_yaw_deg   * DEG2RAD));
    R_body_imu_ = quat_to_rotation(q_body_imu_);
    reset();
}

// 主更新入口: bool 接触标志重载，转调连续接触权重 [0, 1] 重载
void LinearKalmanFilter::update(const ImuData& imu_state,
                       const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                       const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                       const std::array<bool, N_LEGS>& is_contact,
                       double dt) {
    std::array<double, N_LEGS> contact_prob{};
    for (int i = 0; i < N_LEGS; ++i) {
        contact_prob[i] = is_contact[i] ? 1.0 : 0.0;
    }
    update(imu_state, foot_body, foot_vel_body, contact_prob, dt);
}

// 主更新入口: 连续接触权重 [0, 1] 重载 (典型周期 2 ms / 500 Hz)
void LinearKalmanFilter::update(const ImuData& imu_state,
                       const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                       const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                       const std::array<double, N_LEGS>& contact_prob,
                       double dt) {

    if (dt <= 0.0) dt = 0.002;   // 异常 dt 兜底，默认按 500 Hz (0.002 s)

    // 步骤 1: 首帧用 IMU 姿态与配置高度完成初始化
    if (first_update_) { init_from_imu(imu_state); first_update_ = false; }

    // 步骤 2: 姿态融合与外参对齐 (IMU 融合四元数 q_wi -> 标准右手 FLU q_wb = body -> world)
    {
        Eigen::Vector4d q_wi(imu_state.quat.q0, imu_state.quat.q1,
                             imu_state.quat.q2, imu_state.quat.q3);
        // 退化保护: 四元数未就绪 (模长过小) 或出现 NaN 时退回欧拉角反算
        const double qn2 = q_wi.squaredNorm();
        if (qn2 < 1e-6 || !std::isfinite(qn2))
            q_wi = euler_to_quat(imu_state.euler.roll, imu_state.euler.pitch, imu_state.euler.yaw);
        q_wi = normalize_quat(q_wi);
        // R_wb = R_wi * R_body_imu^T 等价于 q_wb = q_wi * conj(q_body_imu)
        out_.quat_wxyz = normalize_quat(quat_mul(q_wi, quat_conj(q_body_imu_)));
    }
    const Eigen::Matrix3d R_wb = quat_to_rotation(out_.quat_wxyz);
    const Eigen::Vector3d rpy  = rpy_from_rotation(R_wb);
    out_.roll  = rpy[0];   // FLU: +roll 表示向右倾倒 (左高右低)
    out_.pitch = rpy[1];   // FLU: +pitch 表示低头 (-pitch 抬头)
    out_.yaw   = rpy[2];   // FLU: +yaw 表示俯视逆时针左转

    Eigen::Vector3d gyro_imu(imu_state.gyro.x, imu_state.gyro.y, imu_state.gyro.z);
    if (!std::isfinite(gyro_imu.squaredNorm())) gyro_imu.setZero();
    out_.ang_vel_body = R_body_imu_ * gyro_imu;

    // 步骤 3: 平移位置与速度估计 (默认 18 维 KF，关闭时退回互补滤波兜底)
    if (imu_state.valid) {
        constexpr double G = 9.81;

        // 步骤 3a: IMU 比力 (g) 转到 body FLU (m/s^2) 再转 world ENU，扣除重力得到运动加速度
        Eigen::Vector3d acc_imu(imu_state.acc.x, imu_state.acc.y, imu_state.acc.z);
        if (!std::isfinite(acc_imu.squaredNorm())) acc_imu.setZero();
        const Eigen::Vector3d acc_body  = (R_body_imu_ * acc_imu) * G;   // g -> m/s^2 (FLU)
        out_.acc_body = acc_body;
        const Eigen::Vector3d acc_world = R_wb * acc_body;               // body(FLU) -> world(ENU)
        const Eigen::Vector3d a_motion  = acc_world - Eigen::Vector3d(0.0, 0.0, G);

        if (cfg_.use_kalman_filter) {
            update_kf(R_wb, a_motion, foot_body, foot_vel_body, contact_prob, dt);
        } else {
            // 互补滤波兜底分支:
            // 步骤 3b: 高频通路 - 对去重力世界加速度做短时积分
            const Eigen::Vector3d vel_imu = out_.vel_world + a_motion * dt;
            const double          z_imu   = out_.pos_world.z() + out_.vel_world.z() * dt;

            // 步骤 3c: 低频通路 - 利用支撑足地面不动假设反算机身速度与高度
            // v_body = -(v_foot_body + omega_body x foot_body), z_meas = -(R_wb * foot_body).z
            Eigen::Vector3d v_body_meas(0.0, 0.0, 0.0);
            double          z_meas_sum = 0.0;
            int             n_stance   = 0;
            for (int i = 0; i < N_LEGS; ++i) {
                if (contact_prob[i] < 0.5) continue;
                v_body_meas -= (foot_vel_body[i] + out_.ang_vel_body.cross(foot_body[i]));
                const Eigen::Vector3d foot_world_dir = R_wb * foot_body[i];
                z_meas_sum -= foot_world_dir.z();
                ++n_stance;
            }

            // 步骤 3d: 支撑腿数足够时做互补融合；不足时仅靠 IMU 积分保持连续
            const bool enough_stance = (n_stance >= cfg_.min_stance_for_correction);
            if (enough_stance) {
                v_body_meas /= n_stance;
                z_meas_sum  /= n_stance;

                const Eigen::Vector3d vel_world_meas = R_wb * v_body_meas;
                out_.vel_world = vel_imu + cfg_.vel_complementary_alpha * (vel_world_meas - vel_imu);
                out_.pos_world.z() = z_imu + cfg_.height_complementary_alpha * (z_meas_sum - z_imu);
                out_.vel_body = out_.vel_body + cfg_.vel_body_lpf_alpha * (v_body_meas - out_.vel_body);
            } else {
                out_.vel_world = vel_imu;
                out_.pos_world.z() = z_imu;
            }

            // 互补滤波模式不跟踪水平位置 (避免无约束积分发散)
            out_.pos_world.x() = 0.0;
            out_.pos_world.y() = 0.0;
            for (int i = 0; i < N_LEGS; ++i) {
                out_.foot_pos_world[i] = out_.pos_world + R_wb * foot_body[i];
            }
        }
    }

    // 步骤 4: 汇总当前接触腿数并置有效标志
    int active = 0;
    for (int i = 0; i < N_LEGS; ++i) {
        if (contact_prob[i] >= 0.5) ++active;
    }
    out_.n_active_contacts = active;
    out_.valid = true;   // IMU 姿态通道有效即维持输出可用
}

// 18 维接触融合线性卡尔曼滤波 (全固定尺寸矩阵，零堆分配)
// 状态: x = [p_b(3), v_b(3), p_f0(3), p_f1(3), p_f2(3), p_f3(3)]^T (world ENU 系)
// 量测: 逐腿执行 7x7 Joseph 形式更新 (与 28x28 批更新等价，且严格维持协方差半正定)
void LinearKalmanFilter::update_kf(const Eigen::Matrix3d& R_wb,
                          const Eigen::Vector3d& a_motion_world,
                          const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                          const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                          const std::array<double, N_LEGS>& contact_prob,
                          double dt) {
    // 步骤 1: 首帧初始化机身初始位置、四足世界位置与协方差初值
    if (!kf_initialized_) {
        kf_x_.setZero();
        kf_x_.segment<3>(0) = Eigen::Vector3d(0.0, 0.0, cfg_.initial_body_height);
        for (int i = 0; i < N_LEGS; ++i) {
            kf_x_.segment<3>(6 + 3 * i) = kf_x_.segment<3>(0) + R_wb * foot_body[i];
        }
        kf_P_.setIdentity();
        kf_P_ *= 0.01;
        kf_initialized_ = true;
    }

    // 步骤 2: IMU 运动学状态预测与协方差传播
    // p_b <- p_b + v_b * dt + 0.5 * a * dt^2,  v_b <- v_b + a * dt
    kf_x_.segment<3>(0) += kf_x_.segment<3>(3) * dt + 0.5 * a_motion_world * (dt * dt);
    kf_x_.segment<3>(3) += a_motion_world * dt;

    // 仅 p_b 与 v_b 存在跨项耦合，其余足端状态预测保持恒等
    Eigen::Matrix<double, 18, 18> A = Eigen::Matrix<double, 18, 18>::Identity();
    A.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
    kf_P_ = A * kf_P_ * A.transpose();

    const double q_p = (cfg_.kf_process_noise_pimu * cfg_.kf_process_noise_pimu) * dt;
    const double q_v = (cfg_.kf_process_noise_vimu * cfg_.kf_process_noise_vimu) * dt;
    const double q_f_base = (cfg_.kf_process_noise_pfoot * cfg_.kf_process_noise_pfoot) * dt;
    const double hi = std::max(1.0, cfg_.kf_high_suspect_number);

    for (int k = 0; k < 3; ++k) {
        kf_P_(k, k) += q_p;
        kf_P_(3 + k, 3 + k) += q_v;
    }
    for (int i = 0; i < N_LEGS; ++i) {
        const double trust = std::clamp(contact_prob[i], 0.0, 1.0);
        // 摆动腿 (trust 接近 0) 按 hi 放大过程噪声，防止悬空脚错误锚定机身
        const double q_fi = q_f_base * (1.0 + (1.0 - trust) * hi);
        const int idx = 6 + 3 * i;
        for (int k = 0; k < 3; ++k) {
            kf_P_(idx + k, idx + k) += q_fi;
        }
    }

    // 步骤 3: 逐腿顺序 7x7 Joseph 形式量测更新
    const double r_p_base = cfg_.kf_sensor_noise_pfoot * cfg_.kf_sensor_noise_pfoot;
    const double r_v_base = cfg_.kf_sensor_noise_vfoot * cfg_.kf_sensor_noise_vfoot;
    const double r_z_base = cfg_.kf_sensor_noise_zfoot * cfg_.kf_sensor_noise_zfoot;
    const double hi2 = hi * hi;

    Eigen::Matrix<double, 7, 18> C;
    Eigen::Matrix<double, 7, 1>  z;
    Eigen::Matrix<double, 7, 7>  R_meas;
    Eigen::Matrix<double, 18, 18> I18 = Eigen::Matrix<double, 18, 18>::Identity();

    for (int i = 0; i < N_LEGS; ++i) {
        const double trust = std::clamp(contact_prob[i], 0.0, 1.0);
        const int fidx = 6 + 3 * i;

        C.setZero();
        // 行 0..2: p_fi - p_b = R_wb * foot_body[i] (运动学相对位置，与是否触地无关，始终可信)
        C.block<3, 3>(0, 0)    = -Eigen::Matrix3d::Identity();
        C.block<3, 3>(0, fidx) =  Eigen::Matrix3d::Identity();
        // 行 3..5: v_b = -R_wb * (foot_vel_body[i] + omega_body x foot_body[i]) (支撑零速约束)
        C.block<3, 3>(3, 3)    =  Eigen::Matrix3d::Identity();
        // 行 6: p_fi.z = 0 (支撑足地面高度假设，平地基准 z=0)
        C(6, fidx + 2) = 1.0;

        z.segment<3>(0) = R_wb * foot_body[i];
        z.segment<3>(3) = -R_wb * (foot_vel_body[i] + out_.ang_vel_body.cross(foot_body[i]));
        z(6) = 0.0;

        // 摆动腿按 hi^2 放大速度与触地高度量测噪声，相对位置量测噪声保持不变
        const double inflate = 1.0 + (1.0 - trust) * hi2;
        R_meas.setZero();
        for (int k = 0; k < 3; ++k) {
            R_meas(k, k)         = r_p_base;
            R_meas(3 + k, 3 + k) = r_v_base * inflate;
        }
        R_meas(6, 6) = r_z_base * inflate;

        const Eigen::Matrix<double, 7, 1>  innov = z - C * kf_x_;
        const Eigen::Matrix<double, 18, 7> PCt   = kf_P_ * C.transpose();
        Eigen::Matrix<double, 7, 7> S = C * PCt + R_meas;
        S = 0.5 * (S + S.transpose());

        Eigen::LDLT<Eigen::Matrix<double, 7, 7>> ldlt(S);
        if (ldlt.info() != Eigen::Success) continue;

        // 卡尔曼增益 K = PCt * S^-1 = (S^-1 * PCt^T)^T
        const Eigen::Matrix<double, 18, 7> K = ldlt.solve(PCt.transpose()).transpose();
        const Eigen::Matrix<double, 18, 1> dx = K * innov;
        if (!dx.allFinite()) continue;

        kf_x_ += dx;
        // Joseph 形式更新并对称化，消除浮点舍入导致协方差失去半正定性
        const Eigen::Matrix<double, 18, 18> I_KC = I18 - K * C;
        kf_P_ = I_KC * kf_P_ * I_KC.transpose() + K * R_meas * K.transpose();
        kf_P_ = 0.5 * (kf_P_ + kf_P_.transpose());
    }

    // 步骤 4: 将估计状态写回输出结构体
    out_.pos_world = kf_x_.segment<3>(0);
    out_.vel_world = kf_x_.segment<3>(3);
    out_.vel_body  = R_wb.transpose() * out_.vel_world;
    for (int i = 0; i < N_LEGS; ++i) {
        out_.foot_pos_world[i] = kf_x_.segment<3>(6 + 3 * i);
    }
}

// 首帧初始化: 用 IMU 四元数经安装外参初始化 FLU 姿态与初始机身高度
void LinearKalmanFilter::init_from_imu(const ImuData& imu) {
    Eigen::Vector4d q_wi(imu.quat.q0, imu.quat.q1, imu.quat.q2, imu.quat.q3);
    const double qn2 = q_wi.squaredNorm();
    if (qn2 < 1e-6 || !std::isfinite(qn2))
        q_wi = euler_to_quat(imu.euler.roll, imu.euler.pitch, imu.euler.yaw);
    q_wi = normalize_quat(q_wi);
    out_.quat_wxyz = normalize_quat(quat_mul(q_wi, quat_conj(q_body_imu_)));
    out_.pos_world = Eigen::Vector3d(0.0, 0.0, cfg_.initial_body_height);
    out_.vel_world.setZero();
}

// 四元数、旋转矩阵与 ZYX 欧拉角工具函数 (四元数统一约定 [w, x, y, z])

// 归一化四元数并强制 w >= 0，避免 q 与 -q 双覆盖引发符号跳变
Eigen::Vector4d LinearKalmanFilter::normalize_quat(const Eigen::Vector4d& q) {
    const double n = q.norm();
    if (n < 1e-12 || !std::isfinite(n)) return Eigen::Vector4d(1.0, 0.0, 0.0, 0.0);
    Eigen::Vector4d q2 = q / n;
    if (q2[0] < 0.0) q2 = -q2;
    return q2;
}

// 四元数共轭 [w, -x, -y, -z] (对单位四元数即求逆)
Eigen::Vector4d LinearKalmanFilter::quat_conj(const Eigen::Vector4d& q) {
    return Eigen::Vector4d(q[0], -q[1], -q[2], -q[3]);
}

// Hamilton 四元数乘法 a * b (顺序均为 [w, x, y, z])
Eigen::Vector4d LinearKalmanFilter::quat_mul(const Eigen::Vector4d& a, const Eigen::Vector4d& b) {
    return Eigen::Vector4d(
        a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3],
        a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2],
        a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1],
        a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0]);
}

// 单位四元数转 3x3 旋转矩阵
Eigen::Matrix3d LinearKalmanFilter::quat_to_rotation(const Eigen::Vector4d& q) {
    const Eigen::Vector4d qn = normalize_quat(q);
    const double w = qn[0], x = qn[1], y = qn[2], z = qn[3];
    Eigen::Matrix3d R;
    R << 1.0 - 2.0*(y*y + z*z),   2.0*(x*y - z*w),       2.0*(x*z + y*w),
         2.0*(x*y + z*w),         1.0 - 2.0*(x*x + z*z), 2.0*(y*z - x*w),
         2.0*(x*z - y*w),         2.0*(y*z + x*w),       1.0 - 2.0*(x*x + y*y);
    return R;
}

// Tait-Bryan ZYX 欧拉角转四元数 (R = Rz(yaw) * Ry(pitch) * Rx(roll))
Eigen::Vector4d LinearKalmanFilter::euler_to_quat(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll  * 0.5), sr = std::sin(roll  * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw   * 0.5), sy = std::sin(yaw   * 0.5);
    return Eigen::Vector4d(
        cr*cp*cy + sr*sp*sy,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy);
}

// 旋转矩阵转 Tait-Bryan ZYX 欧拉角 (pitch 在 +-90 deg 附近存在万向锁，常规工况远离该点)
Eigen::Vector3d LinearKalmanFilter::rpy_from_rotation(const Eigen::Matrix3d& R) {
    const double roll  = std::atan2(R(2,1), R(2,2));
    const double pitch = std::asin (std::max(-1.0, std::min(1.0, -R(2,0))));
    const double yaw   = std::atan2(R(1,0), R(0,0));
    return Eigen::Vector3d(roll, pitch, yaw);
}

}  // namespace estimator
}  // namespace legged
