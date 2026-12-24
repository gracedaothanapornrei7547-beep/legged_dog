// =============================================================================
// 文件: state_estimate_base.hpp
// 模块: legged_estimation
// 功能: 浮动基机身状态估计器抽象基类、配置项与输出结构定义
// 说明: 1. 统一采用标准右手 FLU (body: +X 前, +Y 左, +Z 上) 与 ENU (world: +Z 上)。
//       2. 外参约定 v_body = R_body_imu * v_imu，R_body_imu = Rz(yaw) * Ry(pitch) * Rx(roll)。
//       3. 支持 18 维接触融合卡尔曼滤波，也可通过开关退回互补滤波兜底。
// =============================================================================

#pragma once

#include <array>
#include <Eigen/Core>

#include "legged_common/types.hpp"

namespace legged {
namespace estimator {

struct EstimatorConfig {
    // IMU -> Body(FLU) 安装外参 (deg): R_body_imu = Rz(yaw) * Ry(pitch) * Rx(roll)
    // 实机 Wheeltec H30 与机身 FLU 同向安装，默认 (0, 0, 0)；改安装朝向时只需修改此处
    double imu_mount_roll_deg  = 0.0;
    double imu_mount_pitch_deg = 0.0;
    double imu_mount_yaw_deg   = 0.0;

    double initial_body_height = 0.23;      // 初始机身高度 (m)

    // 18 维接触融合线性卡尔曼滤波参数 (use_kalman_filter = false 时回退至互补滤波)
    // 调参: 过程噪声调大更信运动学量测；量测噪声调大更信 IMU 积分、曲线更平滑但滞后增加
    bool   use_kalman_filter      = true;
    double kf_process_noise_pimu  = 0.02;   // 机身位置过程噪声标准差 (m / sqrt(s))
    double kf_process_noise_vimu  = 0.02;   // 机身速度过程噪声标准差 (m/s / sqrt(s))
    double kf_process_noise_pfoot = 0.002;  // 支撑足位置过程噪声标准差 (m / sqrt(s))
    double kf_sensor_noise_pfoot  = 0.005;  // 运动学相对位置量测噪声标准差 (m)
    double kf_sensor_noise_vfoot  = 0.08;   // 支撑足零速量测噪声标准差 (m/s)
    double kf_sensor_noise_zfoot  = 0.005;  // 支撑足触地高度=0 假设噪声标准差 (m)
    double kf_high_suspect_number = 100.0;  // 摆动腿噪声膨胀系数；调大更彻底切断摆动腿对机身的拉扯

    // 互补滤波兜底参数 (仅 use_kalman_filter = false 时生效)
    double vel_complementary_alpha    = 0.02; // 速度互补增益 (0~1)；调大更跟足端、噪声也更大
    double vel_body_lpf_alpha         = 0.05; // body 系速度输出一阶低通系数
    double height_complementary_alpha = 0.01; // 高度互补增益 (0~1)；调大更跟足端高度
    int    min_stance_for_correction  = 2;    // 启动足端修正所需的最少支撑腿数
};

struct EstimatorOutput {
    Eigen::Vector4d quat_wxyz{1.0, 0.0, 0.0, 0.0};        // 机身到世界系姿态四元数 [w, x, y, z]
    double roll = 0.0, pitch = 0.0, yaw = 0.0;            // FLU ZYX 欧拉角 (rad)
    Eigen::Vector3d ang_vel_body{0.0, 0.0, 0.0};          // 机身系角速度 (rad/s, FLU)
    Eigen::Vector3d acc_body{0.0, 0.0, 0.0};              // 机身系含重力比力 (m/s^2, FLU)

    Eigen::Vector3d pos_world{0.0, 0.0, 0.23};            // 机身世界位置 (ENU, m)
    Eigen::Vector3d vel_world{0.0, 0.0, 0.0};             // 机身世界线速度 (ENU, m/s)
    Eigen::Vector3d vel_body{0.0, 0.0, 0.0};              // 机身系线速度 (FLU, m/s)
    std::array<Eigen::Vector3d, N_LEGS> foot_pos_world{}; // 四足世界位置 (ENU, m)

    int  n_active_contacts = 0;                           // 当前判定接触腿数 (prob >= 0.5)
    bool valid             = true;                        // 估计输出有效标志
};

class StateEstimateBase {
public:
    virtual ~StateEstimateBase() = default;

    virtual void reset() = 0;
    virtual const EstimatorConfig& config() const = 0;
    virtual const Eigen::Matrix3d& R_body_imu() const = 0;
    virtual const EstimatorOutput& output() const = 0;

    virtual void update(const ImuData& imu_data,
                        const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                        const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                        const std::array<bool, N_LEGS>& is_contact,
                        double dt) = 0;

    virtual void update(const ImuData& imu_data,
                        const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                        const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                        const std::array<double, N_LEGS>& contact_prob,
                        double dt) = 0;
};

}  // namespace estimator
}  // namespace legged
