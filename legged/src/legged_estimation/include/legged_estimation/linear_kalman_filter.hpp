// =============================================================================
// 文件: linear_kalman_filter.hpp
// 模块: legged_estimation
// 功能: 18 维接触融合线性卡尔曼滤波器声明 (含互补滤波兜底与姿态数学工具)
// 说明: 1. 状态向量 x = [p_b, v_b, p_f0, p_f1, p_f2, p_f3]^T in R^18 (world ENU 系)。
//       2. 逐腿执行 7x7 Joseph 形式更新以保持协方差矩阵半正定，全固定尺寸零堆分配 (500 Hz)。
//       3. 摆动腿通过过程/量测噪声膨胀系数消除悬空运动对机身速度与高度的错误拉扯。
// =============================================================================

#pragma once

#include "legged_estimation/state_estimate_base.hpp"

namespace legged {
namespace estimator {

class LinearKalmanFilter : public StateEstimateBase {
public:
    explicit LinearKalmanFilter(const EstimatorConfig& cfg = {});

    void reset() override {
        out_ = EstimatorOutput{};
        out_.pos_world = Eigen::Vector3d(0.0, 0.0, cfg_.initial_body_height);
        kf_x_.setZero();
        kf_x_.segment<3>(0) = out_.pos_world;
        kf_P_.setIdentity();
        kf_P_ *= 0.01;
        kf_initialized_ = false;
        first_update_   = true;
    }

    const EstimatorConfig& config() const override { return cfg_; }
    const Eigen::Matrix3d& R_body_imu() const override { return R_body_imu_; }
    const EstimatorOutput& output() const override { return out_; }

    void update(const ImuData& imu_data,
                const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                const std::array<bool, N_LEGS>& is_contact,
                double dt) override;

    void update(const ImuData& imu_data,
                const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                const std::array<double, N_LEGS>& contact_prob,
                double dt) override;

    // 四元数与旋转矩阵静态工具函数 (供测试与上层控制模块复用)
    static Eigen::Vector4d normalize_quat(const Eigen::Vector4d& q);
    static Eigen::Vector4d quat_conj(const Eigen::Vector4d& q);
    static Eigen::Vector4d quat_mul(const Eigen::Vector4d& a, const Eigen::Vector4d& b);
    static Eigen::Matrix3d quat_to_rotation(const Eigen::Vector4d& q);
    static Eigen::Vector4d euler_to_quat(double roll, double pitch, double yaw);
    static Eigen::Vector3d rpy_from_rotation(const Eigen::Matrix3d& R);

private:
    void init_from_imu(const ImuData& imu);

    void update_kf(const Eigen::Matrix3d& R_wb,
                   const Eigen::Vector3d& a_motion_world,
                   const std::array<Eigen::Vector3d, N_LEGS>& foot_body,
                   const std::array<Eigen::Vector3d, N_LEGS>& foot_vel_body,
                   const std::array<double, N_LEGS>& contact_prob,
                   double dt);

    EstimatorConfig cfg_;
    EstimatorOutput out_;
    Eigen::Vector4d q_body_imu_{1.0, 0.0, 0.0, 0.0};
    Eigen::Matrix3d R_body_imu_{Eigen::Matrix3d::Identity()};
    Eigen::Matrix<double, 18, 1>  kf_x_{Eigen::Matrix<double, 18, 1>::Zero()};
    Eigen::Matrix<double, 18, 18> kf_P_{Eigen::Matrix<double, 18, 18>::Identity() * 0.01};
    bool kf_initialized_ = false;
    bool first_update_   = true;
};

}  // namespace estimator
}  // namespace legged
