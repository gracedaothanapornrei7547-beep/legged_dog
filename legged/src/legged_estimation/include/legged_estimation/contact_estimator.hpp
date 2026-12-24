// =============================================================================
// 文件: contact_estimator.hpp
// 模块: legged_estimation
// 功能: 四腿接触状态双阈值迟滞与时间窗去抖滤波器
// 说明: 1. 将 ContactDetector 的瞬时置信度 [0, 1] 滤波为稳定的 bool[4] 接触状态。
//       2. 通过双阈值迟滞带与非对称延时抑制换相瞬间的抖动误切换。
//       3. 全值类型无堆分配，输出供 LinearKalmanFilter 与遥测诊断使用。
// =============================================================================

#pragma once

#include <array>

#include "legged_common/types.hpp"
#include "legged_estimation/contact_detector.hpp"

namespace legged {
namespace contact {

// 接触状态迟滞滤波参数
// 调参: 增大延时或拉宽 prob_on/prob_off 区间可增强抗抖动，但会引入更大换相滞后
struct ContactEstimatorConfig {
    // 双阈值迟滞带 (需满足 prob_on > prob_off，中间灰区将双计时器清零且保持原状态)
    double prob_on   = 0.70;   // confidence >= prob_on 累计触地确认时间
    double prob_off  = 0.30;   // confidence <= prob_off 累计离地确认时间

    // 非对称切换延时 (s)
    double on_delay  = 0.005;  // 触地确认时长 (s)：较短以便尽快纳入支撑估计
    double off_delay = 0.020;  // 离地确认时长 (s)：较长以防支撑末段瞬时掉压误判离地
};

// 单腿接触状态迟滞状态机
class LegContactState {
public:
    explicit LegContactState(const ContactEstimatorConfig& cfg = {}) : cfg_(cfg) {}

    // 重置单腿状态 (initial_contact = true 表示初始假设踩地)
    void reset(bool initial_contact = false) {
        contact_state_ = initial_contact;
        on_time_  = 0.0;
        off_time_ = 0.0;
    }

    bool update(double confidence, double dt) {
        if (confidence >= cfg_.prob_on) {
            on_time_  += dt; off_time_ = 0.0;
        } else if (confidence <= cfg_.prob_off) {
            off_time_ += dt; on_time_  = 0.0;
        } else {
            on_time_ = off_time_ = 0.0;
        }
        if (!contact_state_ && on_time_  >= cfg_.on_delay)  contact_state_ = true;
        if ( contact_state_ && off_time_ >= cfg_.off_delay) contact_state_ = false;
        return contact_state_;
    }

    bool state()         const { return contact_state_; }

private:
    ContactEstimatorConfig cfg_;
    bool   contact_state_ = false;
    double on_time_  = 0.0;
    double off_time_ = 0.0;
};

// 四腿接触状态估计器封装
class ContactEstimator {
public:
    explicit ContactEstimator(const ContactEstimatorConfig& cfg = {}) {
        for (auto& s : states_) s = LegContactState(cfg);
    }

    // 重置全部四条腿的迟滞状态 (如起身过渡或缓启动结束时调用)
    void reset_all(bool initial_contact = false) {
        for (auto& s : states_) s.reset(initial_contact);
    }

    // 每拍批量更新四腿置信度，返回带迟滞去抖的接触标志
    std::array<bool, N_LEGS> update(
        const std::array<double, N_LEGS>& confidences, double dt) {
        std::array<bool, N_LEGS> out{};
        for (int i = 0; i < N_LEGS; ++i) {
            out[i] = states_[i].update(confidences[i], dt);
        }
        return out;
    }

private:
    std::array<LegContactState, N_LEGS> states_;
};

}  // namespace contact
}  // namespace legged
