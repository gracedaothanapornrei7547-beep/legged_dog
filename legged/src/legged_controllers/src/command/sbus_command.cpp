// =============================================================================
// 文件: sbus_command.cpp
// 模块: legged_controllers/command
// 功能: 实现 SBUS 遥控帧到步幅/角速度/站高指令的死区映射与启动配置摘要打印。
// 说明: 推杆超出中心死区后按比例映射至 [stick_scale_min, stick_scale_max]，
//       旋钮将归一化值 [-1, 1] 映射到 [0.3, 1.0] 缩放系数；全部推杆回中时置零抬腿高。
// =============================================================================

#include "legged_controllers/command/sbus_command.hpp"

#include <algorithm>
#include <cstdio>

namespace legged {
namespace sbus {

SbusCmd parse_sbus_command(const SbusFrame& f, double now_s,
                           const SbusMap& m, double default_step_h) {
    SbusCmd c;
    c.step_h = default_step_h;
    // 超时则立即返回无效指令并清零抬腿高，由上层仲裁决定收停或交还导航
    c.fresh  = f.fresh(now_s, m.timeout_s);
    if (!c.fresh) {
        c.step_h = 0.0;
        return c;
    }

    // 摇杆死区与线性比例映射: 死区内输出 0，死区外映射到 [min, max]
    auto stick = [&](int ch, double sign) -> double {
        const int delta  = f.channels[ch] - SBUS_CENTER;
        const int adelta = delta < 0 ? -delta : delta;
        if (adelta <= m.stick_deadzone_raw) return 0.0;
        const int span = (SBUS_MAX - SBUS_CENTER) - m.stick_deadzone_raw;
        double frac = static_cast<double>(adelta - m.stick_deadzone_raw)
                    / static_cast<double>(span);
        frac = std::clamp(frac, 0.0, 1.0);
        const double scale = m.stick_scale_min
                           + (m.stick_scale_max - m.stick_scale_min) * frac;
        return (delta > 0 ? sign : -sign) * scale;
    };
    // 旋钮归一化 [-1, 1] 映射为步幅缩放因子 [0.3, 1.0] (旋钮到最小仍保留 30% 可控量)
    auto knob = [](double v) { return std::clamp(0.65 + 0.35 * v, 0.3, 1.0); };

    const double sx    = stick(m.ch_forward, m.sign_forward);
    const double sy    = stick(m.ch_lateral, m.sign_lateral);
    const double sturn = stick(m.ch_turn, m.sign_turn);

    c.step_x  = sx * knob(f.normalized(m.ch_scale_x)) * m.max_step_x;
    c.step_y  = sy * knob(f.normalized(m.ch_scale_y)) * m.max_step_y;
    c.yawrate = sturn * m.max_yawrate;
    c.step_h  = m.step_h_fixed;

    // ch7 三段开关站高解析 (高档 > reset_raw_min 的复位边沿拦截在 LeggedController::update_command)
    const double hv = f.normalized(m.ch_height);
    c.stance_z = (hv < -0.5) ? m.height_low
               : (hv >  0.5) ? m.height_high
               :               m.height_mid;

    // 任意运动摇杆非零才进入踏步状态，全部回中时保持原站立
    c.gait_enabled = (sx != 0.0 || sy != 0.0 || sturn != 0.0);
    if (!c.gait_enabled) {
        c.step_x = c.step_y = c.yawrate = 0.0;
        c.step_h = 0.0;
    }
    return c;
}

std::string sbus_banner(const SbusMap& m) {
    if (!m.enabled) return "  SBUS 遥控: off\n";
    char l1[256], l2[320], l3[256], l4[200];
    std::snprintf(l1, sizeof l1, "    串口=%s invert=%d dz=%.2f timeout=%.2fs\n",
                  m.port.c_str(), m.invert ? 1 : 0, m.deadzone, m.timeout_s);
    std::snprintf(l2, sizeof l2,
                  "    前后=ch%d(x%+g,满%.2f) 侧移=ch%d(x%+g,满%.2f) 自转=ch%d(x%+g,满%.2f) "
                  "pitch开关=ch%d 旋钮=ch%d/ch%d\n",
                  m.ch_forward, m.sign_forward, m.max_step_x,
                  m.ch_lateral, m.sign_lateral, m.max_step_y,
                  m.ch_turn,    m.sign_turn,    m.max_yawrate,
                  m.ch_pitch,   m.ch_scale_x,   m.ch_scale_y);
    std::snprintf(l3, sizeof l3,
                  "    比例推杆: 过中心±%d死区 -> 步幅 x%.1f~%.1f\n",
                  m.stick_deadzone_raw, m.stick_scale_min, m.stick_scale_max);
    std::snprintf(l4, sizeof l4,
                  "    ch%d 三段: 低%.0f / 中%.0f cm / 高>%d平滑复位 (slew %.2fm/s)\n",
                  m.ch_height, -m.height_low * 100.0, -m.height_mid * 100.0,
                  m.reset_raw_min, m.height_slew_mps);
    return std::string("  SBUS 遥控: ON\n") + l1 + l2 + l3 + l4;
}

}  // namespace sbus
}  // namespace legged
