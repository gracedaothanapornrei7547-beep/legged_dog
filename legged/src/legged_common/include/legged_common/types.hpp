// =============================================================================
// 文件: types.hpp
// 模块: legged_common
// 功能: 定义全工作空间共用的基础类型、传感器快照、总线状态、电机指令与自由度常量
// 说明: 所有矩阵在编译期锁定维度，保障 500Hz 实时控制环零堆分配；
//       坐标系遵循右手 FLU (机身: +X 前, +Y 左, +Z 上) 与 ENU (世界: +Z 上)。
// =============================================================================

#pragma once

#include <array>
#include <cstdint>
#include <Eigen/Core>

namespace legged {

// ============================================================================
// 自由度与腿部常量
// ============================================================================

constexpr int N_LEGS           = 4;
constexpr int N_JOINTS_PER_LEG = 3;
constexpr int N_JOINTS         = N_LEGS * N_JOINTS_PER_LEG;  // 主动关节总数 12
constexpr int WB_TREE_DOF      = 26;                         // 树状开链自由度: 6 (机身) + 12 (主动) + 8 (被动)
constexpr int WB_IND_DOF       = 18;                         // 闭链约化独立自由度: 6 (机身) + 12 (主动)

// ============================================================================
// 固定尺寸矩阵别名
// ============================================================================

using Vec3   = Eigen::Matrix<double, 3, 1>;
using Vec4   = Eigen::Matrix<double, N_LEGS, 1>;
using Vec4u8 = Eigen::Matrix<uint8_t, N_LEGS, 1>;
using Vec12  = Eigen::Matrix<double, N_JOINTS, 1>;
using Mat3x3 = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
using Mat4x3 = Eigen::Matrix<double, N_LEGS, 3, Eigen::RowMajor>;

// ============================================================================
// 顶层控制模式与安全标志位
// ============================================================================

enum class Mode : int {
    DISABLE   = 0,  // 失能 (下发零力矩/零刚度)
    PASSIVE   = 1,  // 被动阻尼 (仅保留安全阻尼)
    STAND     = 2,  // 原地站立平衡
    WALK      = 3,  // 步态行走
    EMERGENCY = 4   // 急停保护
};

// 安全告警位掩码，可按位组合用于日志与降级判定
enum SafetyFlag : int {
    SAFETY_NONE         = 0,       // 正常无告警
    SAFETY_CMD_STALE    = 1 << 0,  // 上层遥控/导航指令超时
    SAFETY_TARGET_STALE = 1 << 1,  // 运动目标轨迹超时
    SAFETY_PLAN_STALE   = 1 << 2,  // MPC 规划结果超时
    SAFETY_TORQUE_CLAMP = 1 << 3,  // 输出力矩触发限幅饱和
    SAFETY_FEEDBACK_BAD = 1 << 4,  // 电机或传感器反馈异常/断联
    SAFETY_EMERGENCY    = 1 << 5   // 触发急停保护状态
};

// ============================================================================
// IMU 传感器数据容器
// ============================================================================

struct ImuEuler {
    double roll  = 0.0;  // rad
    double pitch = 0.0;  // rad
    double yaw   = 0.0;  // rad
};

struct ImuVec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct ImuQuat {
    double q0 = 1.0;  // 实部 w
    double q1 = 0.0;  // 虚部 x
    double q2 = 0.0;  // 虚部 y
    double q3 = 0.0;  // 虚部 z
};

struct ImuData {
    ImuEuler euler{};
    ImuVec3  gyro{};                 // 角速度 (rad/s, 机身 FLU)
    ImuVec3  acc{};                  // 线加速度 (g, 机身 FLU)
    ImuQuat  quat{};
    double   sensor_temp      = 0.0; // 传感器温度 (摄氏度)
    uint32_t sample_timestamp = 0;   // 模块内部采样时间戳 (ms)
    double   last_rx_time     = 0.0; // 主机单调时钟接收时刻 (s)
    bool     valid            = false;
};

// ============================================================================
// CAN 总线状态与电机反馈/指令
// ============================================================================

enum class BusState : uint8_t {
    Active  = 0,
    Warning = 1,
    Passive = 2,
    BusOff  = 3,
    Down    = 4,
    Unknown = 5
};

inline const char* bus_state_name(BusState s) {
    switch (s) {
        case BusState::Active:  return "ACTIVE";
        case BusState::Warning: return "WARNING";
        case BusState::Passive: return "PASSIVE";
        case BusState::BusOff:  return "BUS-OFF";
        case BusState::Down:    return "DOWN";
        default:                return "UNKNOWN";
    }
}

struct MotorFeedback {
    double pos          = 0.0;  // 电机原始位置 (rad)
    double vel          = 0.0;  // 电机原始角速度 (rad/s)
    double tor          = 0.0;  // 电机回报实测力矩 (Nm)
    double temp         = 0.0;  // 电机温度 (摄氏度)
    int    rx_count     = 0;    // 累计收包计数
    double last_rx_time = 0.0;  // 主机单调时钟接收时刻 (s)
};

// 单腿 MIT 混合指令: tau = tau_ff + kp*(pos_des - pos) + kd*(vel_des - vel)
struct LegJointCommand {
    Vec3   pos_des = Vec3::Zero();  // 期望原始关节角 (rad, 顺序: th3, th1, th2)
    Vec3   vel_des = Vec3::Zero();  // 期望原始角速度 (rad/s)
    Vec3   tau_ff  = Vec3::Zero();  // 前馈电机力矩 (Nm)
    double kp      = 0.0;           // 位置刚度 (Nm/rad)
    double kd      = 0.0;           // 速度阻尼 (Nm*s/rad)
};

// ============================================================================
// SBUS 协议常量与帧快照
// ============================================================================

constexpr int     SBUS_FRAME_LEN    = 25;
constexpr uint8_t SBUS_HEADER       = 0x0F;
constexpr uint8_t SBUS_FOOTER       = 0x00;
constexpr int     SBUS_NUM_CHANNELS = 16;
constexpr int     SBUS_MIN          = 172;
constexpr int     SBUS_MAX          = 1811;
constexpr int     SBUS_CENTER       = 992;

enum class FailsafeStatus : uint8_t {
    OK       = 0,
    LOST     = 1,
    FAILSAFE = 3
};

struct SbusFrame {
    std::array<int, SBUS_NUM_CHANNELS> channels{};
    FailsafeStatus status = FailsafeStatus::FAILSAFE;
    bool   valid  = false;
    double t_rx_s = 0.0;

    // 判断帧是否有效且处于合理新鲜度窗口 [-0.05, timeout_s] (s)；负帧龄视作时钟错配按失联处理
    bool fresh(double now_s, double timeout_s) const {
        const double age = now_s - t_rx_s;
        return valid && age >= -0.05 && age <= timeout_s;
    }

    // 将指定通道原始值 [SBUS_MIN, SBUS_MAX] 归一化并限幅至 [-1.0, 1.0]
    double normalized(int ch) const {
        const double v = static_cast<double>(channels[ch] - SBUS_CENTER)
                       / static_cast<double>(SBUS_MAX - SBUS_CENTER);
        if (v >  1.0) return  1.0;
        if (v < -1.0) return -1.0;
        return v;
    }
};

}  // namespace legged
