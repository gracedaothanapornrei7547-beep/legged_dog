// =============================================================================
// 文件: leg_calibration.hpp
// 模块: legged_interface/model
// 功能: 定义单腿硬件标定、连杆几何、关节限位及 raw<->math、body<->local 坐标变换。
// 说明: 实机 FLU 机身坐标系约定；LegCalibration 为纯值类型，500Hz 实时路径零堆分配。
//       警告: 零位偏置与四腿标定表均为实测数据，修改前必须实机断电并低速逐腿验证。
// =============================================================================

#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>

#include "legged_common/types.hpp"

namespace legged {
namespace robot {

// ============================================================================
// 第一部分：腿索引 & 名字
// ============================================================================

constexpr int LEG_FL = 0;
constexpr int LEG_FR = 1;
constexpr int LEG_BL = 2;
constexpr int LEG_BR = 3;

inline constexpr std::array<std::string_view, N_LEGS> LEG_NAMES = {
    "fl", "fr", "bl", "br"
};

// 字符串 -> 腿索引。无效返回 -1（纯函数，不抛异常，适合 500Hz 实时路径）。
inline int leg_index(std::string_view name) 
{
    for (int i = 0; i < N_LEGS; ++i) 
    {
        if (LEG_NAMES[i] == name) return i;
    }
    return -1;
}

// ============================================================================
// 第二部分：连杆几何 (单位: m, rad)
//   主动杆 l1 = 0.13 m，两并联耦合杆 l2 = 0.16 m，延长杆 l3 = 0.055 m。
//   杠杆放大比 k_ratio = (l2 + l3) / l2 = 1.34375，理论最大可达半径 0.345 m。
// ============================================================================

constexpr double LEG_LINK_M         = 0.13;                 // 主动杆基准长度 l1 (m)
constexpr double LEG_L1             = LEG_LINK_M;           // 主动杆长度 l1 (m)
constexpr double LEG_L2             = 0.16;                 // 两根并联耦合杆长度 A->B / C->B (m)
constexpr double LEG_L3             = 0.055;               // 从动延长杆长度 B->足端 (m)
inline const double LEG_GAMMA_RAD   = 60.0 * M_PI / 180.0;  // 髋斜轴倾角 (60 deg, 转为 rad)
constexpr double LEG_BRANCH         = -1.0;                 // 闭链装配支路符号

// ============================================================================
// 第三部分：数学零位偏置（实测数据，严禁随意修改）
// 危险警告: 改动前必须实机断电并低速逐腿验证，防止电机撞机或飞车。
// ============================================================================
// 关系: raw = 0 时 joint_math = deadzone，即 math = dir * raw + deadzone (rad)
inline const double DEADZONE_TH3_RAD = 0.0;
inline const double DEADZONE_TH1_RAD = -45.32 * M_PI / 180.0;
inline const double DEADZONE_TH2_RAD = 154.49 * M_PI / 180.0;

// ============================================================================
// 第四部分：髋关节在 body FLU 系下的物理安装位置 (X_b, Y_b)，单位: m
// ============================================================================
inline constexpr std::array<std::array<double, 2>, N_LEGS> HIP_BODY_XY = {{
    {+0.201, +0.102},  // fl
    {+0.201, -0.102},  // fr
    {-0.201, +0.102},  // bl
    {-0.201, -0.102}   // br
}};

// ============================================================================
// 第五部分：默认静站姿态 (body FLU 系相对髋关节 z 高度，单位: m)
// ============================================================================
constexpr double DEFAULT_STAND_Z_BODY = -0.23;

// ============================================================================
// 第六部分：关节机械限位
// ============================================================================
struct JointLimits {
    double th1_min = -47.0 * M_PI / 180.0;
    double th1_max =  80.0 * M_PI / 180.0;

    double th2_min =  90.0 * M_PI / 180.0;
    double th2_max = 154.49 * M_PI / 180.0;   // 与 DEADZONE_TH2_RAD 实测死区硬限位对齐 (rad)
    double th2_soft = 152.0 * M_PI / 180.0;   // th2 软监督边界: 留约 2.5 deg 余量，提前避开死区硬停

    double th3_min = -60.0 * M_PI / 180.0;
    double th3_max =  30.0 * M_PI / 180.0;
    
    double soft_margin  = 1.0 * M_PI / 180.0;
    double ws_min_reach = 0.10;     // 足端工作空间最小可达半径 (m)
    double ws_max_reach = 0.33;     // 理论最长 0.345 m，取 0.33 m 留约 15 mm 余量防 IK 奇异
    double ws_y_limit   = 0.20;     // 足端工作空间 y 方向半幅上限 (m)
    // 矢状面直下可达 z_local in [0.16, 0.34] m，裁剪时保底防止摆动腿压得过浅
    double ws_z_min_depth = 0.16;

    // 工作空间裁剪: 先钳 y 与 z 下限，再做 xz 径向钳位，且缩放后不破坏 z >= ws_z_min_depth。
    Eigen::Vector3d clamp_workspace(const Eigen::Vector3d& local_xyz) const {
        double lx = local_xyz.x();
        double ly = std::clamp(local_xyz.y(), -ws_y_limit, ws_y_limit);
        double lz = std::max(local_xyz.z(), ws_z_min_depth);

        const double plane_r = std::hypot(lx, lz);
        if (plane_r > ws_max_reach && plane_r > 1e-9) {
            const double scale = ws_max_reach / plane_r;
            lx *= scale;
            lz *= scale;
            if (lz < ws_z_min_depth) {
                lz = ws_z_min_depth;
                const double lx_max = std::sqrt(std::max(0.0, ws_max_reach * ws_max_reach - lz * lz));
                lx = std::clamp(lx, -lx_max, lx_max);
            }
        } else if (plane_r > 0.0 && plane_r < ws_min_reach) {
            const double scale = std::min(ws_min_reach / std::max(plane_r, 1e-6), 1e6);
            lx *= scale;
            lz *= scale;
            if (lz < ws_z_min_depth) {
                lz = ws_z_min_depth;
            }
        }

        return {lx, ly, lz};
    }
};
inline constexpr JointLimits STANDARD_JOINT_LIMITS{};

// ============================================================================
// 第七部分：LegCalibration - 单腿硬件标定与坐标变换
// ============================================================================
//
// 核心接口:
//   body_to_local / local_to_body            - 坐标轴符号翻转
//   raw_to_math_angles / math_to_raw_angles  - raw = dir * (math - deadzone)
//   raw_to_math_velocities / math_to_raw_velocities - 角速度不含 deadzone
//   math_torque_to_motor                     - 力矩按 dir 翻向

class LegCalibration {
public:
    // 基础标识 (对应 CAN 通道定义见 legged_hw::LEG_CAN_CHANNEL)
    int leg_idx;

    // 电机 ID
    int motor_id_th3;
    int motor_id_th1;
    int motor_id_th2;

    // 电机转向符号 (dir^2 = 1)
    double dir_th3;
    double dir_th1;
    double dir_th2;

    // 数学零位偏置 (rad)
    double math_deadzone_th3;
    double math_deadzone_th1;
    double math_deadzone_th2;

    // body <-> local 坐标轴符号 (sign^2 = 1)
    double x_sign;
    double y_sign;
    double z_sign;

    // 默认站立偏移 (m) 与闭链装配支路符号
    double stand_y_body;
    double stand_z_body;
    double branch;

    // ================================================================
    // 坐标映射 (body FLU <-> leg local)
    // ================================================================

    Eigen::Vector3d body_to_local(const Eigen::Vector3d& body_xyz) const {
        return {body_xyz.x() * x_sign,
                body_xyz.y() * y_sign,
                body_xyz.z() * z_sign};
    }

    Eigen::Vector3d local_to_body(const Eigen::Vector3d& local_xyz) const {
        // sign^2 = 1，正逆变换对称
        return {local_xyz.x() * x_sign,
                local_xyz.y() * y_sign,
                local_xyz.z() * z_sign};
    }

    // ================================================================
    // raw <-> math 角度变换 (单位: rad)
    // ================================================================
    // 公式: math = dir * raw + deadzone, raw = (math - deadzone) * dir
    // 参数与返回顺序统一为 (th3, th1, th2)

    Eigen::Vector3d raw_to_math_angles(double raw_th3,double raw_th1,double raw_th2) const {
        return {wrap_to_pi(raw_th3 * dir_th3 + math_deadzone_th3),
                wrap_to_pi(raw_th1 * dir_th1 + math_deadzone_th1),
                wrap_to_pi(raw_th2 * dir_th2 + math_deadzone_th2)};
    }

    Eigen::Vector3d math_to_raw_angles(double math_th3,double math_th1,double math_th2) const {
        return {(math_th3 - math_deadzone_th3) * dir_th3,
                (math_th1 - math_deadzone_th1) * dir_th1,
                (math_th2 - math_deadzone_th2) * dir_th2};
    }
 
    // ================================================================
    // raw <-> math 角速度变换 (单位: rad/s，不含 deadzone)
    // ================================================================

    Eigen::Vector3d raw_to_math_velocities(double w3, double w1, double w2) const {
        return {w3 * dir_th3, w1 * dir_th1, w2 * dir_th2};
    }
    Eigen::Vector3d math_to_raw_velocities(double w3, double w1, double w2) const {
        return {w3 * dir_th3, w1 * dir_th1, w2 * dir_th2};
    }

    // ================================================================
    // 力矩映射 math -> motor (单位: N*m)
    // ================================================================
    Eigen::Vector3d math_torque_to_motor(double tau3, double tau1, double tau2) const {
        return {tau3 * dir_th3, tau1 * dir_th1, tau2 * dir_th2};
    }

    // 电机命令顺序 (th3, th1, th2)
    std::array<int, 3> motor_ids_command_order() const {
        return {motor_id_th3, motor_id_th1, motor_id_th2};
    }

private:
    // 将任意角度归一化到 (-pi, pi] (rad)
    static double wrap_to_pi(double x) {
        return std::atan2(std::sin(x), std::cos(x));
    }
};

// ============================================================================
// 第八部分：四腿实测标定表 (修改前必须实机断电并低速逐腿验证)
// ============================================================================

// 按腿索引构造默认标定对象
LegCalibration make_default_calibration(int leg_idx);

// 只读访问全局标定表
const LegCalibration& get_calibration(int leg_idx);
const LegCalibration& get_calibration(std::string_view leg_name);

}  // namespace robot
}  // namespace legged
