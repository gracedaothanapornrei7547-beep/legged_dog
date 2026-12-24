// =============================================================================
// 文件: leg_kinematics.hpp
// 模块: legged_interface/model
// 功能: 单腿运动学引擎，提供 60 deg 斜轴 + 平面五连杆闭链的 FK、Jacobian 与 IK。
// 说明: 坐标系为单腿 local 系；足端 L = A + k_ratio * (B - A)，k_ratio = (l2 + l3) / l2；
//       500Hz 实时路径使用栈上固定容量结构，零堆分配。
// =============================================================================

#pragma once

#include <Eigen/Core>
#include <array>
#include <optional>
#include <utility>
#include <vector>

namespace legged {
namespace kinematics {

namespace detail {
// 栈上固定容量两圆交点（最多 2 个交点），实时路径零堆分配。
struct CircleIntersections {
    std::array<std::pair<double, double>, 2> pts{};
    int count = 0;
};

CircleIntersections circle_intersections_fixed(
    double x0, double z0, double r0,
    double x1, double z1, double r1);

// 二维两圆求交（仅用于单元测试）；500Hz 实时路径请调用 circle_intersections_fixed。
std::vector<std::pair<double, double>> circle_intersections(
    double x0, double z0, double r0,
    double x1, double z1, double r1);
}  // namespace detail


// 统一采用行主序 (RowMajor) 3x3 矩阵存储布局
using Mat3x3 = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;

// ============================================================================
// FKResult - 正运动学输出（含供 Jacobian 复用的中间量）
// ============================================================================

struct FKResult {
    // 平面闭链关键点与中间量 (注: ya/yb/yc 为平面第二轴，即 local z 方向，单位: m)
    double xa, ya;
    double xb, yb;
    double xc, yc;
    double x_L, z_L;
    double d, h;

    // 3D 足端位置 (local 系，单位: m)
    double act_x, act_y, act_z;

    // 斜轴单位向量分量 (Jacobian 第一列复用)
    double kx, kz;

    // 旋转矩阵分量 (2D -> 3D 变换用；因平面内 y 恒为 0，不含 R12/R22/R32)
    double R11, R13;
    double R21, R23;
    double R31, R33;
};

// ============================================================================
// LegKinematics - 单腿运动学引擎
// ============================================================================

class LegKinematics {
public:
    LegKinematics(double l1, double l2, double l3, double gamma, double branch);

    // 几何派生量 (长度单位: m，角度单位: rad)
    double k_ratio() const { return (l2_ + l3_) / l2_; }
    double l1() const { return l1_; }
    double l2() const { return l2_; }
    double l3() const { return l3_; }
    double gamma() const { return gamma_; }
    double branch() const { return branch_; }
    double kx() const { return kx_; }
    double kz() const { return kz_; }

    // 正运动学 FK: 输入 math 角 (th3, th1, th2) [rad]，输出 FKResult
    FKResult forward_kinematics(double th3, double th1, double th2) const;

    // 雅可比矩阵 Jacobian: 输出 3x3 J_out [m/rad] 与 3D 足端速度 act_v_out [m/s]
    void jacobian(double th3, double th1, double th2,
                  double w3,  double w1,  double w2,
                  const FKResult& fk,
                  Mat3x3& J_out, Eigen::Vector3d& act_v_out) const;

    // 逆运动学 IK: 返回 std::nullopt 表示无解；有解返回 math 角 (th3, th1, th2) [rad]。
    // 传入实测关节限位 [th*_min, th*_max] 时优先选择落在限位内的装配支路，
    // 越界候选支在代价函数中重罚，避免选到 th3 接近 +-180 deg 或 th2 镜像支。
    // 默认 +-1e9 表示不施加限位偏置；实机调用方 kinematic_chain 会传入实测限位。
    std::optional<Eigen::Vector3d> inverse_kinematics(
        double des_x, double des_y, double des_z,
        double th1_min = -1e9, double th1_max = 1e9,
        double th2_min = -1e9, double th2_max = 1e9,
        double th3_min = -1e9, double th3_max = 1e9) const;

private:
    double l1_, l2_, l3_, gamma_, branch_;
    double kx_, kz_;

    // 绕斜轴 u = (kx, 0, kz) 的 Rodrigues 旋转矩阵
    Mat3x3 rot_tilt_axis(double th3) const;
};

}  // namespace kinematics
}  // namespace legged
