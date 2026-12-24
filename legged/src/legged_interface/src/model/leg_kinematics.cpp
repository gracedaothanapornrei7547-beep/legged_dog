// =============================================================================
// 文件: leg_kinematics.cpp
// 模块: legged_interface/model
// 功能: 实现单腿五连杆闭链（含 60 deg 斜轴）的 FK、Jacobian 与限位感知 IK。
// 说明: 坐标系为单腿 local 系；保持固定的浮点运算顺序、双圆交点距离钳位阈值
//       (1e-4 / 2*l2-1e-4 / 1e-6) 与 atan2 分支规则，实时路径零堆分配。
// =============================================================================

#include "legged_interface/model/leg_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace legged {
namespace kinematics {

namespace {

inline double clamp_d(double x, double lo, double hi) {
    return std::max(lo, std::min(hi, x));
}

}  // namespace

// 二维两圆求交: circle_intersections_fixed 供 500Hz 实时路径零堆分配调用，
// circle_intersections 仅作为单元测试便捷封装。
namespace detail {

CircleIntersections circle_intersections_fixed(
    double x0, double z0, double r0,
    double x1, double z1, double r1)
{
    CircleIntersections out{};
    const double dx = x1 - x0;
    const double dz = z1 - z0;
    const double d  = std::hypot(dx, dz);
    if (d > r0 + r1 + 1e-9 || d < std::fabs(r0 - r1) - 1e-9 || d < 1e-12) {
        return out;
    }
    const double a = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d);
    const double h_sq = std::max(0.0, r0 * r0 - a * a);
    const double h = std::sqrt(h_sq);
    const double xm = x0 + a * dx / d;
    const double zm = z0 + a * dz / d;
    const double rx = -dz * (h / d);
    const double rz =  dx * (h / d);
    if (h < 1e-12) {
        out.pts[0] = {xm + rx, zm + rz};
        out.count = 1;
        return out;
    }
    out.pts[0] = {xm + rx, zm + rz};
    out.pts[1] = {xm - rx, zm - rz};
    out.count = 2;
    return out;
}

std::vector<std::pair<double, double>> circle_intersections(
    double x0, double z0, double r0,
    double x1, double z1, double r1)
{
    const auto fixed = circle_intersections_fixed(x0, z0, r0, x1, z1, r1);
    std::vector<std::pair<double, double>> res;
    res.reserve(static_cast<size_t>(fixed.count));
    for (int i = 0; i < fixed.count; ++i) {
        res.push_back(fixed.pts[static_cast<size_t>(i)]);
    }
    return res;
}

}  // namespace detail

// ============================================================================
// 构造函数
// ============================================================================

LegKinematics::LegKinematics(double l1, double l2, double l3, double gamma, double branch)
    : l1_(l1), l2_(l2), l3_(l3), gamma_(gamma), branch_(branch),
      kx_(std::sin(gamma)), kz_(std::cos(gamma)) {}

// ============================================================================
// FK
// ============================================================================

FKResult LegKinematics::forward_kinematics(double th3, double th1, double th2) const {
    FKResult fk{};

    // 命名约定: 平面建模变量沿用 (x, y)，但这里的 y 实际是 local 系的 z 轴。
    // 经 Rodrigues 旋转升到 3D 后才使用 (act_x, act_y, act_z)。

    // 步骤 1: 计算主动杆 l1 末端 A、C 两点 (单位: m)
    fk.xa = l1_ * std::cos(th1);
    fk.ya = l1_ * std::sin(th1);   // 实际为 z_a
    fk.xc = l1_ * std::cos(th2);
    fk.yc = l1_ * std::sin(th2);   // 实际为 z_c

    // 步骤 2: 求闭链交点 B = 圆(A, l2) 与 圆(C, l2) 的交点
    // 精度保护:
    //   - d 下限钳到 1e-4 m: 防止 A 与 C 重合时 atan2(0, 0) 退化，保证法线方向有定义。
    //   - d 上限钳到 2*l2 - 1e-4 m: 防止两圆相离导致 h^2 < 0，保证边界处输出连续不产生 NaN。
    //   真实可达域应由上层 clamp_workspace 与关节限位约束在奇异边界之内。
    double d = std::hypot(fk.xa - fk.xc, fk.ya - fk.yc);
    d = clamp_d(d, 1e-4, 2.0 * l2_ - 1e-4);
    const double h = std::sqrt(std::max(0.0, l2_ * l2_ - (d / 2.0) * (d / 2.0)));
    const double xm = 0.5 * (fk.xa + fk.xc);
    const double ym = 0.5 * (fk.ya + fk.yc);
    const double phi = std::atan2(fk.yc - fk.ya, fk.xc - fk.xa);

    const double nx = -std::sin(phi);
    const double nz =  std::cos(phi);
    fk.xb = xm + branch_ * h * nx;
    fk.yb = ym + branch_ * h * nz;

    fk.d = d;
    fk.h = h;

    // 步骤 3: 按杠杆比例外推足端 L = A + k_ratio * (B - A)
    const double k = k_ratio();
    fk.x_L = fk.xa + (fk.xb - fk.xa) * k;
    fk.z_L = fk.ya + (fk.yb - fk.ya) * k;

    // 步骤 4: 绕 60 deg 斜轴 u = (kx, 0, kz) 做 Rodrigues 旋转
    // 公式: R = I + sin(th3)*[u]x + (1 - cos(th3))*[u]x^2
    // 由于输入向量为 (x_L, 0, z_L)，y 分量恒为 0，仅缓存参与计算的 6 个矩阵元；
    // 若后续扩展非平面 3D 输入，需补齐 R12/R22/R32 并更新下方乘法。
    const double c0 = std::cos(th3);
    const double s0 = std::sin(th3);
    const double v0 = 1.0 - c0;     // 1 - cos(th3)

    fk.kx = kx_;                    // 缓存斜轴分量供 jacobian() 复用，避免重复计算
    fk.kz = kz_;

    fk.R11 = c0 + kx_ * kx_ * v0;   // R[0][0]
    fk.R13 = kx_ * kz_ * v0;        // R[0][2]
    fk.R21 = kz_ * s0;              // R[1][0]
    fk.R23 = -kx_ * s0;             // R[1][2]
    fk.R31 = kx_ * kz_ * v0;        // R[2][0] (对称项 R31 == R13)
    fk.R33 = c0 + kz_ * kz_ * v0;   // R[2][2]

    // (act_x, act_y, act_z) = R * (x_L, 0, z_L)
    fk.act_x = fk.R11 * fk.x_L + fk.R13 * fk.z_L;
    fk.act_y = fk.R21 * fk.x_L + fk.R23 * fk.z_L;
    fk.act_z = fk.R31 * fk.x_L + fk.R33 * fk.z_L;

    return fk;
}

// ============================================================================
// Jacobian
// ============================================================================

void LegKinematics::jacobian(double th3, double th1, double th2,
                             double w3,  double w1,  double w2,
                             const FKResult& fk,
                             Mat3x3& J_out,
                             Eigen::Vector3d& act_v_out) const {
    (void)th3;  // th3 通过 fk 中缓存的旋转矩阵 R 体现，不直接参与偏导

    // 主动杆末端 A、C 对主动角的偏导 (m/rad)
    const double J_a_11 = -l1_ * std::sin(th1);  // d(xa)/d(th1)
    const double J_a_21 =  l1_ * std::cos(th1);  // d(ya)/d(th1)
    const double J_c_12 = -l1_ * std::sin(th2);  // d(xc)/d(th2)
    const double J_c_22 =  l1_ * std::cos(th2);  // d(yc)/d(th2)

    const double r_AB_x = fk.xb - fk.xa;
    const double r_AB_y = fk.yb - fk.ya;
    const double r_CB_x = fk.xb - fk.xc;
    const double r_CB_y = fk.yb - fk.yc;

    // 闭链奇异保护分支:
    //   det_M = AB x CB 为闭链约束矩阵行列式；|det_M| 接近 0 表示 A、B、C 三点近乎共线。
    //   实时控制不能除零或输出 NaN，故强制 |det_M| >= 1e-6 并保持原符号。
    //   进入此分支时 Jacobian 仅保证数值有限而方向失真，下游需依靠力矩硬限幅与变化率
    //   限制保护电机；若实机运行中频繁触发，应检查足端目标是否逼近工作空间边界。
    double det_M = r_AB_x * r_CB_y - r_AB_y * r_CB_x;
    if (std::fabs(det_M) < 1e-6) {
        det_M = (det_M >= 0.0) ? 1e-6 : -1e-6;
    }

    const double N11 = r_AB_x * J_a_11 + r_AB_y * J_a_21;
    const double N22 = r_CB_x * J_c_12 + r_CB_y * J_c_22;

    const double Jk11 = ( r_CB_y / det_M) * N11;
    const double Jk12 = (-r_AB_y / det_M) * N22;
    const double Jk21 = (-r_CB_x / det_M) * N11;
    const double Jk22 = ( r_AB_x / det_M) * N22;

    const double k = k_ratio();
    const double J11_2d = (1.0 - k) * J_a_11 + k * Jk11;
    const double J21_2d = (1.0 - k) * J_a_21 + k * Jk21;
    const double J12_2d = k * Jk12;
    const double J22_2d = k * Jk22;

    // 第 1 列 (th3): u x p，表示绕斜轴单位向量 u = (kx, 0, kz) 转动产生的切向速度
    //   u x p = (-kz * act_y, kz * act_x - kx * act_z, kx * act_y)
    const double J11_3d = -fk.kz * fk.act_y;
    const double J21_3d =  fk.kz * fk.act_x - fk.kx * fk.act_z;
    const double J31_3d =  fk.kx * fk.act_y;

    // 第 2、3 列 (th1, th2): 将 2D 平面雅可比经旋转矩阵 R 映射到 3D local 系
    const double J12_3d = fk.R11 * J11_2d + fk.R13 * J21_2d;
    const double J22_3d = fk.R21 * J11_2d + fk.R23 * J21_2d;
    const double J32_3d = fk.R31 * J11_2d + fk.R33 * J21_2d;

    const double J13_3d = fk.R11 * J12_2d + fk.R13 * J22_2d;
    const double J23_3d = fk.R21 * J12_2d + fk.R23 * J22_2d;
    const double J33_3d = fk.R31 * J12_2d + fk.R33 * J22_2d;

    J_out << J11_3d, J12_3d, J13_3d,
             J21_3d, J22_3d, J23_3d,
             J31_3d, J32_3d, J33_3d;

    act_v_out.x() = J11_3d * w3 + J12_3d * w1 + J13_3d * w2;
    act_v_out.y() = J21_3d * w3 + J22_3d * w1 + J23_3d * w2;
    act_v_out.z() = J31_3d * w3 + J32_3d * w1 + J33_3d * w2;
}

// ============================================================================
// IK 工具：Rodrigues
// ============================================================================

Mat3x3 LegKinematics::rot_tilt_axis(double th3) const {
    const double c = std::cos(th3);
    const double s = std::sin(th3);
    const double v = 1.0 - c;
    Mat3x3 R;
    R << c + kx_*kx_*v,    -kz_*s,             kx_*kz_*v,
         kz_*s,              c,                -kx_*s,
         kx_*kz_*v,          kx_*s,             c + kz_*kz_*v;
    return R;
}

// ============================================================================
// IK - 多支路解析求解 + FK 回代误差筛选
// ============================================================================

std::optional<Eigen::Vector3d> LegKinematics::inverse_kinematics(
    double des_x, double des_y, double des_z,
    double th1_min, double th1_max,
    double th2_min, double th2_max,
    double th3_min, double th3_max) const
{
    // 计算关节角超出 [lo, hi] 的弧度量（范围内为 0），供代价函数惩罚越界支路
    auto oob = [](double v, double lo, double hi) {
        return std::max(0.0, lo - v) + std::max(0.0, v - hi);
    };
    // 步骤 1: 解 th3 使逆旋转到平面后 y 分量为 0
    // R(-th3) 第 2 行: [-kz*s, c, kx*s]，令 q_y = 0 得 th3 = atan2(des_y, kz*des_x - kx*des_z)
    // 取 tan 周期内的两组互补候选解: atan2(A, B) 与 atan2(-A, -B)
    const double A = des_y;
    const double B = kz_ * des_x - kx_ * des_z;
    const double th3_candidates[2] = {
        std::atan2(A, B),
        std::atan2(-A, -B),
    };

    std::optional<Eigen::Vector3d> best;
    double best_cost = 1e18;

    for (double th3_c : th3_candidates) {
        const Mat3x3 R_inv = rot_tilt_axis(-th3_c);
        const double qx = R_inv(0, 0) * des_x + R_inv(0, 1) * des_y + R_inv(0, 2) * des_z;
        const double qy = R_inv(1, 0) * des_x + R_inv(1, 1) * des_y + R_inv(1, 2) * des_z;
        const double qz = R_inv(2, 0) * des_x + R_inv(2, 1) * des_y + R_inv(2, 2) * des_z;
        const double x_L = qx;
        const double z_L = qz;

        const auto A_candidates = detail::circle_intersections_fixed(0.0, 0.0, l1_, x_L, z_L, l2_ + l3_);
        for (int ia = 0; ia < A_candidates.count; ++ia) {
            const auto& [ax, az] = A_candidates.pts[static_cast<size_t>(ia)];
            const double lam = l2_ / (l2_ + l3_);
            const double bx = ax + lam * (x_L - ax);
            const double bz = az + lam * (z_L - az);

            const auto C_candidates = detail::circle_intersections_fixed(0.0, 0.0, l1_, bx, bz, l2_);
            for (int ic = 0; ic < C_candidates.count; ++ic) {
                const auto& [cx, cz] = C_candidates.pts[static_cast<size_t>(ic)];
                const double th1_c = std::atan2(az, ax);
                const double th2_c = std::atan2(cz, cx);

                const FKResult fk_chk = forward_kinematics(th3_c, th1_c, th2_c);
                // 步骤 2: 使用 C++17 三参数 std::hypot 计算回代位置误差 (内置防溢出/下溢缩放)
                const double err = std::hypot(fk_chk.act_x - des_x,
                                              fk_chk.act_y - des_y,
                                              fk_chk.act_z - des_z);
                // 限位惩罚: 任一关节越界时按 x1000 权重重罚，优先选出落在限位内的装配支路；
                // 无完全合规解时退化为选择最接近限位边界的解。
                const double pen = oob(th1_c, th1_min, th1_max)
                                 + oob(th2_c, th2_min, th2_max)
                                 + oob(th3_c, th3_min, th3_max);
                const double cost = err + 10.0 * std::fabs(qy) + 1000.0 * pen;
                if (cost < best_cost) {
                    best_cost = cost;
                    best = Eigen::Vector3d{th3_c, th1_c, th2_c};
                }
            }
        }
    }
    return best;
}

}  // namespace kinematics
}  // namespace legged
