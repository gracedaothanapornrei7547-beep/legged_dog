// =============================================================================
// 文件: leg_calibration.cpp
// 模块: legged_interface/model
// 功能: 定义四条腿的实测电机 ID、转向符号、坐标轴翻号与零位标定表。
// 说明: 危险警告! 以下参数全部来自实机逐腿测量，修改前必须实机断电并低速逐腿验证，
//       否则会导致关节反向驱动、撞限位或电机过流。
// =============================================================================

#include "legged_interface/model/leg_calibration.hpp"

#include <stdexcept>

namespace legged {
namespace robot {

LegCalibration make_default_calibration(int leg_idx) {
    LegCalibration c;
    c.leg_idx = leg_idx;
    c.math_deadzone_th3 = DEADZONE_TH3_RAD;
    c.math_deadzone_th1 = DEADZONE_TH1_RAD;
    c.math_deadzone_th2 = DEADZONE_TH2_RAD;
    c.stand_z_body = DEFAULT_STAND_Z_BODY;
    c.branch = LEG_BRANCH;

    switch (leg_idx) {
        case LEG_FR:  // 前右 (CAN 通道定义见 LEG_CAN_CHANNEL)
            c.motor_id_th3 = 1;
            c.motor_id_th2 = 3;
            c.motor_id_th1 = 2;
            c.dir_th3 = +1.0;
            c.dir_th1 = -1.0;
            c.dir_th2 = +1.0;
            c.x_sign  = +1.0;
            c.y_sign  = +1.0;
            c.z_sign  = -1.0;
            c.stand_y_body = -0.02;
            break;

        case LEG_FL:  // 前左 (CAN 通道定义见 LEG_CAN_CHANNEL)
            c.motor_id_th3 = 4;
            c.motor_id_th2 = 6;
            c.motor_id_th1 = 5;
            c.dir_th3 = -1.0;
            c.dir_th1 = +1.0;
            c.dir_th2 = -1.0;
            c.x_sign  = +1.0;
            c.y_sign  = -1.0;
            c.z_sign  = -1.0;
            c.stand_y_body = +0.02;
            break;

        case LEG_BL:  // 后左 (CAN 通道见 LEG_CAN_CHANNEL; 适配器 serial 002600215742570420353230)
            c.motor_id_th3 = 7;
            c.motor_id_th2 = 9;
            c.motor_id_th1 = 8;
            c.dir_th3 = +1.0;
            c.dir_th1 = -1.0;
            c.dir_th2 = +1.0;
            c.x_sign  = -1.0;  // 后腿髋部绕 z 轴旋转 180 deg，x 方向取反
            c.y_sign  = -1.0;
            c.z_sign  = -1.0;
            c.stand_y_body = +0.02;
            break;

        case LEG_BR:  // 后右 (CAN 通道见 LEG_CAN_CHANNEL; 适配器 serial 003F00245641571220333033)
            c.motor_id_th3 = 11;
            c.motor_id_th2 = 12;
            c.motor_id_th1 = 10;
            c.dir_th3 = -1.0;
            c.dir_th1 = +1.0;
            c.dir_th2 = -1.0;
            c.x_sign  = -1.0;
            c.y_sign  = +1.0;
            c.z_sign  = -1.0;
            c.stand_y_body = -0.02;
            break;

        default:
            throw std::out_of_range("leg_idx out of range [0, 3]");
    }
    return c;
}

// 全局只读标定表: 进程首次调用时初始化一次，依赖 C++11 静态局部初始化保证线程安全。
const LegCalibration& get_calibration(int leg_idx) {
    static const std::array<LegCalibration, N_LEGS> TABLE = {
        make_default_calibration(LEG_FL),
        make_default_calibration(LEG_FR),
        make_default_calibration(LEG_BL),
        make_default_calibration(LEG_BR),
    };
    if (leg_idx < 0 || leg_idx >= N_LEGS) {
        throw std::out_of_range("get_calibration: leg_idx out of range");
    }
    return TABLE[leg_idx];
}

const LegCalibration& get_calibration(std::string_view leg_name) {
    int idx = leg_index(leg_name);
    if (idx < 0) {
        throw std::invalid_argument(
            std::string{"get_calibration: unknown leg name "} + std::string{leg_name});
    }
    return get_calibration(idx);
}

}  // namespace robot
}  // namespace legged
