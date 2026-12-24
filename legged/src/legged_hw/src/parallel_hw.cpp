// =============================================================================
// 文件: parallel_hw.cpp
// 模块: legged_hw
// 功能: 12-DoF 并联四足实机硬件驱动实现（初始化自检、读写调度、限流与安全失能）。
// 说明: 1. preflight() 校验 CAN 控制器状态（拒绝 BUS-OFF/DOWN）及 USB 物理端口映射一致性。
//       2. arm_and_calibrate() 最多重试 3 次批量使能并计算各腿初始足端机身坐标 body0。
//       3. disable_all() 连续执行 3 轮、帧间间隔 2ms 的失能指令，降低总线偶发丢包风险。
// =============================================================================

#include "legged_hw/parallel_hw.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <map>
#include <thread>
#include <utility>
#include <vector>

#include "legged_hw/driver/usb_can.hpp"

namespace legged {

namespace {

// 通过 ip -d link show 解析 SocketCAN 控制器当前状态 (ERROR-ACTIVE/WARNING/PASSIVE/BUS-OFF)
std::string read_can_state_via_ip(const std::string& chan) {
    const std::string cmd = "ip -d link show " + chan + " 2>/dev/null";
    FILE* p = ::popen(cmd.c_str(), "r");
    if (!p) return "";
    std::string out;
    char buf[512];
    while (std::fgets(buf, sizeof(buf), p)) out += buf;
    ::pclose(p);
    auto pos = out.find("can state ");
    if (pos == std::string::npos) return "";
    pos += std::strlen("can state ");
    auto end = out.find_first_of(" \t\n", pos);
    return out.substr(pos, end == std::string::npos ? std::string::npos : end - pos);
}

inline MotorFeedback to_feedback(const can_bridge::MotorState& s) {
    MotorFeedback fb{};
    fb.pos          = s.pos;
    fb.vel          = s.vel;
    fb.tor          = s.tor;
    fb.temp         = s.temp;
    fb.rx_count     = s.rx_count;
    fb.last_rx_time = s.last_rx_time;
    return fb;
}

}  // namespace

ParallelHW::ParallelHW(const ParallelHWConfig& cfg)
    : cfg_(cfg), imu_(cfg.imu_port, cfg.imu_baudrate, false) {
    for (int i = 0; i < N_LEGS; ++i) {
        cals_[i] = &robot::get_calibration(i);
        init_body0_[i] = Vec3(0.0, cals_[i]->stand_y_body, cfg_.init_stance_z);
    }
}

ParallelHW::~ParallelHW() {
    if (initialized_) {
        disable_all();
    }
    if (sbus_) {
        sbus_->stop();
        sbus_.reset();
    }
    if (cmd_vel_) {
        cmd_vel_->detach();
        cmd_vel_.reset();
    }
    imu_.stop();
    for (auto& c : can_) {
        if (c) c->disconnect();
    }
}

void ParallelHW::reset_can_interfaces_if_configured() {
    if (!cfg_.can_reset_on_start) return;

    const char* env_script = std::getenv("CAN_RESET_SCRIPT");
    std::string script_path;
    if (env_script && *env_script) {
        script_path = env_script;
    } else if (std::filesystem::exists("scripts/can-reset.sh")) {
        script_path = "scripts/can-reset.sh";
    }

    if (script_path.empty()) {
        std::fprintf(stderr, "[ParallelHW] 提示: 未检测到 can-reset.sh，跳过 CAN 硬件重置。\n");
        return;
    }

    std::fprintf(stderr, "[ParallelHW] 执行通信硬件重置: sudo %s\n", script_path.c_str());
    const std::string cmd = "sudo " + script_path + " 1>&2";
    const int rc = std::system(cmd.c_str());
    if (rc != 0) {
        std::fprintf(stderr, "[ParallelHW] can-reset.sh 返回码=%d，将在自检阶段复核。\n", rc);
    }
}

// 启动前自检：校验 CAN 控制器状态与 USB 物理端口绑定，任一严重异常返回非 0 并断开已连通道
int ParallelHW::preflight() {
    std::printf("[preflight] 校验 %s CAN 通信总线控制器状态...\n",
                cfg_.only_leg >= 0 ? "单腿测试链路" : "四足全部总线链路");
    bool any_fatal = false;
    for (int i = 0; i < N_LEGS; ++i) {
        if (cfg_.only_leg >= 0 && i != cfg_.only_leg) continue;
        const std::string ch = LEG_CAN_CHANNEL[i];
        const std::string state = read_can_state_via_ip(ch);
        const char* mark = "OK";
        if (state == "ERROR-ACTIVE") {
            mark = "OK";
        } else if (state == "ERROR-WARNING" || state == "ERROR-PASSIVE") {
            mark = "WARN";
        } else if (state == "BUS-OFF") {
            mark = "BUS-OFF";
            any_fatal = true;
        } else {
            mark = "DOWN";
            any_fatal = true;
        }
        std::printf("  [%s] %s (%s): %s\n",
                    mark, robot::LEG_NAMES[i].data(), ch.c_str(),
                    state.empty() ? "(unavailable)" : state.c_str());
    }
    if (any_fatal) {
        std::fprintf(stderr, "[preflight] 错误: CAN 总线 BUS-OFF 或未就绪，中止使能。\n");
        for (auto& c : can_) if (c) c->disconnect();
        return 3;
    }

    std::printf("[preflight] 校验 USB 物理端口与支链拓扑一致性...\n");
    std::map<std::string, std::string> if2usb;
    for (const auto& it : usb_can::scan_usb_can_interfaces()) {
        if2usb[it.ifname] = it.usb_port;
    }

    bool usb_fatal = false;
    for (int i = 0; i < N_LEGS; ++i) {
        if (cfg_.only_leg >= 0 && i != cfg_.only_leg) continue;
        const std::string ch = LEG_CAN_CHANNEL[i];
        const char* want_usb = LEG_USB_PORT[i];
        const auto it = if2usb.find(ch);
        const std::string got_usb = (it == if2usb.end()) ? std::string{} : it->second;
        if (got_usb == want_usb) {
            std::printf("  [OK] %s -> %s @ USB %s\n",
                        robot::LEG_NAMES[i].data(), ch.c_str(), got_usb.c_str());
        } else {
            std::printf("  [ERR] %s -> %s @ USB %s (expected %s)\n",
                        robot::LEG_NAMES[i].data(), ch.c_str(),
                        got_usb.empty() ? "(missing)" : got_usb.c_str(), want_usb);
            usb_fatal = true;
        }
    }
    if (usb_fatal) {
        std::fprintf(stderr, "[preflight] 错误: CAN 物理 USB 端口错位，中止使能。\n");
        for (auto& c : can_) if (c) c->disconnect();
        return 4;
    }
    std::printf("[preflight] 自检通过\n");
    return 0;
}

bool ParallelHW::read_leg_raw(int leg, double& r3, double& r1, double& r2) const {
    if (!can_[leg]) return false;
    const auto& cal = *cals_[leg];
    const auto s3 = can_[leg]->get_motor_state(cal.motor_id_th3);
    const auto s1 = can_[leg]->get_motor_state(cal.motor_id_th1);
    const auto s2 = can_[leg]->get_motor_state(cal.motor_id_th2);
    if (s3.rx_count == 0 || s1.rx_count == 0 || s2.rx_count == 0) return false;
    r3 = s3.pos;
    r1 = s1.pos;
    r2 = s2.pos;
    return true;
}

// 最多重试 3 次流水线批量使能，等待首帧反馈后经正运动学标定各腿初始足端位置
bool ParallelHW::arm_and_calibrate() {
    kinematics::LegKinematics kin(robot::LEG_L1, robot::LEG_L2, robot::LEG_L3,
                                  robot::LEG_GAMMA_RAD, robot::LEG_BRANCH);
    constexpr int MAX_ARM_RETRIES = 3;
    std::array<bool, N_LEGS> leg_ok{};

    for (int i = 0; i < N_LEGS; ++i) {
        if (cfg_.only_leg >= 0 && i != cfg_.only_leg) {
            leg_ok[i] = true;
            init_body0_[i] = Vec3(0.0, cals_[i]->stand_y_body, cfg_.init_stance_z);
        }
    }

    bool all_read = false;
    for (int retry = 0; retry < MAX_ARM_RETRIES && !all_read; ++retry) {
        std::vector<std::pair<can_bridge::CanBridge*, int>> to_arm;
        for (int i = 0; i < N_LEGS; ++i) {
            if (leg_ok[i] || !can_[i]) continue;
            to_arm.emplace_back(can_[i].get(), cals_[i]->motor_id_th3);
            to_arm.emplace_back(can_[i].get(), cals_[i]->motor_id_th1);
            to_arm.emplace_back(can_[i].get(), cals_[i]->motor_id_th2);
        }
        can_bridge::arm_private_vmc_batch(to_arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        all_read = true;
        for (int i = 0; i < N_LEGS; ++i) {
            if (leg_ok[i]) continue;
            double r3 = 0.0, r1 = 0.0, r2 = 0.0;
            if (!read_leg_raw(i, r3, r1, r2)) {
                if (retry == MAX_ARM_RETRIES - 1) {
                    std::fprintf(stderr, "[arm] 错误: [%s] 未收到电机反馈\n", robot::LEG_NAMES[i].data());
                }
                all_read = false;
                continue;
            }
            const Vec3 math0 = cals_[i]->raw_to_math_angles(r3, r1, r2);
            const auto fk0 = kin.forward_kinematics(math0[0], math0[1], math0[2]);
            init_body0_[i] = cals_[i]->local_to_body(Vec3(fk0.act_x, fk0.act_y, fk0.act_z));
            std::printf("  [%s] body0=(%+.3f, %+.3f, %+.3f)\n",
                        robot::LEG_NAMES[i].data(),
                        init_body0_[i].x(), init_body0_[i].y(), init_body0_[i].z());
            leg_ok[i] = true;
        }
    }
    return all_read;
}

bool ParallelHW::init() {
    reset_can_interfaces_if_configured();

    if (imu_.start()) {
        std::printf("[ParallelHW] IMU 已连接 (%s @ %d)\n",
                    cfg_.imu_port.c_str(), cfg_.imu_baudrate);
    } else {
        std::fprintf(stderr, "[ParallelHW] 警告: IMU 串口打开失败 (%s)\n", cfg_.imu_port.c_str());
    }

    if (cfg_.sbus_enabled) {
        sbus_ = std::make_unique<sbus::SbusReader>(cfg_.sbus_port, cfg_.sbus_invert);
        if (!sbus_->start()) {
            std::fprintf(stderr, "[ParallelHW] 警告: SBUS 启动失败 (%s)\n", cfg_.sbus_port.c_str());
            sbus_.reset();
        }
    }

    if (cfg_.cmd_vel_enabled) {
        cmd_vel_ = std::make_unique<ShmCmdVelReader>(cfg_.cmd_vel_timeout_s);
        if (cmd_vel_->attach()) {
            std::printf("[ParallelHW] /cmd_vel SHM 已挂载 (%s)\n", NAV_CMD_SHM_NAME);
        } else {
            std::printf("[ParallelHW] 提示: 暂未检测到 %s，运行期将低频自动挂载\n", NAV_CMD_SHM_NAME);
        }
    }

    for (int i = 0; i < N_LEGS; ++i) {
        can_[i] = std::make_unique<can_bridge::CanBridge>(LEG_CAN_CHANNEL[i], 0xFD, false);
        if (!can_[i]->connect()) {
            if (cfg_.only_leg >= 0 && i != cfg_.only_leg) {
                can_[i].reset();
                continue;
            }
            std::fprintf(stderr, "[ParallelHW] 错误: [%s] CAN 连接失败 (%s)\n",
                         robot::LEG_NAMES[i].data(), LEG_CAN_CHANNEL[i]);
            return false;
        }
        std::printf("  [%s] ch=%s id=[%d,%d,%d] sign=[%+.0f,%+.0f,%+.0f]\n",
                    robot::LEG_NAMES[i].data(), LEG_CAN_CHANNEL[i],
                    cals_[i]->motor_id_th3, cals_[i]->motor_id_th1, cals_[i]->motor_id_th2,
                    cals_[i]->x_sign, cals_[i]->y_sign, cals_[i]->z_sign);
    }

    if (preflight() != 0) {
        return false;
    }
    if (!arm_and_calibrate()) {
        disable_all();
        return false;
    }

    initialized_ = true;
    read(0.0, 0.002);
    return true;
}

void ParallelHW::read(double time_s, double) {
    if (imu_.is_running()) {
        imu_cache_ = imu_.get_state();
    }
    if (sbus_) {
        sbus_cache_ = sbus_->snapshot();
        if (sbus_cache_.valid) {
            // 将 SbusReader 的 steady_clock 绝对时间戳换算为控制环 time_s 基准，避免看门狗时钟错配
            const double now_mono = std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            const double age_s = std::max(0.0, now_mono - sbus_cache_.t_rx_s);
            sbus_cache_.t_rx_s = time_s - age_s;
        }
    }
    if (cmd_vel_) {
        cmd_vel_cache_ = cmd_vel_->snapshot();
    }
    for (int i = 0; i < N_LEGS; ++i) {
        if (!can_[i]) continue;
        const auto& cal = *cals_[i];
        feedback_[i][0] = to_feedback(can_[i]->get_motor_state(cal.motor_id_th3));
        feedback_[i][1] = to_feedback(can_[i]->get_motor_state(cal.motor_id_th1));
        feedback_[i][2] = to_feedback(can_[i]->get_motor_state(cal.motor_id_th2));
    }
}

// 3-Slot 分片下发：slot 0->th3, slot 1->th1, slot 2->th2，四腿并行各发 1 帧以分散总线峰值
void ParallelHW::write_slot(int slot) {
    if (slot < 0 || slot > 2) return;
    for (int i = 0; i < N_LEGS; ++i) {
        if (!can_[i]) continue;
        const auto& cal = *cals_[i];
        const int id = (slot == 0) ? cal.motor_id_th3
                     : (slot == 1) ? cal.motor_id_th1
                                   : cal.motor_id_th2;
        const auto& cmd = commands_[i];
        can_[i]->private_motion_control(
            id, cmd.pos_des[slot], cmd.vel_des[slot], cmd.kp, cmd.kd, cmd.tau_ff[slot]);
    }
}

void ParallelHW::write(double, double) {
    for (int slot = 0; slot < 3; ++slot) {
        write_slot(slot);
    }
}

BusState ParallelHW::get_bus_state(int leg) const {
    return (leg >= 0 && leg < N_LEGS && can_[leg]) ? can_[leg]->bus_state() : BusState::Unknown;
}

std::uint64_t ParallelHW::get_err_frame_count(int leg) const {
    return (leg >= 0 && leg < N_LEGS && can_[leg]) ? can_[leg]->err_frame_count() : 0;
}

void ParallelHW::set_leg_current_limit(int leg, float amps) {
    if (leg < 0 || leg >= N_LEGS || !can_[leg]) return;
    const auto& cal = *cals_[leg];
    can_[leg]->set_current_limit(cal.motor_id_th3, amps);
    can_[leg]->set_current_limit(cal.motor_id_th1, amps);
    can_[leg]->set_current_limit(cal.motor_id_th2, amps);
}

// 安全失能流程：对全部已连接电机的 3 个关节连续发送 3 轮失能帧，每帧间隔 2ms 以防丢包
void ParallelHW::disable_all() {
    for (int round = 0; round < 3; ++round) {
        for (int i = 0; i < N_LEGS; ++i) {
            if (!can_[i]) continue;
            const auto& cal = *cals_[i];
            can_[i]->private_disable(cal.motor_id_th3);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            can_[i]->private_disable(cal.motor_id_th1);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            can_[i]->private_disable(cal.motor_id_th2);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }
    initialized_ = false;
}

}  // namespace legged
