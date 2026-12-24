// =============================================================================
// 文件: cmd_vel_bridge_main.cpp
// 模块: legged_controllers
// 功能: 独立 ROS 2 桥接进程，将 /cmd_vel (Twist) 写入 POSIX 共享内存 /legged_nav_cmd。
// 说明: 隔离 DDS / rclcpp 回调抖动，避免影响 500 Hz 实时控制核；采用无锁 Seqlock
//       写入协议，与 dog_auto/legged_nav_ros/cmd_bridge 保持 48 B 布局兼容。
//       仅在检测到 rclcpp 与 geometry_msgs 时由 CMake 构建。
// =============================================================================

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <memory>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include "legged_common/nav_cmd_shm.hpp"

namespace {

// 读取单调时钟 (s)，供控制端校验 /cmd_vel 新鲜度超时
double mono_now_s() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

class CmdVelBridge : public rclcpp::Node {
public:
    CmdVelBridge() : Node("legged_cmd_bridge") {
        topic_    = declare_parameter<std::string>("topic", "/cmd_vel");
        max_vx_   = declare_parameter<double>("max_vx", 0.75);
        max_vy_   = declare_parameter<double>("max_vy", 0.40);
        max_wz_   = declare_parameter<double>("max_wz", 2.0);
        dead_v_   = declare_parameter<double>("deadzone_v", 0.01);
        dead_wz_  = declare_parameter<double>("deadzone_wz", 0.02);

        // 创建或复用 POSIX 共享内存并清零，防止残留历史速度指令
        fd_ = ::shm_open(legged::NAV_CMD_SHM_NAME, O_CREAT | O_RDWR, 0666);
        if (fd_ < 0 || ::ftruncate(fd_, sizeof(legged::NavCmdShm)) != 0) {
            RCLCPP_FATAL(get_logger(), "shm_open/ftruncate '%s' failed", legged::NAV_CMD_SHM_NAME);
            throw std::runtime_error("shm init failed");
        }
        void* p = ::mmap(nullptr, sizeof(legged::NavCmdShm),
                         PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
        if (p == MAP_FAILED) {
            ::close(fd_);
            fd_ = -1;
            RCLCPP_FATAL(get_logger(), "mmap '%s' failed", legged::NAV_CMD_SHM_NAME);
            throw std::runtime_error("mmap failed");
        }
        shm_ = static_cast<legged::NavCmdShm*>(p);
        write_cmd(0.0, 0.0, 0.0, 0u);

        sub_ = create_subscription<geometry_msgs::msg::Twist>(
            topic_, 10, [this](geometry_msgs::msg::Twist::SharedPtr msg) { on_twist(*msg); });
        RCLCPP_INFO(get_logger(), "legged_cmd_bridge: %s -> shm %s (max vx=%.2f vy=%.2f wz=%.2f)",
                    topic_.c_str(), legged::NAV_CMD_SHM_NAME, max_vx_, max_vy_, max_wz_);
    }

    ~CmdVelBridge() override {
        // 退出前写零速度并解除映射，确保主控端立即安全收停
        if (shm_) {
            write_cmd(0.0, 0.0, 0.0, 0u);
            ::munmap(shm_, sizeof(legged::NavCmdShm));
            shm_ = nullptr;
        }
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

private:
    // 过滤非有限数值、按上限硬限幅，并在超过死区时置位 gait_enabled
    void on_twist(const geometry_msgs::msg::Twist& m) {
        const double vx = std::isfinite(m.linear.x)  ? std::clamp(m.linear.x,  -max_vx_, max_vx_) : 0.0;
        const double vy = std::isfinite(m.linear.y)  ? std::clamp(m.linear.y,  -max_vy_, max_vy_) : 0.0;
        const double wz = std::isfinite(m.angular.z) ? std::clamp(m.angular.z, -max_wz_, max_wz_) : 0.0;
        const uint32_t ge = (std::fabs(vx) > dead_v_
                          || std::fabs(vy) > dead_v_
                          || std::fabs(wz) > dead_wz_) ? 1u : 0u;
        write_cmd(vx, vy, wz, ge);
    }

    // Seqlock 写入: seq 置奇数表示正在写入，填完数据后 release 屏障再置偶数发布
    void write_cmd(double vx, double vy, double wz, uint32_t ge) {
        if (!shm_) return;
        const uint32_t seq = shm_->seq;
        shm_->seq = seq + 1;
        std::atomic_thread_fence(std::memory_order_release);
        shm_->vx           = vx;
        shm_->vy           = vy;
        shm_->omega        = wz;
        shm_->gait_enabled = ge;
        shm_->write_t_s    = mono_now_s();
        std::atomic_thread_fence(std::memory_order_release);
        shm_->seq = seq + 2;
    }

    std::string topic_;
    double max_vx_ = 0.75, max_vy_ = 0.40, max_wz_ = 2.0;
    double dead_v_ = 0.01, dead_wz_ = 0.02;
    int    fd_ = -1;
    legged::NavCmdShm* shm_ = nullptr;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CmdVelBridge>());
    rclcpp::shutdown();
    return 0;
}
