// =============================================================================
// 文件: shm_cmd_vel_reader.cpp
// 模块: legged_hw/driver
// 功能: 实现 POSIX 共享内存 /cmd_vel 的惰性挂载与 Seqlock 无锁一致性读取。
// 说明: 1. 读端通过奇偶序号 + memory_order_acquire 内存栅栏最多重试 8 次确保快照一致。
//       2. 以 CLOCK_MONOTONIC 比较写入时间戳与 timeout_s_，超时返回 fresh=false。
//       3. 不持锁、不分配堆内存，可直接被实时控制主循环每拍调用。
// =============================================================================

#include "legged_hw/driver/shm_cmd_vel_reader.hpp"

#include <atomic>
#include <ctime>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace legged {

double ShmCmdVelReader::mono_now_s() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

ShmCmdVelReader::ShmCmdVelReader(double timeout_s, const std::string& shm_name)
    : shm_name_(shm_name), timeout_s_(timeout_s) {}

ShmCmdVelReader::~ShmCmdVelReader() {
    detach();
}

bool ShmCmdVelReader::attach() {
    if (shm_) return true;
    const int fd = ::shm_open(shm_name_.c_str(), O_RDONLY, 0666);
    if (fd < 0) return false;
    void* p = ::mmap(nullptr, sizeof(NavCmdShm), PROT_READ, MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) {
        ::close(fd);
        return false;
    }
    fd_  = fd;
    shm_ = static_cast<const NavCmdShm*>(p);
    return true;
}

void ShmCmdVelReader::detach() {
    if (shm_) {
        ::munmap(const_cast<NavCmdShm*>(shm_), sizeof(NavCmdShm));
        shm_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

VelocityCommand ShmCmdVelReader::snapshot() {
    VelocityCommand out{};
    const double now_s = mono_now_s();

    // 若 bridge 节点后启动，低频重试挂载而不影响正常控制节拍
    if (!shm_) {
        if ((now_s - last_retry_s_) >= retry_interval_s_) {
            last_retry_s_ = now_s;
            attach();
        }
        return out;
    }

    // Seqlock 一致性读取：奇数表示写端正在更新，重试最多 8 次确认前后序号相同
    NavCmdShm snap{};
    bool ok = false;
    for (int tries = 0; tries < 8 && !ok; ++tries) {
        const uint32_t s1 = shm_->seq;
        std::atomic_thread_fence(std::memory_order_acquire);
        if (s1 & 1u) continue;
        snap.write_t_s    = shm_->write_t_s;
        snap.vx           = shm_->vx;
        snap.vy           = shm_->vy;
        snap.omega        = shm_->omega;
        snap.gait_enabled = shm_->gait_enabled;
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint32_t s2 = shm_->seq;
        if (s1 == s2) ok = true;
    }
    if (!ok) return out;

    if ((now_s - snap.write_t_s) > timeout_s_) {
        return out;
    }

    out.fresh        = true;
    out.gait_enabled = (snap.gait_enabled != 0);
    out.vx           = snap.vx;
    out.vy           = snap.vy;
    out.omega        = snap.omega;
    out.t_rx_s       = snap.write_t_s;
    return out;
}

}  // namespace legged
