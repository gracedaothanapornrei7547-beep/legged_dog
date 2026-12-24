// =============================================================================
// 文件: shm_cmd_vel_reader.hpp
// 模块: legged_hw/driver
// 功能: 基于 POSIX 共享内存的 /cmd_vel 无锁 Seqlock 只读消费端声明（零 DDS 侵入）。
// 说明: 1. 只读映射 /dev/shm/legged_nav_cmd (NavCmdShm, 48 B)，与上游 legged_cmd_bridge ABI 兼容。
//       2. 上游晚启动时在 snapshot() 内按 1s 间隔惰性重试挂载，避免阻塞控制主循环。
//       3. 读取仅含原子内存栅栏与 CLOCK_MONOTONIC 看门狗检查，零堆分配、零阻塞。
// =============================================================================

#pragma once

#include <string>
#include "legged_common/nav_cmd_shm.hpp"

namespace legged {

// POSIX SHM 速度指令只读消费器
class ShmCmdVelReader {
public:
    explicit ShmCmdVelReader(double timeout_s = 0.30,
                             const std::string& shm_name = NAV_CMD_SHM_NAME);
    ~ShmCmdVelReader();

    ShmCmdVelReader(const ShmCmdVelReader&) = delete;
    ShmCmdVelReader& operator=(const ShmCmdVelReader&) = delete;

    // 尝试只读挂载共享内存，未找到时返回 false（运行期可惰性重试）
    bool attach();

    // 解除共享内存映射并关闭文件描述符
    void detach();

    // 当前是否已成功挂载共享内存
    bool attached() const { return shm_ != nullptr; }

    // 无锁读取最新速度指令并执行超时看门狗校验（零堆分配、零阻塞）
    VelocityCommand snapshot();

private:
    static double mono_now_s();

    std::string shm_name_;
    double      timeout_s_         = 0.30;
    double      last_retry_s_      = -10.0;
    double      retry_interval_s_  = 1.0;
    int         fd_                = -1;
    const NavCmdShm* shm_          = nullptr;
};

}  // namespace legged
