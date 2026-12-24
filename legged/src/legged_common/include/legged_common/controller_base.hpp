// =============================================================================
// 文件: controller_base.hpp
// 模块: legged_common
// 功能: 定义控制器统一生命周期抽象接口（初始化、启动、周期更新、停止）
// 说明: 纯 C++17 零外部依赖（不依赖 rclcpp 或 ros_control），
//       统一实机 500Hz 实时线程 (LeggedHWLoop) 的控制器接入规范。
// =============================================================================

#pragma once

namespace legged {

class ControllerBase {
public:
    virtual ~ControllerBase() = default;

    // 启动前一次性初始化（加载参数、分配缓冲），返回 false 表示初始化失败
    virtual bool init() = 0;
    // 进入实时运行前复位内部状态，time_s 为单调时钟时刻 (s)
    virtual void starting(double time_s) = 0;
    // 周期控制回调 (500Hz)，time_s 为当前时刻 (s)，dt_s 为本周期步长 (s)
    virtual void update(double time_s, double dt_s) = 0;
    // 退出或急停停机清理
    virtual void stopping() = 0;
};

}  // namespace legged
