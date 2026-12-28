# legged — 12-DoF 并联五连杆四足实时运控工程

面向 12-DoF 五连杆并联（含 60° 斜轴）四足机器人的纯 **C++17 + Eigen3** 分层实时运控工作空间。核心 500 Hz 控制环采用 PREEMPT_RT 确定性调度，实时路径零堆分配、零 DDS 依赖，支持机载 SBUS 遥控与上层导航 `/cmd_vel` 双源无缝仲裁。

## 硬件规格

- **机构构型**：12-DoF 5-bar 缩放五连杆并联腿（`l1=0.13 m`, `l2=0.16 m`, `l3=0.055 m`, `gamma=60°`），机身质心居中 `(0, 0, 0)`，整机总质量 **`11.52 kg`**（机身 `9.60 kg` + 4 × `0.48 kg` 6061 铝合金连杆）。
- **执行器**：12 × RobStride RS02 准直驱行星电机（`7.75:1` 减速比，峰值 `17 Nm`，额定 `6 Nm`，转子反射惯量 `0.0060 kg*m^2`）。
- **通信与传感**：
  - 4 × USB-CAN（`FL=can5 / 3-1.4`、`FR=can3 / 3-1.3`、`BL=can7 / 3-2.4`、`BR=can6 / 3-2.3`），1 Mbps SocketCAN + 3-Slot 分片并发下发；
  - Wheeltec / Yesense H30 IMU（`/dev/wheeltec_IMU @ 460800`，标准右手 FLU 安装）；
  - SBUS 遥控接收机（`100000 8E2`，自动扫描 `/dev/ttyUSB*` 与反相极性）。

## 包结构（7 个 ROS 2 `ament_cmake` 包）

```text
legged/src/
├── legged_description/   # URDF 与 MuJoCo 闭链模型 (11.52 kg, armature=0.0060)
├── legged_common/        # 共享类型、NavCmdShm (48 B ABI)、TripleBuffer、安全钳位、ADMM QP、256 B 无锁遥测、ControllerBase
├── legged_interface/     # 5-bar 闭链运动学、18-DoF 约化动力学、Trot 步态、2D Raibert、13 态 SRBD-MPC 与 AsyncSrbdMpc
├── legged_estimation/    # StateEstimateBase、18-DoF 接触融合卡尔曼滤波器、接触检测与迟滞滤波
├── legged_wbc/           # WbcBase、WeightedWbc (30x38 全身动力学 QP，含摩擦锥与 ±17 Nm 硬限幅)
├── legged_hw/            # LeggedHW、PREEMPT_RT LeggedHWLoop、ParallelHW 与 CAN/IMU/SBUS/SHM 驱动
└── legged_controllers/   # LeggedController、4 套路面预设、SBUS+/cmd_vel 仲裁、独立桥节点与诊断工具
```

## 编译与运行

```bash
# 1. 拉起 4 路 SocketCAN 接口（幂等，已 UP 绝不 cycle）
sudo scripts/setup-can.sh

# 2. 编译并加载工作空间 (机载端可加 -DLEGGED_ENABLE_NATIVE_ARCH=ON 开启 -march=native)
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DLEGGED_ENABLE_NATIVE_ARCH=ON
source install/setup.bash

# 3. 可选：启动独立 /cmd_vel -> /dev/shm/legged_nav_cmd 桥节点
#    (与 dog_auto/legged_nav_ros/cmd_bridge 的 48 B Seqlock 布局二进制兼容，二选一启动)
ros2 run legged_controllers legged_cmd_bridge

# 4. 启动 500 Hz 实时主控（支持 --terrain / --cmd-mode / --only-leg / --terminal / --help）
ros2 run legged_controllers legged_controller_node --terrain flat --cmd-mode auto

# 5. 硬件、离线自检、性能基准与遥测分析工具
ros2 run legged_controllers imu_test      # 免 CAN / 免使能手掰核验 IMU 安装方向
ros2 run legged_controllers wbc_verify    # 10 项全链路离线自检与块对角/异步 MPC 校验
ros2 run legged_controllers qp_benchmark  # 冷/热/换相分位耗时与 500 Hz 同步/异步环路对比
python3 scripts/plot_telemetry.py log/legged_*.bin --save summary.png  # MTTL v5 遥测解析与出图
```

## 常见路面预设（`--terrain`）

| 预设参数 | 适用路面 | 摩擦系数 `mu` | 周期 / 占空比 | 站高 / 抬腿高 | 最大速度 `vx / vy / wz` |
| --- | --- | :---: | :---: | :---: | :---: |
| `flat`（默认） | 普通水泥/塑胶/室内硬质平地 | `0.70` | `0.40 s / 0.60` | `23 / 6.0 cm` | `0.75 / 0.40 / 2.0` |
| `slippery` | 光滑瓷砖/环氧/湿滑低摩擦路面 | `0.38` | `0.44 s / 0.65` | `22.5 / 5.0 cm` | `0.45 / 0.25 / 1.2` |
| `grass` | 户外草地/碎石/不平土路 | `0.60` | `0.42 s / 0.62` | `22 / 8.0 cm` | `0.55 / 0.30 / 1.5` |
| `slope` | 斜坡/坡道路面 | `0.65` | `0.42 s / 0.65` | `21 / 6.5 cm` | `0.50 / 0.25 / 1.2` |

## 启动参数与指令源模式

- `--cmd-mode auto`（默认）：SBUS 推杆时人工立即优先接管，回中后自动跟随 `/cmd_vel`。
- `--cmd-mode sbus`：仅接收 SBUS 遥控（`ch0` 自转 / `ch2` 前后 / `ch3` 横移 / `ch6` pitch 开关 / `ch7` 三段调高与 `>1750` 平滑复位 / `ch8,ch9` 速度缩放旋钮）。
- `--cmd-mode cmd_vel`：仅接收 `/cmd_vel` SHM 速度指令（仍保留 SBUS `ch7` 安全复位与调高）。
- `--only-leg <0..3>`：单腿悬空调试模式（`0=FL`, `1=FR`, `2=BL`, `3=BR`）。
- `--terminal`：将日志直接打印到终端，不重定向至 `log/legged_*.log`。

## 运维脚本与开机自启

```bash
sudo scripts/install-autostart.sh   # 安装 can-watchdog.service 与 trot-quad.service 开机自启
scripts/pull_logs.sh                # 从机载端 (rc@RC.local) 拉取 legged_*.log / legged_*.bin
```
