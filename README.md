# ROBOCON 2026 足式机器人

<p align="center">
  <img src="https://img.shields.io/badge/ROBOCON-2026%20Season-red?style=flat-square" alt="ROBOCON 2026">
  <img src="https://img.shields.io/badge/ROS-ROS%202%20Humble-blue?style=flat-square" alt="ROS 2">
  <img src="https://img.shields.io/badge/Control-SRBD--MPC%20%2B%20Weighted%20WBC-blueviolet?style=flat-square" alt="SRBD-MPC + Weighted WBC">
  <img src="https://img.shields.io/badge/Real--Time-500Hz%20PREEMPT__RT-success?style=flat-square" alt="500Hz RT">
  <img src="https://img.shields.io/badge/Actuator-灵足%20RS02-orange?style=flat-square" alt="RS02">
  <img src="https://img.shields.io/badge/License-Apache--2.0-green?style=flat-square" alt="Apache-2.0">
</p>

> [!NOTE]
> **版本导航**：当前 `main` 分支（`v2.0`）已升级为 **7 包纯 C++17 SRBD-MPC + 18-DoF 闭链约化动力学 Weighted WBC** 分层实时运控框架（`legged/`）与全自主任务栈（`dog_auto/`）。
> 如需查阅 ROBOCON 2026 赛场一代基线（VMC + 闭式 WBC，含台阶跳 / 碎石路 / 木桥长跳等竞技步态），请切换至 [`v1-vmc-competition`](https://github.com/gracedaothanapornrei7547-beep/legged_dog/tree/v1-vmc-competition) 分支或 [`v1.0`](https://github.com/gracedaothanapornrei7547-beep/legged_dog/releases/tag/v1.0) 标签。

---

## 1. 系统概述

全国大学生机器人大赛 ROBOCON 2026 赛季足式机器人整机开源工程，分为两大独立解耦子系统：
- **`legged/`（500 Hz 实时动力学运控，v2.0 架构）**：面向 12-DOF 放大式五连杆（5-bar pantograph，含 60° 斜轴，整机实测 `11.52 kg`）并联腿与 12 颗**灵足 RS02** 关节电机的纯 **C++17 + Eigen3** 七包分层实时框架。基于 PREEMPT_RT 500 Hz 确定性调度、实时路径零堆分配、零第三方 QP 依赖（自研 ADMM QP）、零 DDS 侵入；集成 18-DoF 接触融合卡尔曼滤波、13 态 SRBD-MPC、18-DoF 闭链约化全身动力学与 30×38 Weighted WBC，内置 4 套地形预设并支持 SBUS 遥控与上层导航 `/cmd_vel` 双源无缝仲裁；
- **`dog_auto/`（任务赛全自主栈）**：以 Livox MID360 3D 激光雷达为核心，结合 Point-LIO 激光惯导里程计、small_gicp 点云重定位与 Nav2 全向跟踪；通过 FSM 决策教练机与 X5 智能机械臂协同，实现视觉识别、物料扫描与自动抓取码垛，与新版 `legged/` 共用 48 B POSIX Seqlock 共享内存 `/legged_nav_cmd` 二进制 ABI。

---

## 2. 实机展示与运行演示

<div align="center">
  <table>
    <tr>
      <td align="center"><b>机器狗正侧视图 (Side View)</b></td>
      <td align="center"><b>机器狗等轴侧视图 (Isometric View)</b></td>
    </tr>
    <tr>
      <td><img src="docs/images/robot_side_view.jpg" width="460" alt="Robot Side View"/></td>
      <td><img src="docs/images/robot_iso_view.jpg" width="460" alt="Robot Isometric View"/></td>
    </tr>
    <tr>
      <td align="center">高刚度 CNC 铝合金镂空连杆 · 紧凑中置电机布局</td>
      <td align="center">分层强弱电物理隔离 · 4 路 CAN 穿透板与双托盘架构</td>
    </tr>
  </table>
</div>

### 实机运行视频

> [!TIP]
> **待插入运行视频**：本地视频 `docs/VID20260630221357.mp4` 未直接提交进 Git 仓库（避免仓库体积膨胀）。请在 GitHub 网页端打开本 `README.md` 点击右上角 **Edit**，将 `docs/VID20260630221357.mp4` 直接拖入此编辑区域，用生成的 `https://github.com/user-attachments/assets/...` 链接替换本提示块即可实现原生在线播放。

---

## 3. 硬件规格与电气拓扑

### 3.1 核心硬件参数
| 模块 | 选型方案 | 接口 / 通信协议 | 运行特性 |
| :--- | :--- | :--- | :--- |
| **机构构型** | 12-DOF 缩放五连杆并联腿 (5-bar pantograph) | - | `l1=0.13 m`, `l2=0.16 m`, `l3=0.055 m`, `gamma=60°` 斜轴；整机 `11.52 kg`（机身 `9.60 kg` + 4 × `0.48 kg` 6061 铝连杆） |
| **驱动电机** | 12 × **灵足 RS02** 准直驱行星电机 | 4 路独立 USB-CAN (1Mbps) | `7.75:1` 减速比，峰值 `17 Nm` / 额定 `6 Nm`，转子反射惯量 `0.0060 kg·m²` |
| **CAN 总线映射** | 4 × 独立 SocketCAN 通道 | 3-Slot 分片并发下发 | `FL=can5 / FR=can3 / BL=can7 / BR=can6` (1 Mbps) |
| **车载上位机** | 车载工控核心 (x86_64) | Ubuntu 22.04 LTS | PREEMPT_RT 实时内核，统一调度导航与 500 Hz 运控 |
| **激光感知** | **Livox MID360** 3D 激光雷达 | RJ45 工业以太网 | 360° × 59° 超大视场角高频点云流 |
| **作业机构** | **X5 智能机械臂单元** | USB 串口 `/dev/ttyX5` | 自定义紧凑二进制协议，集成视觉识别与抓取 |
| **姿态感知** | **Wheeltec / Yesense H30 9 轴 IMU** | USB 串口 `/dev/wheeltec_IMU` | `460800` 波特率，标准右手 FLU 安装 |
| **遥控通信** | **SBUS 航模遥控接收机** | 串口 `100000 8E2` | 自动扫描 `/dev/ttyUSB*` 与反相极性，支持调高、复位与速度缩放 |

### 3.2 硬件电气互联图
```mermaid
flowchart TD
    PWR["<b>⚡ 动力电池组与独立降压供电</b><br/>• 上位机稳压供电 | 机械臂专用稳压供电 | 12 颗电机强电直供"]

    PERIPH["<b>📡 核心感知与作业机构</b><br/>• Livox MID360 3D 激光雷达 (RJ45 工业以太网)<br/>• X5 智能机械臂 (USB 串口 /dev/ttyX5)<br/>• Wheeltec / Yesense H30 IMU (串口 @460800, FLU)<br/>• SBUS 航模遥控接收机 (100000 8E2)"]

    HOST["<b>🖥️ 车载工控上位机 (Ubuntu PREEMPT_RT)</b><br/>【整机计算、感知融合与 500Hz 运控中枢】"]

    ACTUATORS["<b>⚙️ 4 路独立 USB-CAN 穿透板与执行机构</b><br/>• FL=can5 / FR=can3 / BL=can7 / BR=can6 (4 路独立 1Mbps 总线)<br/>• 12 × 灵足 RS02 准直驱行星电机 (每腿 3 自由度)"]

    PWR -.->|"独立稳压供电"| HOST
    PERIPH <-->|"点云 / 串口 / 遥控数据流"| HOST
    HOST <-->|"4 路独立 USB 总线"| ACTUATORS
```

---

## 4. 控制架构与 DDS-Free 无锁实时桥

系统在上位机内部实施了**进程级 DDS 隔离架构**，彻底杜绝上层 ROS 2 通信抖动对 500 Hz 底层动力学控制闭环的影响：

```mermaid
flowchart TD
    L1["<b>【上层】ROS 2 导航与任务决策栈 (dog_auto)</b><br/>• Point-LIO 激光惯导里程计 (MID360) → small_gicp 重定位<br/>• Nav2 全向纯跟踪路径规划器 (发布 /cmd_vel)<br/>• Mission Director 任务状态机 (串口调度 X5 机械臂)"]

    L2["<b>【中层】跨域无锁实时桥 (legged_cmd_bridge / cmd_bridge)</b><br/>• 订阅 ROS 2 /cmd_vel 速度话题（二选一启动，二进制兼容）<br/>• 按 48 B ABI 写入 POSIX 共享内存并维护超时看门狗"]

    SHM[("<b>POSIX 共享内存 /legged_nav_cmd</b><br/>• 48 B 固定布局 + 无锁顺序锁 (Seqlock)<br/>• 单一真源 (Single Source of Truth)")]

    L3["<b>【底层】500Hz PREEMPT_RT 实时运控 (legged_controller_node)</b><br/>• 脱离 ROS 2 / DDS，实时线程绑核 SCHED_FIFO 零堆分配<br/>• SBUS + /cmd_vel 双源无缝仲裁（人工推杆优先）<br/>• 18-DoF 接触融合 KF → 13 态 SRBD-MPC (~41.7 Hz 降频)<br/>• 18-DoF 闭链约化动力学 + 30×38 Weighted WBC (500 Hz)<br/>• 4 路 SocketCAN 3-Slot 并发驱动 ➔ 12 × 灵足 RS02"]

    L1 -->|"/cmd_vel (Twist 速度指令)"| L2
    L2 -->|"Seqlock 无锁原子写入"| SHM
    SHM -->|"mmap 只读直读"| L3
```

---

## 5. 核心算法特性

### 5.1 SRBD-MPC + 闭链约化动力学 Weighted WBC (`legged/`)

- **五连杆 60° 斜轴闭链切空间映射（`legged_interface/model/closed_chain_map`）**：推导含 60° 斜轴的五连杆并联腿一阶/二阶解析闭链雅可比与偏置项，将 26 维树状广义坐标精确投影至 18 维独立广义坐标（$`\boldsymbol{v}_{18} = [\boldsymbol{v}_b^w,\; \boldsymbol{\omega}_b^w,\; \dot{\boldsymbol{q}}_a]^T`$），全程零堆分配；
- **18-DoF 闭链约化全身动力学（`legged_interface/model/reduced_dynamics`）**：综合实测 6061 铝连杆质量惯量与 RS02 转子反射惯量（`0.0060 kg·m²`），建立机身 FLU / 世界 ENU 统一系下的闭链约化动力学方程：

$$
\bar{\boldsymbol{M}}(\boldsymbol{q})\dot{\boldsymbol{v}}_{18} + \bar{\boldsymbol{h}}(\boldsymbol{q}, \boldsymbol{v}_{18}) = \begin{bmatrix} \boldsymbol{0}_6 \\ \boldsymbol{I}_{12} \end{bmatrix}\boldsymbol{\tau}_a + \boldsymbol{J}_c^T \boldsymbol{f}_c
$$

- **13 态单刚体凸 MPC（`legged_interface/mpc/srbd_mpc`）**：状态 $`\boldsymbol{x} = [\phi,\theta,\psi,p_x,p_y,p_z,\omega_x,\omega_y,\omega_z,v_x,v_y,v_z,g]^T \in \mathbb{R}^{13}`$，预测时域 `H=8`、步长 `dt=0.03 s`（前瞻 `0.24 s`），决策变量 `NU=96`、摩擦锥/锁零约束 `NC=160`；默认 `~41.7 Hz` 降频求解（自研零堆分配 ADMM QP），输出第 0 步最优世界系足端反力参考值；
- **30×38 加权全身动力学 QP（`legged_wbc/weighted_wbc`）**：决策变量 $`\boldsymbol{x} = [\dot{\boldsymbol{v}}_{18};\; \boldsymbol{f}_c^{\text{world}}] \in \mathbb{R}^{30}`$，约束维度 `NC=38`（6 条浮动基约化动力学等式 + 20 条四腿单边法向力与四棱摩擦锥 + 12 条 `±17 Nm` 主动电机力矩硬限幅）；500 Hz 实时热启动求解并反算前馈力矩；
- **18 维接触融合线性卡尔曼滤波（`legged_estimation/linear_kalman_filter`）**：状态 $`\boldsymbol{x} = [\boldsymbol{p}_b,\; \boldsymbol{v}_b,\; \boldsymbol{p}_{f0..3}]^T \in \mathbb{R}^{18}`$，逐腿 7×7 Joseph 形式更新保障协方差半正定，结合迟滞接触检测与摆动腿过程/量测噪声膨胀抑制悬空拖拽；
- **多地形预设与双源仲裁（`legged_controllers/`）**：支持 `--cmd-mode <auto|sbus|cmd_vel>` 双源仲裁（`auto` 模式下 SBUS 推杆即时接管，回中后自动跟随 `/cmd_vel`），并提供 4 套 `--terrain` 预设（`MPC` 与 `WBC` 共享同一摩擦系数 $`\mu`$）：

| 预设参数 | 适用路面 | 摩擦系数 `mu` | 周期 / 占空比 | 站高 / 抬腿高 | 最大速度 `vx / vy / wz` |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `flat`（默认） | 普通水泥 / 塑胶 / 室内硬质平地 | `0.70` | `0.40 s / 0.60` | `23 / 6.0 cm` | `0.75 / 0.40 / 2.0` |
| `slippery` | 光滑瓷砖 / 环氧 / 湿滑低摩擦路面 | `0.38` | `0.44 s / 0.65` | `22.5 / 5.0 cm` | `0.45 / 0.25 / 1.2` |
| `grass` | 户外草地 / 碎石 / 不平土路 | `0.60` | `0.42 s / 0.62` | `22 / 8.0 cm` | `0.55 / 0.30 / 1.5` |
| `slope` | 斜坡 / 坡道路面 | `0.65` | `0.42 s / 0.65` | `21 / 6.5 cm` | `0.50 / 0.25 / 1.2` |

- **离线自检与诊断工具**：内置免硬件 9 项全链路自检与耗时基准工具 `wbc_verify`，以及免 CAN 手掰校验 IMU 外参方向的 `imu_test`。

### 5.2 激光惯导 SLAM 与任务决策 (`dog_auto/`)
- **Point-LIO + small_gicp**：紧耦合 MID360 内置 IMU，提供 200 Hz 激光里程计与极速全局重定位；
- **同源栅格代价地图**：建图退出时截取高度带 `0.1m ~ 0.8m` 点云正交投影，自动生成与 PCD 天然对齐的 2D 代价栅格，无需人工对齐坐标系；
- **确定性 FSM 任务教练**：以状态机为核心统筹全场作业（S0 初始化 → S1 数字识别 → S2 原料扫描 → S3/S4 左右抓取 → S5 分区分拣码垛 → 自主返航）。

---

## 6. 代码组织结构与快速运行

### 6.1 目录结构
```text
legged_control/
├── README.md                 # 整机总架构文档 (本文件)
├── LICENSE                   # Apache-2.0 开源协议
├── docs/images/              # 实机展示照片
├── legged/                   # 500 Hz 实时 SRBD-MPC + Weighted WBC 运控工程 (7 包 C++17)
│   ├── README.md             # 编译、预设、自检与运维脚本说明
│   ├── scripts/              # CAN 拉起、看门狗、USB 端口锁定与开机自启脚本
│   └── src/
│       ├── legged_description/   # URDF 与 MuJoCo 闭链物理描述文件 (11.52 kg)
│       ├── legged_common/        # 共享类型、NavCmdShm (48 B ABI)、ADMM QP、无锁遥测
│       ├── legged_interface/     # 五连杆闭链运动学、18-DoF 约化动力学、步态、Raibert、SRBD-MPC
│       ├── legged_estimation/    # 18-DoF 接触融合卡尔曼滤波器与接触检测
│       ├── legged_wbc/           # WbcBase 与 30×38 WeightedWbc 全身动力学 QP
│       ├── legged_hw/            # LeggedHW、PREEMPT_RT 控制环与 CAN/IMU/SBUS/SHM 驱动
│       └── legged_controllers/   # LeggedController、地形预设、桥节点、wbc_verify、imu_test
└── dog_auto/                 # 任务赛全自主系统 (ROS 2 Humble)
    ├── README.md             # 编译与发车指南
    ├── nav/                  # MID360 激光导航栈 (point_lio, small_gicp, nav2)
    ├── dicision/             # 任务决策机 (mission_director, X5 串口协议)
    └── legged_nav/           # 任务赛底盘实时桥 (cmd_bridge, nav_quad 共享内存通信)
```

更多编译与部署细节请参阅 [legged/README.md](legged/README.md) 与 [dog_auto/README.md](dog_auto/README.md)。

### 6.2 `legged/` 快速编译与运行
```bash
cd legged

# 1. 拉起 4 路 SocketCAN 接口（幂等，已 UP 绝不 cycle）
sudo scripts/setup-can.sh

# 2. 编译并加载工作空间
colcon build --symlink-install
source install/setup.bash

# 3. 可选：启动独立 /cmd_vel -> /dev/shm/legged_nav_cmd 桥节点
#    （与 dog_auto/legged_nav_ros/cmd_bridge 二进制兼容，二选一启动）
ros2 run legged_controllers legged_cmd_bridge

# 4. 启动 500 Hz 实时主控
ros2 run legged_controllers legged_controller_node --terrain flat --cmd-mode auto

# 5. 免硬件离线自检与 IMU 安装方向核验
ros2 run legged_controllers wbc_verify
ros2 run legged_controllers imu_test
```

---

## License

本项目遵循 [Apache-2.0 License](LICENSE) 开源协议。
