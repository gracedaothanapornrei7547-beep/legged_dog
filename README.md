# legged_dog

面向 12-DoF 缩放五连杆并联四足机器人的 500 Hz 实时动力学运动控制框架（纯 C++17 + Eigen3）。

<p align="center">
  <img src="https://img.shields.io/badge/C%2B%2B-17%20%2B%20Eigen3-blue?style=flat-square" alt="C++17 + Eigen3">
  <img src="https://img.shields.io/badge/ROS-2%20Humble-22314E?style=flat-square" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Control-SRBD--MPC%20%2B%20Weighted%20WBC-blueviolet?style=flat-square" alt="SRBD-MPC + Weighted WBC">
  <img src="https://img.shields.io/badge/Real--Time-500Hz%20PREEMPT__RT-success?style=flat-square" alt="500Hz PREEMPT_RT">
  <img src="https://img.shields.io/badge/License-Apache--2.0-green?style=flat-square" alt="Apache-2.0">
</p>

> [!NOTE]
> 当前 `main` 分支为 `v2.0`（SRBD-MPC + 18-DoF 闭链约化动力学 Weighted WBC）。早期基于 VMC 与闭式力分配的实现归档于 [`v1.0`](https://github.com/gracedaothanapornrei7547-beep/legged_dog/tree/v1.0) 标签。

## Demo

<div align="center">
  <table>
    <tr>
      <td><img src="docs/images/robot_side_view.jpg" width="440" alt="Side View"/></td>
      <td><img src="docs/images/robot_iso_view.jpg" width="440" alt="Isometric View"/></td>
    </tr>
    <tr>
      <td align="center">侧视图</td>
      <td align="center">等轴侧视图</td>
    </tr>
  </table>
</div>

https://github.com/user-attachments/assets/e48e8374-1df3-4eec-b63d-37769962f41b

## Highlights

- **零第三方求解器依赖**：全栈基于 C++17 与 Eigen3 实现，内置编译期定长 ADMM QP 求解器，不依赖 Pinocchio、OCS2、OSQP 或 qpOASES。
- **闭链解析动力学建模**：针对 60° 斜轴缩放五连杆机构，推导 26 → 18 维一阶/二阶闭链切空间投影及含 16 根连杆惯量与转子反射惯量的 18-DoF 约化动力学。
- **SRBD-MPC + Weighted WBC 分层架构**：上层 `~41.7 Hz` 凸 MPC 进行 `0.24 s` 前瞻接触力分配，下层 `500 Hz` 加权 WBC 在动力学、摩擦锥与 `±17 Nm` 关节力矩硬约束下求解全身加速度与前馈力矩。
- **500 Hz 硬实时零堆分配**：控制循环运行于 `PREEMPT_RT` + `SCHED_FIFO`，实时路径零动态内存分配、零 DDS 依赖；外部 `/cmd_vel` 经 48 B POSIX Seqlock 共享内存解耦并支持 SBUS 优先仲裁。
- **多地形工况与离线校验**：内置 `flat / slippery / grass / slope` 4 套预设及 9 项全链路离线数值校验工具 `wbc_verify`。

## Architecture & Algorithms

```mermaid
flowchart LR
    SENS["Sensors<br/>4xCAN · IMU · SBUS / SHM"] --> EST["State Estimation<br/>Contact + 18-DoF KF"]
    EST --> PLAN["Gait & Foot Planner<br/>Trot + 2D Raibert"]
    EST --> MPC["SRBD-MPC (~41.7 Hz)<br/>13-State · 96x160 QP"]
    EST --> DYN["Closed-Chain Dynamics<br/>26->18 Map · 18-DoF"]
    PLAN --> MPC
    PLAN --> WBC["Weighted WBC (500 Hz)<br/>30x38 QP · +-17 Nm"]
    MPC -->|"f_ref"| WBC
    DYN -->|"M_bar, h_bar, J_c"| WBC
    WBC -->|"tau_a, q_next"| ACT["Actuators<br/>12xRobStride RS02"]
```

### SRBD-MPC (`legged_interface/mpc`)

状态向量定义在世界系（ENU），并入重力分量作为第 13 维状态：$`\boldsymbol{x} = [\phi, \theta, \psi, \boldsymbol{p}, \boldsymbol{\omega}, \boldsymbol{v}, g]^T \in \mathbb{R}^{13}`$。在当前偏航角 $`\psi`$ 下计算等效世界系惯量 $`\boldsymbol{I}_w = \boldsymbol{R}_z(\psi)\boldsymbol{I}_b\boldsymbol{R}_z^T(\psi)`$（$`\boldsymbol{I}_b = \operatorname{diag}(0.145, 0.373, 0.450)\;\text{kg}\cdot\text{m}^2`$），经前向欧拉离散并按预测时域 `H = 8`、`dt = 0.03 s`（前瞻 `0.24 s`）凝聚为 96 变量 × 160 约束的稠密凸 QP：

$$
\min_{\boldsymbol{U} \in \mathbb{R}^{96}} \; \tfrac{1}{2}\boldsymbol{U}^T(\boldsymbol{B}_{qp}^T \boldsymbol{Q}\boldsymbol{B}_{qp} + \boldsymbol{R})\boldsymbol{U} + \left[\boldsymbol{B}_{qp}^T \boldsymbol{Q}(\boldsymbol{A}_{qp}\boldsymbol{x}_0 - \boldsymbol{X}_{\text{ref}})\right]^T \boldsymbol{U}
$$

- **约束**：支撑腿施加单边法向力界 $`f_{z,\min} \le f_z \le f_{z,\max}`$ 与四棱锥摩擦锥 $`|f_x|, |f_y| \le \mu f_z`$；摆动腿锁定三分力为 0。
- **调度**：12 分频（`~41.7 Hz`）求解，偏航参考作 $`\pm\pi`$ 展开，水平位置权重置 0 以面向速度与姿态跟踪；输出第 0 步最优足端反力 $`\boldsymbol{f}_{\text{ref}}^{\text{world}}`$。

### Closed-Chain Weighted WBC (`legged_wbc`, `legged_interface/model`)

**18-DoF 闭链约化动力学**：针对缩放五连杆构型（`l1=0.13 m`, `l2=0.16 m`, `l3=0.055 m`, `gamma=60°`），构建一阶/二阶解析闭链映射 $`\dot{\boldsymbol{q}}_p = \boldsymbol{J}_{pa}\dot{\boldsymbol{q}}_a,\; \ddot{\boldsymbol{q}}_p = \boldsymbol{J}_{pa}\ddot{\boldsymbol{q}}_a + \boldsymbol{b}_p`$，将 26 维树状坐标切空间投影至 18 维独立广义速度 $`\boldsymbol{v}_{18} = [\boldsymbol{v}_b^w, \boldsymbol{\omega}_b^w, \dot{\boldsymbol{q}}_a]^T`$。计入机身（`9.60 kg`）、16 根铝合金连杆（`1.92 kg`）与转子反射惯量（`0.0060 kg·m²`）：

$$
\bar{\boldsymbol{M}}(\boldsymbol{q})\dot{\boldsymbol{v}}_{18} + \bar{\boldsymbol{h}}(\boldsymbol{q}, \boldsymbol{v}_{18}) = \begin{bmatrix} \boldsymbol{0}_6 \\ \boldsymbol{I}_{12} \end{bmatrix}\boldsymbol{\tau}_a + \boldsymbol{J}_c^T \boldsymbol{f}_c
$$

**30×38 加权 QP（500 Hz）**：决策变量为 $`\boldsymbol{x} = [\dot{\boldsymbol{v}}_{18};\; \boldsymbol{f}_c^{\text{world}}] \in \mathbb{R}^{30}`$。最小二乘目标按权重依次覆盖支撑足零滑移（`1.0e4`，阻尼 `kd = 20.0`）、机身系解耦姿态角加速度（`2.0e3`）、质心线加速度（`8.0e2`）、摆动足操作空间加速度（`5.0e2`）、MPC 反力跟踪（`w_xy = 4.0, w_z = 1.0`）及广义加速度正则（`1.0e-2`）。

**硬约束与力矩映射**：38 行线性约束包含 6 条浮动基约化动力学等式、20 条法向力与四棱摩擦锥约束（摆动腿锁零）及 12 条主动电机力矩限幅（$`|\boldsymbol{\tau}_a| \le 17\;\text{Nm}`$）。求解后由逆动力学反算前馈力矩并执行单步积分：

$$
\boldsymbol{\tau}_a = \bar{\boldsymbol{M}}_a\dot{\boldsymbol{v}}_{18} + \bar{\boldsymbol{h}}_a - \boldsymbol{J}_{ca}^T\boldsymbol{f}_c, \qquad \boldsymbol{q}_{\text{next}} = \boldsymbol{q} + \dot{\boldsymbol{q}}\Delta t + \tfrac{1}{2}\ddot{\boldsymbol{q}}_a\Delta t^2
$$

单拍 QP 异常时自动回退至重力前馈以维持输出连续。

### Solver, Estimation & Planning

- **ADMM QP (`legged_common/admm_qp`)**：编译期定长模板 `AdmmQpSolver<N, M>`，自动识别等式约束并赋予更高惩罚因子 $`\rho_{\text{eq}}`$；每次求解仅执行一次 `Eigen::LDLT` 分解，迭代内完成过松弛（$`\alpha = 1.6`$）箱式投影与帧间热启动，统一求解 MPC（`96×160`）与 WBC（`30×38`）。
- **状态估计 (`legged_estimation`)**：18 维接触融合卡尔曼滤波（逐腿 7×7 Joseph 形式更新保障半正定，摆动腿施加噪声膨胀，含互补滤波兜底）；结合力矩残差与垂向高度误差双判据触地检测及双阈值（`0.70 / 0.30`）非对称迟滞滤波。
- **步态与落脚规划 (`legged_interface`)**：对角 Trot（摆动相 $`\sin^2(\pi s)`$ 轨迹）与抬脚上升沿锁存的 2D Raibert 捕获点偏移，支持 `flat / slippery / grass / slope` 4 套预设（MPC 与 WBC 共用摩擦系数 $`\mu`$）。

## Packages & Hardware

| Package (`legged/src/`) | Responsibility |
| :--- | :--- |
| `legged_description` | URDF 与 MuJoCo 闭链模型描述（`11.52 kg`, `armature=0.0060`） |
| `legged_common` | 共享类型、`NavCmdShm`（48 B Seqlock ABI）、安全钳位、ADMM QP、无锁遥测 |
| `legged_interface` | 五连杆闭链运动学、18-DoF 约化动力学、Trot、2D Raibert、13 态 SRBD-MPC |
| `legged_estimation` | 18-DoF 接触融合卡尔曼滤波、双判据触地检测与迟滞滤波 |
| `legged_wbc` | `WbcBase` 与 30×38 `WeightedWbc` 全身动力学 QP |
| `legged_hw` | `LeggedHW`、`PREEMPT_RT` `LeggedHWLoop` 与 CAN / IMU / SBUS / SHM 驱动 |
| `legged_controllers` | `LeggedController`、地形预设、桥节点、`wbc_verify`、`imu_test` |

- **机构**：12-DoF 缩放五连杆并联腿，整机 `11.52 kg`（机身 `9.60 kg` + 4 × `0.48 kg`）。
- **执行与通信**：12 × RobStride RS02（减速比 `7.75:1`，峰值 `17 Nm`），4 路 1 Mbps SocketCAN（`FL=can5 / FR=can3 / BL=can7 / BR=can6`），3-Slot 分片并发。
- **传感与遥控**：Wheeltec / Yesense H30 IMU（`/dev/wheeltec_IMU @ 460800`，FLU）；SBUS 接收机（`100000 8E2`）。
- **计算与日志**：Ubuntu 22.04 LTS `PREEMPT_RT`，`SCHED_FIFO` 优先级 80，内置 `MTTL v5`（256 B 记录）无锁二进制遥测。

## Quick Start

```bash
cd legged
sudo scripts/setup-can.sh
colcon build --symlink-install && source install/setup.bash
ros2 run legged_controllers legged_controller_node --terrain flat --cmd-mode auto
ros2 run legged_controllers wbc_verify
```

命令行参数、地形预设详表、`legged_cmd_bridge`、`imu_test` 与开机自启脚本见 [legged/README.md](legged/README.md)。

## License

[Apache-2.0](LICENSE)
