# legged_dog

面向 12-DoF 缩放五连杆并联四足机器人的 500 Hz 实时动力学运动控制框架（纯 C++17 + Eigen3）。

<p align="center">
  <a href="https://github.com/gracedaothanapornrei7547-beep/legged_dog/actions/workflows/ci.yml"><img src="https://github.com/gracedaothanapornrei7547-beep/legged_dog/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-17%20%2B%20Eigen3-blue?style=flat-square" alt="C++17 + Eigen3">
  <img src="https://img.shields.io/badge/ROS-2%20Humble-22314E?style=flat-square" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Control-SRBD--MPC%20%2B%20Weighted%20WBC-blueviolet?style=flat-square" alt="SRBD-MPC + Weighted WBC">
  <img src="https://img.shields.io/badge/Real--Time-500Hz%20PREEMPT__RT-success?style=flat-square" alt="500Hz PREEMPT_RT">
  <img src="https://img.shields.io/badge/License-Apache--2.0-green?style=flat-square" alt="Apache-2.0">
</p>

> [!NOTE]
> 当前 `main` 分支为 `v2.0`（SRBD-MPC + 18-DoF 闭链约化动力学 Weighted WBC）。早期基于 VMC 与闭式力分配的实现归档于 [`v1.0`](https://github.com/gracedaothanapornrei7547-beep/legged_dog/tree/v1.0) 标签。

## 核心特性

- **零第三方求解器依赖**：全栈基于 C++17 与 Eigen3 实现，内置编译期定长 ADMM QP 求解器（支持 `solve_block_diag` 块对角加速），不依赖 Pinocchio、OCS2、OSQP 或 qpOASES。
- **闭链解析动力学建模**：针对 60° 斜轴缩放五连杆机构，推导 26 → 18 维一阶/二阶闭链切空间投影及含 16 根连杆惯量与转子反射惯量的 18-DoF 约化动力学。
- **异步 SRBD-MPC + Weighted WBC 分层架构**：上层 `~41.7 Hz` 凸 MPC 通过无等待 `TripleBuffer` 异步求解 `0.24 s` 前瞻接触力分配（相对稠密版提速 `4.05×–4.11×`），下层 `500 Hz` 加权 WBC 在动力学、摩擦锥与 `±17 Nm` 关节力矩硬约束下求解全身加速度与前馈力矩。
- **500 Hz 硬实时零堆分配**：控制循环运行于 `PREEMPT_RT` + `SCHED_FIFO`，实时路径零动态内存分配、零 DDS 依赖；外部 `/cmd_vel` 经 48 B POSIX Seqlock 共享内存解耦并支持 SBUS 优先仲裁。
- **可复现校验与基准体系**：内置 `flat / slippery / grass / slope` 4 套预设、10 项全链路离线校验 `wbc_verify`、分位耗时压测 `qp_benchmark` 及 `MTTL v5` 遥测解析脚本 `plot_telemetry.py`，由 GitHub Actions CI 自动验证。

## 实机展示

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

## 系统架构与算法

```mermaid
flowchart TD
    SENS["传感与指令输入<br/>4×CAN · IMU · SBUS / SHM"] --> EST["状态估计<br/>触地检测 + 18-DoF KF"]
    EST --> PLAN["步态与落脚规划<br/>Trot + 2D Raibert"]
    EST --> MPC["SRBD-MPC (异步 ~41.7 Hz)<br/>13 态 · 96×160 块对角 QP"]
    EST --> DYN["闭链约化动力学<br/>26→18 投影 · 18-DoF"]
    PLAN --> MPC
    PLAN --> WBC["Weighted WBC (500 Hz)<br/>30×38 QP · ±17 Nm"]
    MPC -->|"TripleBuffer f_ref"| WBC
    DYN -->|"M_bar, h_bar, J_c"| WBC
    WBC -->|"tau_a, kd"| ACT["执行器<br/>12×RobStride RS02"]
```

### SRBD-MPC (`legged_interface/mpc`)

状态向量定义在世界系（ENU），并入重力分量作为第 13 维状态：$`\boldsymbol{x} = [\phi, \theta, \psi, \boldsymbol{p}, \boldsymbol{\omega}, \boldsymbol{v}, g]^T \in \mathbb{R}^{13}`$。在当前偏航角 $`\psi`$ 下计算等效世界系惯量 $`\boldsymbol{I}_w = \boldsymbol{R}_z(\psi)\boldsymbol{I}_b\boldsymbol{R}_z^T(\psi)`$（$`\boldsymbol{I}_b = \mathrm{diag}(0.145, 0.373, 0.450)\;\text{kg}\cdot\text{m}^2`$），经前向欧拉离散并按预测时域 `H = 8`、`dt = 0.03 s`（前瞻 `0.24 s`）凝聚为 96 变量 × 160 约束的稠密凸 QP：

$$
\min_{\boldsymbol{U} \in \mathbb{R}^{96}} \frac{1}{2}\boldsymbol{U}^T(\boldsymbol{B}_{qp}^T \boldsymbol{Q}\boldsymbol{B}_{qp} + \boldsymbol{R})\boldsymbol{U} + \left[\boldsymbol{B}_{qp}^T \boldsymbol{Q}(\boldsymbol{A}_{qp}\boldsymbol{x}_0 - \boldsymbol{X}_{\text{ref}})\right]^T \boldsymbol{U}
$$

- **约束与加速**：支撑腿施加单边法向力界 $`f_{z,\min} \le f_z \le f_{z,\max}`$ 与四棱锥摩擦锥 $`|f_x|, |f_y| \le \mu f_z`$，摆动腿锁定三分力为 0。利用时不变块 Toeplitz 递推凝聚 `P` 与 32 块 `5×3` 块对角 ADMM 求解，与稠密参考解最大偏差 `< 1.3e-12 N`。
- **异步调度**：默认通过无等待 `TripleBuffer` 与原子代号 `reset_epoch_` 将 MPC 解耦至独立后台线程（`~41.7 Hz` 提交），消除 500 Hz 主环尖峰并隔离跨复位旧解；可通过 `async_worker = false` 切回同步模式用于确定性回放。

### 闭链 Weighted WBC (`legged_wbc`, `legged_interface/model`)

**18-DoF 闭链约化动力学**：针对缩放五连杆构型（`l1=0.13 m`, `l2=0.16 m`, `l3=0.055 m`, `gamma=60°`），构建一阶/二阶解析闭链映射 $`\dot{\boldsymbol{q}}_p = \boldsymbol{J}_{pa}\dot{\boldsymbol{q}}_a,\; \ddot{\boldsymbol{q}}_p = \boldsymbol{J}_{pa}\ddot{\boldsymbol{q}}_a + \boldsymbol{b}_p`$，将 26 维树状坐标切空间投影至 18 维独立广义速度 $`\boldsymbol{v}_{18} = [\boldsymbol{v}_b^w, \boldsymbol{\omega}_b^w, \dot{\boldsymbol{q}}_a]^T`$。计入机身（`9.60 kg`）、16 根铝合金连杆（`1.92 kg`）与转子反射惯量（`0.0060 kg·m²`）：

$$
\bar{\boldsymbol{M}}(\boldsymbol{q})\dot{\boldsymbol{v}}_{18} + \bar{\boldsymbol{h}}(\boldsymbol{q}, \boldsymbol{v}_{18}) = \begin{bmatrix} \boldsymbol{0}_6 \\ \boldsymbol{I}_{12} \end{bmatrix}\boldsymbol{\tau}_a + \boldsymbol{J}_c^T \boldsymbol{f}_c
$$

**30×38 加权 QP（500 Hz）**：决策变量为 $`\boldsymbol{x} = [\dot{\boldsymbol{v}}_{18};\; \boldsymbol{f}_c^{\text{world}}] \in \mathbb{R}^{30}`$。最小二乘目标按权重依次覆盖支撑足零滑移（`1.0e4`，阻尼 `kd = 20.0`）、机身系解耦姿态角加速度（`2.0e3`）、质心线加速度（`8.0e2`）、摆动足操作空间加速度（`5.0e2`）、MPC 反力跟踪（`w_xy = 4.0, w_z = 1.0`）及广义加速度正则（`1.0e-2`）。

**硬约束与力矩映射**：38 行线性约束包含 6 条浮动基约化动力学等式、20 条法向力与四棱摩擦锥约束（摆动腿锁零）及 12 条主动电机力矩限幅（$`|\boldsymbol{\tau}_a| \le 17\;\text{Nm}`$）。求解后由逆动力学反算前馈力矩；主控制器以 $`\boldsymbol{\tau}_a`$ 前馈加底层轻阻尼驱动电机（`leg_kp = 0`），`WeightedWbc` 输出接口同时提供单步积分参考角 $`\boldsymbol{q}_{\text{next}}`$ 供位置混合模式扩展：

$$
\boldsymbol{\tau}_a = \bar{\boldsymbol{M}}_a\dot{\boldsymbol{v}}_{18} + \bar{\boldsymbol{h}}_a - \boldsymbol{J}_{ca}^T\boldsymbol{f}_c, \qquad \boldsymbol{q}_{\text{next}} = \boldsymbol{q} + \dot{\boldsymbol{q}}\Delta t + \frac{1}{2}\ddot{\boldsymbol{q}}_a\Delta t^2
$$

单拍 QP 异常时自动回退至重力前馈与安全关节 PD 保持连续输出。

### 求解器、状态估计与规划

- **ADMM QP (`legged_common/admm_qp`)**：编译期定长模板 `AdmmQpSolver<N, M>`，自动识别等式约束并赋予更高惩罚因子 $`\rho_{\text{eq}}`$；每次求解仅执行一次 `Eigen::LDLT` 分解，预计算 $`\rho^{-1}`$、复用残差中间乘积 $`\boldsymbol{P}\boldsymbol{x}`$ 与 $`\boldsymbol{A}^T\boldsymbol{y}`$，并提供块对角特化接口 `solve_block_diag<BR, BC>`。
- **状态估计 (`legged_estimation`)**：18 维接触融合卡尔曼滤波（逐腿 7×7 Joseph 形式更新保障半正定，摆动腿施加噪声膨胀，含互补滤波兜底）；结合力矩残差与垂向高度误差双判据触地检测及双阈值（`0.70 / 0.30`）非对称迟滞滤波。
- **步态与落脚规划 (`legged_interface`)**：对角 Trot（摆动相 $`\sin^2(\pi s)`$ 轨迹）与抬脚上升沿锁存的 2D Raibert 捕获点偏移，支持 `flat / slippery / grass / slope` 4 套预设（MPC 与 WBC 共用摩擦系数 $`\mu`$）。

## 性能基准

以下数据由 GitHub Actions CI 自动实测（[run `52266705829`](https://github.com/gracedaothanapornrei7547-beep/legged_dog/actions/runs/52266705829)，`ros:humble-ros-base` / Ubuntu 22.04，4 vCPU `Intel Xeon Platinum 8573C`，`g++ 11.4.0 -O3` 默认可移植编译）：

| 场景 (`qp_benchmark`) | Mean (us) | P95 (us) | P99 (us) | Max (us) | 迭代 Mean/Max | 收敛率 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `WBC 30×38` 冷启动 | 37.4 | 42.6 | 52.6 | 56.6 | 20.0 / 20 | 100.0% |
| `WBC 30×38` 稳态热启动 | 18.2 | 18.3 | 26.4 | 40.0 | 1.0 / 10 | 100.0% |
| `WBC 30×38` 相位切换 | 20.7 | 37.9 | 56.1 | 56.3 | 3.6 / 40 | 100.0% |
| `MPC 96×160` Dense 冷启动 | 589.8 | 644.2 | 649.7 | 665.5 | 15.6 / 20 | 100.0% |
| `MPC 96×160` BlockDiag 冷启动 | 143.7 | 165.5 | 179.2 | 184.8 | 15.6 / 20 | 100.0% |
| `MPC 96×160` Dense 热启动 (24 ms) | 610.8 | 698.1 | 714.8 | 803.3 | 18.0 / 30 | 100.0% |
| `MPC 96×160` BlockDiag 热启动 | 151.0 | 190.7 | 197.0 | 221.0 | 18.0 / 30 | 100.0% |
| `MPC 96×160` BlockDiag 换相阶跃 | 180.1 | 228.4 | 261.7 | 270.0 | 24.6 / 40 | 100.0% |

- **等价性与加速比**：4 步态相位下块对角 MPC 与稠密参考解最大误差 `1.243e-12 N`；冷启动加速 **`4.11×`**，热启动加速 **`4.05×`**（稠密热启动 Max `803.3 us` 超越 667 us 单 CAN 分片窗，优化后压至 `221.0 us`）。
- **500 Hz 闭环（600 拍，含动力学 + MPC + WBC）**：同步 MPC 为 `Mean 54.0 / P95 195.8 / P99 240.0 / Max 472.5 us`；异步 `TripleBuffer` MPC 降至 **`Mean 40.4 / P95 80.7 / P99 84.4 / Max 129.1 us`**（`>667 us` 与 `>2000 us` 均为 `0/600`，后台线程 `50` 次求解 `Mean 164.4 / Max 295.0 us / fail=0`）。
- 机载端可追加 `-DLEGGED_ENABLE_NATIVE_ARCH=ON` 开启 `-march=native` SIMD 加速（注：以上为 x86 CI 基准，实机周期仍需在目标机载板实测）。

## 代码结构与硬件规格

| 包名 (`legged/src/`) | 功能职责 |
| :--- | :--- |
| `legged_description` | URDF 与 MuJoCo 闭链模型描述（`11.52 kg`, `armature=0.0060`） |
| `legged_common` | 共享类型、`NavCmdShm`（48 B Seqlock）、`TripleBuffer`、安全钳位、ADMM QP、无锁遥测 |
| `legged_interface` | 五连杆闭链运动学、18-DoF 约化动力学、Trot、2D Raibert、13 态 SRBD-MPC 与 `AsyncSrbdMpc` |
| `legged_estimation` | 18-DoF 接触融合卡尔曼滤波、双判据触地检测与迟滞滤波 |
| `legged_wbc` | `WbcBase` 与 30×38 `WeightedWbc` 全身动力学 QP |
| `legged_hw` | `LeggedHW`、`PREEMPT_RT` `LeggedHWLoop` 与 CAN / IMU / SBUS / SHM 驱动 |
| `legged_controllers` | `LeggedController`、地形预设、桥节点、`wbc_verify`、`qp_benchmark`、`imu_test` |

- **机构与执行**：12-DoF 缩放五连杆并联腿，整机 `11.52 kg`（机身 `9.60 kg` + 4 × `0.48 kg`）；12 × RobStride RS02（减速比 `7.75:1`，峰值 `17 Nm`），4 路 1 Mbps SocketCAN（`FL=can5 / FR=can3 / BL=can7 / BR=can6`），3-Slot 分片并发。
- **传感与计算**：Wheeltec / Yesense H30 IMU（`/dev/wheeltec_IMU @ 460800`，FLU）；SBUS（`100000 8E2`）；Ubuntu 22.04 LTS `PREEMPT_RT`，`SCHED_FIFO` 优先级 80，内置 `MTTL v5`（256 B）无锁遥测。

## 快速开始

```bash
cd legged
sudo scripts/setup-can.sh
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DLEGGED_ENABLE_NATIVE_ARCH=ON
source install/setup.bash
ros2 run legged_controllers legged_controller_node --terrain flat --cmd-mode auto
ros2 run legged_controllers wbc_verify
ros2 run legged_controllers qp_benchmark
python3 scripts/plot_telemetry.py log/legged_*.bin --save summary.png
```

命令行参数、地形预设详表、`legged_cmd_bridge`、`imu_test` 与开机自启脚本见 [legged/README.md](legged/README.md)。

## 开源协议

[Apache-2.0](LICENSE)
