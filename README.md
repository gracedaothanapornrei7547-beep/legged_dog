# 12-DoF 并联五连杆四足机器人实时运控框架

<p align="center">
  <img src="https://img.shields.io/badge/C%2B%2B-C%2B%2B17%20%2B%20Eigen3-blue?style=flat-square" alt="C++17 + Eigen3">
  <img src="https://img.shields.io/badge/ROS-ROS%202%20Humble-22314E?style=flat-square" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Control-SRBD--MPC%20%2B%20Weighted%20WBC-blueviolet?style=flat-square" alt="SRBD-MPC + Weighted WBC">
  <img src="https://img.shields.io/badge/Real--Time-500Hz%20PREEMPT__RT-success?style=flat-square" alt="500Hz RT">
  <img src="https://img.shields.io/badge/Actuator-RobStride%20RS02-orange?style=flat-square" alt="RobStride RS02">
  <img src="https://img.shields.io/badge/License-Apache--2.0-green?style=flat-square" alt="Apache-2.0">
</p>

> [!NOTE]
> **版本说明**：当前 `main` 分支为 `v2.0` **SRBD-MPC + 18-DoF 闭链约化动力学 Weighted WBC** 七包分层实时运控框架（`legged/`）。如需查看早期 `v1.0` 版本（VMC + 闭式力分配方案），可切换至 [`v1.0`](https://github.com/gracedaothanapornrei7547-beep/legged_dog/tree/v1.0) 标签。

---

## 1. 整体亮点与系统架构

本项目是面向 **12-DoF 缩放五连杆并联腿四足机器人**（含 60° 斜轴构型，整机实测 `11.52 kg`，12 × RobStride RS02 准直驱行星电机）的实时动力学运动控制框架（`legged/`）。整体以纯 **C++17 + Eigen3** 构建为 7 个职责解耦的 ROS 2 `ament_cmake` 包，在 PREEMPT_RT 实时内核下实现 **500 Hz** 确定性闭环力控。

### 核心工程与算法亮点

- **全栈自研，零第三方重型求解器依赖**：不依赖 Pinocchio、OCS2、OSQP 或 qpOASES；从 60° 斜轴闭链运动学、18-DoF 闭链约化动力学到编译期定长 ADMM QP 求解器，全部由纯 C++17 + Eigen3 原生实现，编译轻量、全链路透明可控。
- **严格五连杆闭链动力学（非串联近似）**：解析推导 26 维树状坐标到 18 维独立广义坐标的一阶/二阶切空间投影，完整计入 16 根 6061 铝合金连杆实测质量惯量与 RS02 转子反射惯量（`0.0060 kg·m²`）。
- **SRBD-MPC + Weighted WBC 分层协同**：上层 `~41.7 Hz` 前瞻未来 `0.24 s` 步态接触序列预分配最优地面反力，下层 `500 Hz` 在浮动基动力学等式、四棱摩擦锥与 `±17 Nm` 电机力矩硬限幅下联合优化全身加速度与接触力。
- **500 Hz PREEMPT_RT 硬实时与零 DDS 侵入**：实时主线程绑核 `CPU 3`、`SCHED_FIFO` 优先级 `80`，控制环全程零堆分配；4 路独立 SocketCAN 采用 3-Slot 分片并发下发；外部 `/cmd_vel` 经可选独立桥进程与 48 B POSIX Seqlock 共享内存 `/legged_nav_cmd` 无锁解耦，支持 SBUS 人工优先仲裁与单拍异常重力前馈兜底。
- **多地形即切与免硬件全链路自检**：内置 `flat / slippery / grass / slope` 4 套预设（MPC 与 WBC 严格同步摩擦系数 $`\mu`$），配套 9 项离线全链路数值验证与 500 Hz 耗时基准工具 `wbc_verify` 以及免 CAN 核验工具 `imu_test`。

### 总体控制闭环架构

```mermaid
flowchart TD
    SBUS["<b>SBUS 遥控输入</b><br/>(100000 8E2 · 自动反相扫描)"]
    CMDVEL["<b>外部速度指令 /cmd_vel</b><br/>(可选 legged_cmd_bridge → 48 B Seqlock SHM)"]
    ARB["<b>双源指令仲裁</b><br/>(auto 模式下 SBUS 推杆优先 / 回中跟随 SHM)"]

    HW_CAN["<b>4×SocketCAN 驱动 (1 Mbps)</b><br/>3-Slot 分片并发 · 12×RobStride RS02"]
    HW_IMU["<b>Wheeltec / Yesense H30 IMU</b><br/>(@460800 · 标准右手 FLU)"]

    CONTACT["<b>无传感器触地检测与迟滞滤波</b><br/>ContactDetector + ContactEstimator"]
    KF["<b>18-DoF 接触融合卡尔曼滤波</b><br/>LinearKalmanFilter (7×7 Joseph 更新)"]

    GAIT["<b>Trot 相位调度 + 2D Raibert 捕获点</b><br/>(抬脚上升沿锁存落脚偏移)"]
    MPC["<b>13 态 SRBD 线性凸 MPC (~41.7 Hz)</b><br/>H=8, dt=0.03s · 96×160 ADMM QP"]

    CC["<b>60° 斜轴五连杆闭链映射</b><br/>26→18 切空间投影 (T, b_t)"]
    DYN["<b>18-DoF 闭链约化动力学</b><br/>M_bar (18×18), h_bar (18×1)"]
    WBC["<b>30×38 Weighted WBC (500 Hz)</b><br/>ADMM QP · 动力学/摩擦锥/±17 Nm 硬约束"]
    ACT["<b>逆动力学前馈 + 一步积分</b><br/>tau_a (12×1), q_next (12×1)"]

    SBUS -->|"速度 / 调高 / 复位"| ARB
    CMDVEL -->|"mmap 只读直读 /legged_nav_cmd"| ARB
    HW_CAN -->|"q, dq, tau 反馈"| CONTACT
    HW_CAN -->|"q, dq 实测"| CC
    HW_IMU -->|"四元数 / 角速度 / 比力"| KF
    CONTACT -->|"接触权重 [0..1]"| KF
    KF -->|"p_b, v_b, R_wb, omega_b"| GAIT
    KF -->|"x0 (13 态)"| MPC
    ARB -->|"v_cmd, yaw_rate_cmd"| GAIT
    ARB -->|"v_des, yaw_rate_des"| MPC
    GAIT -->|"名义支撑相 / 摆动目标"| MPC
    GAIT -->|"support_weight, a_swing_des"| WBC
    MPC -->|"第 0 步 f_ref_world"| WBC
    CC -->|"T, b_t, J_foot, Jdot_v"| DYN
    DYN -->|"M_bar, h_bar, J_c"| WBC
    WBC -->|"dv_18, f_c"| ACT
    ACT -->|"tau_a, q_next 力控帧"| HW_CAN
```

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

https://github.com/user-attachments/assets/e48e8374-1df3-4eec-b63d-37769962f41b

---

## 3. 核心算法亮点：SRBD-MPC + 闭链 Weighted WBC

### 为什么采用 MPC + WBC 分层协同

| 层级 | 模块与频率 | 问题规模 | 核心职责与输出 |
| :--- | :--- | :---: | :--- |
| **上层前瞻规划** | **13 态 SRBD-MPC** (`~41.7 Hz`, `0.24 s` 前瞻) | `96×160` 凝聚凸 QP | 基于未来 8 步步态接触表与简化单刚体动力学，前瞻规划质心/姿态演化并预分配最优地面反力 $`\boldsymbol{f}_{\text{ref}}^{\text{world}}`$ |
| **下层全身力控** | **闭链 Weighted WBC** (`500 Hz`, 单拍 `2 ms`) | `30×38` 全身动力学 QP | 基于精确 18-DoF 闭链约化动力学，统筹支撑零滑移、机身姿态/位置、摆动追踪与 MPC 力跟踪，严格满足摩擦锥与 `±17 Nm` 电机硬限幅，输出前馈力矩 $`\boldsymbol{\tau}_a`$ 与一步积分期望关节角 $`\boldsymbol{q}_{\text{next}}`$ |

两层优势互补：**MPC 解决“往哪发力更预见、不短视”，WBC 解决“当前拍怎么在闭链动力学与物理硬边界内精准执行多任务”。**

### 3.1 上层前瞻规划：13 态 SRBD 线性凸 MPC (`legged_interface/mpc/srbd_mpc`)

将重力加速度并入第 13 维状态，在世界 ENU 系构建单刚体状态向量：

$$
\boldsymbol{x} = \begin{bmatrix} \phi & \theta & \psi & p_x & p_y & p_z & \omega_x & \omega_y & \omega_z & v_x & v_y & v_z & g \end{bmatrix}^T \in \mathbb{R}^{13}
$$

在当前偏航角 $`\psi`$ 下计算世界系等效惯量 $`\boldsymbol{I}_w = \boldsymbol{R}_z(\psi)\boldsymbol{I}_b\boldsymbol{R}_z^T(\psi)`$（$`\boldsymbol{I}_b = \operatorname{diag}(0.145, 0.373, 0.450)\;\text{kg}\cdot\text{m}^2`$），经前向欧拉离散为 $`\boldsymbol{x}_{k+1} = \boldsymbol{A}_d\boldsymbol{x}_k + \boldsymbol{B}_d\boldsymbol{u}_k`$。取预测时域 `H = 8`、步长 `dt = 0.03 s`（前瞻 `0.24 s`），消去中间状态凝聚为关于四腿未来地面反力序列 $`\boldsymbol{U} \in \mathbb{R}^{96}`$ 的稠密凸 QP：

$$
\min_{\boldsymbol{U} \in \mathbb{R}^{96}} \; \tfrac{1}{2}\boldsymbol{U}^T\left(\boldsymbol{B}_{qp}^T \boldsymbol{Q}\boldsymbol{B}_{qp} + \boldsymbol{R}\right)\boldsymbol{U} + \left[\boldsymbol{B}_{qp}^T \boldsymbol{Q}\left(\boldsymbol{A}_{qp}\boldsymbol{x}_0 - \boldsymbol{X}_{\text{ref}}\right)\right]^T \boldsymbol{U}
$$

**核心设计亮点**：
- **步态接触表驱动的 160 条约束**：每步每腿 5 条线性约束——支撑腿施加单边法向力界 $`f_{z,\min} \le f_z \le f_{z,\max}`$ 与四棱锥摩擦锥 $`|f_x| \le \mu f_z,\; |f_y| \le \mu f_z`$；摆动腿锁定 $`f_x = f_y = f_z = 0`$；
- **偏航连续展开与速度导向权重**：对期望 yaw 做 $`\pm\pi`$ 展开防止跃变；默认将 $`p_x, p_y`$ 权重置 `0`，专注追踪速度、高度与姿态；切向力正则（`1.0e-5`）高于垂向力正则（`2.0e-6`）以主动抑制水平内力与打滑；
- **低抖动降频与近收敛放行**：默认 12 分频（`500 Hz / 12 ≈ 41.7 Hz`）求解并将第 0 步最优反力送入 WBC；实时允许接近收敛解（`primal_res < 0.2` 且 `dual_res < 5.0`），避免因微差残差丢帧。

### 3.2 下层全身力控：30×38 闭链 Weighted WBC (`legged_wbc/weighted_wbc`)

在每个 500 Hz 控制拍内联合优化 18 维广义加速度与 12 维世界系地面反力，决策变量为 $`\boldsymbol{x} = [\dot{\boldsymbol{v}}_{18};\; \boldsymbol{f}_c^{\text{world}}] \in \mathbb{R}^{30}`$。

**5 项加权最小二乘任务优先级**：

| 任务项 | 默认权重 | 关键亮点与工程作用 |
| :--- | :---: | :--- |
| **支撑足零滑移** | `1.0e4` | 最高权重按 `support_weight` 缩放，追踪 $`\boldsymbol{J}_i\dot{\boldsymbol{v}}_{18} + \dot{\boldsymbol{J}}_i\boldsymbol{v}_{18} = -k_d\boldsymbol{v}_i`$（$`k_d = 20.0\;\text{s}^{-1}`$），抑制足端滑动 |
| **机身姿态角加速度** | `2.0e3` | 经 $`\boldsymbol{R}_{bw}`$ 旋至**机身系加权**，保证任意 yaw 角下权重严格解耦对应 roll / pitch / yaw 轴 |
| **机身质心线加速度** | `8.0e2` | 在世界 ENU 系跟踪期望质心线加速度 $`\boldsymbol{a}_{\text{body,des}}^{\text{world}}`$ |
| **摆动足加速度** | `5.0e2` | 摆动腿操作空间精确跟踪 $`\boldsymbol{J}_i\dot{\boldsymbol{v}}_{18} + \dot{\boldsymbol{J}}_i\boldsymbol{v}_{18} = \boldsymbol{a}_{\text{swing,des}}`$ |
| **MPC 反力跟踪与正则** | `w_xy=4.0, w_z=1.0` | 跟踪上层 SRBD-MPC 的 $`\boldsymbol{f}_{\text{ref}}^{\text{world}}`$ 并加重水平力惩罚；配合 `w_ddq_reg=1.0e-2` 保证全摆动/腾空瞬间 Hessian 正定 |

**38 行物理硬约束**：
- **行 `[0..5]`（6 条等式）**：浮动基约化动力学等式 $`\bar{\boldsymbol{M}}_f\dot{\boldsymbol{v}}_{18} - \boldsymbol{J}_{cf}^T\boldsymbol{f}_c = -\bar{\boldsymbol{h}}_f`$；
- **行 `[6..25]`（20 条不等式/等式）**：4 腿单边法向推力（`[0, 300] N`）与四棱摩擦锥 $`|f_x|, |f_y| \le \mu f_z`$；`support_weight <= 0.05` 时锁定摆动腿地面反力为 0；
- **行 `[26..37]`（12 条不等式）**：12 轴主动电机力矩硬限幅 $`-\tau_{\max} - \bar{\boldsymbol{h}}_a \le \bar{\boldsymbol{M}}_a\dot{\boldsymbol{v}}_{18} - \boldsymbol{J}_{ca}^T\boldsymbol{f}_c \le \tau_{\max} - \bar{\boldsymbol{h}}_a`$（$`\tau_{\max} = 17\;\text{Nm}`$）。

**逆动力学反算与安全兜底**：求解后反算 12 轴前馈力矩并做一步二次积分生成期望关节角：

$$
\boldsymbol{\tau}_a = \bar{\boldsymbol{M}}_a \dot{\boldsymbol{v}}_{18} + \bar{\boldsymbol{h}}_a - \boldsymbol{J}_{ca}^T \boldsymbol{f}_c, \qquad \boldsymbol{q}_{\text{next}} = \boldsymbol{q} + \dot{\boldsymbol{q}}\Delta t + \tfrac{1}{2}\ddot{\boldsymbol{q}}_a \Delta t^2
$$

对未严格达容差但残差很小的有限解（`primal_res < 0.05` 且 `dual_res < 1.0`）允许近似放行；单拍 QP 异常时控制器自动回退至重力前馈，杜绝力矩断流。

### 3.3 两大核心底座：五连杆闭链约化动力学 & 自研零堆分配 ADMM QP

1. **60° 斜轴五连杆闭链映射 (`closed_chain_map`) + 18-DoF 约化动力学 (`reduced_dynamics`)**
   - 针对缩放五连杆并联腿（$`l_1 = 0.13\;\text{m}`$、$`l_2 = 0.16\;\text{m}`$、$`l_3 = 0.055\;\text{m}`$、斜轴 $`\gamma = 60^\circ`$），定义主动关节 $`\boldsymbol{q}_a = [\theta_3, \theta_1, \theta_2]^T`$ 与相对被动关节 $`\boldsymbol{q}_p = [\operatorname{wrap}(\alpha_1 - \theta_1),\; \operatorname{wrap}(\alpha_2 - \theta_2)]^T`$，解析求出一阶/二阶闭链关系：

$$
\dot{\boldsymbol{q}}_p = \boldsymbol{J}_{pa}\dot{\boldsymbol{q}}_a, \qquad \ddot{\boldsymbol{q}}_p = \boldsymbol{J}_{pa}\ddot{\boldsymbol{q}}_a + \boldsymbol{b}_p, \qquad \boldsymbol{J}_{pa} = \boldsymbol{J}_\alpha - \boldsymbol{I}_2
$$

   - 将 26 维树状广义坐标切空间投影至 18 维独立广义速度 $`\boldsymbol{v}_{18} = [\boldsymbol{v}_b^w,\; \boldsymbol{\omega}_b^w,\; \dot{\boldsymbol{q}}_a]^T`$（投影矩阵 $`\boldsymbol{T} \in \mathbb{R}^{26\times 18}`$ 与偏置 $`\boldsymbol{b}_t \in \mathbb{R}^{26}`$），并结合 3D Rodrigues 旋转矩阵输出足端运动学与 $`\det(\boldsymbol{M})`$ 奇异判定；
   - 依次累加机身（`9.60 kg`，质心居中，主惯量 `[0.085, 0.266, 0.338] kg·m²`）、16 根 6061 铝连杆（单腿 `OA=0.095, ABL=0.175, OC=0.095, CB=0.115 kg`，整机 `11.52 kg`）的惯量/科氏/重力/闭链偏置及转子反射惯量（`0.0060 kg·m²`），形成精确闭链动力学方程：

$$
\bar{\boldsymbol{M}}(\boldsymbol{q})\dot{\boldsymbol{v}}_{18} + \bar{\boldsymbol{h}}(\boldsymbol{q}, \boldsymbol{v}_{18}) = \begin{bmatrix} \boldsymbol{0}_6 \\ \boldsymbol{I}_{12} \end{bmatrix}\boldsymbol{\tau}_a + \boldsymbol{J}_c^T \boldsymbol{f}_c
$$

2. **编译期定长 ADMM QP 求解器 (`legged_common/admm_qp`)**
   - 模板类 `AdmmQpSolver<N, M>` 基于纯 Eigen3 栈上定长矩阵实现，统一支撑 `96×160`（SRBD-MPC）与 `30×38`（Weighted WBC），全程零堆分配、每实例独立热启动：

$$
\min_{\boldsymbol{x} \in \mathbb{R}^N} \; \tfrac{1}{2}\boldsymbol{x}^T\boldsymbol{P}\boldsymbol{x} + \boldsymbol{q}^T\boldsymbol{x} \qquad \text{s.t.} \qquad \boldsymbol{l} \le \boldsymbol{A}\boldsymbol{x} \le \boldsymbol{u}
$$

   - 自动识别等式行（$`|u_i - l_i| < 10^{-9}`$）并赋予更高惩罚因子 $`\rho_{\text{eq}}`$（WBC 取 `200 / 10`，MPC 取 `0.5 / 1e-2`）；每次求解仅对 $`\boldsymbol{H} = \boldsymbol{P} + \sigma\boldsymbol{I} + \boldsymbol{A}^T\operatorname{diag}(\boldsymbol{\rho})\boldsymbol{A}`$ 执行**一次** `Eigen::LDLT` 分解，迭代内仅做回代、过松弛（$`\alpha = 1.6`$）箱式投影与对偶更新。

---

## 4. 状态估计、步态规划与多地形自适应

### 4.1 18-DoF 接触融合卡尔曼滤波 + 双判据触地检测 (`legged_estimation`)

- **`LinearKalmanFilter`**：18 维状态 $`\boldsymbol{x} = [\boldsymbol{p}_b,\; \boldsymbol{v}_b,\; \boldsymbol{p}_{f0},\; \boldsymbol{p}_{f1},\; \boldsymbol{p}_{f2},\; \boldsymbol{p}_{f3}]^T \in \mathbb{R}^{18}`$（世界 ENU 系）。姿态由 IMU 四元数经外参 $`\boldsymbol{R}_{\text{body,imu}}`$ 统一至标准右手 FLU；量测更新逐腿执行 `7×7` **Joseph 形式**协方差更新保障半正定，摆动腿通过过程/量测噪声膨胀消除悬空运动对机身速度与高度的错误拉扯，并保留互补滤波兜底分支。
- **`ContactDetector` + `ContactEstimator`**：采用力矩残差（$`\boldsymbol{\tau}_{\text{ext}} = \boldsymbol{\tau}_{\text{meas}} - \boldsymbol{\tau}_{\text{ff}}`$ 扣除空载 EMA 基线，阈值 `1.0 Nm`）与足端垂向高度误差（`5 mm` 连续 3 帧 / `6 ms`）双判据，叠加抬脚 `arm` 迟滞（`20 ms` / `3 mm`）防刚离地误判，经 `0.70 / 0.30` 双阈值与非对称延时（`on_delay=5 ms`, `off_delay=20 ms`）去抖后送入 KF。

### 4.2 对角 Trot、2D Raibert 捕获点锁存与 4 套地形预设

- **对角 Trot 相位调度（`gait_schedule`）**：相位偏置 `FL=BR=0.5, FR=BL=0.0`，支撑相匀速反扫，摆动相采用 $`\sin^2(\pi s)`$ 软着陆抛物线并输出解析位置/速度/加速度。
- **2D Raibert 捕获点偏移（`raibert_planner`）**：在 `stance → swing` 上升沿由 `TouchdownLatch` 锁存整步不变，抑制高频噪声引起的摆动目标抖动：

$$
\Delta x = \operatorname{clip}\!\left(k_{vx}(v_x - v_{x,\text{cmd}}),\; \pm 0.035\right), \qquad \Delta y = \operatorname{clip}\!\left(-k_{\text{roll}}\omega_x + k_{vy}(v_y - v_{y,\text{cmd}}),\; \pm 0.040\right)
$$

- **4 套多地形预设（`terrain_presets`）**：命令行 `--terrain` 一键切换，SRBD-MPC 与 Weighted WBC 严格同步同一摩擦系数 $`\mu`$：

| 预设参数 | 适用路面 | 摩擦系数 `mu` | 周期 / 占空比 | 站高 / 抬腿高 | 最大速度 `vx / vy / wz` |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `flat`（默认） | 普通水泥 / 塑胶 / 室内硬质平地 | `0.70` | `0.40 s / 0.60` | `23 / 6.0 cm` | `0.75 / 0.40 / 2.0` |
| `slippery` | 光滑瓷砖 / 环氧 / 湿滑低摩擦路面 | `0.38` | `0.44 s / 0.65` | `22.5 / 5.0 cm` | `0.45 / 0.25 / 1.2` |
| `grass` | 户外草地 / 碎石 / 不平土路 | `0.60` | `0.42 s / 0.62` | `22 / 8.0 cm` | `0.55 / 0.30 / 1.5` |
| `slope` | 斜坡 / 坡道路面 | `0.65` | `0.42 s / 0.65` | `21 / 6.5 cm` | `0.50 / 0.25 / 1.2` |

---

## 5. 硬件平台、代码结构与快速运行

### 5.1 硬件规格与实时遥测

| 模块 | 选型方案 | 接口 / 通信协议 | 关键参数 |
| :--- | :--- | :--- | :--- |
| **机构构型** | 12-DOF 缩放五连杆并联腿 | - | `l1=0.13 m`, `l2=0.16 m`, `l3=0.055 m`, `gamma=60°`；整机 `11.52 kg`（机身 `9.60 kg` + 4 × `0.48 kg`） |
| **驱动电机** | 12 × **RobStride RS02** 准直驱电机 | 4 路独立 USB-CAN (1 Mbps) | `7.75:1` 减速比，峰值 `17 Nm` / 额定 `6 Nm`，转子反射惯量 `0.0060 kg·m²` |
| **CAN 总线映射** | 4 × 独立 SocketCAN 通道 | 3-Slot 分片并发下发 | `FL=can5 / FR=can3 / BL=can7 / BR=can6` (1 Mbps) |
| **姿态感知** | **Wheeltec / Yesense H30 IMU** | USB 串口 `/dev/wheeltec_IMU` | `460800` 波特率，标准右手 FLU 安装 |
| **遥控接收** | **SBUS 接收机** | 串口 `100000 8E2` | 自动扫描 `/dev/ttyUSB*` 与反相极性，支持调高、复位与速度缩放 |
| **车载上位机** | x86_64 工控机 | Ubuntu 22.04 LTS | PREEMPT_RT 实时内核；内置 `MTTL v5`（`32 B Header + N × 256 B`）无锁二进制遥测与安全失能保护 |

### 5.2 `legged/` 包结构（7 个 `ament_cmake` 包）

```text
legged/
├── README.md                 # 详细编译、调参、自检与运维脚本说明
├── scripts/                  # setup-can.sh, can-watchdog.sh, can-reset.sh, lock-can-by-usb.sh 等
└── src/
    ├── legged_description/   # URDF 与 MuJoCo 闭链模型描述文件 (11.52 kg, armature=0.0060)
    ├── legged_common/        # 共享类型、NavCmdShm (48 B ABI)、安全钳位、ADMM QP、无锁遥测
    ├── legged_interface/     # 五连杆闭链运动学、18-DoF 约化动力学、Trot、2D Raibert、13 态 SRBD-MPC
    ├── legged_estimation/    # 18-DoF 接触融合卡尔曼滤波器、双判据接触检测与迟滞滤波
    ├── legged_wbc/           # WbcBase 与 30×38 WeightedWbc 全身动力学 QP
    ├── legged_hw/            # LeggedHW、PREEMPT_RT LeggedHWLoop 与 CAN/IMU/SBUS/SHM 驱动
    └── legged_controllers/   # LeggedController、4 套地形预设、桥节点、wbc_verify、imu_test
```

更多部署与调参细节请参阅 [legged/README.md](legged/README.md)。

### 5.3 快速编译、运行与离线自检

```bash
cd legged

# 1. 拉起 4 路 SocketCAN 接口（幂等，已 UP 绝不 cycle）
sudo scripts/setup-can.sh

# 2. 编译并加载工作空间
colcon build --symlink-install
source install/setup.bash

# 3. 可选：启动独立 /cmd_vel -> /dev/shm/legged_nav_cmd 桥节点
ros2 run legged_controllers legged_cmd_bridge

# 4. 启动 500 Hz 实时主控（支持 --terrain / --cmd-mode / --only-leg / --terminal）
ros2 run legged_controllers legged_controller_node --terrain flat --cmd-mode auto

# 5. 免硬件离线自检与 IMU 外参方向核验
ros2 run legged_controllers wbc_verify   # 9 项全链路数值校验 + 500 Hz 均摊耗时基准
ros2 run legged_controllers imu_test     # 免 CAN / 免使能手掰核验 IMU 安装方向
```

`wbc_verify` 一次性覆盖 9 项核心验证：18-DoF KF 收敛、IMU/FLU 全链路符号自洽、闭链解析雅可比与二阶偏置数值差分、`M_bar` 正定性、WeightedWbc 三工况（4 腿支撑 / 2 腿对角 / 全摆动腾空）、SRBD-MPC 凸优化求解与 4 套地形预设一致性，并输出 `dyn + wbc + mpc/12` 相对于 `2000 us` 周期的均摊耗时预算。

---

## License

本项目遵循 [Apache-2.0 License](LICENSE) 开源协议。
