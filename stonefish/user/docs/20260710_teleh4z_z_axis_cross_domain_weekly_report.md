# Teleh4z Z 轴跨域仿真工作周报

报告日期：2026-07-10  
相关仓库：

- Stonefish：`/home/clj/stonefish_base`
- Gazebo / teleaqua resources：`/home/clj/teleaqua-resources`

## 一、本周工作概述

本周工作围绕 Teleh4z 在 Stonefish 与 Gazebo/PX4 之间的 Z 轴跨域仿真对齐展开。整体目标是将原先难以稳定比较的 6 自由度水空跨域过程，收缩为可控、可复现、可定量分析的 Z 轴跨域实验链路。

本周主要完成三项工作：

1. 实现 Teleh4z 在 Stonefish 和 Gazebo 中的跨域仿真链路。
2. 组织静态 Z 轴穿越自由液面实验，建立控制器无关的水动力基线。
3. 组织 Z 轴动态跨域实验，对比 Stonefish 与 Gazebo/PX4 的跨域响应。

当前总体判断是：两边在总质量、完全浸没最大浮力和完全出水/完全浸没稳定区已经基本对齐；主要差异集中在自由液面部分浸没过渡区，以及动态跨域过程中的事件时间、姿态峰值和瞬态响应。

## 二、实现 Teleh4z 在 Stonefish 和 Gazebo 中的跨域

### 2.1 Stonefish 侧跨域实现

Stonefish 侧以 `Teleh4zZAxisCrossDomainTest` 作为动态跨域测试入口，围绕水下保持、跨越自由液面上升和空中悬停三个阶段组织任务：

- `S0_UNDERWATER_HOVER`：水下定深保持。
- `S1_CROSS_DOMAIN_ASCEND`：沿 Z 轴上升并穿越自由液面。
- `S2_AIR_HOVER`：出水后在空中高度附近悬停。

实现过程中将 Teleh4z 机臂固定为展开构型，并保留四个 `HybridPropellerManager` 作为跨域推进器。控制上采用 Z 向高度 PID、姿态 PID 和阶段化参数切换，使机器人能够先在水下稳定，再跨越自由液面，最后进入空中悬停。

Stonefish 侧另一个关键改动是推进器跨域混合模型。原先如果直接用几何浸没比例作为推力混合系数，出水过程会出现过硬的推力跳变。当前 `HybridPropellerManager` 中引入了有效密度思想：先计算推进器浸没比例，再结合桨尖速度、深度和 Froude 数估计通气效应，通过有效密度 `rho_eff` 表示气室形成后的推力退化，并加入低通滤波模拟气室形成和消散的滞后。这样可以让水下推进器推力到空气旋翼推力之间的过渡更连续，也更符合水空交界面附近通气主导的物理趋势。

### 2.2 Gazebo 侧跨域实现

Gazebo 侧主要完成了三部分：Z 轴约束模型、跨域空气旋翼模型和 PX4 offboard 任务链路。

首先，在 `teleh4z_zaxis` 模型中加入了原生 SDF 物理约束。模型增加不可见的 `z_axis_carriage_link`，通过 `z_axis_slider_joint` 与 `world` 建立 Z 向 prismatic 关节，只允许沿世界 Z 轴平移；再通过 `z_axis_attitude_joint` 将滑块与 `base_link` 用 ball 关节连接。这样可以硬锁 X/Y 平移，同时保留 roll、pitch、yaw 姿态自由度。

这个方案没有引入额外自定义约束插件，也没有在仿真循环中强行覆盖模型位姿或速度，因此不会破坏 PX4 到 Gazebo 推进器插件的控制链路。SDF 已通过 `gz sdf -k` 校验。

其次，Gazebo 中使用 `HybridAirPropellerModel` 承担空气旋翼跨域推力计算。该模型接收 PX4 输出的电机命令，根据旋翼位置和水面高度计算浸没比例，在水面附近使用连续过渡，并对电机转速和浸没比例做滤波，最终把推力和反扭矩施加到旋翼 link 上。它目前是 Gazebo 侧对应 Stonefish 混合推进器的工程实现版本，后续仍需要继续向有效密度、通气效应和扭矩混合策略靠拢。

最后，Gazebo/PX4 任务由 Z 轴跨域 runner 组织。当前控制链路为：

```text
runner trajectory setpoint
-> PX4 offboard position controller
-> PX4 actuator / motor output
-> Gazebo command/motor_speed
-> HybridAirPropellerModel
-> Gazebo wrench
```

这样保留了 PX4 的姿态和高度闭环，避免 runner 绕过飞控直接控制推进器。

### 2.3 主要问题与解决

本周在 Gazebo 跨域链路中遇到的第一个关键问题是 PX4 长时间无法 arm，电机输出保持为 0。排查后确认，QGC 不是任务必须条件；之前手动流程能 arm，是因为 QGC 帮助完成了飞控状态确认和 arm 请求。当前 runner 改为通过 ROS 2/PX4 topic 发送 offboard、arm 和 force arm 请求，并增加了 `OFFBOARD` 状态确认、preflight ready 等待、推进器诊断 ready 检查和超时机制。处理后 PX4 能够进入 armed/offboard 状态，电机命令也能正常进入 Gazebo 推进器插件。

第二个关键问题是水下悬停失败。早期现象是 runner 已经给出固定水下深度参考，但机器人仍持续下沉或上冲。进一步检查发现，Gazebo 原 hydrodynamics 插件主要提供阻尼、附加质量和浸没比例诊断，并没有真正施加与排水体积对应的静态浮力；而 Stonefish 中 Teleh4z 接近中性浮力。因此 Gazebo 中未 arm 时模型会自然下沉，arm 后 PX4 需要同时承担抗重力、定深和跨域任务，导致水下阶段难以稳定。

解决方式是在 Gazebo hydrodynamics 插件中加入随 hullRatio，也就是机体浸没比例变化的浮力项：

```text
buoyancyZ = buoyancy_force_N * hullRatio
```

完全浸没时浮力约为 `15.377871758 N`，接近自由液面时随浸没比例连续减小，完全出水后浮力消失。这个修正使 Gazebo 水下静态行为开始接近 Stonefish 中性浮力设定，后续调参也可以从“控制器硬抗重力”转向“质量、浮力、阻尼、推进器和控制器逐项对齐”。

第三个问题是跨域过程中水平漂移会干扰 Z 轴分析。Stonefish 侧通过任务设计和约束处理降低水平漂移影响；Gazebo 侧则通过原生 Z 轴导轨约束硬锁 X/Y 平移，只保留 Z 向运动和姿态自由度，从物理模型层面把实验收缩为 Z 轴跨域问题。

## 三、组织静态 Z 轴穿越实验

### 3.1 实验目的

静态 Z 轴穿越实验的目标是建立一个不受控制器、推进器推力和速度阻力影响的自由液面基线。实验中关闭控制器和推进器推力，固定 XY、yaw、roll 以及指定 pitch，只让机器人以离散采样方式从水下扫到空中。

该实验主要回答以下问题：

- Stonefish 与 Gazebo 的最大浮力是否一致。
- 完全浸没和完全出水区域的竖直净力是否一致。
- 自由液面附近的浸没率、浮力和静态平衡点是否一致。
- 当前差异主要来自总质量/体积，还是来自部分浸没建模方式。

### 3.2 实验实现

Stonefish 侧新增 `Teleh4zStaticFreeSurfaceTest`，支持图形模式和 headless 模式。默认扫掠范围为 `z = -1.0 m` 到 `+1.0 m`，步长 `0.01 m`，姿态包含 pitch = `0 deg`、`+10 deg`、`-10 deg`。测试中机臂固定为展开构型，四个混合推进器保留用于浸没率测量，但转速和推力为零。

Gazebo 侧新增静态自由液面实验工具，并使用专用静态模型 `teleh4z_zaxis_static_deployed`。该模型移除了 Z 轴导轨等对静态力学不必要的约束影响，并与 Stonefish 使用一致的展开构型。Gazebo 正常模型也同步调整了总质量和最大浮力，使完全浸没最大浮力约为 `15.377871758 N`，与 Stonefish 对齐。

为了支持静态诊断，Stonefish 核心接口也做了最小只读扩展：推进器可读取原始浸没率，实体可读取当前排水体积质心，复合体按排水体积加权汇总浮心。这样可以直接比较两边在自由液面附近的浸没率、浮力、净力和浮心变化。

### 3.3 实验结果与结论

静态实验表明，Stonefish 与 Gazebo 的最大浮力已经对齐到约 `15.3779 N`，完全浸没和完全出水区域基本匹配。这说明当前两边在总质量和最大排水量层面已经完成主要对齐，后续不应继续优先从总质量或最大浮力方向调参。

主要差异集中在自由液面部分浸没过渡区。Gazebo 的过渡宽度约为 `0.202-0.212 m`，Stonefish 的过渡宽度约为 `0.130-0.139 m`。也就是说，Gazebo 的自由液面过渡更宽、更平滑，Stonefish 的浸没率和浮力变化更集中、更陡。

半浸没位置差异通常只有几毫米，说明 Z 轴原点或整体高度偏置不是主要问题。静态平衡点差异在厘米级以内，说明两边浮沉趋势基本一致，但自由液面附近力曲线形状仍会影响最终平衡位置。

静态实验的总体结论是：Stonefish 与 Gazebo 在完全浸没/完全出水稳定区已经基本一致，当前剩余差异主要来自部分浸没时的自由液面几何切割、浸没率计算和浮力分布模型。后续动态跨域误差应基于这个静态基线继续分析，而不是直接归因于控制器或推进器单一因素。

![静态自由液面 Z sweep，pitch = 0 deg](../../Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot/fig1_static_sweep_pitch_p00p000.png)

![静态自由液面 Z sweep，pitch = +10 deg](../../Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot/fig1_static_sweep_pitch_p10p000.png)

![静态自由液面 Z sweep，pitch = -10 deg](../../Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot/fig1_static_sweep_pitch_m10p000.png)

![静态自由液面一致性指标](../../Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot/table1_static_sweep_consistency.png)

## 四、组织 Z 轴动态跨域实验

### 4.1 实验目的与流程

动态 Z 轴跨域实验用于验证 Teleh4z 在实际闭环任务中从水下到空中的跨域能力，并比较 Stonefish 与 Gazebo/PX4 的动态响应差异。

动态任务按以下流程执行：

1. 水下定深保持，观察水下阶段是否稳定。
2. 沿 Z 轴上升，跨越自由液面。
3. 出水后继续到目标空中高度并悬停。

Stonefish 侧使用自身 PID 和混合推进器模型完成任务；Gazebo 侧使用 PX4 offboard position controller、Gazebo 跨域旋翼插件和水动力/浮力模型完成任务。两边都围绕同一 Z 轴跨域任务进行比较。

### 4.2 实验结果

当前单次 trial 指标如下：

| Source | tracking RMSE (m) | tracking MAE (m) | exit time (s) | transition duration (s) | peak tilt (deg) | thrust impulse (Ns) |
|---|---:|---:|---:|---:|---:|---:|
| Stonefish | 0.160710 | 0.090675 | 10.87 | 0.155 | 7.828 | 91.176 |
| Gazebo | 0.214681 | 0.141690 | 8.52 | 1.519 | 0.586 | 90.526 |

Stonefish 与 Gazebo 在推力冲量上非常接近，说明完成跨域任务所需的总体控制代价处在相近量级。但两边的瞬态过程有明显差异：Gazebo 的跨界面持续时间更长，过渡更缓；Stonefish 的出水过渡更快，姿态峰值更高，说明当前 Stonefish 的跨域响应更激烈。

以 `stable_exit_surface` 事件为中心对齐 `[-5 s, +5 s]` 窗口后，sim2sim 一致性指标如下：

| comparison | exit time error (s) | z RMSE (m) | z MAE (m) | z NRMSE | vz RMSE (m/s) | z Pearson r | z Spearman rho |
|---|---:|---:|---:|---:|---:|---:|---:|
| Stonefish-Gazebo | -2.350 | 0.182108 | 0.150910 | 0.104140 | 0.102179 | 0.984990 | 0.902553 |

Z 轨迹趋势相关性较高，Pearson 相关系数约为 `0.985`，说明两边整体上升趋势是一致的。但出水事件时间仍存在约 `2.35 s` 差异，说明自由液面瞬态建模、推进器跨域过渡和控制响应仍需要进一步对齐。

![Stonefish-Gazebo Z 轴动态跨域对齐结果](../../Tests/Teleh4zZAxisCrossDomainTest/pic/stonefish_vs_gazebo_aligned_20260709_191432.png)

![Z 轴动态跨域单平台指标](../../Tests/Teleh4zZAxisCrossDomainTest/pic/table1_z_axis_trial_metrics.png)

![Z 轴动态跨域 sim2sim 一致性指标](../../Tests/Teleh4zZAxisCrossDomainTest/pic/table2_z_axis_sim2sim_consistency.png)

### 4.3 动态实验中的问题与解释

动态实验中最重要的现象是：即使静态最大浮力已经对齐，跨域瞬态仍不完全一致。这与静态 Z sweep 的结论一致，因为两边最大差异本来就集中在自由液面部分浸没区。Gazebo 的静态过渡区更宽、更平滑，因此动态穿越自由液面时也表现为更长的过渡过程；Stonefish 的静态过渡区更窄、更陡，因此动态出水过程更快、更激烈。

另一个现象是 Stonefish 的姿态峰值明显高于 Gazebo。当前推测这与 Stonefish 推进器有效密度/通气模型、扭矩混合方式、自由液面局部浮力变化和控制器参数共同相关，不能单独归因于某一项。由于静态实验已经排除了总质量和最大浮力作为主要误差来源，后续更应集中检查自由液面过渡区模型、推进器跨域推力曲线和水下/空中控制切换响应。

Gazebo 侧还需要进一步验证浮力修正后的水下悬停稳定性。如果 S0 阶段仍有稳定偏置，应优先微调浮力或检查机体浸没比例；如果无明显偏置但振荡明显，则应优先检查水下阻尼和 PX4 Z 轴控制参数。

## 五、本周结论

本周已经完成 Teleh4z Z 轴跨域实验从“单侧能运行”到“Stonefish-Gazebo 可比较”的关键转换。

首先，Stonefish 侧已经具备完整的 Z 轴跨域动态任务和更合理的混合推进器跨域模型；Gazebo 侧已经具备 PX4 offboard 驱动、Z 轴硬物理约束、跨域空气旋翼插件和浸没比例相关浮力模型。两边都可以围绕同一跨域任务生成可对比结果。

其次，静态 Z 轴自由液面实验建立了控制器无关的物理基线。结果表明，总质量和最大浮力已经基本对齐，主要差异来自自由液面部分浸没过渡区，而不是 Z 原点、总质量或完全浸没排水量。

最后，动态跨域实验表明两边 Z 轨迹整体趋势高度相关，但出水事件时间和瞬态姿态响应仍存在差异。结合静态实验可以判断，下一阶段的重点应放在自由液面部分浸没模型、推进器跨域推力/扭矩过渡、Gazebo 水下阻尼与 PX4 控制参数对齐上。

## 六、下一步计划

1. 固定当前总质量和最大浮力参数，不再优先从质量或最大排水量方向调参。
2. 继续对齐 Stonefish 与 Gazebo 的自由液面部分浸没建模，重点检查机体几何切割、浸没率计算和浮力分布。
3. 在 Gazebo Z 轴硬约束模型上重新运行 PX4 跨域任务，重点验证水下悬停、出水事件时间和空中悬停稳定性。
4. 对比推进器空气、水下和跨域过渡推力曲线，逐步将 Gazebo 侧模型向 Stonefish 有效密度/通气模型靠拢。
5. 在完成单次 trial 对齐后，组织多 trial 统计，为后续论文实验提供更稳定的 sim2sim baseline。
