# Teleh4z Gazebo Z 轴跨域仿真窗口工作报告

生成日期：2026-07-10  
相关仓库：

- Stonefish：`/home/clj/stonefish_base`
- Gazebo / teleaqua resources：`/home/clj/teleaqua-resources`
- Gazebo 容器工作区：`/home/clj/teleh4z-sim`

## 1. 工作背景

本窗口的工作围绕 Teleh4z Z 轴跨域仿真从 Stonefish 迁移到 Gazebo / PX4 展开。起点是 Stonefish 中已经存在的 `Teleh4zZAxisCrossDomainTest` 和跨域混合推进器 `HybridPropellerManager.cpp`，目标是在 Gazebo 中建立一条可运行、可记录、可继续与 Stonefish 对齐的 Z 轴跨域实验链路。

本窗口涉及的问题不是单一代码实现，而是一整条闭环链路：

- Gazebo 模型是否具备对应的跨域推进器和水动力模型。
- PX4 是否能接管 Teleh4z 并输出电机命令。
- runner 是否能组织“水下悬停、跨域升空、空中悬停”的任务时间线。
- CSV 是否能落到宿主机实验目录，便于后处理。
- 水下阶段是否具备正确的浮力、阻尼和定深能力。
- Gazebo 物理参数后续如何与 Stonefish 的质量、密度、浮力和推进器参数对齐。

截至本报告生成时，Gazebo / PX4 链路已经能够启动、arm、驱动 hybrid air propeller、跨越自由液面并在空中悬停；但水下定深质量仍需要继续校准，尤其是浮力、阻尼和 PX4 水下控制适配。

## 2. 主要实现内容

### 2.1 Gazebo 侧 hybrid air propeller 模型

当前 Gazebo 使用的跨域空气旋翼插件位于：

```text
/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp
```

模型 `teleh4z_zaxis` 中四个空气旋翼使用该插件：

```text
/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf
```

当前设计要点：

- 订阅 PX4 / Gazebo 电机命令 topic：`command/motor_speed`。
- 根据旋翼 link 世界坐标和水面高度计算浸没比例。
- 使用 `transition_band` 在水面附近做连续过渡。
- 对 motor omega 和 submergence 做滤波，避免跨域瞬间跳变。
- 按空气 / 水下推力参数混合计算推力和反扭矩。
- 使用 `AddWorldWrench` 将推力作用到旋翼 link。
- 发布每个旋翼的诊断状态 topic，供 runner 写入 CSV。

该插件承担了 Stonefish `HybridPropellerManager.cpp` 在 Gazebo 中的第一版对应实现，但当前 Gazebo 侧仍是工程近似版本，后续需要继续与 Stonefish 中的有效密度、通气效应和扭矩混合策略对齐。

### 2.2 PX4 接入与 runner

Gazebo Z 轴跨域 runner 位于：

```text
/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py
```

launch 文件位于：

```text
/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py
```

一键启动脚本位于：

```text
/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh
```

本窗口完成了从“自写 runner 直接给推进器命令”到“接回 PX4 offboard 控制链路”的切换。当前控制链路为：

```text
runner trajectory setpoint
-> PX4 offboard position controller
-> PX4 actuator / motor output
-> Gazebo command/motor_speed
-> HybridAirPropellerModel
-> Gazebo wrench
```

这一设计保留 PX4 姿态和高度控制闭环，避免 runner 直接绕过飞控导致空中姿态不可控。

### 2.3 一键启动脚本

`start_zaxis_cross_domain.sh` 当前负责：

- 同步 ROS 2 package 到容器工作区。
- 编译 `teleh4z_manager`。
- 清理旧的 Gazebo、PX4、ROS 2 bridge 和 runner 进程。
- 在容器中生成 PX4 启动脚本和 runner 启动脚本。
- 启动 Gazebo / PX4 终端。
- 启动 ROS 2 runner 终端。
- 将 CSV 输出保存到宿主机挂载路径：

```text
/home/clj/teleaqua-resources/experiments/zaxis/src
```

CSV 文件名带时间戳，例如：

```text
teleh4z_z_axis_cross_domain_px4_YYYYMMDD_HHMMSS.csv
```

当前脚本的核心默认参数包括：

```text
WATER_DEPTH_M=1.0
AIR_HEIGHT_M=0.7
UNDERWATER_HOVER_S=5.0
UNDERWATER_ASCENT_S=5.0
UNDERWATER_ASCENT_TARGET_Z_M=-0.10
SURFACE_EXIT_S=5.0
PREARM_SETTLE_S=2.0
OFFBOARD_CONFIRM_SETTLE_S=0.5
REQUIRE_PROP_DIAG_BEFORE_ARM=true
SURFACE_EXIT_GUARD_ENABLED=true
```

这些参数都可以通过环境变量在启动时覆盖。

## 3. 跨域任务流程

当前 Gazebo / PX4 Z 轴跨域任务按以下阶段组织。

### 3.1 S0 水下悬停

阶段标签：

```text
S0_UNDERWATER_HOVER
```

设计目标：

- 机器人在水下固定深度附近保持一段时间。
- runner 在 PX4 进入 `OFFBOARD+ARMED` 后重新捕获当前位置作为 S0 悬停参考。
- mission timer 从 `OFFBOARD+ARMED` 后才开始，避免未 arm 阶段消耗任务时间。

当前实现细节：

- runner 在启动后持续发布 AIR mode setpoint 和 offboard setpoint。
- 等待 propeller diagnostic ready、AIR mode ready、OFFBOARD confirmed、preflight ready 后再 arm。
- arm 成功后调用：

```text
_capture_initial_reference(force=True, reason='PX4 armed mission hover reference')
```

该逻辑用于避免“未 arm 时先下沉，后续 S0 追赶早期参考点”的问题。

### 3.2 S1 水下上升

阶段标签：

```text
S1_UNDERWATER_ASCENT
```

当前目标不再是直接从预设 `1.0 m` 到水面附近，而是先捕获实际 S1 起点：

```text
_capture_ascent_start(...)
```

然后按照名义速度重算有效上升时长，减少由于 S0 阶段误差导致的轨迹突变。

当前默认：

```text
UNDERWATER_ASCENT_S=5.0
UNDERWATER_ASCENT_TARGET_Z_M=-0.10
```

其中 `z_m` 的约定是正值表示水下深度，负值表示水面以上高度。

### 3.3 S2 穿越水面

阶段标签：

```text
S2_SURFACE_EXIT
```

当前默认从水面附近目标继续爬升到：

```text
AIR_HEIGHT_M=0.7
```

对应最终：

```text
z_ref_m=-0.7
```

runner 当前还预留了 surface exit guard 逻辑：

```text
S2_SURFACE_EXIT_GUARD
```

该逻辑用于在跨域推力条件不足时暂停或延迟进入最终爬升段。不过当前脚本默认：

```text
SURFACE_EXIT_GUARD_TIMEOUT_S=0.0
```

因此 guard 逻辑虽然存在，默认并不实际延时。

### 3.4 S5 空中悬停

阶段标签：

```text
S5_AIR_HOVER
```

目标为：

```text
z_ref_m=-0.7
```

即水面以上约 `0.7 m`。此前成功 CSV 显示，空中阶段 PX4 能够保持近似悬停，旋翼命令和推力输出稳定在可接受范围内。

## 4. PX4 arm 与 QGC 问题

调试过程中曾出现 PX4 长时间无法 arm、旋翼不转、`m0-m3` 一直为 0 的问题。

确认结果：

- QGC 不是脚本控制的必要条件。
- 手柄 / QGC 能 arm 的原因，是 QGC 帮助完成了飞控状态确认和 arm 请求。
- 当前 runner 通过 ROS 2 / PX4 topic 直接发送 offboard、arm 和 force arm 请求。
- PX4 airframe 中也增加了若干与仿真 arm 相关的参数放宽。

关键处理包括：

- 使用 force arm magic 参数。
- 等待 PX4 `OFFBOARD` 确认后再 arm。
- 增加 preflight ready 等待和超时机制。
- 增加 propeller diagnostic ready 检查，避免推进器插件尚未接入时 arm。
- 默认关闭 auto disarm 配置覆盖。

这些处理后，PX4 能够进入 `nav=14`、`arm=2`，电机输出不再保持 0。

## 5. 水下悬停问题与浮力修正

### 5.1 问题现象

最新调试阶段发现，即使 runner 已经发出 `S0_UNDERWATER_HOVER` 固定深度参考，机器人水下深度仍持续变化。

典型 CSV：

```text
/home/clj/teleaqua-resources/experiments/zaxis/src/teleh4z_z_axis_cross_domain_px4_20260706_193433.csv
```

从该 CSV 可见：

- `S0_UNDERWATER_HOVER` 阶段 `z_ref_m` 基本固定。
- 实际 `z_m` 仍出现明显下沉和上冲。
- CSV 第一行已经在约 `z_m=3.95 m`，而不是预期水下 `1 m`。
- 说明 runner 开始控制前，模型已经在水下自由下沉。

这说明当时的问题不是“runner 没有发悬停参考”，而是 Gazebo 物理模型缺少与 Stonefish 中性浮力对应的水下静态平衡。

### 5.2 原因分析

Stonefish 中 Teleh4z 的密度被设置为与水相同，因此完全浸没时理论上接近中性浮力。

Gazebo 模型虽然有 `buoyancy_shell_link` 和 `base_buoyancy_collision` 等结构，但原 hydrodynamics 插件主要提供：

- 水动力阻尼
- 二次阻尼
- 附加质量
- 附加质量科氏项
- 液面浸没比例诊断

它并没有真正给机体施加与排水体积对应的静态浮力。因此未 arm 时机器人必然下沉；arm 后 PX4 又需要用空气旋翼在水下同时承担抗重力、定深和后续跨域任务，导致 S0 阶段很难稳定。

### 5.3 当前浮力修正

当前 hydrodynamics 插件中已加入浮力项，相关文件：

```text
/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.hpp
/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp
```

SDF 中启用：

```text
<enable_buoyancy>true</enable_buoyancy>
<buoyancy_force_N>15.377871758</buoyancy_force_N>
```

当前实现逻辑：

```text
buoyancyZ = buoyancy_force_N * hullRatio
worldForce += (0, 0, buoyancyZ)
```

也就是说：

- 完全浸没时提供接近设定值的向上浮力。
- 接近自由液面时随 `hullRatio` 连续减小。
- 完全出水后浮力消失。
- 同时保留 hydrodynamics state 发布，记录 buoyancy、drag、gravity 和 center of buoyancy。

该修正的目的，是让 Gazebo 水下静态行为与 Stonefish 中性浮力设定接近，而不是让 PX4 控制器硬抗全部重力。

### 5.4 后续对齐原则

后续 Stonefish 与 Gazebo 参数需要按以下顺序对齐：

1. 总质量与惯量。
2. 排水体积与最大浮力。
3. 静态完全浸没净力。
4. 自由液面附近部分浸没曲线。
5. 水动力阻尼和附加质量。
6. hybrid propeller 空气、水下和跨域过渡推力曲线。

浮力不应长期保留为拍脑袋常数。最终应由：

```text
F_b = rho_water * g * displaced_volume
```

或中性浮力目标：

```text
F_b ~= mass_total * g
```

反推得到。

## 6. CSV 记录与数据路径

Gazebo / PX4 Z 轴跨域 CSV 当前输出到：

```text
/home/clj/teleaqua-resources/experiments/zaxis/src
```

CSV 文件名带时间戳，避免覆盖历史结果。

CSV 主要列与 Stonefish 侧对齐，包括：

```text
time_s
source
trial_id
condition
z_m
z_ref_m
vz_mps
roll_rad
pitch_rad
yaw_rad
command
m0
m1
m2
m3
domain_state
event_label
submersion_ratio
thrust_N
force_z_N
control_source
notes
```

其中：

- `z_m`：正值表示水下深度，负值表示水面以上高度。
- `z_ref_m`：同样采用正下负上的水面相对坐标。
- `command`：任务阶段标签。
- `m0-m3`：空气旋翼命令。
- `thrust_N` / `force_z_N`：hybrid air propeller 诊断推力。
- `notes`：记录 PX4 nav state、arm state、air/water mode、ack 等调试信息。

该格式已经可以与 Stonefish Z 轴跨域 CSV 进入同一套后处理脚本。

## 7. 已验证内容

本窗口已验证或确认的内容包括：

- `teleh4z_manager` ROS 2 package 可以在 `teleh4z-sim` 容器中编译。
- 一键启动脚本能够同步 ROS 2 package 并启动 PX4 / Gazebo / runner。
- runner 可以请求 PX4 `OFFBOARD` 和 `ARMED`。
- QGC 不是脚本运行的必要条件。
- PX4 能够向 Gazebo 输出 `command/motor_speed`。
- `HybridAirPropellerModel` 能接收电机命令、旋转旋翼并施加推力。
- CSV 能保存到宿主机 `experiments/zaxis/src`。
- 水下悬停失败不是因为没有固定 `z_ref_m`，而是物理浮力和水下控制模型不完整。
- hydrodynamics 插件已加入浸没比例相关浮力项，并在容器内完成编译。

## 8. 当前遗留问题

### 8.1 水下悬停仍需重新验证

浮力修正后，需要重新运行：

```bash
/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh
```

然后重点检查：

- CSV 初始 `z_m` 是否接近 `1.0 m`。
- `S0_UNDERWATER_HOVER` 阶段 `z_m` 是否围绕 `z_ref_m` 小幅波动。
- 是否出现明显上浮或下沉偏置。
- `buoyancy_force_N=15.377871758` 是否偏大或偏小。

如果持续上浮，应降低浮力；如果仍持续下沉，应增加浮力或检查 hullRatio。

### 8.2 PX4 空中控制器并不等价于水下控制器

当前仍然是 PX4 offboard position controller 在水下工作。即使补齐浮力，PX4 的高度控制参数也主要面向空中多旋翼，不一定适合水下慢速、强阻尼、高附加质量场景。

后续可选路线：

- 继续用 PX4 控制，但单独调水下阶段的 MPC 参数。
- 在 runner 中只对任务给 setpoint，不插手控制。
- 增加水下阶段独立 depth-hold controller，再与 PX4 空中控制切换。
- 直接对接 Teleh4z 实机控制栈中的跨域模式。

### 8.3 Stonefish 与 Gazebo 参数尚未完全一致

当前 Gazebo 浮力值已经从“无浮力”进入“可调浮力”，但还没有完成系统性参数对齐。

需要补充：

- Gazebo SDF 总质量统计。
- Stonefish Teleh4z 总质量、体积、密度设置统计。
- 完全浸没状态下净力对比。
- 自由液面 sweep 下 `submersion_ratio` 与 `net_force_z_N` 对比。
- 推进器空气 / 水下推力曲线对比。

### 8.4 surface exit guard 默认未实际延时

当前 runner 有 surface exit guard 机制，但默认：

```text
SURFACE_EXIT_GUARD_TIMEOUT_S=0.0
```

因此默认任务仍然直接进入 `S2_SURFACE_EXIT`。如果后续发现跨域瞬间推力不足或姿态扰动过大，可以打开 guard timeout，让机器人先到水面上方较低高度并等待推力满足阈值后再爬升到最终空中悬停高度。

## 9. 建议的下一步工作

建议后续按以下顺序推进：

1. 重新运行 Gazebo / PX4 Z 轴跨域实验，确认浮力修正后的 `S0_UNDERWATER_HOVER` 表现。
2. 用最新 CSV 计算 S0 阶段 `z_m - z_ref_m` 的均值、RMSE、最大误差和漂移率。
3. 如果 S0 有稳定偏置，优先调 `buoyancy_force_N`。
4. 如果 S0 无偏置但振荡明显，优先调水下阻尼或 PX4 Z 轴控制参数。
5. 将 Gazebo 静态自由液面 sweep 与 Stonefish sweep 重新对齐，确认最大浮力和自由液面曲线。
6. 再回到动态跨域任务，比较 Stonefish 与 Gazebo 的跨域时间、峰值姿态、推力冲量和高度误差。
7. 最后整理为 ICRA 2027 论文实验链路中的 sim2sim baseline。

## 10. 当前结论

本窗口完成了 Gazebo Teleh4z Z 轴跨域仿真从“能运行”到“开始具备物理可信度”的关键推进。

最重要的认识是：此前水下悬停失败并不是 runner 没有发悬停指令，也不是单纯 PID 缺失，而是 Gazebo 侧没有与 Stonefish 中性浮力对应的静态浮力模型。补上浮力后，后续调试可以从“控制器救火”转向“质量、浮力、阻尼、推进器和 PX4 控制逐项对齐”。

这也为后续 Stonefish / Gazebo 参数统一奠定了明确路线：先静态力学一致，再动态跨域一致，最后才讨论控制策略和论文指标。
