# Phase G 运行时验证证据

本阶段未修改控制器或动力学实现；验证基于现有 CSV、对齐表格和已确认的代码/配置证据。无法由现有日志直接确认的箭头继续标记为 TBD。

## 输入产物

| 产物 | 路径 | 用途 |
|---|---|---|
| Stonefish 主闭环 CSV | `Tests/Teleh4zZAxisCrossDomainTest/csv/teleh4z_z_axis_cross_domain_20260708_152307.csv` | 复核 Stonefish runtime cadence、`z_ref`、domain、推力和姿态指标 |
| Gazebo/PX4 主闭环 CSV | `/home/clj/teleaqua-resources/experiments/zaxis/src/teleh4z_z_axis_cross_domain_px4_20260709_161912.csv` | 复核 Gazebo/PX4 runner cadence、diagnostics、RPM/omega、推力和姿态指标 |
| 对齐指标表 | `Tests/Teleh4zZAxisCrossDomainTest/pic/table1_z_axis_trial_metrics.csv` | 复核 `peak_tilt_deg`、transition duration、thrust impulse |
| 静态 sweep 对齐表 | `Tests/Teleh4zStaticFreeSurfaceTest/analysis/cross_domain_matched_icra_20260709/table1_static_sweep_consistency.csv` | 作为 Phase C 静态 sample-point vs mesh 体积差异的运行产物证据 |

## 已验证内容

### 1. 日志 cadence 和来源标签

| 链路 | 行数 | 时间范围 | dt 中位数 | source | control_source |
|---|---:|---:|---:|---|---|
| Stonefish | 5000 | `0.005 -> 25.000 s` | `0.005 s` | `stonefish_native` | `stonefish_pid` |
| Gazebo/PX4 | 1448 | `0.000 -> 28.558 s` | `0.020 s` | `gazebo_px4` | `px4_offboard_position_velocity_ff` |

结论：

- Stonefish CSV cadence 与 `Teleh4zZAxisCrossDomainTestManager(200.0)` 的 200 Hz 管理器配置一致。
- Gazebo/PX4 CSV cadence 与 runner 约 50 Hz 记录节奏一致；物理引擎 1 ms step 与 PX4 内部控制频率仍未由该 CSV 暴露。

### 2. `z_ref`、command 和 domain 标签

| 链路 | `z_ref_m` 有效行 | command 标签 | domain 标签 | domain mismatch |
|---|---:|---|---|---:|
| Stonefish | 5000/5000 | `S0_UNDERWATER_HOVER`, `S1_CROSS_DOMAIN_ASCEND`, `S2_AIR_HOVER` | `water`, `transition`, `air` | 0 |
| Gazebo/PX4 | 1448/1448 | `S0_UNDERWATER_HOVER`, `S1_UNDERWATER_ASCENT`, `S2_SURFACE_EXIT`, `S5_AIR_HOVER` | `water`, `transition`, `air` | 0 |

结论：

- 两条链路的 `z_ref_m` 在现有主闭环日志中均无空值。
- domain 标签与 `submersion_ratio` 分段规则一致，未发现日志层面的标签冲突。

### 3. 推力求和一致性

运行时 CSV 中重新计算四桨推力和，并与 `T_sum_N` 对比：

| 链路 | 最大残差 | 平均残差 | 结论 |
|---|---:|---:|---|
| Stonefish | `2.0e-06 N` | `4.042e-07 N` | `T_sum_N` 与四个 `T*_N` 字段一致 |
| Gazebo/PX4 | `2.0e-06 N` | `3.474e-07 N` | `T_sum_N` 与四个 `T*_N` 字段一致 |

该检查只能验证日志字段内部一致性；它不能单独证明 `T*_N` 就是物理引擎当步实际施加的全部 force。Stonefish 物理使用值需要结合 tick 顺序代码证据；Gazebo 插件内部 wrench 与 diagnostics 同 `PreUpdate()` 已由代码证据确认，但 ROS bridge 到 runner 仍有异步边界。

### 4. RPM / omega 单位关系

| 链路 | 可验证字段 | 结果 |
|---|---|---|
| Stonefish | CSV 有 RPM，无 per-motor omega | 只能结合代码确认 `RPM = omega * 30 / pi`；现有 CSV 不能独立复算 |
| Gazebo/PX4 | CSV 同时有 `RPM*` 与 `omega*` | `RPM = omega * 30 / pi` 最大残差 `5.244e-06`，平均残差 `2.100e-06` |

结论：

- Gazebo/PX4 运行日志支持插件 diagnostics 的 omega 单位为 rad/s、runner RPM 换算为 `omega * 30 / pi`。
- Stonefish 运行日志当前缺少 `omega` 原始字段；RPM 换算公式已由代码确认，但不是独立运行时验证。

### 5. transition 窗口和 peak tilt 指标复算

按对齐脚本定义 `0.05 < submersion_ratio < 0.95` 重新计算 transition rows 和 `peak_tilt_deg`：

| 链路 | transition rows | `peak_tilt_deg` 复算 | 表格值 | transition duration | thrust impulse |
|---|---:|---:|---:|---:|---:|
| Stonefish | 32 | `7.828150 deg` | `7.828150 deg` | `0.155000 s` | `91.176289 Ns` |
| Gazebo/PX4 | 78 | `0.586021 deg` | `0.586021 deg` | `1.519000 s` | `90.526230 Ns` |

结论：

- `peak_tilt_deg` 的运行产物定义已闭合：transition 窗口内 roll/pitch 单轴绝对值最大值。
- 两条链路 thrust impulse 接近，但 transition duration 和 peak tilt 差异显著，说明最终积分指标相近并不代表跨域姿态/时序动力学一致。

### 6. Gazebo 姿态来源

Gazebo/PX4 CSV 的 `notes` 字段均为 `odom=1`。

结论：

- 当前对齐产物中的 Gazebo roll/pitch/yaw 来自 Gazebo odometry quaternion，而不是 PX4 local position fallback。
- 因此 `peak_tilt_deg` 对 Gazebo/PX4 链路而言是物理模型姿态日志，不是 PX4 内部 attitude setpoint。

### 7. 静态 sweep 运行产物边界

Phase C 已确认现有 matched static sweep 表格量化了 Gazebo sample-point 近似与 Stonefish mesh 体积积分的差异，例如 pitch 0 deg transition width 和 equilibrium z 不完全一致。

结论：

- 该差异已由运行产物量化，不再是“是否存在差异”的 TBD。
- 但 Gazebo static runner 的 `set_pose -> hydrodynamics_state` 精确 tick 对齐仍未由时间戳闭合。

## 仍未由 Phase G 闭合的运行时边界

以下内容需要新增默认关闭的诊断日志、topic trace，或外部 PX4 源码：

- Stonefish controller output before/after saturation、per-motor command、per-motor omega、per-motor reaction torque 未在现有主闭环 CSV 中同时暴露。
- Stonefish 主闭环未直接记录 submerged volume、center of buoyancy、buoyancy torque、net torque；若要量化 peak tilt 归因，需要 diagnostic-only logger。
- Gazebo/PX4 CSV 没有 PX4 uORB 内部信号，例如 `vehicle_attitude_setpoint`、`vehicle_rates_setpoint`、`actuator_motors`，因此 PX4 内部 controller/allocator 仍是外部源码或运行时 trace 边界。
- Gazebo/PX4 CSV 没有 controller timestamp、physics timestamp、bridge receive timestamp，无法测量 ROS2 bridge / runner diagnostics 的延迟或零阶保持。
- Gazebo 主闭环 CSV 没有 hydrodynamics_state、net force/net torque、per-rotor sample-point 明细；只能确认 air prop diagnostics 与 odometry 层面的输出。
- Gazebo z-axis 运行时 arm joint state 未记录；SDF 初始展开角仍需 joint state trace 确认。

## 建议的后续诊断方式

若后续需要继续闭合以上 TBD，建议按 Phase G3 要求单独增加默认关闭的 diagnostic-only 输出：

- Stonefish：增加独立 logger 或环境变量开关，记录 controller timestamp、physics timestamp、pre/post saturation、per-motor omega/thrust/torque、buoyancy force/torque、net force/torque。
- Gazebo/PX4：增加 rosbag/topic trace，采集 `/fmu/out/vehicle_attitude_setpoint`、`/fmu/out/vehicle_rates_setpoint`、`/fmu/out/actuator_motors`、prop diagnostics、odometry 和 hydrodynamics_state，并保留每条消息时间戳。
- 所有新增诊断应默认关闭，不改变控制周期、命令值或 physics step；每次诊断改动单独记录 diff。
