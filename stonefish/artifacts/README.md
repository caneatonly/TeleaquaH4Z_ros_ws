# Teleh4z 仿真链路梳理产物

最后更新：2026-07-13，最终制图与追踪表初版已生成。

验收记录：`ACCEPTANCE.md`

最终交付物补充：

- `parameter_traceability.csv`
- `diagrams/stonefish_chain.mmd`
- `diagrams/gazebo_px4_chain.mmd`
- `diagrams/README.md`
- `simulator_chain_comparison.md`

## 阶段状态

| 阶段 | 状态 | 当前产物 |
|---|---|---|
| Phase A：仓库与运行入口盘点 | 已完成 | `evidence/stonefish_file_inventory.md`，`evidence/gazebo_file_inventory.md`，`evidence/unresolved_items.md` |
| Phase B：`z_ref` 主闭环链路 | 已完成 | `stonefish_chain_engineering.md`，`gazebo_chain_engineering.md`，`evidence/stonefish_code_evidence.md`，`evidence/gazebo_code_evidence.md` |
| Phase C：静态 Z sweep 支路 | 已完成 | `stonefish_chain_engineering.md`，`gazebo_chain_engineering.md`，`evidence/stonefish_code_evidence.md`，`evidence/gazebo_code_evidence.md`，`evidence/unresolved_items.md` |
| Phase D：执行器和 RPM 支路 | 已完成 | `stonefish_chain_engineering.md`，`gazebo_chain_engineering.md`，`evidence/stonefish_code_evidence.md`，`evidence/gazebo_code_evidence.md`，`evidence/unresolved_items.md` |
| Phase E：姿态与 peak tilt 支路 | 已完成 | `stonefish_chain_engineering.md`，`gazebo_chain_engineering.md`，`evidence/stonefish_code_evidence.md`，`evidence/gazebo_code_evidence.md`，`evidence/unresolved_items.md` |
| Phase F：模块卡片整理 | 已完成 | `module_cards/README.md`，`module_cards/stonefish/*.md`，`module_cards/gazebo/*.md` |
| Phase G：运行时验证 | 已完成（现有日志范围内） | `evidence/runtime_validation.md`，`evidence/unresolved_items.md` |
| 最终制图与追踪表 | 初版完成（SVG 待导出） | `parameter_traceability.csv`，`diagrams/*.mmd`，`diagrams/README.md`，`simulator_chain_comparison.md` |

## 验收状态

当前 Phase A-G 交付物已于 2026-07-13 验收通过。

验收范围是 `artifacts/` 下的文档化链路梳理、证据索引、模块卡片和现有运行产物验证。该结论不表示所有外部源码边界或未采集运行时信号已经闭合；剩余边界继续以 TBD、部分解决或运行时待验证形式记录在 `evidence/unresolved_items.md`。

验收后已继续按计划补齐最终交付物初版，包括参数/变量追踪表、两张 Mermaid 工程结构图和模块级横向对比表。

## Phase A 证据摘要

Stonefish 已确认入口：

```bash
scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless --duration 30
```

关键证据：

- `scripts/sim.sh` 构建并运行指定 test target，同时设置 Z-axis CSV 相关环境变量默认值。
- `scripts/run_test.sh` 将目标解析到 `build/Tests/Teleh4zZAxisCrossDomainTest`。
- `Tests/CMakeLists.txt` 定义了 `Teleh4zZAxisCrossDomainTest`。
- `Tests/Teleh4zZAxisCrossDomainTest/main.cpp` 创建 `Teleh4zZAxisCrossDomainTestManager(200.0)`。
- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` 在 C++ 内直接构建 robot、mission、controller、mixer、actuator 和 CSV logger。

Gazebo/PX4 已确认入口：

```bash
cd /home/clj/teleaqua-resources
./start_zaxis_cross_domain.sh
```

关键证据：

- `start_zaxis_cross_domain.sh` 在容器中分两个终端启动 Gazebo/PX4 和 ROS2 runner。
- 脚本设置 `PX4_SYS_AUTOSTART=4026`，`PX4_SIM_MODEL=teleh4z_zaxis`，`WORLD_NAME=playground`，CSV 输出路径位于 `/home/user/external/experiments/zaxis/src`。
- `z_axis_cross_domain.launch.py` bridge `/clock`、`/model/<model>/odometry` 和四个推进器诊断 topic，然后启动 `z_axis_cross_domain_runner`。
- `z_axis_cross_domain_runner.py` 发布 PX4 offboard trajectory setpoint 并写入 Gazebo/PX4 CSV。
- `models/teleh4z_zaxis/model.sdf` 配置 Z 轴约束模型、四个 hybrid air propeller、水下推进器、水动力、pose publisher 和 odometry publisher。
- `worlds/playground.sdf` 配置 gravity 和 1 ms ODE physics。

## Phase B 证据摘要

Stonefish 主链：

- `commandedTargetAlt_` 是当前 Stonefish 链路中的 `z_ref`。
- `updateMission(dt)` 负责在 `WATER_HOLD`、`ASCEND`、`AIR_HOVER` 间生成或渐变 `commandedTargetAlt_`。
- `SimulationStepCompleted(dt)` 读取位姿/速度，执行 Z PID、姿态 PID、混控，并调用四个 `HybridPropellerManager::setSetpoint()`。
- `HybridPropellerManager::Update()` 将 setpoint 转为 air/water 混合 thrust/torque，并向刚体施加 force/torque。
- CSV 中 `z_ref_m` 写入 `commandedTargetAlt_`，`source=stonefish_native`，`control_source=stonefish_pid`。

Gazebo/PX4 主链：

- runner 内的 `z_ref_m` 是 Gazebo/PX4 链路中的任务层 Z 参考，正值表示水下深度，负值表示水面以上高度。
- runner 将 `z_ref_m` 转换为 PX4 local z setpoint，并发布到 `/fmu/in/trajectory_setpoint`。
- runner 不直接发布 Gazebo motor speed；PX4 根据 offboard setpoint 生成 actuator output。
- PX4 airframe `4026_gz_teleh4z` 将空推电机映射到 Gazebo `command/motor_speed` 的 motorNumber 0..3。
- `HybridAirPropellerModel` 在 Gazebo `PreUpdate()` 中读取 `command/motor_speed`，生成 omega、thrust、torque、submergence，并通过 `AddWorldWrench()` 施加力/力矩。
- CSV 中 `z_ref_m` 写入 runner 生成的任务参考，`source=gazebo_px4`，`control_source=px4_offboard_position_velocity_ff`。

## 问题收敛状态

详见 `evidence/unresolved_items.md`。本轮已通过本地代码、配置、现有 CSV/表格和一次 `/tmp` 重新生成比对，收敛了大部分 Phase A-G TBD：

- Stonefish tick 顺序已确认：actuator update 和 hydrodynamics 在 tick callback，`SimulationStepCompleted()` 在 post tick 最后执行。
- Stonefish 默认水密度为 `1000.0 kg/m^3`，空气密度为 `1.0 kg/m^3`；`setWaterType(0.2)` 不改变液体密度。
- Stonefish 正向 cross-domain 测试中 `airHoverDuration_` 不参与结束条件，结束由 `autoTestDuration_` 控制。
- Gazebo world-level buoyancy 不作用于默认 `teleh4z_zaxis_0`；Z-axis 水动力来自模型内 `HybridHydrodynamics`。
- Gazebo 水下推进器不参与当前 PX4 z-axis offboard 主链；静态 sweep 中保留的水推插件无 command 时不施加 wrench。
- Gazebo air prop `command/motor_speed` 在插件侧是 rad/s 角速度参考。
- Phase D 已确认 Stonefish 混控输出是归一化 setpoint，Stonefish/Gazebo CSV 的 RPM 都来自各自执行器内部滤波后的 omega 换算。
- Phase E 已确认 `peak_tilt_deg` 是 transition 窗口内 roll/pitch 单轴最大绝对值；并确认 Gazebo 当前 hydrodynamics plugin 未看到 CB 偏心浮力矩实现。
- Phase F 已将 A-E 的核心链路整理为 Stonefish/Gazebo 各 7 张模块卡片。
- Phase G 已用现有主闭环 CSV 复算日志 cadence、`z_ref`、domain、`T_sum_N`、Gazebo RPM/omega 和 `peak_tilt_deg`。
- Gazebo static deployed SDF 已由当前生成脚本重新生成并确认字节级一致。
- Gazebo sample-point 近似与 Stonefish mesh 体积积分的差异已有现有 matched static sweep 表格量化。

仍需外部源码或运行时验证的边界：

- PX4 内部 position controller 如何处理 runner 发布的 `TrajectorySetpoint.velocity.z`，宿主机当前未找到 PX4-Autopilot 源码。
- PX4 内部 actuator output 到 `command/motor_speed` 的生成细节，当前只确认 airframe bridge 映射和 Gazebo 插件入口。
- ROS2 bridge / runner 读取 prop diagnostics 的跨进程延迟；插件内部 diagnostics 与 `AddWorldWrench()` 已确认同 `PreUpdate()`。
- Gazebo static runner `set_pose` 后读取的 `hydrodynamics_state` 与 physics tick 的精确同步关系。
- Stonefish `rho_eff_` 已确认参与 hybrid thrust mixing，但当前源码未看到它实时回写到底层 water `FDThrust` 密度。
- PX4 内部 position/yaw setpoint 如何生成 roll/pitch attitude setpoint、rate setpoint 和 actuator motor command。
- Gazebo z-axis 运行时左右机臂 joint state 是否始终保持 SDF 初始展开角，需要运行时 topic/joint state trace。

## Phase C 证据摘要

Stonefish 静态 sweep：

- 入口为 `Tests/Teleh4zStaticFreeSurfaceTest/main.cpp`，默认扫描 ENU `z=-1..+1 m`、pitch `0,+10,-10 deg`。
- `desiredPose()` 将 ENU `z_m` 转为 Stonefish 内部 pose 的 `-z_m`。
- `forceCurrentPose()` 每步清零推进器 setpoint、强制 Bullet base transform 并清零速度。
- `BuildScenario()` 使用静水、展开机臂、浮体 mesh 和中性推进器，不走主闭环控制器。
- `SolidEntity::ComputeHydrodynamicForcesSurface()` 通过三角网格与水面的裁剪/四面体积分生成 `Vsub`、浮力和 CB。
- CSV 汇总 body/arm 的 submerged volume、浮力、阻力、重力、net force、CB，以及四个 propeller raw submergence。

Gazebo 静态 sweep：

- 入口为 `/home/clj/teleaqua-resources/start_static_free_surface_sweep.sh`，会构建 hydrodynamics plugin、启动 server-only Gazebo，并 spawn `teleh4z_zaxis_static_deployed`。
- `run_static_sweep.py` 通过 `/world/<world>/set_pose` 逐点设置 z/pitch，再订阅 `/model/<model>/hydrodynamics_state` 写 CSV。
- `prepare_static_model.py` 生成 `<static>true</static>` 的固定展开机臂模型，并把总质量和满浸没浮力匹配到 Stonefish deployed-arm 模型。
- Gazebo `HydrodynamicsPlugin` 用 sample points 平均计算 hull submergence，`buoyancy_z_N = buoyancy_force_N * hullRatio`。
- Gazebo `center_of_buoyancy_z` 是浸没 sample points 的加权世界 Z；这与 Stonefish 的网格体积 CB 不是同一种算法。

## Phase D 证据摘要

Stonefish 执行器/RPM 支路：

- `applyMix()` 输出的是归一化 setpoint，测试默认夹到 `[-1,1]`。
- `HybridPropellerManager::setSetpoint()` 将同一归一化命令分发给 water thruster 和 air propeller。
- water thruster 将归一化命令乘 `maxSetpointWater_=700`，作为期望角速度进入 `FirstOrder(0.01875)`，再由 `FDThrust` 计算 thrust/torque。
- air propeller 将归一化命令乘 `omegaLim(maxRPMAir)`，用内部 PI-like 更新得到 omega，再按空气密度、入流速度和桨系数计算 thrust/torque。
- `HybridPropellerManager::Update()` 用 propeller mesh 面积裁剪计算 raw submergence，`getCurrentInWater()` 来自 raw ratio `>0.5`；最终用 `rho_eff_` 和 `effectiveRatio_` 混合 water/air thrust、torque、omega。
- Stonefish CSV 中的 RPM 为混合并滤波后的 `omega_ * 30 / pi`，不是原始 setpoint，也不是单一 air/water 支路 RPM。

Gazebo/PX4 执行器/RPM 支路：

- PX4 airframe `4026_gz_teleh4z` 将 air motor 1..4 映射到 Gazebo `command/motor_speed` 的 `motorNumber=0..3`，`SIM_GZ_EC_MAX=1585`，注释对应约 `15140 RPM`。
- `model.sdf` 中四个 `HybridAirPropellerModel` 均设置 `normalizedCommand=false`、`maxRotVelocity=1585`、`timeConstantUp=0.015`、`timeConstantDown=0.03` 和 air/water thrust/torque 系数。
- 插件侧 raw command 在 `CommandToOmega()` 中被当作 rad/s 角速度参考；`PreUpdate()` 低通得到 `omega`，并以 `omega^2` 计算 air/water thrust 和 torque。
- Gazebo 介质混合使用五个 sample points 的 submergence，并按 `filteredSubmergence` 线性混合 air/water 系数。
- 插件在同一 `PreUpdate()` 中先 `AddWorldWrench()`，再发布 diagnostics `[cmd, omega, thrust, torque, submergence, domain_code]`；runner CSV 中 RPM 为 diagnostics `omega * 30 / pi`。
- SDF 内 water thruster plugin 监听 `/teleh4z_manual/servo_*`，当前 z-axis launch 未 bridge 这些 topic；无 command 时该插件不施加 wrench。

## Phase E 证据摘要

Stonefish 姿态/peak tilt 支路：

- 姿态反馈来自 `robot_->getTransform()`，经 `quatToEuler()` 和 `modelEulerToRobotEuler()` 转为 CSV/控制器使用的 roll/pitch/yaw。
- angular velocity 优先从 Bullet multibody base omega 读取。
- `WATER_HOLD` 中 desired roll/pitch 来自 XY PID，限幅 `0.4 rad`；`AIR_HOVER` 中来自位置/速度比例项，限幅 `0.05 rad`；`ASCEND` 阶段使用默认水平目标。
- air/water roll/pitch PID gains 不同；非 `WATER_HOLD` 时 yaw output 被强制为 0。
- 姿态力矩来源包括四桨差动/偏心推力矩、推进器轴向 reaction torque，以及 Stonefish 水动力中的浮力矩和阻尼力矩。
- Stonefish tilt protection 使用 `acos(abs(bodyZ.z()))` 且阈值为 `80 deg`，但对比表中的 `peak_tilt_deg` 不是这个保护角。

Gazebo/PX4 姿态/peak tilt 支路：

- Gazebo z-axis 模型用 prismatic joint 约束平移到 world Z，用 ball joint 保留 `base_link` 姿态自由度。
- runner 只发布 position+yaw offboard setpoint；`OffboardControlMode.attitude/body_rate/direct_actuator=False`，roll/pitch 由 PX4 内部控制器和 Gazebo 物理响应产生。
- PX4 airframe 中可确认姿态/速率参数、tilt limit、air motor allocator 几何，但 PX4 内部 controller 源码仍未闭合。
- air propeller plugin 对各 prop link 施加 world force/torque；Hydrodynamics plugin 施加 damping/added-mass torque。
- Gazebo hydrodynamics plugin 当前未看到用 `center_of_buoyancy_z` 生成 `CB-CG` 浮力矩；这与 Stonefish 明确施加浮力矩不同。
- runner 优先用 Gazebo odometry quaternion 写 roll/pitch/yaw；fallback 到 PX4 local position 时 roll/pitch 为空。

共同指标定义：

- `plot_z_axis_cross_domain_compare.py` 将 transition 定义为 `0.05 < submersion_ratio < 0.95`。
- `peak_tilt_deg = max(max(abs(roll_deg), abs(pitch_deg)))`，不是 3D body tilt，也不是 roll/pitch 合成角。

## Phase F 证据摘要

已建立模块卡片目录：

```text
artifacts/module_cards/
├── README.md
├── stonefish/
│   ├── sf_p01_parameters_and_scenario.md
│   ├── sf_t01_mission_and_domain_strategy.md
│   ├── sf_c01_controller_and_mixer.md
│   ├── sf_i01_internal_command_interface.md
│   ├── sf_a01_hybrid_propeller_actuator.md
│   ├── sf_d01_free_surface_and_rigid_body_dynamics.md
│   └── sf_s01_state_logging_and_metrics.md
└── gazebo/
    ├── gz_p01_launch_sdf_airframe_parameters.md
    ├── gz_t01_runner_task_and_domain_strategy.md
    ├── gz_c01_px4_controller_allocator_boundary.md
    ├── gz_i01_ros_bridge_and_plugin_interfaces.md
    ├── gz_a01_hybrid_air_propeller_actuator.md
    ├── gz_d01_hydrodynamics_and_rigid_body_dynamics.md
    └── gz_s01_state_logging_and_metrics.md
```

卡片覆盖七类核心模块：

- 参数/场景配置；
- 任务与跨域策略；
- 控制器与 allocator 边界；
- 命令接口与 topic/plugin 边界；
- 执行器/RPM/thrust；
- 自由液面、水动力和刚体动力学；
- 状态、日志和后处理指标。

每张卡片均记录：

- 初始化输入、运行时输入、内部状态、主要转换、输出；
- 单位、坐标系、更新时机、日志可见性；
- 影响的实验变量；
- 与对侧仿真器的差异；
- 证据索引；
- 当前未解决问题。

Phase F 本身未新增代码层 TBD；卡片中的 unresolved questions 来自当时 Phase A-E 已登记的外部源码或运行时验证边界。Phase G 与最终制图阶段新增或保留的边界详见 `evidence/unresolved_items.md`、`parameter_traceability.csv` 和 `simulator_chain_comparison.md`。

## Phase G 证据摘要

本阶段未运行新仿真、未修改控制器或动力学实现；仅用现有运行产物复核关键箭头。

已确认：

- Stonefish 主闭环 CSV 为 5000 行，`0.005 -> 25.000 s`，`dt=0.005 s`，来源标签为 `source=stonefish_native`、`control_source=stonefish_pid`。
- Gazebo/PX4 主闭环 CSV 为 1448 行，`0.000 -> 28.558 s`，`dt` 中位数约 `0.020 s`，来源标签为 `source=gazebo_px4`、`control_source=px4_offboard_position_velocity_ff`。
- 两条链路的 `z_ref_m` 均全行有效；domain 标签与 `submersion_ratio` 分段规则一致，mismatch 为 0。
- 两条链路的 `T_sum_N` 与四桨推力求和一致，最大残差均为 `2.0e-06 N`。
- Gazebo/PX4 CSV 可独立复算 `RPM = omega * 30 / pi`，最大残差 `5.244e-06`；Stonefish CSV 缺少 per-motor omega，只能结合代码确认 RPM 换算。
- `peak_tilt_deg` 已按 transition 窗口内 roll/pitch 单轴最大绝对值复算：Stonefish `7.828150 deg`，Gazebo/PX4 `0.586021 deg`，与 `table1_z_axis_trial_metrics.csv` 一致。
- Gazebo/PX4 CSV 的 `notes` 均为 `odom=1`，说明当前对齐产物中的 roll/pitch/yaw 来自 Gazebo odometry quaternion。

仍未闭合：

- PX4 内部 position/yaw setpoint 到 attitude/rate/actuator output 的 uORB 链路。
- ROS2 bridge、runner、PX4 controller、Gazebo physics 之间的精确 timestamp 对齐和延迟。
- Stonefish/Gazebo 主闭环中的完整力矩归因日志，包括 pre/post saturation、per-motor reaction torque、buoyancy torque、hydrodynamic drag、net force/net torque。
- Gazebo arm joint runtime state。

## 修改说明

Phase A、Phase B、Phase C、Phase D、Phase E、Phase F 和 Phase G 均未修改控制器或动力学实现，只创建和更新了 `artifacts/` 下的文档。
