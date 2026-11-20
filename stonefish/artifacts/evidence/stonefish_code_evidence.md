# Stonefish 代码证据

当前记录：Phase E，已补充姿态与 peak tilt 支路。

## 入口与调度

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-B01 | `Tests/Teleh4zZAxisCrossDomainTest/main.cpp` | 19-35 | 解析 `--duration`，写入或读取 `SF_AUTOTEST_DURATION`。 |
| SF-E-B02 | `Tests/Teleh4zZAxisCrossDomainTest/main.cpp` | 55-64 | 创建 `Teleh4zZAxisCrossDomainTestManager(200.0)`，headless 时运行 `ConsoleSimulationApp`。 |

## z_ref 生成

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-B03 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 27-66 | 构造函数默认值：`zWater_=1.0`，`zAir_=-0.70`，`targetAltRate_=0.25`。 |
| SF-E-B04 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 69-88 | 环境变量覆盖 z-axis 任务参数。 |
| SF-E-B05 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 104-105 | `targetAlt_` 和 `commandedTargetAlt_` 初始化到 `zWater_`。 |
| SF-E-B06 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 666-716 | `updateMission()` 根据 state 生成/渐变 `commandedTargetAlt_`。 |

## 控制器与接口

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-B07 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 145-163 | air/water PID 参数。 |
| SF-E-B08 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 814-835 | 用四个推进器 `getCurrentInWater()` 布尔值平均做域判断并切换 PID。 |
| SF-E-B09 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 837-847 | `pos.z() - commandedTargetAlt_` 进入 altitude PID，输出 throttle 并限幅。 |
| SF-E-B10 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 849-910 | position-to-attitude、attitude/yaw PID 与输出限幅。 |
| SF-E-B11 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 175-200 | `applyMix()` 生成四个推进器 setpoint 并调用 `setSetpoint()`。 |

## 执行器与力

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-B12 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 603-637 | 创建四个 `HybridPropellerManager` 并挂载到左右机臂。 |
| SF-E-B13 | `Library/src/actuators/HybridPropellerManager.cpp` | 294-308 | `setSetpoint()` 将输入传给 water thruster 和 air propeller。 |
| SF-E-B14 | `Library/src/actuators/HybridPropellerManager.cpp` | 367-535 | `Update()` 获取环境、计算浸没状态、更新 thruster/propeller。 |
| SF-E-B15 | `Library/src/actuators/HybridPropellerManager.cpp` | 539-608 | 混合 water/air thrust、torque、omega。 |
| SF-E-B16 | `Library/src/actuators/HybridPropellerManager.cpp` | 610-665 | 滤波并施加 central force 和 torque。 |

## 反馈与日志

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-B17 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 718-750 | `lockRobotXY()` 将 pose 和 velocity 的 x/y 置零。 |
| SF-E-B18 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 752-786 | 每个 step 读取 pose、velocity、angular velocity，并调用 `updateMission()`。 |
| SF-E-B19 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 237-296 | CSV header，包含 `z_ref_m`、RPM、thrust、hybrid coefficients。 |
| SF-E-B20 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 307-454 | CSV row，将 `z_ref_m` 写为 `commandedTargetAlt_`。 |

## 已收敛问题

- `HybridPropellerManager::Update()` 在 tick callback 中先于 hydrodynamics 和 post-tick `SimulationStepCompleted()` 执行；`SimulationStepCompleted()` 写入的 setpoint 下一 tick 生效。
- CSV 中 hydrodynamic force getter 在 post tick 读取，已由同一 tick 的 hydrodynamics 阶段更新并施加。

## Phase C：静态自由液面 sweep

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-C01 | `Tests/Teleh4zStaticFreeSurfaceTest/main.cpp` | 53-80 | 解析静态 sweep CLI 参数，创建 `Teleh4zStaticFreeSurfaceTestManager(200.0, config)` 并运行。 |
| SF-E-C02 | `Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.h` | 13-23 | `StaticSweepConfig` 默认 z/pitch/settle/output 参数。 |
| SF-E-C03 | `Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp` | 59-71 | `desiredPose()` 将 ENU z 转为 Stonefish 内部 pose，并设置 roll/pitch/yaw。 |
| SF-E-C04 | `Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp` | 73-97 | `forceCurrentPose()` 清零 prop setpoint、强制 Bullet base transform 和速度。 |
| SF-E-C05 | `Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp` | 99-126 | 打开 CSV 并写入静态 sweep header。 |
| SF-E-C06 | `Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp` | 137-206 | 汇总浮体 `Vsub/Fb/Fd/Ff/CB` 和 prop raw submergence，写一行 CSV。 |
| SF-E-C07 | `Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp` | 229-243 | `SimulationStepCompleted()` 每步强制位姿，settle 后写 row 并推进网格点。 |
| SF-E-C08 | `Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp` | 245-354 | 构建静水、浮体 mesh、固定展开机臂和中性推进器。 |
| SF-E-C09 | `Library/src/entities/SolidEntity.cpp` | 1375-1807 | 跨自由液面时按三角面深度裁剪，积分 `Vsub` 和 `CBsub`，计算浮力/阻力。 |
| SF-E-C10 | `Library/src/entities/SolidEntity.cpp` | 1885-1937 | `ComputeHydrodynamicForces()` 区分 fully outside/inside/crossing，并更新 `Vsub/P_CBsub/Fb`。 |
| SF-E-C11 | `Library/src/entities/SolidEntity.cpp` | 629-661 | hydrodynamic force、submerged volume、instantaneous CB getter。 |

## Phase C 已收敛问题

- `forceCurrentPose()` 在 post-tick `SimulationStepCompleted()` 内执行，发生在当次 Ocean hydrodynamics 之后，影响下一次 tick。
- `setWaterType(0.2)` 不改变 `Ocean::liquid`；默认 water density 为 `1000.0 kg/m^3`。
- 静态 CSV 中 drag 项在强制静止、静水、无 current 条件下为 0；现有 CSV 显示 `drag_z_N=-0.000000000`。

## Phase D：执行器和 RPM 支路

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-D01 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 30-42 | 测试默认 `minSp_=-1`、`maxSp_=1`、`maxSetpointAir_=150000`、`maxSetpointWater_=700`。 |
| SF-E-D02 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 80-87 | `SF_MAX_SETPOINT_AIR`、`SF_MAX_SETPOINT_WATER`、`SF_WATER_THROTTLE_LIMIT` 可覆盖默认值。 |
| SF-E-D03 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 175-200 | `applyMix()` 生成并 clamp 四个归一化 setpoint。 |
| SF-E-D04 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 603-626 | 创建四个 `HybridPropellerManager`：water rotor `FirstOrder(0.01875)`，water `FDThrust`，air/water 最大 setpoint。 |
| SF-E-D05 | `Library/src/actuators/HybridPropellerManager.cpp` | 294-308 | `setSetpoint()` 将归一化输入分发给 water thruster 和 air propeller。 |
| SF-E-D06 | `Library/src/actuators/Thruster.cpp` | 60-74 | water thruster 将归一化 setpoint 乘以 `setpointLimit`，并设置 rotor output limit。 |
| SF-E-D07 | `Library/include/actuators/ActuatorDynamics.h` | 45-50, 110-121 | rotor dynamics 输入语义为期望角速度 rad/s；`FirstOrder` 对输出做一阶动态并限幅。 |
| SF-E-D08 | `Library/src/actuators/Thruster.cpp` | 139-178 | water thruster 用 rotor omega 和 `FDThrust` 计算推力/扭矩。 |
| SF-E-D09 | `Library/include/actuators/ActuatorDynamics.h` | 471-493 | `FDThrust::Update()` 使用 `n=omega/(2*pi)`、直径、密度和 kt/kq 计算 thrust/torque。 |
| SF-E-D10 | `Library/src/actuators/Propeller.cpp` | 37-49, 119-131 | air propeller 将 `maxRPM` 转为 `omegaLim`，用 setpoint*omegaLim 与 PI-like 更新得到 omega。 |
| SF-E-D11 | `Library/src/actuators/Propeller.cpp` | 141-221 | air propeller 用空气密度、入流速度和 `omega` 计算 thrust/torque，并施加力/矩。 |
| SF-E-D12 | `Library/src/actuators/HybridPropellerManager.cpp` | 367-535 | 基于 propeller mesh 面积裁剪计算 raw/filtered submergence，并限制 submerged air preview command。 |
| SF-E-D13 | `Library/src/actuators/HybridPropellerManager.cpp` | 551-608 | 用 `rho_eff_`、`effectiveRatio_` 混合 water/air thrust、torque、omega。 |
| SF-E-D14 | `Library/src/actuators/HybridPropellerManager.cpp` | 610-665 | 对 thrust/torque/omega 滤波并向 attached solid 施加 central force 和 torque。 |
| SF-E-D15 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 377-399, 422-432 | CSV 从 `getOmega()` 计算 `RPM = omega * 30 / pi`，并记录 raw/water/air thrust 与混合系数。 |

## Phase D 已收敛与剩余边界

- Stonefish 执行器 setpoint 已确认是归一化量；水下支路在 `Thruster` 中转换为期望角速度，空中支路在 `Propeller` 中转换为 `omegaLim` 参考。
- `getCurrentInWater()` 来源已确认：raw mesh area submergence 大于 `0.5`，不是滤波比例。
- 当前源码中未看到 `HybridPropellerManager` 将 `rho_eff_` 回写到 `FDThrust::setFluidDensity()`；因此 water `FDThrust` 密度仍按构造参数和模型内部状态理解，后续若需要物理等价性应单独验证。

## Phase E：姿态与 peak tilt 支路

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| SF-E-E01 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 118-143 | quaternion 转 Euler；`modelEulerToRobotEuler()` 对 roll 做 `wrapPi(roll-pi)`。 |
| SF-E-E02 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 769-783 | `SimulationStepCompleted()` 从 robot transform 和 Bullet multibody 读取姿态、线速度、角速度。 |
| SF-E-E03 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 793-803 | tilt protection 使用 body Z 与 world Z 的夹角，超过 80 deg 后停桨。 |
| SF-E-E04 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 145-163 | air/water roll、pitch、yaw PID 参数。 |
| SF-E-E05 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 849-890 | 根据 mission state 生成 `desRoll/desPitch`；WATER_HOLD 使用 XY PID，AIR_HOVER 使用位置/速度比例项，ASCEND 使用默认水平目标。 |
| SF-E-E06 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 892-910 | roll/pitch/yaw error、PID 输出、符号翻转和限幅；非 WATER_HOLD 时 yaw 输出归零。 |
| SF-E-E07 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 175-200 | `rollOut/pitchOut/yawOut` 通过 `applyMix()` 差动到四桨 setpoint。 |
| SF-E-E08 | `Library/src/actuators/HybridPropellerManager.cpp` | 657-665 | 推进器施加 central force、偏心推力矩和轴向 reaction torque。 |
| SF-E-E09 | `Library/src/entities/SolidEntity.cpp` | 1735-1793, 1885-1937, 2053-2057 | 跨自由液面和全浸没状态均会生成/施加浮力矩与水动力阻尼力矩。 |
| SF-E-E10 | `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | 273-293, 403-415 | CSV 写入 roll/pitch/yaw、角速度和角加速度字段。 |
| SF-E-E11 | `scripts/plot_z_axis_cross_domain_compare.py` | 453-468, 1048-1082 | 后处理在 transition rows 中计算 `peak_tilt_deg=max(abs(roll),abs(pitch))` 并写入 trial metrics 表。 |

## Phase E 已收敛与剩余边界

- `targetYawRate_` 当前代码中实际作为 yaw angle target 使用；非 `WATER_HOLD` 时 yaw 控制输出被强制为 0。
- `peak_tilt_deg` 指标已确认不是 3D tilt protection 角，而是 transition 阶段 roll/pitch 绝对值最大值。
- CSV 记录了浮力 force 但不记录 `Tb/Tdq/Tdf` 水动力力矩；姿态力矩链路需要从源码而非 CSV 直接读取。
