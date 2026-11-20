# Stonefish 工程级链路记录

当前版本：Phase E，已补充姿态与 peak tilt 支路。  
范围：`Teleh4zZAxisCrossDomainTest` 主链、执行器/RPM 支路、姿态/peak tilt 支路与 `Teleh4zStaticFreeSurfaceTest` 静态自由液面 sweep 支路。

## 主链概览

```text
运行入口
→ C++ TestManager 初始化参数
→ mission state 生成 commandedTargetAlt_ (z_ref)
→ SimulationStepCompleted 读取 pose / velocity / attitude
→ Z PID + 姿态 PID
→ applyMix 生成四个 propeller setpoint
→ HybridPropellerManager::setSetpoint
→ HybridPropellerManager::Update 生成 omega / thrust / torque
→ ApplyCentralForce / ApplyTorque
→ Bullet / Stonefish rigid-body update
→ robot pose / velocity feedback
→ CSV / console log
```

## 节点记录

### [SF-B01] 运行入口

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/main.cpp`
- 类/函数：`main`
- 输入：
  - CLI: `--headless`
  - CLI: `--duration <s>`
  - 环境变量：`SF_AUTOTEST_DURATION`
- 变换：
  - `--duration` 写入 `SF_AUTOTEST_DURATION`；
  - 创建 `Teleh4zZAxisCrossDomainTestManager(200.0)`；
  - headless 时使用 `sf::ConsoleSimulationApp`。
- 输出：
  - `SimulationManager` 以 200 steps/s 进入仿真循环。
- 调用时机：
  - executable 启动时一次。
- 证据：
  - `main.cpp:19-35` 解析 duration；
  - `main.cpp:55-64` 创建 manager 并运行 headless app。
- 未解决问题：
  - `app.Run(true)` 内部如何调度 physics step 属于 Stonefish 框架，Phase B 未展开。

### [SF-B02] z_ref 参数初始化

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`Teleh4zZAxisCrossDomainTestManager::Teleh4zZAxisCrossDomainTestManager`
- 输入：
  - 默认：`zWater_=1.0`，`zAir_=-0.70`，`targetAltRate_=0.25`，`waterHoldDuration_=5.0`
  - 环境变量：`SF_ZAXIS_INITIAL_Z`，`SF_ZAXIS_AIR_Z`，`SF_ZAXIS_TARGET_RATE`，`SF_ZAXIS_HOLD_DURATION`
- 变换：
  - 默认值可由环境变量覆盖；
  - 初始化 `targetAlt_ = zWater_`；
  - 初始化 `commandedTargetAlt_ = targetAlt_`。
- 输出：
  - 初始 `commandedTargetAlt_`，作为 Stonefish 链路中的 `z_ref`。
- 调用时机：
  - manager 构造时一次。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:27-66` 默认成员；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:69-88` 环境变量覆盖；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:104-105` 初始化目标高度。
- 未解决问题：
  - `zWater_` / `zAir_` 的符号约定已由使用方式确认，但需在 Phase B/C 与 Gazebo 的 `z_ref_m` 约定正式对齐。

### [SF-B03] 场景与执行器初始化

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`BuildScenario`
- 输入：
  - `zWater_`，`zAir_`，`targetAltRate_`
  - mesh: `teleh4z_body.obj`，`teleh4z_buoyancy_shell.obj`，`teleh4z_arm_left.obj`，`teleh4z_arm_right.obj`，`propeller_air.obj`
  - 环境变量：`SF_WAVE_HEIGHT`，`SF_FD_PRESCALER`，`SF_CARBON_DENSITY`，`SF_PLASTIC_DENSITY`
- 变换：
  - 重置 mission/control 状态；
  - 开启 ocean 和 currents；
  - 创建 robot link、固定展开机臂；
  - 创建 4 个 `HybridPropellerManager`；
  - 将四个推进器挂到左右机臂；
  - 初始化 CSV 和 IMU。
- 输出：
  - `robot_`，`baseLink_`，`props_[0..3]`，`imu_`；
  - 初始机器人 pose: `(0,0,zWater_)`。
- 调用时机：
  - simulation build 阶段一次。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:456-473` 重置状态；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:485-499` ocean / NED；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:553-581` robot link 与固定机臂；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:603-637` 推进器与安装位置；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:643-648` CSV、IMU、AddRobot。
- 已解决问题：
  - 默认 water density 为 `1000.0 kg/m^3`；`setWaterType(0.2)` 只影响 OpenGL ocean 的 water type，headless 下不改变液体密度。

### [SF-B04] mission state 生成 z_ref

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`updateMission`
- 输入：
  - `dt`
  - 当前 `missionState_`
  - `zWater_`，`zAir_`，`targetAltRate_`，`waterHoldDuration_`
  - 反馈：`getRobotPose().getOrigin().z()`
- 变换：
  - `WATER_HOLD`: `commandedTargetAlt_=zWater_`；
  - `ASCEND`: `targetAlt_=zAir_`，`commandedTargetAlt_` 按 `targetAltRate_ * dt` 渐变；
  - 当当前 z 到达 `zAir_ + 0.10` 以下，进入 `AIR_HOVER`；
  - `AIR_HOVER`: 继续将 `commandedTargetAlt_` 渐变到 `zAir_`。
- 输出：
  - `commandedTargetAlt_` [m]，作为 Z 控制器 `z_ref`；
  - `missionState_`。
- 调用时机：
  - 每个 `SimulationStepCompleted(dt)` 内调用一次。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:666-716`。
- 已解决问题：
  - `airHoverDuration_` 在正向 cross-domain 测试中未参与 `AIR_HOVER` 结束条件；当前结束由 `autoTestDuration_` / `SF_AUTOTEST_DURATION` 控制。

### [SF-B05] 状态反馈读取与 Z 轴约束

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`SimulationStepCompleted`，`lockRobotXY`
- 输入：
  - `robot_->getTransform()`
  - `mainBody->getLinearVelocity()` / `getAngularVelocity()`
  - Bullet `btMultiBody` base velocity / omega
- 变换：
  - 将 robot pose 转为 `pos` 和 euler；
  - 优先从 Bullet multibody 读取 base velocity / omega；
  - `lockRobotXY()` 将 pose 的 x/y 与 base velocity x/y 置零。
- 输出：
  - `pos.z()`，`linearVel.z()`，`euler`，`angularVel`，供控制器和日志使用。
- 调用时机：
  - 每个 physics step 完成后。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:752-786` 读取反馈并调用 mission；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:718-750` 约束 x/y pose 和 velocity。
- 未解决问题：
  - `lockRobotXY()` 是控制外的硬约束式修正；它对能量/力学闭环的影响需在 Phase G 验证。

### [SF-B06] 域判断与 PID 参数切换

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`SimulationStepCompleted`，`setAirPIDParams`，`setWaterPIDParams`
- 输入：
  - `props_[i]->getCurrentInWater()`，四个推进器的布尔水中状态
- 变换：
  - 平均四个布尔值得到 `propSubmergedRatio`；
  - 仅当 `propSubmergedRatio >= 1.0` 时认为 `inWater=true`；
  - `inWater` 切换时重置 PID 并选择 air/water PID。
- 输出：
  - PID 参数组；
  - `propSubmergedRatio` [0,1]，用于日志和 throttle limit。
- 调用时机：
  - 每个 step；参数切换只在 first update 或域变化时发生。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:145-163` PID 参数；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:814-835` 域判断和切换。
- 已解决问题：
  - `getCurrentInWater()` 的几何来源已在 Phase D 确认：来自 propeller mesh raw submerged area ratio 的 `>0.5` 判定。

### [SF-B07] Z 控制器与姿态控制器

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`SimulationStepCompleted`
- 输入：
  - `pos.z()` [m]
  - `commandedTargetAlt_` [m]
  - `dt`
  - `linearVel`，`euler`
- 变换：
  - `altErr = clamp(pos.z() - commandedTargetAlt_, -1, 1)`；
  - `altOut = pidAlt_.step(altErr, dt)`；
  - `throttle = -altOut`；
  - throttle 根据 water/air/partial-submersion 限幅；
  - WATER_HOLD 和 AIR_HOVER 分别生成 `desRoll` / `desPitch`；
  - roll/pitch/yaw PID 生成 `rollOut` / `pitchOut` / `yawOut` 并限幅；
  - 非 WATER_HOLD 时 yaw 输出强制为 0。
- 输出：
  - `throttle`
  - `rollOut`，`pitchOut`，`yawOut`
- 调用时机：
  - 每个 step。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:837-847` Z PID 和 throttle；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:849-890` position-to-attitude reference；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:892-910` attitude/yaw controller。
- 已解决问题：
  - `targetYawRate_` 名称容易误导；当前代码实际用它构造 `wrapPi(targetYawRate_ - euler.z())`，语义更接近 yaw angle target。非 `WATER_HOLD` 时 yaw 输出被强制为 0。

### [SF-B08] mixer 到执行器 setpoint

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`applyMix`
- 输入：
  - `throttle`
  - `rollOut`，`pitchOut`，`yawOut`
- 变换：
  - Quad-X 形式混合为四个 `thrust0..3`；
  - 每个值 clamp 到 `[-1, 1]`；
  - 调用 `props_[i]->setSetpoint(...)`。
- 输出：
  - 四个 HybridPropellerManager 归一化 setpoint，测试默认限幅为 `[-1, 1]`。
- 调用时机：
  - 每个 step，控制器计算后。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:175-200`；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:912` 调用。
- 已解决问题：
  - setpoint 到水下 thruster / air propeller 的具体单位转换见 Phase D。

### [SF-B09] HybridPropellerManager 执行器输出

- 文件：`Library/src/actuators/HybridPropellerManager.cpp`
- 类/函数：`setSetpoint`，`Update`
- 输入：
  - `setpoint_`
  - `dt`
  - ocean / atmosphere
  - propeller world transform and mesh
- 变换：
  - `setSetpoint()` 同时设置 water thruster setpoint 和 air propeller normalized setpoint；
  - `Update()` 计算浸没面积比例、滤波浸没比例、water/air thrust、有效密度、混合 thrust/torque/omega；
  - 对 thrust/torque/omega 做滤波；
  - 使用 `ApplyCentralForce` 与 `ApplyTorque` 将力/矩作用到 attached solid。
- 输出：
  - `omega_`，`thrust_`，`torque_`
  - per-prop force / torque 进入刚体动力学。
- 调用时机：
  - Stonefish tick callback 中、hydrodynamics 之前执行；`SimulationStepCompleted()` 写入的 setpoint 会在下一次 tick 的 actuator update 生效。
- 证据：
  - `HybridPropellerManager.cpp:294-308` setpoint；
  - `HybridPropellerManager.cpp:367-535` 浸没和 motor update；
  - `HybridPropellerManager.cpp:539-608` thrust / torque 混合；
  - `HybridPropellerManager.cpp:610-665` 滤波与施加力矩。
- 已解决问题：
  - `SimulationManager::SimulationTickCallback()` 先更新 actuators，再算 hydrodynamics；`SimulationPostTickCallback()` 最后调用 `SimulationStepCompleted()`。

### [SF-B10] 状态日志与反馈闭环闭合

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 类/函数：`initCsvLog`，`logCsvRow`
- 输入：
  - `pos`，`euler`，`linearVel`，`angularVel`
  - `commandedTargetAlt_`
  - `props_[i]->getThrust()`，`getOmega()`，`getRhoEff()` 等
  - `baseLink_->getHydrodynamicForces()`，`getWettedSurface()`
- 变换：
  - CSV header 记录 state、force、RPM、hybrid coefficients、metadata；
  - 每行将 `z_ref_m` 写为 `commandedTargetAlt_`；
  - `source=stonefish_native`，`control_source=stonefish_pid`。
- 输出：
  - `teleh4z_z_axis_cross_domain_YYYYMMDD_HHMMSS.csv`
  - console step log。
- 调用时机：
  - CSV 初始化在 `BuildScenario()`；
  - 每个 step 调用 `logCsvRow()`。
- 证据：
  - `Teleh4zZAxisCrossDomainTestManager.cpp:237-296` CSV 初始化；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:307-454` CSV row；
  - `Teleh4zZAxisCrossDomainTestManager.cpp:922-945` log and console summary。
- 已解决问题：
  - CSV 在 post tick 中读取 hydrodynamic getter；该 getter 已由同一 tick 的 hydrodynamics 阶段更新并施加。

## Phase B 初步结论

- Stonefish 的 `z_ref` 主变量是 `commandedTargetAlt_`，由 C++ mission state 直接生成。
- 控制链路在 `SimulationStepCompleted(dt)` 内同步执行，没有 ROS2 topic 或外部 controller。
- 域切换依据是四个推进器 `getCurrentInWater()` 的布尔平均；只有四个都在水中时使用 water PID。
- 执行器 setpoint 到真实 thrust 的完整单位链已在 Phase D 展开：混控输出为归一化 setpoint，RPM 为混合滤波后的 `omega_` 换算值。

## Phase C 静态 Z Sweep 支路

```text
Teleh4zStaticFreeSurfaceTest 入口
→ StaticSweepConfig 生成 z/pitch 网格
→ BuildScenario 创建静水、浮体 mesh、展开机臂和中性推进器
→ 每步 forceCurrentPose 强制目标位姿并清零速度/推进器
→ Ocean / SolidEntity 计算跨自由液面水动力
→ writeCurrentRow 读取 Vsub、Fb/Fd/Ff、CB 和 prop raw submergence
→ static_sweep CSV
```

### [SF-C01] 静态 sweep 入口与参数

- 文件：`Tests/Teleh4zStaticFreeSurfaceTest/main.cpp`
- 输入：`--z-start`，`--z-stop`，`--z-step`，`--roll-deg`，`--pitch-deg`，`--yaw-deg`，`--settle-steps`，`--output`。
- 变换：CLI 写入 `StaticSweepConfig`；headless 时运行 `StaticSweepConsoleApp`；manager 频率为 200 Hz。
- 输出：静态 sweep 仿真循环。
- 证据：`main.cpp:53-80`。
- 运行时边界：GUI 模式是否用于正式产物未确认；当前已确认的批处理入口为 headless。

### [SF-C02] sweep 网格与位姿约定

- 文件：`Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.h/.cpp`
- 输入：默认 `zStart=-1.0`，`zStop=1.0`，`zStep=0.01`，`pitchDeg={0,10,-10}`，`settleSteps=3`。
- 变换：`desiredPose()` 将 ENU `z_m` 转为 Stonefish NED/内部 pose：position 为 `(0,0,-z_enu)`，orientation 使用 `Quaternion(roll, M_PI - pitch, yaw)`。
- 输出：每个 z/pitch 网格点的目标位姿。
- 证据：`Teleh4zStaticFreeSurfaceTestManager.h:13-23`，`Teleh4zStaticFreeSurfaceTestManager.cpp:23-36`，`59-71`。
- 未解决问题：`M_PI - pitch` 与模型初始坐标系的几何对齐已由代码确认，但还未通过图形/运行截图验证。

### [SF-C03] 静态场景构建

- 文件：`Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp`
- 输入：body / buoyancy shell / arm / propeller mesh，材料密度，静水 ocean。
- 变换：`setFluidDynamicsPrescaler(1)`，`EnableOcean(0)`，`setWaterType(0.2)`；base、左右机臂设为 `FLOATING` 且 buoyancy enabled；propeller 设为 `SURFACE` 且 buoyancy disabled；四个 `HybridPropellerManager` 挂到展开机臂。
- 输出：`buoyantBodies_={baseLink_, armLeft_, armRight_}`，`props_[0..3]`，静态 CSV。
- 证据：`Teleh4zStaticFreeSurfaceTestManager.cpp:245-354`。
- 已解决问题：默认 water density 为 `1000.0 kg/m^3`；`setWaterType(0.2)` 不改变 `Ocean::liquid`。

### [SF-C04] 强制位姿与中性推进器

- 文件：`Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp`
- 输入：当前 sweep 目标位姿。
- 变换：每步将四个 prop setpoint 设为 0；直接设置 Bullet multibody base transform；base velocity 和 omega 清零；更新 collider transform。
- 输出：控制器和推进器不参与静态 sweep，水动力状态在固定姿态下采样。
- 证据：`Teleh4zStaticFreeSurfaceTestManager.cpp:73-97`，`229-243`。
- 已解决问题：`forceCurrentPose()` 在 post tick 的 `SimulationStepCompleted()` 内执行，发生在当次 hydrodynamics 之后，影响下一次 tick 的 hydrodynamics。

### [SF-C05] 浸没体积、浮力和 CB 计算来源

- 文件：`Library/src/entities/SolidEntity.cpp`
- 输入：实体 physics mesh、Ocean depth、当前 CG transform。
- 变换：跨自由液面时逐三角面判断三个顶点深度；对穿越水面的面做线性裁剪；用四面体积分累加 `Vsub` 和 `CBsub`；无波时浮力为 `-_Vsub * density * gravity`，力矩为 `(CB-CG) x Fb`。
- 输出：`Vsub`、`P_CBsub`、`Fb/Tb`、阻力项、湿表面积。
- 证据：`SolidEntity.cpp:1375-1807`，`1885-1937`；getter 位于 `629-661`。
- 未解决问题：mesh 封闭性、法向方向和 `P_CB` 基准对体积符号的敏感性未在 Phase C 运行验证。

### [SF-C06] CSV 字段与记录逻辑

- 文件：`Tests/Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp`
- 输入：`buoyantBodies_` 的 hydrodynamic getters、质量/体积、四个 prop raw submergence。
- 变换：汇总 body/arm 的 submerged volume、mass、buoyancy、drag、gravity、net force；按 submerged volume 加权 CB；断言实际位姿接近命令位姿、prop setpoint/thrust 近零。
- 输出：`teleh4z_static_sweep_*.csv`，字段包含 `submersion_ratio_body`、四个 `submersion_ratio_propeller_i`、`buoyancy_z_N`、`drag_z_N`、`gravity_z_N`、`net_force_z_N`、`center_of_buoyancy_z`。
- 证据：`Teleh4zStaticFreeSurfaceTestManager.cpp:99-126`，`137-206`。
- 已解决问题：静水、无 current、速度清零并 settle 后，drag 项应为 0；现有 CSV 中 `drag_z_N` 为 `-0.000000000`。

## Phase C 初步结论

- Stonefish 静态 sweep 是 controller-free / actuator-neutral 支路，不修改主控制链。
- `z_m` 以 ENU 语义输出；内部 pose 使用 `-z_m` 放入 Stonefish 坐标。
- 主体浸没比例来自真实 physics mesh 的跨平面裁剪体积；四个螺旋桨浸没比例来自 `HybridPropellerManager::getSubmergedRatioRaw()`。
- 与 Gazebo 对比时，Stonefish 的 `center_of_buoyancy_z` 是体积加权 CB，而不是采样点平均。
- Stonefish 调度顺序已确认：actuator/hydrodynamics 在 tick callback 中先执行，`SimulationStepCompleted()` 在 post tick 最后执行。

## Phase D 执行器与 RPM 支路

```text
throttle / rollOut / pitchOut / yawOut
→ applyMix 生成归一化 setpoint [-1,1]
→ HybridPropellerManager::setSetpoint
→ Thruster: normalized setpoint * maxSetpointWater_ → desired omega [rad/s] → FirstOrder
→ Propeller: normalized setpoint * omegaLim(maxRPMAir) → PI-like motor update
→ HybridPropellerManager 计算 prop mesh 浸没面积比例
→ effectiveRatio_ 混合 water/air thrust、torque、omega
→ thrust/torque/omega 一阶滤波
→ ApplyCentralForce / ApplyTorque
→ CSV: RPM = omega_ * 30 / pi
```

### [SF-D01] 混控输出的物理语义

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 输入：`throttle`，`rollOut`，`pitchOut`，`yawOut`。
- 变换：`applyMix()` 用 Quad-X 符号约定生成四个值，并夹到 `minSp_=-1.0`、`maxSp_=1.0`；测试构造函数默认 `maxSetpointAir_=150000.0`，`maxSetpointWater_=700.0`，可由环境变量覆盖。
- 输出：四个归一化执行器 setpoint，不是 RPM 或 thrust。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:30-42`，`80-87`，`175-200`。
- 已解决问题：Phase B 中 “setpoint 单位待确认” 收敛为归一化控制量。

### [SF-D02] HybridPropellerManager 分发 setpoint

- 文件：`Library/src/actuators/HybridPropellerManager.cpp`
- 输入：`setSetpoint(s)`。
- 变换：若 `normalized_==true`，内部 `setpoint_` 再夹到 `[-1,1]`；同一个 setpoint 传给 `thruster_->setSetpoint(setpoint_)`，并以归一化形式传给 `propeller_->setSetpoint(...)`。
- 输出：water thruster 和 air propeller 的内部命令缓存。
- 证据：`HybridPropellerManager.cpp:294-308`。
- 已解决问题：当前测试创建四个 `HybridPropellerManager(..., normalizedSetpoint=true, ...)`，因此本链路使用归一化 setpoint。

### [SF-D03] 水下 thruster：setpoint 到 omega / thrust / torque

- 文件：
  - `Library/src/actuators/Thruster.cpp`
  - `Library/include/actuators/ActuatorDynamics.h`
  - `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 输入：归一化 setpoint、`maxSetpointWater_=700.0`、`FirstOrder(tau=0.01875)`、`FDThrust(D=0.1, ktp=0.1, ktn=0.1, kq=0.05, rho=20.0)`。
- 变换：
  - `Thruster::setSetpoint()` 将归一化输入乘以 `setpointLimit`，得到期望转子角速度命令；
  - `FirstOrder::Update(dt, sp)` 对该角速度命令做一阶动态，输出 `omega`；
  - `FDThrust::Update(omega)` 用 `n=omega/(2*pi)`、入流速度 `u`、直径和系数计算水下推力/反扭矩。
- 输出：`thruster_->getOmega()`，`getThrust()`，`getTorque()`。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:603-626`，`Thruster.cpp:60-74`，`139-178`，`ActuatorDynamics.h:45-50`，`110-121`，`471-493`。
- 注意：`FDThrust` 初始 `rho=20.0` 是本测试传入值；当前 `HybridPropellerManager` 源码没有把 `rho_eff_` 回写进 `FDThrust::setFluidDensity()`。

### [SF-D04] 空中 propeller：setpoint 到 omega / thrust / torque

- 文件：`Library/src/actuators/Propeller.cpp`
- 输入：归一化 setpoint、`maxRPMAir=maxSetpointAir_`、空气密度和入流速度。
- 变换：
  - 构造函数将 `maxRPM` 转为 `omegaLim=maxRPM/60*2*pi`；
  - `Update(dt)` 用 `error=setpoint*omegaLim-omega`、`kp=8.0`、`ki=3.0` 更新 `omega`；
  - 空气推力使用 `density * D^3 * |n| * (D*kT0*n + alpha*u)`；
  - 反扭矩使用 `-kQ0 * density * |n| * n * D^5`；
  - 推力限幅 `1000 N`，扭矩限幅 `100 Nm`。
- 输出：`propeller_->getOmega()`，`getThrust()`，`getTorque()`。
- 证据：`Propeller.cpp:37-49`，`66-70`，`119-131`，`141-221`。

### [SF-D05] 介质判定与混合输出

- 文件：`Library/src/actuators/HybridPropellerManager.cpp`
- 输入：propeller mesh、Ocean depth、Atmosphere density、thruster/propeller 输出。
- 变换：
  - 预计算 propeller mesh 三角面面积；
  - 每个 `Update(dt)` 按三角顶点相对水面的深度裁剪浸没面积，得到 `submergedRatioRaw_`；
  - `currentInWater_ = submergedRatio > 0.5`；
  - `submergedRatioFiltered_` 以 `submersionTau_` 一阶滤波；
  - 当桨接近/穿越自由液面时，按 `rho_eff_` 和 `effectiveRatio_` 混合 water/air thrust、torque、omega；
  - `thrust_`、`torque_`、`omega_` 再按各自 tau 滤波。
- 输出：`thrust_`、`torque_`、`omega_`、`rho_eff_`、`effectiveRatio_`、`getCurrentInWater()`。
- 证据：`HybridPropellerManager.cpp:149-187`，`216-293`，`367-535`，`551-608`，`610-635`，`732-735`。
- 已解决问题：`getCurrentInWater()` 来自 raw mesh area ratio 的 `>0.5` 判定，不是滤波比例。

### [SF-D06] 力/力矩施加与 RPM 记录

- 文件：
  - `Library/src/actuators/HybridPropellerManager.cpp`
  - `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 输入：混合后的 `thrust_`，`torque_`，`omega_`。
- 变换：沿推进器局部 X 轴施加 central force；同时施加力臂导致的 torque 和轴向反扭矩；CSV 将 `getOmega()` 转为 `RPM = omega * 30 / pi`。
- 输出：刚体受力/受矩；CSV 的 `T1..T4`、`T_sum`、`RPM1..RPM4`、`rho_eff_*`、`eff_ratio_*`、`raw_T*`、`water_T*`、`air_T*`。
- 证据：`HybridPropellerManager.cpp:657-665`，`Teleh4zZAxisCrossDomainTestManager.cpp:273-293`，`377-399`，`422-432`。

## Phase D 初步结论

- Stonefish 控制器输出是归一化 setpoint；水下支路把它乘以 `maxSetpointWater_` 后作为期望角速度，空中支路把它乘以 `omegaLim(maxRPMAir)` 后更新空气桨 omega。
- Stonefish CSV 的 RPM 是 `HybridPropellerManager` 混合并滤波后的 `omega_` 换算值，包含 water/air 支路混合，不等同于任一原始命令。
- Stonefish 跨介质混合使用 propeller mesh 面积裁剪比例、`rho_eff_` 和 `effectiveRatio_`，不是 Gazebo 那种固定 sample-point 线性系数。
- 当前未修改任何控制器、执行器或动力学源码。

## Phase E 姿态与 Peak Tilt 支路

```text
robot_->getTransform()
→ quatToEuler + modelEulerToRobotEuler
→ roll / pitch / yaw feedback
→ mission/domain 选择 desired roll/pitch
→ roll/pitch/yaw PID
→ applyMix 差动四桨 setpoint
→ per-prop thrust offset torque + prop reaction torque
→ hydrodynamic buoyancy/drag torque
→ Bullet/Featherstone 姿态积分
→ CSV roll/pitch/yaw
→ plot_z_axis_cross_domain_compare.py 计算 transition 内 peak_tilt_deg
```

### [SF-E01] 姿态反馈来源与坐标转换

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 输入：`robot_->getTransform()`，`btMultiBody::getBaseOmega()`。
- 变换：
  - `quatToEuler()` 将 quaternion 转为 roll/pitch/yaw；
  - `modelEulerToRobotEuler()` 将 roll 做 `wrapPi(modelEuler.x() - pi)`；
  - angular velocity 优先从 Bullet multibody base omega 读取。
- 输出：控制器和 CSV 使用的 `euler`、`angularVel`。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:118-143`，`769-783`。

### [SF-E02] Tilt protection

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 输入：body Z axis 的 world Z 分量。
- 变换：`tiltAngle = acos(abs(bodyZ.z()))`；仿真时间超过 `0.5 s` 且 tilt 超过 `80 deg` 时置 `isKilled_` 并 `applyMix(0,0,0,0)`。
- 输出：保护停桨；console 打印 roll/pitch/tilt。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:793-803`。
- 注意：该保护使用真实 3D body-Z tilt；论文/对比表里的 `peak_tilt_deg` 不是这个公式，而是后处理脚本中的 roll/pitch 最大绝对值。

### [SF-E03] desired roll/pitch 生成

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 输入：`targetX_=0`，`targetY_=0`，当前 `pos.x/y`，`linearVel.x/y`，`missionState_`，`euler.z()`。
- 变换：
  - `WATER_HOLD`：XY PID 输出 `xCmd/yCmd`，限幅 `0.4 rad`，再按 yaw 旋转成 `desPitch/desRoll`；
  - `AIR_HOVER`：用 `kAirPos=0.05`、`kAirVel=0.08` 生成 `xCmd/yCmd`，限幅 `0.05 rad`，再按 yaw 旋转成 `desPitch/desRoll`；
  - `ASCEND`：不生成 XY attitude command，使用默认 `targetRoll_=0`、`targetPitch_=0` 并重置 XY PID。
- 输出：`desRoll`、`desPitch`。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:849-890`。

### [SF-E04] 姿态 PID 与输出限幅

- 文件：`Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- 输入：`desRoll/desPitch`，`euler.x/y/z`。
- 变换：
  - air PID：roll/pitch `PIDCtrl(0.2,0,0.1)`，yaw `PIDCtrl(0.2,0,0.1)`；
  - water PID：roll/pitch `PIDCtrl(0.4,0,0.1)`，yaw `PIDCtrl(0.2,0,0.1)`；
  - errors: `rollErr=desRoll-euler.x()`，`pitchErr=euler.y()-desPitch`，`yawErr=wrapPi(targetYawRate_-euler.z())`；
  - PID 输出再取负；
  - 限幅：roll `[-0.35,0.35]`，pitch `[-0.25,0.25]`，yaw `[-0.15,0.15]`；
  - 非 `WATER_HOLD` 时 `yawOut=0` 并 reset yaw PID。
- 输出：`rollOut`、`pitchOut`、`yawOut`。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:145-163`，`892-910`。

### [SF-E05] 姿态力矩来源

- 文件：
  - `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
  - `Library/src/actuators/HybridPropellerManager.cpp`
  - `Library/src/entities/SolidEntity.cpp`
- 输入：`rollOut/pitchOut/yawOut`，四桨位置，浮力/阻尼。
- 变换：
  - `applyMix()` 通过四桨差动生成 roll/pitch/yaw 控制效果；
  - 每个 `HybridPropellerManager` 施加 central force，并显式施加 `(propPos-CG) x thrust` 与轴向 reaction torque；
  - `SolidEntity` 在全浸没时用 `(CB-CG) x Fb` 生成浮力矩；跨自由液面时也在 `ComputeHydrodynamicForcesSurface()` 中累积 buoyancy/drag torque；
  - `ApplyHydrodynamicForces()` 将 `Tb + Tdq + Tdf` 施加到刚体。
- 输出：进入 Bullet/Featherstone 的外力矩，驱动 roll/pitch/yaw 变化。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:175-200`，`HybridPropellerManager.cpp:657-665`，`SolidEntity.cpp:1735-1793`，`1885-1937`，`2053-2057`。

### [SF-E06] CSV 与 peak tilt 后处理

- 文件：
  - `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
  - `scripts/plot_z_axis_cross_domain_compare.py`
- 输入：CSV `roll,pitch,yaw,ang_vx,ang_vy,ang_vz`，`submersion_ratio`。
- 变换：
  - CSV 直接写 `euler.x/y/z` 和 angular velocity；
  - 后处理脚本定义 transition 为 `0.05 < submersion_ratio < 0.95`；
  - `peak_tilt_deg = max(max(abs(roll_deg), abs(pitch_deg)))` over transition rows。
- 输出：`table1_z_axis_trial_metrics.csv` 中的 `peak_tilt_deg`。
- 证据：`Teleh4zZAxisCrossDomainTestManager.cpp:273-293`，`403-415`，`922-923`；`plot_z_axis_cross_domain_compare.py:453-468`，`1048-1082`。
- 已解决问题：当前对比表中的 peak tilt 不是 `acos(bodyZ.z)`，也不是 `sqrt(roll^2+pitch^2)`。

## Phase E 初步结论

- Stonefish 姿态控制为本地 C++ PID，roll/pitch 命令在不同 mission state 下生成方式不同；`ASCEND` 阶段默认目标姿态为水平。
- Stonefish 姿态响应的力矩来源同时包括四桨差动/偏心推力、轴向 reaction torque、浮力矩和水动力阻尼力矩。
- Stonefish 与 Gazebo 对比表中的 `peak_tilt_deg` 是 transition 窗口内 roll/pitch 绝对值的最大值，不是 3D body-Z tilt protection 角。
- 当前未修改任何控制器、执行器或动力学源码。
