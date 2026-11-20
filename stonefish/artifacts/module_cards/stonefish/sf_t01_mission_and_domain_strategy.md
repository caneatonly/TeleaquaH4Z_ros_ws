# Module ID: SF-T01

## Name

Stonefish 任务与跨域策略

## Role

生成 `commandedTargetAlt_`，维护 `WATER_HOLD`、`ASCEND`、`AIR_HOVER` 状态，并根据四个推进器水中布尔状态切换 air/water PID。

## Code location

- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`

## Initialization inputs

`zWater_`、`zAir_`、`targetAltRate_`、`waterHoldDuration_`、`autoTestDuration_`。

## Runtime inputs

`dt`、当前 mission state、当前 `pos.z()`、四个 `props_[i]->getCurrentInWater()`。

## Internal state

`missionTimer_`、`missionState_`、`targetAlt_`、`commandedTargetAlt_`、`lastInWater_`、`firstModeUpdate_`。

## Main transformation

`updateMission(dt)` 生成或渐变 `commandedTargetAlt_`；`SimulationStepCompleted()` 对四个推进器水中布尔值求平均，只有全部为水中时切到 water PID。

## Outputs

`z_ref_m=commandedTargetAlt_`、mission command label、domain state、PID 参数组。

## Units

z reference: m；rate: m/s；domain ratio: 0..1。

## Coordinate frame

Stonefish 主链使用其内部/world z；CSV 直接写 `commandedTargetAlt_`。

## Update frequency / callback timing

每个 `SimulationStepCompleted(dt)` 调用；发生在 actuator/hydrodynamics tick 之后。

## Logging availability

CSV `z_ref_m`、`command`、`domain_state`、`event_label`、`submersion_ratio`、notes 中 mission state。

## Current experiment variables influenced

transition time、z tracking、PID 参数切换、throttle limit、peak tilt 进入哪个控制阶段。

## Difference from counterpart simulator

Gazebo/PX4 的任务状态由 ROS2 runner 生成，runner 发布 PX4 offboard setpoint；Stonefish 直接在 C++ 内闭环。

## Evidence

- `stonefish_chain_engineering.md`: SF-B04, SF-B06
- `stonefish_code_evidence.md`: SF-E-B03..B08
- `unresolved_items.md`: A-TBD-009, B-TBD-002

## Unresolved questions

无当前静态源码层 TBD；运行时 tick 对齐留给 Phase G。
