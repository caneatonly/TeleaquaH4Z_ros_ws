# Module ID: SF-I01

## Name

Stonefish 内部命令接口

## Role

描述控制器输出如何通过内部函数调用进入 actuator object，以及日志如何读取执行器状态。

## Code location

- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- `Library/src/actuators/HybridPropellerManager.cpp`

## Initialization inputs

`props_[0..3]` 指针和 actuator attach transforms。

## Runtime inputs

`applyMix(throttle, rollOut, pitchOut, yawOut)` 输出；debug single prop 环境变量。

## Internal state

每个 `HybridPropellerManager` 的 `setpoint_`、`omega_`、`thrust_`、`torque_`、submergence states。

## Main transformation

无 ROS/topic；`applyMix()` 直接调用 `props_[i]->setSetpoint()`；CSV 直接调用 getter 读取 thrust/RPM/submergence/hybrid coefficients。

## Outputs

四个 actuator setpoint；CSV 的 T/RPM/rho/eff/raw/water/air thrust 字段。

## Units

接口 setpoint 为归一化量；getter omega 为 rad/s；CSV RPM 为 `omega*30/pi`。

## Coordinate frame

执行器 force axis 来自 attached transform；CSV thrust 为标量，totalForce console summary 用 world force axis。

## Update frequency / callback timing

`SimulationStepCompleted()` 写 setpoint；下一 tick actuator update 使用。

## Logging availability

CSV 全量记录 per-prop thrust/RPM 和混合系数；不记录 per-prop reaction torque。

## Current experiment variables influenced

command-to-RPM 延迟、T_sum、thrust impulse、peak tilt。

## Difference from counterpart simulator

Gazebo/PX4 通过 PX4 actuator output、Gazebo transport topic、plugin callback、ROS bridge diagnostics 串联，存在异步边界。

## Evidence

- `stonefish_chain_engineering.md`: SF-B08, SF-B10, Phase D
- `stonefish_code_evidence.md`: SF-E-B11, SF-E-B19..B20, SF-E-D05, SF-E-D15

## Unresolved questions

无当前 Phase F 新增问题；需要运行时验证 setpoint 生效延迟对齐。
