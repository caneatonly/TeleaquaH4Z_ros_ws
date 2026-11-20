# Module ID: SF-C01

## Name

Stonefish Z/姿态控制器与混控

## Role

从 z error、XY error 和姿态误差生成 throttle、rollOut、pitchOut、yawOut，并混合为四个归一化 propeller setpoint。

## Code location

- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`

## Initialization inputs

air/water PID 参数；`waterThrottleLimit_`；`minSp_=-1`、`maxSp_=1`。

## Runtime inputs

`pos`、`linearVel`、`euler`、`angularVel`、`commandedTargetAlt_`、mission state、domain state。

## Internal state

`pidAlt_`、`pidPosX_`、`pidPosY_`、`pidRoll_`、`pidPitch_`、`pidYawRate_` 及积分项。

## Main transformation

altitude PID 生成 throttle；WATER_HOLD/AIR_HOVER 分别生成 desired roll/pitch；roll/pitch/yaw PID 输出经符号翻转和限幅后进入 `applyMix()`。

## Outputs

四个归一化 propeller setpoint；CSV notes 中的 throttle、des_roll、des_pitch、roll_out、pitch_out、yaw_out。

## Units

姿态 rad；控制输出为归一化量；throttle/setpoint 无量纲。

## Coordinate frame

roll/pitch/yaw 来自修正后的 robot Euler；XY command 按 yaw 旋转。

## Update frequency / callback timing

每个 `SimulationStepCompleted(dt)` 一次；其写入的 setpoint 在下一 physics tick 的 actuator update 生效。

## Logging availability

CSV notes 记录 controller 输出；CSV 不单独列 controller pre/post saturation 字段。

## Current experiment variables influenced

z tracking、transition response、peak tilt、per-motor setpoint、RPM/thrust、settling time。

## Difference from counterpart simulator

Gazebo/PX4 的 position-to-attitude、rate 和 allocator 在 PX4 内部；当前宿主机未闭合源码，只确认 airframe 参数和 plugin 入口。

## Evidence

- `stonefish_chain_engineering.md`: SF-B07, SF-B08, Phase E
- `stonefish_code_evidence.md`: SF-E-B07..B11, SF-E-E04..E07
- `unresolved_items.md`: A-TBD-010, E-TBD-001

## Unresolved questions

CSV 缺少 pre-saturation 与 post-saturation 独立字段；Phase G 可增加 diagnostic-only 日志建议。
