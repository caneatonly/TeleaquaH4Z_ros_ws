# Module ID: SF-P01

## Name

Stonefish 参数、场景和运行入口

## Role

建立 `Teleh4zZAxisCrossDomainTest` 的运行入口、默认任务参数、环境参数、机体几何、机臂展开状态和四个 hybrid propeller 实例。

## Code location

- `scripts/sim.sh`
- `scripts/run_test.sh`
- `Tests/Teleh4zZAxisCrossDomainTest/main.cpp`
- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`

## Initialization inputs

- CLI: `--headless`、`--duration`
- 环境变量：`SF_AUTOTEST_DURATION`、`SF_ZAXIS_INITIAL_Z`、`SF_ZAXIS_AIR_Z`、`SF_ZAXIS_TARGET_RATE`、`SF_MAX_SETPOINT_AIR`、`SF_MAX_SETPOINT_WATER` 等。
- mesh/material: body、buoyancy shell、left/right arm、propeller mesh。

## Runtime inputs

无外部 topic；运行时主要由内部仿真 step 和环境变量初始化值驱动。

## Internal state

`robot_`、`baseLink_`、`props_[0..3]`、`imu_`、mission/control 参数、CSV logger。

## Main transformation

构建 Stonefish headless/graphical simulation manager，启用 ocean/atmosphere，创建 Teleh4z 刚体、固定展开机臂和四个 `HybridPropellerManager`。

## Outputs

可运行的 Stonefish physics scene；初始 pose；四个执行器对象；CSV 输出路径。

## Units

位置 m，角度 rad，频率由 manager `200.0` steps/s 入口给出。

## Coordinate frame

Stonefish 主测试 CSV 写 `pos_x/y/z`、roll/pitch/yaw；`modelEulerToRobotEuler()` 对 roll 做修正。

## Update frequency / callback timing

初始化一次；运行时由 Stonefish simulation tick 调度。

## Logging availability

CSV header/row 由 `initCsvLog()` 和 `logCsvRow()` 写入。

## Current experiment variables influenced

初始 z、目标 z、mission duration、执行器最大 setpoint、机体质量/浮力、propeller 几何和后续所有闭环指标。

## Difference from counterpart simulator

Stonefish 场景和控制器在 C++ manager 内部直接构建；Gazebo/PX4 由 host launcher、SDF、PX4 airframe、ROS2 runner 和插件共同构成。

## Evidence

- `stonefish_chain_engineering.md`: SF-B01, SF-B02, SF-B03
- `stonefish_code_evidence.md`: SF-E-B01..B06, SF-E-B12, SF-E-D01..D04

## Unresolved questions

无当前 Phase F 新增问题；运行时构建参数是否被 shell 环境覆盖需在 Phase G 验证。
