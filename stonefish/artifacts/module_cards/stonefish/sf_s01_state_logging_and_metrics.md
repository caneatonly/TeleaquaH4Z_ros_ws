# Module ID: SF-S01

## Name

Stonefish 状态反馈、CSV 和指标

## Role

记录 ground-truth pose/velocity/attitude、执行器状态、水动力状态和后处理指标输入。

## Code location

- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- `scripts/plot_z_axis_cross_domain_compare.py`

## Initialization inputs

`SF_ZAXIS_CSV_DIR`、`SF_ZAXIS_CSV_LOG`、timestamp、默认 compare script input path。

## Runtime inputs

robot transform、Bullet base velocity/omega、base hydrodynamic getters、prop getters、mission state。

## Internal state

CSV stream、last linear/angular velocity for finite-difference acceleration。

## Main transformation

每个 step 将 state、force、RPM、hybrid coefficients 和 metadata 写 CSV；后处理脚本对齐 Stonefish/Gazebo，计算 transition metrics。

## Outputs

`teleh4z_z_axis_cross_domain_*.csv`；`table1_z_axis_trial_metrics.csv`；`table2_z_axis_sim2sim_consistency.csv`。

## Units

position m；attitude rad in CSV, deg in metrics；velocity m/s；omega rad/s internal, RPM in CSV；force N。

## Coordinate frame

CSV 直接写 Stonefish pose/euler；compare script 对 Stonefish 部分列做符号归一化。

## Update frequency / callback timing

CSV 每个 `SimulationStepCompleted()` 写一行；compare script 离线运行。

## Logging availability

已记录核心 state、RPM、thrust、buoyancy force；未记录 per-prop torque、hydrodynamic torque、controller pre/post saturation 分离字段。

## Current experiment variables influenced

所有表格/图指标，包括 tracking RMSE、transition duration、velocity drop、peak tilt、settling time、thrust impulse。

## Difference from counterpart simulator

Gazebo CSV 由 ROS2 runner 写，优先使用 Gazebo odometry 和 bridged plugin diagnostics，存在 bridge/runner 异步边界。

## Evidence

- `stonefish_chain_engineering.md`: SF-B10, SF-E06
- `stonefish_code_evidence.md`: SF-E-B19..B20, SF-E-E10..E11

## Unresolved questions

CSV 与 physics exact tick 已在框架时序层面确认；更细的 controller timestamp/physics timestamp 仍需 Phase G 运行时诊断。
