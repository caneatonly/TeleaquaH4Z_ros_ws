# Module ID: GZ-S01

## Name

Gazebo/PX4 状态、diagnostics、CSV 和指标

## Role

汇总 Gazebo odometry、PX4 status/local fallback、propeller diagnostics，并生成与 Stonefish 对齐的 CSV 和后处理指标。

## Code location

- `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
- `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- `scripts/plot_z_axis_cross_domain_compare.py`

## Initialization inputs

output CSV path, model name, bridge topics, trial_id/condition。

## Runtime inputs

Gazebo odometry, PX4 local position/status/health/air-water status, prop diagnostics, sim clock。

## Internal state

latest odom/local/status/prop_diag caches, writer, last written clock, event labels。

## Main transformation

优先用 Gazebo odometry 写 pose/velocity/attitude；fallback 到 PX4 local position 时 roll/pitch 为空；读取 prop diagnostics 生成 T/RPM/cmd/omega/domain code；compare script 离线计算 trial metrics。

## Outputs

Gazebo/PX4 CSV；aligned figures；trial metrics tables。

## Units

position m；attitude rad in CSV, deg in metrics；omega rad/s；RPM converted；force N。

## Coordinate frame

CSV notes 标明 odom=1 时为 Gazebo world Z-up；fallback 使用 PX4 local frame。

## Update frequency / callback timing

runner timer 50 Hz；bridged diagnostics asynchronous；offline compare script resamples/aligns。

## Logging availability

Logs roll/pitch/yaw only when odometry exists; hydrodynamics_state not bridged in main z-axis launch。

## Current experiment variables influenced

tracking metrics, transition duration, velocity drop, peak tilt, settling, thrust impulse。

## Difference from counterpart simulator

Stonefish CSV is written inside post-tick C++ manager; Gazebo CSV is written by ROS2 runner reading bridged data。

## Evidence

- `gazebo_chain_engineering.md`: GZ-B09, GZ-E06
- `gazebo_code_evidence.md`: GZ-E-B26..B28, GZ-E-D10, GZ-E-E11..E13
- `unresolved_items.md`: B-TBD-007, E-TBD-002

## Unresolved questions

Bridge latency and exact tick alignment require runtime trace; fallback behavior can leave roll/pitch unavailable if odometry is absent.
