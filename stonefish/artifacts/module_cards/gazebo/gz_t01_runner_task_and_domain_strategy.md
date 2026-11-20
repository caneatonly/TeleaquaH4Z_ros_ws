# Module ID: GZ-T01

## Name

Gazebo/PX4 runner 任务与域策略

## Role

生成 `z_ref_m`、PX4 local z/yaw setpoint、command label、domain state 和 CSV mission metadata。

## Code location

- `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py`

## Initialization inputs

launch args: `water_depth_m`、`air_height_m`、`underwater_hover_s`、`underwater_ascent_s`、`surface_exit_s`、guard parameters、rate。

## Runtime inputs

sim clock、PX4 status/local position、Gazebo odometry、prop diagnostics、air-water status。

## Internal state

captured x/y/z/yaw references、mission timer、latest odom/local position/status/diagnostics、surface exit guard state。

## Main transformation

OFFBOARD+ARMED 后启动 mission timer；生成 `z_ref_m` 与 `local_z_ref/local_vz_ref`；发布 PX4 offboard messages；用 diagnostics submersion 生成 domain labels。

## Outputs

`/fmu/in/offboard_control_mode`、`/fmu/in/trajectory_setpoint`、CSV mission fields。

## Units

`z_ref_m` m；`local_z_ref` PX4 local m；`local_vz_ref` m/s；timer s。

## Coordinate frame

`z_ref_m` 正值为水下深度、负值为空中高度；runner 转为 PX4 local z。

## Update frequency / callback timing

ROS2 timer 默认 50 Hz；依赖 bridged `/clock`。

## Logging availability

CSV records `z_ref_m`、`vz_ref_mps`、command、domain_state、event_label、notes。

## Current experiment variables influenced

z tracking、transition timing、surface exit, settling time, domain window for metrics。

## Difference from counterpart simulator

Stonefish mission state 在 C++ manager 内同步执行；Gazebo runner 通过 ROS2/PX4 topic 间接控制。

## Evidence

- `gazebo_chain_engineering.md`: GZ-B03..B06, GZ-E02
- `gazebo_code_evidence.md`: GZ-E-B07..B17, GZ-E-E03

## Unresolved questions

PX4 如何内部处理 `TrajectorySetpoint.velocity.z` 仍需 PX4 源码或运行时验证。
