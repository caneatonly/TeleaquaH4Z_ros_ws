# Module ID: GZ-I01

## Name

ROS2 bridge、Gazebo topic 和插件接口

## Role

连接 Gazebo odometry/diagnostics 到 ROS2 runner，并连接 PX4 actuator output 到 Gazebo plugin command topic。

## Code location

- `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py`
- `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp`
- `/home/clj/teleaqua-resources/plugins/bidir_motor_model/BiDirectionalMotorModel.cpp`

## Initialization inputs

model name、bridge topic list、SDF command/diagnostic topic names。

## Runtime inputs

Gazebo `/clock`、`/model/<model>/odometry`、`/model/<model>/hybrid_air_propeller_i/state`、`/<model>/command/motor_speed`。

## Internal state

runner latest message caches；plugin `lastCmd_` and `hasCommand_`。

## Main transformation

ROS/Gazebo bridge exposes clock/odometry/diagnostics to runner; `HybridAirPropellerModel::OnActuators()` caches velocity array; diagnostics publishes `[cmd, omega, thrust, torque, sub, domain]`。

## Outputs

runner CSV input streams; plugin command cache; diagnostics topics。

## Units

motor command rad/s at plugin side; diagnostics thrust N, torque Nm, omega rad/s, submergence 0..1。

## Coordinate frame

odometry in Gazebo world Z-up when available；plugin force axis derived from `axisFrameLinkName=base_link`。

## Update frequency / callback timing

Bridge asynchronous；plugin command callback event-driven；plugin physics work in `PreUpdate()`。

## Logging availability

Runner logs diagnostics values; bridge latency not directly recorded。

## Current experiment variables influenced

RPM/thrust CSV timing, domain labels, peak tilt logging, startup arming readiness。

## Difference from counterpart simulator

Stonefish uses direct C++ calls and getters; Gazebo uses topic/bridge/plugin callback boundaries。

## Evidence

- `gazebo_chain_engineering.md`: GZ-B03, GZ-B08, GZ-B09, GZ-D03..D05
- `gazebo_code_evidence.md`: GZ-E-B08, GZ-E-B23..B25, GZ-E-D04..D10
- `unresolved_items.md`: B-TBD-007

## Unresolved questions

ROS bridge to runner diagnostics latency requires runtime timestamp/topic trace.
