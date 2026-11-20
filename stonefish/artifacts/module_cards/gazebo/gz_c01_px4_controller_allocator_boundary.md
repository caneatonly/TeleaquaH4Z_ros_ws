# Module ID: GZ-C01

## Name

PX4 控制器与 allocator 边界

## Role

描述当前本地证据能确认的 PX4 控制/分配入口，以及尚未闭合的内部链路。

## Code location

- `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z`
- `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`

## Initialization inputs

PX4 airframe params: `MC_*` attitude/rate params, `MPC_*` position params, `CA_*` allocator geometry, `SIM_GZ_EC_*` mapping。

## Runtime inputs

PX4 offboard mode and trajectory setpoint from runner; PX4 estimator state inside SITL。

## Internal state

TBD / 外部源码待查：PX4 position controller, attitude controller, rate controller, allocator, actuator outputs。

## Main transformation

本地可确认：position+yaw setpoint enters PX4；airframe params configure controllers and allocator；air motor outputs map to Gazebo `command/motor_speed` motorNumber 0..3。

## Outputs

Gazebo actuator command array consumed by `HybridAirPropellerModel`。

## Units

airframe motor speed max 1585 rad/s；PX4 internal normalized/thrust units TBD。

## Coordinate frame

PX4 local frame and allocator frame; SDF-to-PX4 conversion comments in airframe for UUV rotors。

## Update frequency / callback timing

TBD；PX4 internal control loop frequency not confirmed from local source。

## Logging availability

Runner logs PX4 status/ack and Gazebo plugin diagnostics, not PX4 internal attitude/rate setpoints。

## Current experiment variables influenced

motor command, RPM, thrust, z response, peak tilt, settling。

## Difference from counterpart simulator

Stonefish controller/mixer source is local and fully traced; PX4 internals remain a boundary.

## Evidence

- `gazebo_chain_engineering.md`: GZ-B07, GZ-D01, GZ-E03
- `gazebo_code_evidence.md`: GZ-E-B18..B21, GZ-E-D01, GZ-E-E04
- `unresolved_items.md`: A-TBD-007, B-TBD-005, D-TBD-006, E-TBD-006

## Unresolved questions

PX4 position/yaw setpoint to attitude/rate/actuator output requires PX4-Autopilot source or runtime uORB trace.
