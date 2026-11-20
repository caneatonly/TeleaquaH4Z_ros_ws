# Module ID: GZ-A01

## Name

Gazebo HybridAirPropellerModel 执行器

## Role

将 Gazebo/PX4 motor speed command 转为滤波 omega、air/water thrust、torque、submergence diagnostics 和 prop link wrench。

## Code location

- `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
- `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp`

## Initialization inputs

SDF: joint/link names、motorNumber、normalizedCommand、time constants、maxRotVelocity、motor/moment constants、surface_z、transition_band、sample points。

## Runtime inputs

Gazebo actuator velocity array, dt, prop link pose, base link pose。

## Internal state

`lastCmd_`、`filteredOmega_`、`filteredSubmergence_`、command mutex state。

## Main transformation

raw command to omegaRef; exponential low-pass to omega; sample-point submergence; `omega^2` thrust/torque; linear air/water blending; `AddWorldWrench()`; diagnostics publish。

## Outputs

world force/torque on prop link；diagnostics `[cmd, omega, thrust, torque, submergence, domain_code]`。

## Units

raw command and omega rad/s；RPM in runner via `omega*30/pi`；thrust N；torque Nm。

## Coordinate frame

force/torque axis is `axisFramePose.Rot().RotateVector(thrustAxis)` with `axisFrameLinkName=base_link`。

## Update frequency / callback timing

Gazebo `PreUpdate()` each physics step if command exists。

## Logging availability

Diagnostics bridged to runner CSV; plugin internal `omegaRef` not separately logged。

## Current experiment variables influenced

RPM, thrust impulse, transition response, peak tilt via asymmetric prop forces。

## Difference from counterpart simulator

Stonefish uses dual water/air actuator objects and mesh-area/effective-density mixing; Gazebo uses fixed sample points and linear coefficient blending。

## Evidence

- `gazebo_chain_engineering.md`: GZ-B08, Phase D, GZ-E04
- `gazebo_code_evidence.md`: GZ-E-B22..B25, GZ-E-D02..D10, GZ-E-E05..E06
- `unresolved_items.md`: B-TBD-004, D-TBD-004

## Unresolved questions

PX4-side command generation before plugin remains outside this module and unresolved in GZ-C01。
