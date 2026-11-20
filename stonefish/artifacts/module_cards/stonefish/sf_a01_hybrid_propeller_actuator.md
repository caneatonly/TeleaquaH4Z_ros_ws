# Module ID: SF-A01

## Name

Stonefish HybridPropellerManager 执行器

## Role

将归一化 setpoint 转成 water/air 两套执行器内部 omega、thrust、torque，并按跨介质状态混合后施加力和力矩。

## Code location

- `Library/include/actuators/HybridPropellerManager.h`
- `Library/src/actuators/HybridPropellerManager.cpp`
- `Library/src/actuators/Thruster.cpp`
- `Library/src/actuators/Propeller.cpp`
- `Library/include/actuators/ActuatorDynamics.h`

## Initialization inputs

propeller mesh、diameter、air thrust/torque coefficient、`maxRPMAir`、water `FirstOrder` rotor dynamics、water `FDThrust`、`maxSetpointWater`、handedness。

## Runtime inputs

setpoint、dt、Ocean depth、Atmosphere density、propeller transform、mesh triangles。

## Internal state

`setpoint_`、`submergedRatioRaw_`、`submergedRatioFiltered_`、`rho_eff_`、`effectiveRatio_`、`thrust_`、`torque_`、`omega_`。

## Main transformation

water branch: normalized setpoint to desired omega via `maxSetpointWater` and `FirstOrder` dynamics; air branch: normalized setpoint to `omegaLim(maxRPM)` and propeller update; hybrid manager computes mesh-area submergence and mixes water/air thrust/torque/omega.

## Outputs

per-prop force, offset torque, reaction torque, getter values for CSV.

## Units

setpoint dimensionless；omega rad/s；RPM from CSV conversion；thrust N；torque Nm；density kg/m^3。

## Coordinate frame

force applied along propeller local X axis after attached transform; reaction torque along same local axis.

## Update frequency / callback timing

Stonefish actuator update in physics tick, before hydrodynamics and before `SimulationStepCompleted()`.

## Logging availability

CSV records thrust/RPM/rho/eff/raw/water/air thrust; torque is not in CSV.

## Current experiment variables influenced

RPM magnitude, T_sum, thrust impulse, transition force discontinuity, peak tilt via asymmetric thrust.

## Difference from counterpart simulator

Gazebo air propeller plugin uses raw rad/s command, `omega^2` thrust law, fixed sample-point submergence and linear air/water coefficient blending.

## Evidence

- `stonefish_chain_engineering.md`: SF-B09, Phase D, SF-E05
- `stonefish_code_evidence.md`: SF-E-B13..B16, SF-E-D05..D15, SF-E-E08
- `unresolved_items.md`: D-TBD-001..D-TBD-003, D-TBD-007

## Unresolved questions

`rho_eff_` participates in hybrid mixing, but current source did not show it being written back to bottom-level water `FDThrust` density.
