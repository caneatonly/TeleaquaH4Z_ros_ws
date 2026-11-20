# Module ID: GZ-D01

## Name

Gazebo HybridHydrodynamics、约束和刚体动力学

## Role

提供 Z-axis guide/attitude freedom、sample-point submergence、buoyancy、hydrodynamic damping、added mass and torque contributions。

## Code location

- `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
- `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp`

## Initialization inputs

SDF joints, base mass/inertia, hydrodynamics sample points, `buoyancy_force_N`, transition band, added mass/damping coefficients。

## Runtime inputs

base link pose, world linear/angular velocity, current, physics dt。

## Internal state

filtered relative velocity/acceleration, limited acceleration, medium scale, hull/prop submergence ratios。

## Main transformation

Z-axis prismatic joint constrains translation; ball joint leaves attitude free; hydrodynamics plugin computes hull ratio, damping wrench, added-mass force/torque, buoyancy Z force, and publishes hydrodynamics state。

## Outputs

world force/torque on `base_link`; hydrodynamics diagnostics。

## Units

force N；torque Nm；submergence 0..1；z m；angular rates rad/s。

## Coordinate frame

Gazebo world Z-up；hydrodynamics computes local state via inverse pose rotation, then transforms force/torque to world。

## Update frequency / callback timing

Gazebo physics `PreUpdate()` per step。

## Logging availability

hydrodynamics state exists but z-axis runner does not bridge it in main trial; static sweep runner uses it。

## Current experiment variables influenced

transition width, z response, peak tilt, buoyancy force, drag, CB diagnostics。

## Difference from counterpart simulator

Stonefish mesh volume integration produces CB and buoyancy torque; Gazebo hydrodynamics plugin currently adds buoyancy as vertical force only and records CB Z as diagnostics。

## Evidence

- `gazebo_chain_engineering.md`: GZ-B02, Phase C, GZ-E01, GZ-E04
- `gazebo_code_evidence.md`: GZ-E-B05..B06, GZ-E-C13..C18, GZ-E-E01..E02, GZ-E-E07..E08
- `unresolved_items.md`: A-TBD-005, E-TBD-004

## Unresolved questions

Main z-axis trial does not bridge hydrodynamics_state; runtime force/torque contribution needs Phase G diagnostics if quantitative attribution is required.
