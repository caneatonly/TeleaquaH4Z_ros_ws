# Module ID: SF-D01

## Name

Stonefish 自由液面、水动力和刚体动力学

## Role

计算 mesh 与自由液面的交互、浸没体积、CB、浮力/阻力/力矩，并将执行器和水动力外力矩推进到 Bullet/Featherstone 刚体响应。

## Code location

- `Library/src/entities/SolidEntity.cpp`
- `Library/src/entities/forcefields/Ocean.cpp`
- `Library/src/core/SimulationManager.cpp`
- `Tests/Teleh4zStaticFreeSurfaceTest/*`

## Initialization inputs

Ocean/Atmosphere、gravity、body/arm meshes、hydrodynamics settings、material density、static sweep config。

## Runtime inputs

body pose、CG transform、mesh vertices、Ocean depth、linear/angular velocity、current。

## Internal state

`Vsub`、`P_CBsub`、`Fb/Tb`、`Fdq/Tdq`、`Fdf/Tdf`、`Swet`。

## Main transformation

跨自由液面时按三角面裁剪和体积积分计算 `Vsub` 与 CB；全浸没时使用 body volume/CB；浮力矩由 `(CB-CG)xFb` 产生；`ApplyHydrodynamicForces()` 施加 force/torque。

## Outputs

刚体 hydrodynamic force/torque；static sweep CSV 的 volume/buoyancy/CB/net force；主链 CSV 的 buoyancy force 和 Swet。

## Units

volume m^3；force N；torque Nm；surface m^2；z m。

## Coordinate frame

Stonefish internal/world transform；static sweep 输出 ENU `z_m` 但内部 pose 使用 `-z_m`。

## Update frequency / callback timing

hydrodynamics 在 physics tick 中 actuator update 之后、post-tick `SimulationStepCompleted()` 之前计算。

## Logging availability

主链 CSV 记录 buoyancy force 和 Swet，不记录 hydrodynamic torque；static sweep CSV 记录 CB、volume、force。

## Current experiment variables influenced

transition width、equilibrium z、peak tilt、buoyancy torque、net vertical force。

## Difference from counterpart simulator

Gazebo static/hydrodynamics 使用 sample-point submergence 和 `buoyancy_force_N * hullRatio`；当前 Gazebo hydrodynamics plugin 未看到 CB 偏心浮力矩。

## Evidence

- `stonefish_chain_engineering.md`: Phase C, SF-E05
- `stonefish_code_evidence.md`: SF-E-C09..C11, SF-E-E09
- `unresolved_items.md`: C-TBD-001..C-TBD-006, E-TBD-003

## Unresolved questions

主链运行时 hydrodynamic torque 未直接写 CSV；若要量化 peak tilt 归因，Phase G 需要 diagnostic-only torque 日志。
