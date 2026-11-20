# Gazebo File Inventory - Phase A

Scope: Teleh4z Z-axis cross-domain Gazebo/PX4 chain found under `/home/clj/teleaqua-resources` and mirrored ROS2 workspace `/home/clj/teleh4z-sim/ros2_ws`.

| 文件路径 | 类型 | 作用 | 是否关键 | 备注 |
|---|---|---|---|---|
| `/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh` | 启动脚本 | 一键启动容器、同步资源、构建插件/ROS2 package、启动 Gazebo/PX4 和 ROS2 runner | 是 | Phase A 确认的 Gazebo/PX4 主入口。 |
| `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py` | ROS2 launch | 启动 clock/odometry/prop diagnostics bridges 和 `z_axis_cross_domain_runner` | 是 | 参数入口和 ROS2 bridge 入口。 |
| `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | ROS2 node | 发布 PX4 offboard setpoint、air/water setpoint、arm/offboard commands，并写 CSV | 是 | Gazebo 侧任务层与日志层核心。 |
| `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/setup.py` | ROS2 package config | 注册 `z_axis_cross_domain_runner` console script | 是 | 证实 launch executable。 |
| `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | Gazebo model | 定义 Z-axis constrained Teleh4z model、sensors、air/water prop plugins、hydrodynamics plugin、odometry publisher | 是 | Gazebo model/actuator/dynamics 配置核心。 |
| `/home/clj/teleaqua-resources/worlds/playground.sdf` | Gazebo world | 定义 gravity、1 ms ODE physics、world plugins、graded buoyancy、水池视觉 | 是 | `start_zaxis_cross_domain.sh` 默认 `WORLD_NAME=playground`。 |
| `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z` | PX4 airframe | 定义 PX4 Gazebo actuator mappings、CA rotor geometry、controller parameters | 是 | `PX4_SYS_AUTOSTART=4026` 对应文件。 |
| `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | Gazebo plugin source | Hybrid air propeller model, subscribes motor speed and publishes diagnostics | 是 | Phase D 关键。Phase A 只确认路径。 |
| `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/build/libgz-sim-hybrid-air-propeller-model-system.so` | Gazebo plugin binary | SDF 中四个 air propeller plugin 的动态库 | 是 | 运行依赖。 |
| `/home/clj/teleaqua-resources/plugins/bidir_motor_model/BiDirectionalMotorModel.cpp` | Gazebo plugin source | 水下推进器 plugin source | 是 | Phase D 需要追踪。 |
| `/home/clj/teleaqua-resources/plugins/bidir_motor_model/build/libgz-sim-bidir-motor-model-system.so` | Gazebo plugin binary | SDF 中四个 water propeller plugin 的动态库 | 是 | 运行依赖。 |
| `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | Gazebo plugin source | Hybrid hydrodynamics source, includes transition diagnostics and buoyancy/drag/added mass | 是 | Phase C/E 关键。 |
| `/home/clj/teleaqua-resources/plugins/hydrodynamics/build/libhydrodynamics.so` | Gazebo plugin binary | SDF 中 `zyshine3_gz_plugins::HybridHydrodynamics` 动态库 | 是 | 运行依赖。 |
| `/home/clj/teleaqua-resources/plugins/hydrodynamics/README.md` | plugin docs | 解释 HybridHydrodynamics 参数、topic 和模型假设 | 有用 | 辅助证据，仍需以 cpp/sdf 为准。 |
| `/home/clj/teleaqua-resources/experiments/zaxis/src/` | 数据目录 | Gazebo/PX4 Z-axis CSV 输出目录 | 是 | 含 `teleh4z_z_axis_cross_domain_px4_*.csv`。 |
| `/home/clj/teleh4z-sim/ros2_ws/src/teleh4z_manager/` | ROS2 workspace copy | 容器/工作区内 teleh4z_manager package copy | 是 | 与 resources 目录内容相近；当前脚本会从 external 复制进容器。 |
| `/home/clj/stonefish_base/user/docs/20260710_teleh4z_gazebo_z_axis_cross_domain_window_report.md` | 工作报告 | 记录 Gazebo/PX4 链路、入口脚本、CSV 目录、任务阶段 | 是 | 作为历史运行证据，但仍以脚本/代码为准。 |

## Confirmed Gazebo/PX4 Commands

Primary host-side launcher:

```bash
cd /home/clj/teleaqua-resources
./start_zaxis_cross_domain.sh
```

The launcher creates and runs two container commands. If no graphical terminal is available, it prints manual equivalents:

```bash
docker exec -it teleh4z-sim env WORLD_NAME=playground MODEL_NAME=teleh4z_zaxis_0 MODEL_START_Z=-1.0 PX4_SYS_AUTOSTART=4026 PX4_SIM_MODEL=teleh4z_zaxis bash /tmp/teleh4z-zaxis-scripts/start-px4-zaxis.sh
docker exec -it teleh4z-sim env MODEL_NAME=teleh4z_zaxis_0 OUTPUT_CSV_PATH=/home/user/external/experiments/zaxis/src/teleh4z_z_axis_cross_domain_px4_<timestamp>.csv ... bash /tmp/teleh4z-zaxis-scripts/start-runner-zaxis.sh
```

The runner command inside the container resolves to:

```bash
ros2 launch teleh4z_manager z_axis_cross_domain.launch.py model_name:=teleh4z_zaxis_0 output_csv_path:=...
```

Evidence:

- `start_zaxis_cross_domain.sh` sets `PX4_SYS_AUTOSTART=4026`, `PX4_SIM_MODEL=teleh4z_zaxis`, `WORLD_NAME=playground`, and default CSV path under `/home/user/external/experiments/zaxis/src`.
- The script starts `simulation-gazebo`, PX4 SITL, and then `ros2 launch teleh4z_manager z_axis_cross_domain.launch.py`.
- `setup.py` registers `z_axis_cross_domain_runner = teleh4z_manager.z_axis_cross_domain_runner:main`.

## Phase A Observations

- The runner publishes PX4 offboard trajectory setpoints and does not directly publish Gazebo motor speeds.
- `model.sdf` connects PX4/Gazebo motor output topic `command/motor_speed` to four `HybridAirPropellerModel` instances.
- Gazebo physics dt is configured in `worlds/playground.sdf` as `max_step_size=0.001`.
- The Z-axis experiment model contains a world prismatic joint plus ball joint to constrain translation to Z while leaving attitude free.
