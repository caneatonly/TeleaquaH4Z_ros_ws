# 模块卡片索引

当前版本：Phase F，基于 Phase A-E 的代码与配置证据整理。

## Stonefish

| 模块 ID | 文件 | 角色 |
|---|---|---|
| SF-P01 | `stonefish/sf_p01_parameters_and_scenario.md` | 参数、场景和运行入口 |
| SF-T01 | `stonefish/sf_t01_mission_and_domain_strategy.md` | z_ref、任务状态和域切换 |
| SF-C01 | `stonefish/sf_c01_controller_and_mixer.md` | Z/姿态控制器与混控 |
| SF-I01 | `stonefish/sf_i01_internal_command_interface.md` | 内部函数调用和命令接口 |
| SF-A01 | `stonefish/sf_a01_hybrid_propeller_actuator.md` | HybridPropellerManager 执行器 |
| SF-D01 | `stonefish/sf_d01_free_surface_and_rigid_body_dynamics.md` | 自由液面、水动力和刚体受力 |
| SF-S01 | `stonefish/sf_s01_state_logging_and_metrics.md` | 状态反馈、CSV 和指标 |

## Gazebo / PX4

| 模块 ID | 文件 | 角色 |
|---|---|---|
| GZ-P01 | `gazebo/gz_p01_launch_sdf_airframe_parameters.md` | 启动、SDF 和 PX4 airframe 参数 |
| GZ-T01 | `gazebo/gz_t01_runner_task_and_domain_strategy.md` | runner 任务状态、z_ref 和域标签 |
| GZ-C01 | `gazebo/gz_c01_px4_controller_allocator_boundary.md` | PX4 控制器/allocator 边界 |
| GZ-I01 | `gazebo/gz_i01_ros_bridge_and_plugin_interfaces.md` | ROS2 bridge、Gazebo topic 和插件接口 |
| GZ-A01 | `gazebo/gz_a01_hybrid_air_propeller_actuator.md` | HybridAirPropellerModel 执行器 |
| GZ-D01 | `gazebo/gz_d01_hydrodynamics_and_rigid_body_dynamics.md` | HybridHydrodynamics、约束和刚体动力学 |
| GZ-S01 | `gazebo/gz_s01_state_logging_and_metrics.md` | odometry、diagnostics、CSV 和指标 |

## 使用说明

- 每张卡片只记录当前本地代码/配置已经确认的链路。
- 无法从本地源码闭合的内容标为 `TBD / 待验证`，并同步到 `artifacts/evidence/unresolved_items.md`。
- 模块卡片不是替代工程链路文档，而是为后续结构图、参数追踪表和论文级框图提供可复用节点。
