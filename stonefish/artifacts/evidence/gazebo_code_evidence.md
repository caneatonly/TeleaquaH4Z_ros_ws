# Gazebo / PX4 代码证据

当前记录：Phase E，已补充姿态与 peak tilt 支路。

## 启动与配置

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-B01 | `/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh` | 24-53 | 默认容器、model、world、CSV、任务参数、PX4 airframe/model。 |
| GZ-E-B02 | `/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh` | 119-145 | 同步 external resources，构建插件和 ROS2 package。 |
| GZ-E-B03 | `/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh` | 193-221 | 启动 Gazebo world 和 PX4 SITL。 |
| GZ-E-B04 | `/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh` | 276-299 | 容器内执行 `ros2 launch teleh4z_manager z_axis_cross_domain.launch.py`。 |
| GZ-E-B05 | `/home/clj/teleaqua-resources/worlds/playground.sdf` | 5-10 | gravity 和 ODE 1 ms physics。 |
| GZ-E-B06 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 8-48 | Z-axis slider + ball joint 约束结构。 |

## ROS2 runner 与 bridge

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-B07 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py` | 9-128 | launch 参数声明。 |
| GZ-E-B08 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py` | 157-189 | bridge `/clock`、odometry、四个 prop diagnostics。 |
| GZ-E-B09 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py` | 191-241 | 启动 `z_axis_cross_domain_runner` 并传参。 |
| GZ-E-B10 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 191-209 | PX4 input publishers。 |
| GZ-E-B11 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 211-254 | clock、odometry、PX4 status/local position、prop diagnostics subscriptions。 |
| GZ-E-B12 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 277 | 50 Hz timer。 |

## z_ref 生成与发布

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-B13 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 328-411 | `_tick()` 主循环，OFFBOARD+ARMED 后启动 mission timer，生成并发布 setpoint。 |
| GZ-E-B14 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 713-773 | `_local_z_reference()` 生成 `z_ref_m`、`local_z_ref`、`local_vz_ref` 和 command label。 |
| GZ-E-B15 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 845-849 | `z_ref_m` 转 PX4 local z。 |
| GZ-E-B16 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 476-509 | 发布 OffboardControlMode 与 TrajectorySetpoint。 |
| GZ-E-B17 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 653-686 | 请求 OFFBOARD 和 ARM 的 VehicleCommand。 |

## PX4 airframe 与 Gazebo actuator

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-B18 | `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z` | 55-60 | 自定义 control allocator，8 rotors，4 air + 4 UUV。 |
| GZ-E-B19 | `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z` | 65-145 | rotor geometry / axes / thrust coefficients。 |
| GZ-E-B20 | `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z` | 150-193 | attitude/rate/position/UUV controller 参数。 |
| GZ-E-B21 | `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z` | 199-216 | air motor Gazebo mapping 到 `command/motor_speed` motorNumber 0..3。 |
| GZ-E-B22 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 872-990 | 四个 HybridAirPropellerModel 插件配置。 |
| GZ-E-B23 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 155-171 | 订阅 command topic，发布 diagnostics。 |
| GZ-E-B24 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 180-260 | PreUpdate 中从 command 生成 omega、submergence、thrust/torque，并 AddWorldWrench。 |
| GZ-E-B25 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 313-327 | diagnostics 数据顺序：`cmd, omega, thrust, torque, submergence, domain_code`。 |

## 反馈与日志

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-B26 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 1170-1178 | PosePublisher 和 OdometryPublisher。 |
| GZ-E-B27 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 256-275 | CSV header。 |
| GZ-E-B28 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 851-980 | CSV row，写入 odometry、prop diagnostics、`z_ref_m`、`vz_ref_mps`。 |

## 当前剩余边界

- PX4 内部 position controller、attitude controller、allocator 的源码链路尚未展开。
- `command/motor_speed` 在 Gazebo 插件侧已确认为 rad/s 角速度参考；PX4 内部 actuator 输出生成细节仍需 PX4 源码或运行时 topic 验证。
- `HybridAirPropellerModel` 内部 diagnostics 与 wrench 同 `PreUpdate()`；ROS2 runner、PX4 controller、Gazebo physics、bridge 的跨进程 tick 同步关系仍需运行时验证。

## Phase C：静态自由液面 sweep

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-C01 | `/home/clj/teleaqua-resources/start_static_free_surface_sweep.sh` | 4-19 | 默认容器/model/world/gui，并在容器中构建 hydrodynamics plugin。 |
| GZ-E-C02 | `/home/clj/teleaqua-resources/start_static_free_surface_sweep.sh` | 21-63 | 设置 Gazebo resource/plugin path，启动 server-only Gazebo，spawn static deployed 模型并运行 Python sweep。 |
| GZ-E-C03 | `/home/clj/teleaqua-resources/experiments/static_free_surface/run_static_sweep.py` | 37-60 | 静态 sweep CLI 默认参数和输出路径。 |
| GZ-E-C04 | `/home/clj/teleaqua-resources/experiments/static_free_surface/run_static_sweep.py` | 85-142 | 订阅 `/model/<model>/hydrodynamics_state` 并解析 Float_V 数据。 |
| GZ-E-C05 | `/home/clj/teleaqua-resources/experiments/static_free_surface/run_static_sweep.py` | 144-175 | 通过 `/world/<world>/set_pose` 设置模型位姿。 |
| GZ-E-C06 | `/home/clj/teleaqua-resources/experiments/static_free_surface/run_static_sweep.py` | 178-228 | 遍历 pitch/z，等待 settle，匹配 diagnostics，写 CSV。 |
| GZ-E-C07 | `/home/clj/teleaqua-resources/experiments/static_free_surface/prepare_static_model.py` | 11-15 | 定义目标总质量、满浸没浮力和机臂质量。 |
| GZ-E-C08 | `/home/clj/teleaqua-resources/experiments/static_free_surface/prepare_static_model.py` | 23-107 | 生成 static deployed SDF：固定机臂、移除 Z 轴约束/控制器、重写 mass/buoyancy。 |
| GZ-E-C09 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis_static_deployed/model.sdf` | 3-4 | 模型为 `teleh4z_zaxis_static_deployed` 且 `<static>true</static>`。 |
| GZ-E-C10 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis_static_deployed/model.sdf` | 334-390 | 左右机臂固定展开。 |
| GZ-E-C11 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis_static_deployed/model.sdf` | 769-887 | 四个 air propeller plugin 和 per-prop sample points。 |
| GZ-E-C12 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis_static_deployed/model.sdf` | 996-1062 | HydrodynamicsPlugin 配置：base link、transition band、满浮力、sample points、prop link lists、added mass/drag 参数。 |
| GZ-E-C13 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 265-310 | 读取 hydrodynamics SDF 参数，包括 `surface_z`、`transition_band`、density、`enable_buoyancy`、`buoyancy_force_N`。 |
| GZ-E-C14 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 390-433 | 读取 body sample points、water thruster links、air prop links。 |
| GZ-E-C15 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 577-617 | 每步计算 hull ratio、water/air prop ratios，并在 medium cutoff 时仍发布 hydrodynamics state。 |
| GZ-E-C16 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 715-733 | 计算 `buoyancyZ = buoyancy_force_N * hullRatio`，发布状态并向 base link 施加 wrench。 |
| GZ-E-C17 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 792-839 | sample-point submergence 和 link-origin submergence 计算。 |
| GZ-E-C18 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 878-932 | CB Z 为浸没 sample points 加权平均；Float_V 输出字段顺序。 |

## Phase C 已收敛与剩余边界

- 静态 SDF 已由当前 `prepare_static_model.py` 重新生成并与现有文件字节级一致，SHA256 为 `e8f42e923ab6bd07c3d34de26814b5e5764407bddeec0dffc4f247ae843f6311`。
- `set_pose` 后读取的 diagnostics 与 Gazebo physics tick 的精确同步关系仍需运行时验证。
- sample-point 近似与 Stonefish 网格体积积分之间的误差已有 matched static sweep 表格量化；pitch 0 deg 时 transition width 分别为 Gazebo `0.202000 m`、Stonefish `0.129911 m`。

## Phase D：执行器和 RPM 支路

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-D01 | `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z` | 6, 26, 199-216 | PX4 airframe 开启 Gazebo actuator 输出，并将 air motor 1..4 映射到 `command/motor_speed`；最大值 `1585` 对应约 `15140 RPM`。 |
| GZ-E-D02 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 872-990 | 四个 `HybridAirPropellerModel` 配置：`normalizedCommand=false`、`bidirectional=true`、`maxRotVelocity=1585`、air/water 系数、sample points。 |
| GZ-E-D03 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 55-93 | 插件读取 SDF 参数，包括 command topic、diagnostic topic、motor number、time constants、max velocity、motor/moment constants、transition band。 |
| GZ-E-D04 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 155-178 | 插件订阅 `command/motor_speed` 并发布 diagnostics topic。 |
| GZ-E-D05 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 264-279 | `CommandToOmega()` 在 `normalizedCommand=false` 时将 raw command 直接 clamp 为 rad/s `omegaRef`。 |
| GZ-E-D06 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 180-215 | `PreUpdate()` 读取 raw command，按 up/down time constant 滤波得到 `omega`，并设置 joint velocity。 |
| GZ-E-D07 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 217-244 | 用 sample-point submergence 和 `omega^2` 计算 air/water thrust、torque，并按 filtered submergence 线性混合。 |
| GZ-E-D08 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 282-310, 328-368 | sample-point submergence、domain code 和插件默认参数。 |
| GZ-E-D09 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 249-260, 313-327 | 同一 `PreUpdate()` 中 `AddWorldWrench()` 后发布 `[cmd, omega, thrust, torque, submergence, domain_code]` diagnostics。 |
| GZ-E-D10 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 248-275, 887-980 | runner 订阅 prop diagnostics，CSV 将 diagnostics `omega` 转为 `RPM = omega * 30 / pi`，并记录 cmd/omega/domain code。 |
| GZ-E-D11 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 992-1085 | 水下推进器插件监听 `/teleh4z_manual/servo_0..3`。 |
| GZ-E-D12 | `/home/clj/teleaqua-resources/plugins/bidir_motor_model/BiDirectionalMotorModel.cpp` | 137-179 | 水推插件订阅 servo topic；没有 command 时 `PreUpdate()` return，不施加 wrench。 |
| GZ-E-D13 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py` | 157-189 | 当前 z-axis launch 只 bridge clock、odometry 和四个 air prop diagnostics，不 bridge manual servo topics。 |

## Phase D 已收敛与剩余边界

- Gazebo 插件侧 `command/motor_speed` raw command 已确认为 rad/s 角速度参考；CSV RPM 来自 diagnostics 中的滤波后 `omega`。
- 当前 Z-axis 主链不通过水下推进器插件施加力；水推支路因没有 manual servo command 保持未激活。
- PX4 内部从 offboard position setpoint 到 air motor actuator output 的源码链路仍未在宿主机闭合，需要 PX4-Autopilot 源码或运行时 uORB/topic trace。

## Phase E：姿态与 peak tilt 支路

| 编号 | 文件 | 行号 | 证据摘要 |
|---|---|---:|---|
| GZ-E-E01 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 8-48 | Z-axis slider 约束平移，ball joint 保留 `base_link` 姿态自由度。 |
| GZ-E-E02 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 50-80 | `base_link` gravity、angular velocity decay、mass 和 inertia。 |
| GZ-E-E03 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 445-453, 476-509 | runner 捕获 yaw0，发布 position+yaw TrajectorySetpoint；`OffboardControlMode.attitude/body_rate/direct_actuator=False`。 |
| GZ-E-E04 | `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z` | 55-103, 150-185 | PX4 allocator air motor 几何、姿态/速率参数、position tilt/acceleration 参数。 |
| GZ-E-E05 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 408-465, 468-655 | 左右机臂与四个 air prop link/joint 的力臂配置。 |
| GZ-E-E06 | `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp` | 249-260 | air prop plugin 基于 `base_link` 旋转 thrust axis，并对 prop link 施加 world wrench。 |
| GZ-E-E07 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 565-637, 684-733 | hydrodynamics plugin 由 local 速度/角速度生成 damping、added-mass force/torque，并施加 world wrench；buoyancy 只作为 world force 加入。 |
| GZ-E-E08 | `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp` | 878-932 | `center_of_buoyancy_z` 仅进入 hydrodynamics_state diagnostics；未看到用于生成 buoyancy torque。 |
| GZ-E-E09 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 840-870 | arm joint trajectory controller 配置 `initial_position=1.57079632679`，joint state publisher 发布左右机臂关节。 |
| GZ-E-E10 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py` | 157-241 | 当前 z-axis launch bridge/runner 不包含 `/arm_trajectory` 或 `mode_manager`。 |
| GZ-E-E11 | `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf` | 1176-1178 | Gazebo OdometryPublisher 输出模型 odometry。 |
| GZ-E-E12 | `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py` | 851-870, 929-942, 1024-1037 | runner 优先用 Gazebo odometry quaternion 转 Euler 写 roll/pitch/yaw；fallback 时 roll/pitch 为空。 |
| GZ-E-E13 | `scripts/plot_z_axis_cross_domain_compare.py` | 453-468, 1048-1082 | 后处理在 transition rows 中计算 `peak_tilt_deg=max(abs(roll),abs(pitch))` 并写入 trial metrics 表。 |

## Phase E 已收敛与剩余边界

- Gazebo/PX4 runner 不直接发布 roll/pitch 或 body-rate 命令；roll/pitch 由 PX4 内部控制器和 Gazebo 物理响应共同产生。
- Gazebo 当前 hydrodynamics plugin 未看到 CB 偏心浮力矩，这与 Stonefish 明确施加 buoyancy torque 的实现不同。
- arm joints 配置为初始展开，但当前 launch 未桥接 arm trajectory；实际 runtime joint state 需要运行时验证。
