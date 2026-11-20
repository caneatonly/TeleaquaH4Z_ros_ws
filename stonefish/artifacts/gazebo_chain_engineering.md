# Gazebo / PX4 工程级链路记录

当前版本：Phase E，已补充姿态与 peak tilt 支路。  
范围：`start_zaxis_cross_domain.sh` 主链、执行器/RPM 支路、姿态/peak tilt 支路与 `start_static_free_surface_sweep.sh` 静态自由液面 sweep 支路。

## 主链概览

```text
host launcher
→ container: Gazebo + PX4 SITL
→ ROS2 launch bridge + z_axis_cross_domain_runner
→ runner 生成 z_ref_m 和 PX4 local_z_ref
→ /fmu/in/trajectory_setpoint + /fmu/in/offboard_control_mode
→ PX4 position / attitude / allocator
→ Gazebo command/motor_speed
→ HybridAirPropellerModel
→ AddWorldWrench
→ Gazebo physics
→ /model/<model>/odometry + PX4 local_position
→ runner feedback and CSV
```

## 节点记录

### [GZ-B01] Host 启动入口

- 文件：`/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh`
- 类型：shell launcher
- 输入：
  - 环境变量：`MODEL_NAME`，`WORLD_NAME`，`OUTPUT_CSV_PATH`，`WATER_DEPTH_M`，`AIR_HEIGHT_M`，`PX4_SYS_AUTOSTART`，`PX4_SIM_MODEL` 等
- 变换：
  - 默认 `MODEL_NAME=teleh4z_zaxis_0`，`WORLD_NAME=playground`，`PX4_SYS_AUTOSTART=4026`，`PX4_SIM_MODEL=teleh4z_zaxis`；
  - 同步 external resources 到容器；
  - 编译 plugins 和 `teleh4z_manager`；
  - 生成两个容器内脚本：PX4/Gazebo 侧和 ROS2 runner 侧；
  - 启动两个终端。
- 输出：
  - Gazebo/PX4 进程；
  - ROS2 runner 进程；
  - CSV 输出路径。
- 调用时机：
  - host 上手动执行一次。
- 证据：
  - `start_zaxis_cross_domain.sh:24-53` 默认参数；
  - `start_zaxis_cross_domain.sh:119-145` 同步/构建；
  - `start_zaxis_cross_domain.sh:163-224` 生成 PX4/Gazebo 脚本；
  - `start_zaxis_cross_domain.sh:226-300` 生成 runner 脚本；
  - `start_zaxis_cross_domain.sh:324-328` 打印控制链路与输出路径。
- 未解决问题：
  - 运行时实际容器内源码版本仍需通过容器检查或运行日志确认。

### [GZ-B02] Gazebo world 与模型物理入口

- 文件：
  - `/home/clj/teleaqua-resources/worlds/playground.sdf`
  - `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
- 输入：
  - `WORLD_NAME=playground`
  - `PX4_GZ_MODEL_POSE="0,0,$MODEL_START_Z,0,0,0"`
- 变换：
  - world 设置 gravity 和 ODE physics；
  - model 通过 world prismatic joint 约束 x/y，只允许 carriage 沿 world Z 平移；
  - ball joint 连接 `base_link`，保留姿态自由度；
  - model 定义 IMU、气压、磁力计、navsat、pose/odometry publisher。
- 输出：
  - Gazebo 物理状态；
  - `/model/<model>/odometry`。
- 调用时机：
  - Gazebo 启动和每个 physics step。
- 证据：
  - `playground.sdf:5-10` gravity 和 1 ms physics；
  - `model.sdf:8-48` Z-axis guide；
  - `model.sdf:58-80` base inertial；
  - `model.sdf:1170-1178` pose / odometry publisher。
- 已解决问题：
  - world-level `gz-sim-buoyancy-system` 的 `<enable>` 列表没有 `teleh4z_zaxis_0`；默认 Z-axis 模型不在该 world-level buoyancy 白名单内。

### [GZ-B03] ROS2 launch bridge 与 runner 注入

- 文件：`/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py`
- 输入：
  - launch args: `model_name`，`output_csv_path`，`water_depth_m`，`air_height_m`，`underwater_hover_s`，`underwater_ascent_s`，`surface_exit_s` 等
- 变换：
  - bridge `/clock`；
  - bridge `/model/<model>/odometry`；
  - bridge 四个 hybrid air propeller diagnostic topics；
  - 启动 `z_axis_cross_domain_runner` 并传入任务参数。
- 输出：
  - ROS2 topic: `/clock`，`/model/<model>/odometry`，`/model/<model>/hybrid_air_propeller_i/state`
  - runner node。
- 调用时机：
  - `ros2 launch ...` 启动时。
- 证据：
  - `z_axis_cross_domain.launch.py:9-128` launch 参数；
  - `z_axis_cross_domain.launch.py:157-189` bridge；
  - `z_axis_cross_domain.launch.py:191-241` runner；
  - `z_axis_cross_domain.launch.py:244-271` LaunchDescription。
- 未解决问题：
  - QoS 与 bridge 延迟未测量。

### [GZ-B04] runner 参数、topic 与反馈订阅

- 文件：`/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- 类/函数：`TeleH4ZZAxisCrossDomainRunner.__init__`
- 输入：
  - launch 参数；
  - PX4 out topics；
  - Gazebo odometry 和 propeller diagnostics。
- 变换：
  - 声明并读取任务参数；
  - 创建 PX4 publishers：
    - `/fmu/in/offboard_control_mode`
    - `/fmu/in/trajectory_setpoint`
    - `/fmu/in/vehicle_command`
    - `/fmu/in/vehicle_air_water_status_setpoint`
    - `/fmu/in/config_overrides`
  - 订阅 `/clock`、Gazebo odometry、PX4 local position/status/health/air-water status/command ack、prop diagnostics。
- 输出：
  - runner 内部 `_latest_odom`，`_latest_local_position`，`_prop_diag` 等缓存；
  - 50 Hz timer。
- 调用时机：
  - node 初始化一次；timer 默认 `rate_hz=50`。
- 证据：
  - `z_axis_cross_domain_runner.py:33-63` 参数声明；
  - `z_axis_cross_domain_runner.py:65-134` 参数读取；
  - `z_axis_cross_domain_runner.py:191-209` publishers；
  - `z_axis_cross_domain_runner.py:211-254` subscriptions；
  - `z_axis_cross_domain_runner.py:277` timer。
- 未解决问题：
  - PX4 local position 与 Gazebo odometry 的坐标对齐需要 Phase G 运行时验证。

### [GZ-B05] runner mission 生成 z_ref_m

- 文件：`/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- 类/函数：`_tick`，`_local_z_reference`
- 输入：
  - simulation clock；
  - `_latest_local_position`；
  - `_latest_odom`；
  - mission 参数：`water_depth_m`，`air_height_m`，`underwater_hover_s`，`underwater_ascent_s`，`underwater_ascent_target_z_m`，`surface_exit_s`
- 变换：
  - 只有 PX4 `OFFBOARD+ARMED` 后才启动 mission timer；
  - `S0_UNDERWATER_HOVER`: 捕获实际初始深度作为 `z_ref_m`；
  - `S1_UNDERWATER_ASCENT`: 从 measured ascent start 插值到 `underwater_ascent_target_z_m`；
  - `S2_SURFACE_EXIT`: 插值到 `-air_height_m`；
  - `S5_AIR_HOVER`: 保持 `-air_height_m`；
  - 将 `z_ref_m` 转为 PX4 local z setpoint。
- 输出：
  - `z_ref_m` [m]：正数表示水下深度，负数表示水面以上高度；
  - `local_z_ref` [PX4 local frame]；
  - `local_vz_ref` [m/s]；
  - `command_label`。
- 调用时机：
  - runner timer 每 tick。
- 证据：
  - `z_axis_cross_domain_runner.py:328-411` timer 主循环；
  - `z_axis_cross_domain_runner.py:390-407` OFFBOARD+ARMED 后 mission timer；
  - `z_axis_cross_domain_runner.py:713-773` mission z reference；
  - `z_axis_cross_domain_runner.py:775-802` measured ascent start；
  - `z_axis_cross_domain_runner.py:845-849` `z_ref_m` 到 local z 的转换。
- 未解决问题：
  - `z_ref_m` 的正负约定与 Stonefish `commandedTargetAlt_` 的 z-up 坐标需要在比较文档中显式转换。

### [GZ-B06] Offboard setpoint 发布

- 文件：`/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- 类/函数：`_publish_offboard_control`，`_publish_offboard_mode`，`_publish_trajectory`
- 输入：
  - `local_z_ref`
  - `local_vz_ref`
  - captured x/y/yaw reference
- 变换：
  - 发布 `OffboardControlMode`，其中 `position=True`，其他控制通道 false；
  - 发布 `TrajectorySetpoint`，position 为 `[x0,y0,local_z_ref]`，velocity 为 `[NaN,NaN,local_vz_ref]`。
- 输出：
  - `/fmu/in/offboard_control_mode`
  - `/fmu/in/trajectory_setpoint`
- 调用时机：
  - runner timer 每 tick。
- 证据：
  - `z_axis_cross_domain_runner.py:476-484` offboard control；
  - `z_axis_cross_domain_runner.py:486-496` OffboardControlMode；
  - `z_axis_cross_domain_runner.py:498-509` TrajectorySetpoint。
- 未解决问题：
  - PX4 内部 position/velocity feed-forward 如何使用该 velocity z，Phase B 未展开到 PX4 源码。

### [GZ-B07] PX4 mode/arm 与控制器/allocator

- 文件：
  - `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
  - `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z`
- 输入：
  - `/fmu/in/vehicle_command`
  - `/fmu/in/trajectory_setpoint`
  - PX4 airframe 参数
- 变换：
  - runner 请求 AIR mode、OFFBOARD、ARM；
  - airframe 设置 `CA_AIRFRAME=9`，8 rotors，4 air motors + 4 UUV thrusters；
  - airframe 设置 multicopter attitude/rate/position 参数；
  - airframe 设置 Gazebo actuator bridge mapping。
- 输出：
  - PX4 actuator outputs；
  - Gazebo motor speed topic。
- 调用时机：
  - runner 定期请求 mode/arm；
  - PX4 内部控制循环，频率 TBD。
- 证据：
  - `z_axis_cross_domain_runner.py:511-518` air mode setpoint；
  - `z_axis_cross_domain_runner.py:653-686` OFFBOARD/ARM vehicle command；
  - `4026_gz_teleh4z:55-60` control allocator 基本配置；
  - `4026_gz_teleh4z:65-145` rotor geometry；
  - `4026_gz_teleh4z:150-193` attitude/rate/position/UUV 参数；
  - `4026_gz_teleh4z:199-216` air motor Gazebo mapping。
- 未解决问题：
  - PX4 内部 controller 源码未在 Phase B 进入；目前只确认配置入口和外部 setpoint/topic。

### [GZ-B08] Gazebo air propeller plugin 接收 motor speed

- 文件：
  - `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
  - `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp`
- 输入：
  - Gazebo `gz.msgs.Actuators` topic：`/<model>/command/motor_speed`
  - `motorNumber=0..3`
  - SDF: `maxRotVelocity=1585`，air/water motor constants，`surface_z=0`，`transition_band=0.08`
- 变换：
  - plugin 订阅 command topic；
  - `OnActuators()` 缓存 velocity array；
  - `PreUpdate()` 将 raw command 转为 `omegaRef`，按 time constant 滤波；
  - 计算 sample-point submergence；
  - air/water thrust 和 torque 按 filtered submergence 线性混合；
  - `AddWorldWrench()` 作用到 propeller link；
  - 发布 diagnostics `[cmd, omega, thrust, torque, submergence, domain_code]`。
- 输出：
  - per-prop wrench；
  - `/model/<model>/hybrid_air_propeller_i/state`。
- 调用时机：
  - Gazebo `PreUpdate`。
- 证据：
  - `model.sdf:872-990` 四个 hybrid air propeller 插件配置；
  - `HybridAirPropellerModel.cpp:55-93` 读取 SDF 参数；
  - `HybridAirPropellerModel.cpp:155-171` topic subscribe / diagnostics advertise；
  - `HybridAirPropellerModel.cpp:180-260` PreUpdate 主体；
  - `HybridAirPropellerModel.cpp:264-279` command to omega；
  - `HybridAirPropellerModel.cpp:282-310` submergence；
  - `HybridAirPropellerModel.cpp:313-327` diagnostics。
- 已解决问题：
  - Gazebo 插件侧 raw command 在 `normalizedCommand=false` 时直接作为 `omegaRef`，单位语义为 rad/s，并被 clamp 到 `maxRotVelocity=1585`。

### [GZ-B09] 状态反馈与 CSV

- 文件：`/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- 类/函数：`_write_log_row`
- 输入：
  - Gazebo odometry；
  - PX4 local position/status/air-water status；
  - prop diagnostics。
- 变换：
  - 优先使用 Gazebo odometry 写 `pos_x/y/z`，没有 odom 时用 PX4 local fallback；
  - 从 diagnostics 读取 `cmd`，`omega`，`thrust`，`torque`，`sub`，`domain_code`；
  - `RPM = omega * 30 / pi`；
  - `z_ref_m` 写入 CSV；
  - `control_source=px4_offboard_position_velocity_ff`。
- 输出：
  - Gazebo/PX4 CSV 行。
- 调用时机：
  - runner timer 每 tick；若 sim clock 未前进则避免重复写行。
- 证据：
  - `z_axis_cross_domain_runner.py:256-275` CSV header；
  - `z_axis_cross_domain_runner.py:422-432` 写日志节流；
  - `z_axis_cross_domain_runner.py:851-980` row 内容。
- 已解决问题 / 剩余边界：
  - 插件内部同一 `PreUpdate()` 中先 `AddWorldWrench()`，再发布 diagnostics，使用同一组 `rawCmd/omega/thrust/torque/submergence`；ROS bridge 到 runner 的跨进程延迟仍需运行时验证。

## Phase B 初步结论

- Gazebo/PX4 的 `z_ref` 主变量是 runner 内的 `z_ref_m`，再转换为 PX4 local z setpoint。
- runner 不直接控制 Gazebo motor speed；它发布 PX4 offboard setpoint，让 PX4 生成 actuator outputs。
- 空气旋翼插件已确认接收 `command/motor_speed` 并生成 per-prop thrust/torque；水下推进器插件监听 `/teleh4z_manual/servo_*`，当前 z-axis launch 未启动该 manual servo bridge，因此不参与当前 PX4 offboard 主链。
- Gazebo 链路存在异步边界：ROS2 runner 50 Hz、PX4 controller、Gazebo physics 1 ms、plugin `PreUpdate`，需要 Phase G 运行时验证时间对齐。

## Phase C 静态 Z Sweep 支路

```text
start_static_free_surface_sweep.sh
→ build hydrodynamics plugin
→ gz sim server-only playground.sdf
→ spawn teleh4z_zaxis_static_deployed
→ run_static_sweep.py 逐点 set_pose
→ HydrodynamicsPlugin::PreUpdate 计算 sample-point submergence 和 buoyancy
→ /model/<model>/hydrodynamics_state
→ static_sweep CSV
```

### [GZ-C01] Host 静态 sweep 入口

- 文件：`/home/clj/teleaqua-resources/start_static_free_surface_sweep.sh`
- 输入：`CONTAINER`，`MODEL_NAME`，`WORLD_NAME`，`GUI`，以及传给 runner 的 `SWEEP_ARGS`。
- 变换：启动容器；构建 `/home/user/external/plugins/hydrodynamics`；设置 `GZ_SIM_RESOURCE_PATH` 和 `GZ_SIM_SYSTEM_PLUGIN_PATH`；启动 Gazebo server-only；通过 `/world/<world>/create` spawn `teleh4z_zaxis_static_deployed`。
- 输出：Gazebo server、静态模型、Python sweep runner。
- 证据：`start_static_free_surface_sweep.sh:4-19`，`21-63`。
- 未解决问题：容器内 `/home/user/external` 是否与宿主机 `/home/clj/teleaqua-resources` 完全同步，需运行时确认。

### [GZ-C02] 静态 runner 参数、位姿设置与 CSV

- 文件：`/home/clj/teleaqua-resources/experiments/static_free_surface/run_static_sweep.py`
- 输入：默认 `z-start=-1.0`，`z-stop=1.0`，`z-step=0.01`，`pitch-deg=[0,10,-10]`，`settle-steps=20`，`settle-step-s=0.005`。
- 变换：对每个 z/pitch 调用 `/world/<world>/set_pose`；等待观测时间；从 `/model/<model>/hydrodynamics_state` 读取并匹配实际 z/pitch；写 CSV。
- 输出：`experiments/static_free_surface/output/teleh4z_static_sweep_*.csv`。
- 证据：`run_static_sweep.py:37-60`，`85-142`，`144-175`，`178-228`。
- 运行时边界：`set_pose` 后第一条匹配 diagnostics 与 Gazebo 同一物理步的严格关系仍需 topic 时间戳或 trace 验证。

### [GZ-C03] 静态 deployed 模型生成与质量/浮力匹配

- 文件：
  - `/home/clj/teleaqua-resources/experiments/static_free_surface/prepare_static_model.py`
  - `/home/clj/teleaqua-resources/models/teleh4z_zaxis_static_deployed/model.sdf`
- 输入：普通 `teleh4z_zaxis` 模型；目标总质量 `14.608978170 / 9.81 kg`；目标满浸没浮力 `15.377871758 N`。
- 变换：设置 `<static>true</static>`；移除 Z-axis carriage/slider/attitude joint；左右机臂固定为展开姿态；移除 joint trajectory controller；重写 link mass；写入 `buoyancy_force_N`。
- 输出：专用静态模型 `teleh4z_zaxis_static_deployed`。
- 证据：`prepare_static_model.py:11-15`，`23-67`，`68-107`；`model.sdf:3-4`，`334-390`，`996-1007`。
- 已解决问题：用当前 `prepare_static_model.py` 重新生成的 SDF 与现有 `model.sdf` 字节级一致，SHA256 为 `e8f42e923ab6bd07c3d34de26814b5e5764407bddeec0dffc4f247ae843f6311`。

### [GZ-C04] 静态模型中的推进器与水动力配置

- 文件：`/home/clj/teleaqua-resources/models/teleh4z_zaxis_static_deployed/model.sdf`
- 输入：四个 air prop link、四个 water thruster link、hydrodynamics sample points。
- 变换：air prop 插件仍存在并定义 per-prop sample points，但静态 runner 不发布 motor command；HydrodynamicsPlugin 读取 base link、surface/transition band、满浮力、sample points、water/air prop link lists。
- 输出：`hydrodynamics_state` 中 body ratio、四个 air prop ratio、buoyancy/drag/gravity/net/CB。
- 证据：`model.sdf:392-578`，`769-887`，`996-1062`。
- 已解决问题：水下推进器插件虽保留，但静态 runner 不发布 servo command；`BiDirectionalMotorModel` 在无 command 时直接 return，不施加 wrench。静态 CSV 使用 hydrodynamics plugin 输出的 air prop ratio。

### [GZ-C05] HydrodynamicsPlugin 浸没比例、浮力与 CB

- 文件：`/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp/.hpp`
- 输入：SDF `surface_z`，`transition_band`，`sample_point`，`buoyancy_force_N`，link world pose。
- 变换：`SampleSubmergence()` 在 transition band 内线性插值；`ComputeLinkSubmergence()` 对 base link sample points 取平均得到 hull ratio；空气螺旋桨 ratio 使用 link origin submergence；`buoyancyZ = buoyancy_force_N * hullRatio`；CB Z 是 sample points 的 submergence 加权平均。
- 输出：body ratio、prop ratios、buoyancy Z、drag Z、gravity Z、net force Z、center of buoyancy Z，并向 base link 施加 world wrench。
- 证据：`hydrodynamics.cpp:265-310`，`390-433`，`577-617`，`715-733`，`792-828`，`831-839`，`878-932`；声明位于 `hydrodynamics.hpp:58-79`。
- 已解决问题：
  - 这不是网格体积积分，而是离散采样近似；已有 matched static sweep 分析表量化了差异。例如 pitch 0 deg 时 transition width：Gazebo `0.202000 m`，Stonefish `0.129911 m`；equilibrium z：Gazebo `-0.098750 m`，Stonefish `-0.087591 m`。

## Phase C 初步结论

- Gazebo 静态 sweep 不经过 PX4，不发布 offboard setpoint，也不直接发布 motor speed。
- 静态模型是 `<static>true</static>` 且机臂固定展开；runner 通过 Gazebo `set_pose` 服务逐点扫描。
- Gazebo `submersion_ratio_body` 是 hydrodynamics sample points 的平均浸没比例，`buoyancy_z_N` 是该比例乘满浸没浮力。
- Gazebo `center_of_buoyancy_z` 是浸没 sample points 的加权世界 Z，不等价于 Stonefish 的网格体积 CB。
- 静态模型生成脚本与当前 SDF 已通过重新生成和 SHA256 比对确认一致。

## Phase D 执行器与 RPM 支路

```text
runner 发布 position offboard setpoint
→ PX4 position/attitude/allocator 生成 air motor actuator output
→ airframe SIM_GZ_EC_FUNC1..4 映射到 command/motor_speed motorNumber 0..3
→ HybridAirPropellerModel::OnActuators 缓存 raw command
→ CommandToOmega: raw command clamp 到 [0,1585] 或 [-1585,1585] rad/s
→ timeConstantUp/Down 低通得到 omega
→ omega^2 生成 air/water thrust 与 torque
→ sample-point submergence 线性混合
→ AddWorldWrench
→ diagnostics: cmd, omega, thrust, torque, submergence, domain_code
→ runner CSV: RPM = omega * 30 / pi
```

### [GZ-D01] PX4 到 Gazebo motor_speed 的边界

- 文件：`/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z`
- 输入：PX4 内部 air motor 输出。
- 变换：
  - `SIM_GZ_EN=1` 开启 Gazebo actuator 输出映射；
  - `SIM_GZ_EC_FUNC1..4=101..104` 将 4 个 air motor 映射到 Gazebo `command/motor_speed` 的 `motorNumber=0..3`；
  - `SIM_GZ_EC_MAX1..4=1585`，注释说明对应 `15140 RPM`。
- 输出：Gazebo `gz.msgs.Actuators.velocity[]`。
- 证据：`4026_gz_teleh4z:6`，`26`，`199-216`。
- 待验证边界：PX4 内部 controller/allocator 如何从 offboard setpoint 生成这些 actuator 输出，仍需 PX4 源码或运行时 uORB/topic trace。

### [GZ-D02] HybridAirPropellerModel SDF 参数

- 文件：`/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
- 输入：四个 air propeller plugin block。
- 变换：每个插件配置同一套动力参数：`normalizedCommand=false`，`bidirectional=true`，`timeConstantUp=0.015`，`timeConstantDown=0.03`，`maxRotVelocity=1585`，`motorConstantAir=1.64e-05`，`motorConstantWater=2.2e-05`，`momentConstantAir/Water=0.018`，`transition_band=0.08`，`submergenceFilterAlpha=0.95`，五个 sample points。
- 输出：四个 plugin 实例分别发布 `hybrid_air_propeller_0..3/state`。
- 证据：`model.sdf:872-990`。

### [GZ-D03] raw command 到 omega

- 文件：`/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp`
- 输入：`gz.msgs.Actuators.velocity[motorNumber]`。
- 变换：
  - `OnActuators()` 缓存 velocity array；
  - `CommandToOmega()` 在 `normalizedCommand=false` 时直接把 raw command clamp 到 `[-maxRotVelocity,maxRotVelocity]`，作为 `omegaRef`；
  - `PreUpdate()` 用 `timeConstantUp/Down` 的指数低通更新 `omega`；
  - `joint.SetVelocity()` 使用 `turnDirSign * omega`。
- 输出：滤波后的 `omega` [rad/s]。
- 调用时机：Gazebo `PreUpdate`。
- 证据：`HybridAirPropellerModel.cpp:155-178`，`180-215`，`264-279`。
- 已解决问题：插件侧 raw command 的物理语义是 rad/s 角速度参考。

### [GZ-D04] 推力、反扭矩与介质混合

- 文件：`/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp`
- 输入：`omega`，SDF motor/moment constants，sample points，surface/transition band。
- 变换：
  - 用五个 sample points 计算 `submergence`；
  - `filteredSubmergence = alpha * old + (1-alpha) * raw`；
  - `signedOmega2` 进入 air/water thrust：`motorConstantAir/Water * signedOmega2`；
  - 反扭矩：`-turnDirSign * momentConstantAir/Water * signedOmega2`；
  - thrust/torque 按 `filteredSubmergence` 线性混合，并夹到 `maxThrust/maxTorque`。
- 输出：per-prop `thrust`、`torque`、`filteredSubmergence`。
- 证据：`HybridAirPropellerModel.cpp:217-244`，`282-310`，`328-368`。
- 与 Stonefish 差异：Gazebo 使用固定 sample-point 与固定 air/water 系数线性混合；Stonefish 使用 propeller mesh 面积裁剪和 `effectiveRatio_`。

### [GZ-D05] 力/力矩施加与 diagnostics/RPM

- 文件：
  - `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp`
  - `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- 输入：`axisWorld`，`thrust`，`torque`，diagnostics。
- 变换：
  - plugin 在同一次 `PreUpdate()` 中先 `AddWorldWrench(axisWorld * thrust, axisWorld * torque)`，再发布 diagnostics；
  - diagnostics 数据顺序为 `[cmd, omega, thrust, torque, submergence, domain_code]`；
  - runner 订阅四个 diagnostics topic，CSV 中 `RPM = omega * 30 / pi`。
- 输出：Gazebo link wrench；CSV 的 `T1..T4`、`RPM1..RPM4`、`cmd1..cmd4`、`omega1..omega4`、`domain_code1..4`。
- 证据：`HybridAirPropellerModel.cpp:249-260`，`313-327`；`z_axis_cross_domain_runner.py:248-275`，`887-980`。
- 剩余边界：plugin 内部 wrench 与 diagnostics 同步已确认；ROS bridge 到 runner 的跨进程延迟仍需运行时验证。

### [GZ-D06] 水下推进器支路在当前 Z-axis 主链中不激活

- 文件：
  - `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
  - `/home/clj/teleaqua-resources/plugins/bidir_motor_model/BiDirectionalMotorModel.cpp`
  - `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py`
- 输入：水推插件监听 `/teleh4z_manual/servo_0..3`。
- 变换：当前 z-axis launch 只 bridge clock、odometry 和四个 air prop diagnostics；未 bridge manual servo topics；`BiDirectionalMotorModel::PreUpdate()` 在没有 command 时直接 return。
- 输出：当前 PX4 offboard Z-axis 主链中，水下推进器插件不施加 wrench。
- 证据：`model.sdf:992-1085`，`BiDirectionalMotorModel.cpp:137-179`，`z_axis_cross_domain.launch.py:157-189`。

## Phase D 初步结论

- Gazebo 插件侧 `cmd` 是角速度参考 rad/s，`omega` 是经过插件低通后的 rad/s；CSV RPM 来自 diagnostics 中的 `omega * 30 / pi`。
- Gazebo air propeller thrust/torque 由 `omega^2` 和固定 SDF 系数生成，介质切换由 sample-point submergence 线性混合。
- 当前 Z-axis 主链只通过 air propeller plugin 施加垂向推进力；SDF 内的 water thruster plugin 因无 manual servo command 不参与。
- PX4 内部从 offboard position setpoint 到 actuator output 的控制器/allocator 细节仍是外部源码或运行时验证边界。

## Phase E 姿态与 Peak Tilt 支路

```text
runner 捕获 x/y/z/yaw reference
→ OffboardControlMode(position=True, attitude=False)
→ TrajectorySetpoint(position + yaw)
→ PX4 position/attitude/rate/allocator
→ air motor actuator output
→ Gazebo air prop wrenches on four prop links
→ HybridHydrodynamics damping/added-mass torque + buoyancy force
→ z_axis_attitude_joint(ball) 允许 base_link 姿态自由响应
→ OdometryPublisher /model/<model>/odometry
→ runner quaternion_to_euler 写 roll/pitch/yaw
→ plot_z_axis_cross_domain_compare.py 计算 transition 内 peak_tilt_deg
```

### [GZ-E01] 姿态自由度与 Z-axis 约束

- 文件：`/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
- 输入：SDF model/joint 配置。
- 变换：
  - `z_axis_slider_joint` 是 world 到 carriage 的 prismatic joint，只允许 world Z 平移；
  - `z_axis_attitude_joint` 是 carriage 到 `base_link` 的 ball joint，保留 base attitude 自由度；
  - `base_link` 设置 angular velocity decay `0.01`，并定义质量/惯量。
- 输出：模型质心位置受 Z-axis guide 约束，但 roll/pitch/yaw 可由外力矩驱动。
- 证据：`model.sdf:8-48`，`50-80`。

### [GZ-E02] runner 不直接发布姿态命令

- 文件：`/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
- 输入：PX4 local position heading 与任务 `local_z_ref/local_vz_ref`。
- 变换：
  - runner 捕获 `_yaw0`；
  - `OffboardControlMode.position=True`，`attitude=False`，`body_rate=False`，`direct_actuator=False`；
  - `TrajectorySetpoint` 发布 position `[x0,y0,local_z_ref]`、velocity z feed-forward 和 yaw，`yawspeed=NaN`。
- 输出：PX4 position/yaw setpoint；roll/pitch setpoint 由 PX4 内部 position/attitude controller 生成。
- 证据：`z_axis_cross_domain_runner.py:445-453`，`476-509`。
- 待验证边界：PX4 内部 position-to-attitude 和 rate controller 源码当前未在宿主机仓库中闭合。

### [GZ-E03] PX4 姿态/速率参数与 allocator 几何

- 文件：`/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z`
- 输入：PX4 airframe 参数。
- 变换：
  - `CA_AIRFRAME=9`，`CA_ROTOR_COUNT=8`，其中 air motors 为 rotor 0..3；
  - air motor 几何配置给出每个 rotor 的 `PX/PY/PZ`、axis、`CT` 和 `KM`；
  - multicopter attitude/rate 参数包括 `MC_ROLL_P`、`MC_PITCH_P`、`MC_YAW_P`、roll/pitch/yaw rate PID；
  - position 参数包括 `MPC_TILTMAX_AIR=30`、`MPC_ACC_HOR=2.0` 等。
- 输出：PX4 内部控制器/allocator 的配置入口。
- 证据：`4026_gz_teleh4z:55-103`，`150-185`。
- 待验证边界：这里只确认参数，不确认 PX4 源码内部公式与实际 runtime uORB 数据。

### [GZ-E04] 姿态力矩来源：推进器与水动力

- 文件：
  - `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
  - `/home/clj/teleaqua-resources/plugins/hybrid_air_propeller_model/HybridAirPropellerModel.cpp`
  - `/home/clj/teleaqua-resources/plugins/hydrodynamics/hydrodynamics.cpp`
- 输入：四个 air prop link、air prop thrust/torque、hydrodynamic state。
- 变换：
  - air prop links 挂在左右 arm links 上，arm links 挂在 base link 上；
  - `HybridAirPropellerModel` 用 `axisFrameLinkName=base_link` 和 `thrustAxis=0 0 1` 得到 world force/torque axis；
  - plugin 对各 prop link 调用 `AddWorldWrench(axisWorld * thrust, axisWorld * torque)`；
  - `HybridHydrodynamics` 从 local linear/angular velocity 计算 damping wrench、added-mass inertia/coupling torque，乘 mediumScale 后转 world 并 `AddWorldWrench()`；
  - buoyancy 在当前 hydrodynamics plugin 中作为 `worldForce += (0,0,buoyancyZ)` 加入，未看到用 `center_of_buoyancy_z` 生成 buoyancy torque。
- 输出：Gazebo physics 中的推进器力矩、水动力阻尼/附加质量力矩、浮力。
- 证据：`model.sdf:408-465`，`468-655`，`872-990`，`1099-1167`；`HybridAirPropellerModel.cpp:249-260`；`hydrodynamics.cpp:565-637`，`684-733`。
- 与 Stonefish 差异：Stonefish 明确施加 `(_CB-CG) x Fb` 浮力矩；Gazebo 当前插件只发布/记录 CB Z，未将其用于 buoyancy torque。

### [GZ-E05] 机臂状态与力臂边界

- 文件：
  - `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
  - `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/launch/z_axis_cross_domain.launch.py`
- 输入：arm joint controller 与 launch bridge。
- 变换：
  - SDF 中 `JointTrajectoryController` 对 `arm_left_joint` 和 `arm_right_joint` 设置 `initial_position=1.57079632679`；
  - 当前 z-axis launch 只 bridge clock、odometry 和 air prop diagnostics，未 bridge `/arm_trajectory`，也未启动 `mode_manager`。
- 输出：配置层面机臂初始为展开；本次 Phase E 未通过 runtime joint state 验证实际关节位置。
- 证据：`model.sdf:840-870`；`z_axis_cross_domain.launch.py:157-241`。
- 待验证边界：正式运行时的 arm joint state 仍需 topic/joint state trace 确认。

### [GZ-E06] 姿态日志与 peak tilt 后处理

- 文件：
  - `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
  - `/home/clj/teleaqua-resources/ros2_packages/teleh4z_manager/teleh4z_manager/z_axis_cross_domain_runner.py`
  - `scripts/plot_z_axis_cross_domain_compare.py`
- 输入：Gazebo `/model/<model>/odometry`，prop diagnostics submersion ratio。
- 变换：
  - model 使用 `OdometryPublisher`；
  - runner 优先用 Gazebo odometry quaternion，经 `_quaternion_to_euler()` 写 `roll,pitch,yaw`；若没有 odom fallback 到 PX4 local position 时，roll/pitch 为空；
  - 后处理脚本定义 transition 为 `0.05 < submersion_ratio < 0.95`；
  - `peak_tilt_deg = max(max(abs(roll_deg), abs(pitch_deg)))` over transition rows。
- 输出：CSV 姿态字段与 `table1_z_axis_trial_metrics.csv` 的 `peak_tilt_deg`。
- 证据：`model.sdf:1176-1178`；`z_axis_cross_domain_runner.py:851-870`，`929-942`，`1024-1037`；`plot_z_axis_cross_domain_compare.py:453-468`，`1048-1082`。

## Phase E 初步结论

- Gazebo/PX4 runner 只发布 position+yaw offboard setpoint，不直接发布 roll/pitch 或 body-rate 命令。
- Gazebo 模型通过 ball joint 保留姿态自由度，因此 peak tilt 来自真实 Gazebo odometry 姿态，而不是 runner 内部构造值。
- Gazebo 当前 hydrodynamics plugin 未看到 CB 偏心浮力矩；这与 Stonefish 的浮力矩实现不同，可能影响部分浸没阶段的 roll/pitch 响应。
- `peak_tilt_deg` 指标定义与 Stonefish 相同：transition 窗口内 roll/pitch 绝对值最大值。
