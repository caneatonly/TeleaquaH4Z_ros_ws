# Module ID: GZ-P01

## Name

Gazebo/PX4 启动、SDF 和 airframe 参数

## Role

定义 Gazebo/PX4 z-axis 实验的 host 启动入口、容器同步、world/model、PX4 airframe、执行器映射和物理参数。

## Code location

- `/home/clj/teleaqua-resources/start_zaxis_cross_domain.sh`
- `/home/clj/teleaqua-resources/worlds/playground.sdf`
- `/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf`
- `/home/clj/teleaqua-resources/teleai_airframes/4026_gz_teleh4z`

## Initialization inputs

host env: `MODEL_NAME`、`WORLD_NAME`、`PX4_SYS_AUTOSTART=4026`、`PX4_SIM_MODEL=teleh4z_zaxis`、CSV path、mission args。

## Runtime inputs

PX4 SITL、Gazebo physics、ROS2 launch parameters。

## Internal state

container build/sync state、Gazebo model/world entities、PX4 params。

## Main transformation

host script 同步 external resources、构建 plugins/ROS2 package、启动 Gazebo/PX4 和 runner；SDF 定义约束、links、plugins；airframe 定义 controller/allocator 参数和 Gazebo actuator mapping。

## Outputs

Gazebo world/model、PX4 SITL、ROS2 runner、CSV 输出。

## Units

world physics dt 1 ms；model/SDF m/rad/kg；airframe actuator max rad/s。

## Coordinate frame

Gazebo world Z-up；PX4 local frame 由 runner 转换；airframe 注释包含 SDF 到 PX4 坐标转换。

## Update frequency / callback timing

初始化一次；Gazebo physics 1 ms；runner 默认 50 Hz。

## Logging availability

start script 打印链路和输出路径；CSV 由 runner 写。

## Current experiment variables influenced

质量/惯量、约束、执行器映射、控制参数、physics dt、所有 Gazebo/PX4 指标。

## Difference from counterpart simulator

Stonefish 由 C++ test manager 直接构建场景和控制器；Gazebo/PX4 分散在 shell、SDF、PX4 airframe、ROS2 launch 和插件中。

## Evidence

- `gazebo_chain_engineering.md`: GZ-B01, GZ-B02, GZ-B07, Phase D/E
- `gazebo_code_evidence.md`: GZ-E-B01..B06, GZ-E-B18..B22, GZ-E-D01..D02, GZ-E-E01..E05

## Unresolved questions

容器内 runtime 源码版本和 joint state 需要 Phase G 运行时确认。
