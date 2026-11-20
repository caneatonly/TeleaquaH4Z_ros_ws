# TeleH4Z 空水两栖机器人仿真工作区

本仓库在 `clj` 分支维护 TeleH4Z 的两套仿真工程：**Gazebo Harmonic + PX4 + ROS 2 Humble**，以及基于 **Stonefish** 修改的跨介质仿真工程。内容包括机器人模型、推进器与水动力实现、空水模式管理、电脑手柄控制、实验脚本和研究记录；Gazebo 部分同时保留 TeleaquaH8 的模型与配置。

两套工程分别构建和运行。Gazebo 使用 QGroundControl/PX4 接收手柄输入，Stonefish 手柄场景通过 SDL 直接读取电脑手柄。这里的手柄控制指电脑游戏手柄，不包含 315 MHz 实体遥控器接入。

## 文档导航

| 需要做什么 | 阅读文档 |
|---|---|
| 运行 Stonefish 手柄演示，查看安装、启动、按钮和排障步骤 | [Stonefish 手柄控制使用说明](docs/stonefish_gamepad.md) |
| 部署 Gazebo/PX4，使用 QGC 手柄和空水切换 | [Gazebo 环境搭建指南](环境搭建指南.md) |
| 查询所有目录的详细职责与两套控制链路 | [仓库详细总览](docs/repository_overview.md) |
| 查询 Stonefish 分支取舍、代码来源与导入范围 | [Stonefish 版本整理记录](docs/stonefish_version_resolution.md) |
| 查询本次已完成和未完成的验证 | [Stonefish 验证记录](docs/stonefish_validation.md) |
| 查询 Gazebo 执行器、模式和 topic 约定 | [TeleH4Z 模型接口约定](gazebo/models/teleh4z/TELEH4Z_CONTRACT.md) |

## 两套仿真工程

| 项目 | Gazebo / PX4 | Stonefish |
|---|---|---|
| 主要用途 | PX4 接入、空水模式与机臂管理、手柄操作、跨域实验 | 跨介质推进与水动力研究、手柄演示、控制和动力学实验 |
| 主要目录 | `src/`、`gazebo/` | `stonefish/` |
| 手柄输入 | QGC → PX4 → ROS 2 → Gazebo 插件 | SDL → C++ App / Manager → 执行器 |
| 模型与场景 | SDF、world、PX4 airframe | C++ 场景、SCN、OBJ 与纹理 |
| 构建方式 | ROS 2 `colcon`、Gazebo 插件 CMake | Stonefish 独立 CMake 与 `scripts/sim.sh` |
| 运行环境 | Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic、PX4、QGC | Ubuntu 22.04、OpenGL 4.3+、SDL2；当前 Tests 配置还要求 ROS 2 Humble |

## 仓库结构

`gazebo/` 对应本仓库原来的 `teleaqua-resources/` 目录，仅调整名称以便与 `stonefish/` 对照。旧文档或历史记录中提到的 `teleaqua-resources`，在当前仓库中对应 `gazebo/`。

```text
TeleaquaH4Z_ros_ws/
├── src/                              ROS 2 工作区源码
│   ├── px4_msgs/                     PX4 消息定义
│   └── teleh4z_manager/              模式管理与推进器控制包
├── gazebo/                           Gazebo/PX4 外部资源
│   ├── models/                       H4Z/H8 模型、原始 DAE/STL、纹理
│   ├── worlds/                       playground 等水池场景
│   ├── plugins/                      浮力、水动力、混合空气桨、双向水推插件
│   ├── teleai_airframes/             PX4 SITL 4024/4026 配置
│   ├── ros2_packages/                含手柄与 Z 轴实验的控制包副本
│   ├── scripts/                      宿主机仿真、手柄和实验启动脚本
│   ├── experiments/                  静态自由液面实验与分析
│   └── docs/images/                  QGC 操作截图
├── stonefish/                        完整 Stonefish 工程
│   ├── Library/                      核心库、执行器、水动力与渲染
│   ├── 3rdparty/                     Bullet 等第三方代码
│   ├── Tests/                        手柄、空中、水下、跨域及标定场景
│   │   ├── Data/                     OBJ、纹理与 SCN 场景资源
│   │   └── common/                   手柄映射与空桨标定公共代码
│   ├── scripts/                      构建、运行、模型转换和分析脚本
│   ├── artifacts/                    两套仿真链路分析、图示和证据
│   ├── user/                         已归档的报告、论文、图片和研究资料
│   ├── teleaqua_doc_work/            历史 Gazebo 文档工作副本
│   ├── docs/                         Stonefish 上游文档
│   ├── ResourceManager/              资源嵌入辅助工具
│   ├── docker/、.devcontainer/        开发环境配置
│   ├── Dockerfile、CMakeLists.txt     Stonefish 环境和构建入口
│   └── COLCON_IGNORE                 与根 ROS 2 构建隔离
├── docs/                             手柄说明、目录总览、版本与验证记录
├── archive/                          历史 Docker/PX4 辅助脚本
├── AGENTS.md                         仓库维护约定
├── 环境搭建指南.md                    Gazebo 部署与 QGC 操作
└── README.md                         项目介绍与使用入口
```

`stonefish/` 保留来源仓库全部已跟踪内容，包括历史研究材料；构建目录、虚拟环境和本机未跟踪文件不属于导入范围。历史 CSV、报告与图表用于追溯原工作，不能代替当前版本验收。

## 获取代码

```bash
git clone --branch clj https://github.com/TeleLoong/TeleaquaH4Z_ros_ws.git
cd TeleaquaH4Z_ros_ws
```

已有克隆需要先切换到 `clj` 并更新。Stonefish 以普通目录保存，源码不依赖嵌套 Git 仓库。

## Stonefish 手柄控制

### 场景选择

| 可执行程序 | 功能 | 操作入口 |
|---|---|---|
| `Teleh4zGamepadControlTest` | 水面前进、后退与差动转向 | 左摇杆；适合首先检查手柄链路 |
| `Teleh4zOceanVelocityControlTest` | 水面移动、机臂操作、空水模式与飞行速度指令 | 模式、停机和机臂按钮，配合双摇杆 |
| `Teleh4zVelocityControlTest` | 空中速度控制实验 | 界面开启 `Gamepad control`，配合双摇杆 |

### 快速启动

先按 [Stonefish 使用说明](docs/stonefish_gamepad.md)准备 Linux、ROS 2、显卡和 SDL 依赖，并在程序启动前连接手柄。以下命令从仓库根目录执行：

```bash
cd stonefish
bash scripts/check_teleh4z_meshes.sh
bash scripts/sim.sh Teleh4zGamepadControlTest --wave 0 --current 0
```

`sim.sh` 会配置 CMake、编译指定目标并设置动态库路径，无需系统级 `sudo make install`。基础水面场景中，左摇杆上下控制前进/后退，左右控制差动转向；Esc 退出。

空水切换场景入口为：

```bash
# 在 stonefish/ 下执行
SF_WAVE_HEIGHT=0 bash scripts/sim.sh Teleh4zOceanVelocityControlTest
```

这个场景初始为 `FLIGHT`、停机、机臂折叠。模式切换、机臂展开和启动有操作条件，请按使用说明第 6 节操作，不套用基础水面场景的按钮含义。

当前提交已包含由同级 Gazebo 真实 CAD 生成的 15 个 OBJ。模型来源、输出哈希和依赖版本记录在 [模型清单](stonefish/Tests/Data/teleh4z_mesh_manifest.json)中；再次生成模型的步骤见手柄使用说明。

## Gazebo / PX4 手柄控制

Gazebo 工程提供空水模式切换、机臂轨迹与到位检查、切换超时回滚、QGC 手柄映射和水推旁路控制。模型包括 `teleh4z`、Z 轴实验模型、`teleaquah8p` 及其单目相机版本；主要世界为 `playground.sdf`。

### 部署与启动

先按 [Gazebo 环境搭建指南](环境搭建指南.md)创建 `teleh4z-sim` 容器并准备依赖。常用挂载关系为：

| 宿主机目录 | 容器内目录 |
|---|---|
| 仓库根目录 | `/home/user/ros2_ws` |
| `gazebo/` | `/home/user/external` |

**当前 ROS 2 控制包存在两份不同版本。**资源目录的 `ros2_packages/teleh4z_manager/` 包含手柄按钮、水推摇杆映射和 Z 轴 runner；根目录 `src/teleh4z_manager/` 尚未包含全部相同内容。新环境构建手柄功能前，先保存本地修改，再在容器内同步并构建：

```bash
cp -a /home/user/external/ros2_packages/teleh4z_manager/. /home/user/ros2_ws/src/teleh4z_manager/
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select teleh4z_manager --symlink-install
source install/setup.bash
```

之后在**宿主机**进入资源目录启动 Gazebo、PX4、ROS 2 控制链路和 QGC：

```bash
cd "$HOME/TeleaquaH4Z_ros_ws/gazebo"
./scripts/start_sim_gamepad.sh
```

QGC 连接后，在 `Joystick` 页面选择并校准手柄。默认按钮 Y 请求 AIR、A 请求 WATER；编号可通过 launch 参数调整。只启动基础仿真可使用 `./scripts/start_sim.sh`，调试时可用 `SKIP_PLUGIN_BUILD=1` 跳过插件编译。

### 插件、模型和模式调试

容器内重编译常用 Gazebo 插件：

```bash
cd /home/user/external/plugins
./build_plugin.sh
```

修改模型、世界或 airframe 后，按部署指南执行 `/home/user/sync_external_into_px4.sh`，再重启对应场景。修改 ROS 2 节点后重新构建工作区。

手动启动模式管理与桥接：

```bash
ros2 launch teleh4z_manager mode_manager.launch.py
```

发送模式请求：

```bash
ros2 topic pub --once /teleh4z/mode_request std_msgs/msg/String "{data: 'air'}"
ros2 topic pub --once /teleh4z/mode_request std_msgs/msg/String "{data: 'water'}"
```

模型接口、机臂时长、切换超时、水推参数和完整排障步骤见模型接口约定与环境搭建指南。

## 实验与分析资料

| 内容 | 位置 |
|---|---|
| Gazebo 静态自由液面扫描 | `gazebo/experiments/static_free_surface/` |
| Gazebo Z 轴跨域实验 | `gazebo/scripts/start_zaxis_cross_domain.sh` 与资源侧 ROS 2 控制包 |
| Stonefish 跨域、静态、开环推力、动力学及空桨标定场景 | `stonefish/Tests/` |
| Stonefish 构建、数据处理和绘图 | `stonefish/scripts/` |
| 两套仿真器控制、执行器与水动力实现对比 | `stonefish/artifacts/` |
| 历史周报、论文和实验材料 | `stonefish/user/` |

具体场景的参数、模型和控制链路有所不同，运行前阅读对应说明；`stonefish/teleaqua_doc_work/` 是历史 Gazebo 文档副本，当前部署以根目录指南为准。

## 版本来源与验证状态

Stonefish 代码基线为 `L1J11n/stonefish_base` 的 `main@94fb12152d533f579f51344539f2ff788a5d11f9`，补入 `feature/teleh4z-gamepad-control@29adb9f5` 独有的 4 份资料。基础手柄代码已合入该主线；分支取舍、集成修改和精确文件来源见[版本整理记录](docs/stonefish_version_resolution.md)及 [IMPORT_PROVENANCE.md](stonefish/IMPORT_PROVENANCE.md)。

2026-11-20 的交付检查通过了来源文件完整性、15 个模型的结构与哈希、CPU 摇杆映射边界、脚本语法和文档链接检查。**Linux 完整编译、OpenGL 图形运行、实体手柄操作及空水切换演示仍待验收。**重新生成的模型与历史未提交 OBJ 的动力学等价性尚未验证。详细范围见[验证记录](docs/stonefish_validation.md)。

## 维护与许可证

Gazebo 与 Stonefish 分别维护构建目录。保留 `stonefish/COLCON_IGNORE`；不要向版本库提交根 ROS 2 的 `build/`、`install/`、`log/`，Gazebo 插件构建目录或 Stonefish 构建缓存。交付中的 OBJ 是模型资源，应连同来源清单维护。

集成目录的修改不会自动同步到个人来源仓库，后续升级应比较固定提交并审查本仓库的修改。Stonefish 上游来源见 [README_ORIGIN.md](stonefish/README_ORIGIN.md)，许可证见 [COPYING.txt](stonefish/COPYING.txt)；各第三方组件保留原有声明。
