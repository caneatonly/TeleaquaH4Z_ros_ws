# Stonefish 手柄控制使用说明

本说明对应本仓库 `clj` 分支的 `stonefish/` 工程，代码基线为 `stonefish_base/main@94fb1215`。具体分支取舍见[版本整理记录](stonefish_version_resolution.md)，实际检查结果见[验证记录](stonefish_validation.md)。

## 1. 功能与入口

| 程序 | 使用场景 | 手柄操作概况 |
|---|---|---|
| `Teleh4zGamepadControlTest` | 先验证手柄读取和水面推进 | 左摇杆前进/后退、差动转向 |
| `Teleh4zOceanVelocityControlTest` | 水面移动、机臂操作和空中速度指令 | 模式切换、停机/启动、折叠/展开及摇杆控制 |
| `Teleh4zVelocityControlTest` | 空中速度控制实验 | 四轴速度/偏航指令；界面勾选控制 |

建议先运行基础演示，再使用空水切换场景。这里使用 SDL 直接读取电脑游戏手柄，不需要 QGC 或 PX4；但当前 `Tests/CMakeLists.txt` 的配置仍要求 ROS 2 Humble。315 MHz 实体遥控器不属于这条输入链路。

## 2. 环境与获取代码

目标运行环境为 Ubuntu 22.04、ROS 2 Humble、支持 OpenGL 4.3+ 的显卡、SDL2 和电脑可识别的手柄。现有启动程序会设置 NVIDIA PRIME/GLX 环境，因此优先使用具备 NVIDIA 驱动的 Linux 环境。macOS 原生和其他 GPU 路线未在本次验证。

```bash
git clone --branch clj https://github.com/TeleLoong/TeleaquaH4Z_ros_ws.git
cd TeleaquaH4Z_ros_ws
cd stonefish
```

本工程是普通子目录，Stonefish 本身不需要额外初始化子模块。应先连接手柄再启动程序：当前核心库启动时打开 SDL 的第 0 个手柄，不保证热插拔重新枚举。

## 3. 原生 Linux 构建

先按已有 ROS 2 安装流程准备 Humble，确认 `/opt/ros/humble/setup.bash` 存在。在 Ubuntu 安装构建依赖：

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake pkg-config \
  libgl1-mesa-dev libglu1-mesa-dev libglm-dev libsdl2-dev libfreetype6-dev libomp-dev \
  ros-humble-ament-cmake ros-humble-rclcpp ros-humble-geometry-msgs \
  ros-humble-std-msgs ros-humble-rosidl-typesupport-cpp joystick
source /opt/ros/humble/setup.bash
```

以下命令均在 `stonefish/` 下执行：

```bash
bash scripts/check_teleh4z_meshes.sh
bash scripts/sim.sh Teleh4zGamepadControlTest --wave 0 --current 0
```

`sim.sh` 会配置 `BUILD_TESTS=ON`、编译指定目标、设置当前构建目录的动态库路径并运行，不需要 `sudo make install`。第一次编译会构建 Stonefish 核心库，需要一定时间；全部测试的 CMake 配置仍会检查 ROS 2 依赖。

如只构建不启动：

```bash
cmake -S . -B build -DBUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --target Teleh4zGamepadControlTest -j"$(nproc)"
bash scripts/run_test.sh Teleh4zGamepadControlTest --help
```

切换构建目录可设置 `STONEFISH_BUILD_DIR`；同一构建目录不能混用不同源码路径的 CMake cache。根工作区的 `colcon build` 不会构建这个子工程，因为 `stonefish/COLCON_IGNORE` 将其隔离。

## 4. Docker 路线

此路线使用 Stonefish 自己的 `Dockerfile`，与 Gazebo 的 `teleh4z-sim` 容器分开。前提是 Linux 已安装 Docker 和 NVIDIA Container Toolkit，且宿主机能够显示 OpenGL 窗口。

在 `stonefish/` 下执行：

```bash
bash scripts/docker_build.sh
xhost +si:localuser:"$(id -un)"
bash scripts/docker_run.sh bash scripts/sim.sh Teleh4zGamepadControlTest --wave 0 --current 0
```

退出后可撤销该 X11 授权：

```bash
xhost -si:localuser:"$(id -un)"
```

脚本默认将当前 `stonefish/` 挂载为 `/workspace`，并映射启动时存在的 `/dev/input/js*`。如果第一次运行容器或增加了手柄，先在宿主机确认设备，再重新运行容器。遇到 X11/设备权限问题时按第 8 节定位，不将容器启动成功视为手柄验收通过。

## 5. 基础水面手柄演示

```bash
bash scripts/sim.sh Teleh4zGamepadControlTest --wave 0 --current 0
```

| 输入 | 对应功能 |
|---|---|
| 左摇杆 Y 轴（SDL axis 1） | 向上为前进，向下为后退 |
| 左摇杆 X 轴（SDL axis 0） | 左右水平推进器的差动转向 |
| 摇杆回中 | 手动推进指令归零；机器人仍可能因惯性或水流移动 |
| Esc 或关闭窗口 | 退出程序 |

左右推进器命令为 `clamp(forward + turn)` 与 `clamp(forward - turn)`，范围 `[-1, 1]`，默认摇杆死区 `0.15`。程序检测不到或发现手柄断开时会写入零手动指令。此演示只控制两个水平水推，不包含空中飞行或空水模式按钮。

预期可观察到：

1. 启动日志列出手柄设备、轴和按键数。
2. 窗口出现机器人和 `GAMEPAD CONTROL` 面板。
3. 操作左摇杆时，左右 `setpoint` 改变。
4. 水面机器人产生前后移动或转向。

上述是验收步骤，不表示本次已经连接手柄运行通过。

支持 `--wave`、`--current`、`--trial`；不传参数时波高默认 `0.3 m`。环境变量 `SF_WAVE_HEIGHT`、`SF_CURRENT_VEL`、`SF_TRIAL` 会覆盖相应命令行值；比较结果时先检查终端环境。可用 `bash scripts/run_test.sh Teleh4zGamepadControlTest --help` 查看帮助。

## 6. 空水切换与起飞场景

```bash
SF_WAVE_HEIGHT=0 bash scripts/sim.sh Teleh4zOceanVelocityControlTest
```

该程序通过环境变量设置波高，不使用基础演示的 `--wave` 参数。初始为 `FLIGHT` 模式、手动停机、机臂折叠；手柄控制开关默认开启，断开手柄后会关闭，需要重连并按界面实际状态恢复。

### 6.1 按钮与摇杆

以下是 SDL 的零起始编号。Xbox 常见按钮名称仅作提示，实际以 `GAMEPAD MONITOR` 中的编号为准。

| 输入 | 功能 |
|---|---|
| button 3，通常 Y | 请求切换 `FLIGHT` / `MARINE` |
| button 4，通常 LB | 手动停机 / 请求重新启动 |
| button 5，通常 RB | 折叠 / 展开机臂 |
| MARINE：左摇杆上下/左右 | 前进后退 / 差动转向 |
| FLIGHT：左摇杆左右 | 偏航角速度目标，最大 `0.45 rad/s` |
| FLIGHT：左摇杆上下 | 高度变化速度目标，最大 `0.35 m/s` |
| FLIGHT：右摇杆上下/左右 | 前后 / 横向速度目标，最大 `0.80 m/s` |

右摇杆在源码中使用 SDL axis 3 和 4。轴向符号以界面命令和实际响应为准，不把不同驱动的轴编号视为通用映射。

### 6.2 水面操作顺序

1. 等待机器人与水面接触，确认初始停机、机臂折叠。
2. 按 button 3 请求 `MARINE`，查看终端是否输出 `Switched to MARINE mode`。
3. 用左摇杆小幅测试前进、后退与转向。
4. 切换被拒绝时先查看 `[MODE]` 原因，不重复快速按键。

进入 `MARINE` 要求空中电机已停机、机臂折叠且机体接触水面。该场景的水面推进使用独立路径，不能把手动停机按钮理解成在任意模式下永久锁住全部手柄输入。

### 6.3 起飞操作顺序

1. 摇杆回中，按 button 3 返回 `FLIGHT`。
2. 保持电机停机，按 button 5 展开机臂。
3. 按 button 4 请求启动，等待启动延时并观察界面。
4. 用左摇杆上下小幅改变高度，再测试其他速度指令。

机臂折叠/展开只在 `FLIGHT`、停机且电机未启用时允许。机臂折叠状态不允许启动空中电机。这里描述源码中的联锁和操作顺序；实际稳定起飞、空水往返及当前重新生成模型的动力学效果仍需 Linux 图形环境验收。

取消 `Gamepad control` 或断开手柄会把速度/水面指令清零，不等价于空中电机必然停转。需要退出时使用 Esc；空中停机按 button 4，并确认界面和终端状态。

## 7. 其他空中速度控制场景

```bash
bash scripts/sim.sh Teleh4zVelocityControlTest
```

该程序的 `Gamepad control` 默认关闭，需要在界面勾选。左摇杆为偏航/高度，右摇杆为水平速度；不要套用基础水面演示的摇杆含义。其参数与初始场景也不同，不把三个可执行程序混用为同一实验。

## 8. 排障与模型再生成

| 问题 | 检查 |
|---|---|
| `ament_cmake` / `rclcpp` 未找到 | ROS 2 Humble 依赖及当前终端是否已 source |
| SDL 找不到手柄 | 启动前连接设备；`ls -l /dev/input/js*`；`jstest /dev/input/js0` |
| 多个手柄，控制错设备 | 当前默认 SDL 第 0 个设备；先断开非目标手柄后重启 |
| 宿主机正常、容器无输入 | 容器启动时是否已有 js 设备、设备与组权限是否映射 |
| 重连后没有响应 | 重新启动程序，检查 `Gamepad control` 开关 |
| 无法打开窗口/GLX 报错 | `DISPLAY`、X11 权限、NVIDIA 驱动及容器 GPU 配置 |
| 缺少 `teleh4z_*.obj` | 检查拉取是否完整；运行下方真实模型再生成步骤 |
| 水面模式请求被拒绝 | 停机、折叠、机体接触水面三个条件及终端日志 |
| CMake 指向旧目录 | 新建构建目录并设置 `STONEFISH_BUILD_DIR` |

本次提交包含从同级 Gazebo 原始 CAD 转换的真实 OBJ，通常不需要再次生成。重新生成会替换模型，可能改变后续动力学结果，应记录版本并重新验收。需要时在 `stonefish/` 下执行：

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-mesh.txt
.venv/bin/python scripts/convert_teleh4z_meshes.py --simplify --force
bash scripts/check_teleh4z_meshes.sh
```

转换脚本默认读取 `../teleaqua-resources/models/teleh4z/meshes/`，也可通过 `--source-dir` / `--dest-dir` 指定路径。`Tests/Data/teleh4z_mesh_manifest.json` 保存来源 SHA256、输出 SHA256、面数和生成依赖版本。脚本处理 DAE 场景节点变换，使用真实 CAD，不使用占位几何。

原 `simplify_teleh4z_meshes.py`、`generate_physics_meshes.py` 等历史脚本保留旧路径，本说明的统一转换入口已同时生成普通与 `_simple` 模型，不必再调用这些旧脚本。占位模型只适合环境试运行，不能替代这里的交付模型或用于论文结论。

## 9. CPU 映射检查与验收记录

无需 ROS/SDL/OpenGL，可先运行摇杆映射边界检查：

```bash
bash scripts/check_gamepad_mapper.sh
```

该检查涵盖缺失输入、回中噪声、满行程和全部 int16 轴值的有限性与范围，不代表物理仿真或实物手柄已经验证。


提交、源码和资源检查不能代替完整演示。本次 Mac 环境检查范围与待完成项见 [stonefish_validation.md](stonefish_validation.md)。Linux 验收时至少记录运行提交、显卡、手柄型号、构建结果、水面推进和空中操作结果；可补充短视频和启动日志。
