# Stonefish 交付验证记录

日期：2026-11-20。源码基线和补充资料见[版本记录](stonefish_version_resolution.md)。检查环境为 macOS arm64，Apple Command Line Tools 提供的 C++ 编译器及任务隔离 Python 环境。

## 1. 已执行检查

| 项目 | 结果与范围 |
|---|---|
| 来源完整性 | 基线全部 1205 个文件和功能分支独有 4 个文件均保留；与来源 blob 比较，5 个集成修改文件单独列出 |
| 已有 Gazebo 文件 | 仅根 README 和 AGENTS 增加入口/维护说明，既有 Gazebo/PX4/ROS 2 源码与资源保持原内容 |
| CPU 手柄映射 | `scripts/check_gamepad_mapper.sh` 编译运行通过：缺失输入、回中、死区、正负满行程、全部 65536 个 int16 轴值的有限性与范围 |
| 模型生成 | 真实 DAE/STL 转为 11 个普通 OBJ 与 4 个简化 OBJ；生成记录见 `stonefish/Tests/Data/teleh4z_mesh_manifest.json` |
| 模型结构与来源 | 检查源/输出 SHA256、顶点/法线数量、有限坐标、三角面索引；未使用占位模型 |
| 场景资源 | 核对三套手柄场景 C++ 中明确引用的 OBJ 与纹理均存在；`check_teleh4z_meshes.sh` 通过 |
| 转换脚本防覆盖 | 输出已存在且不传 `--force` 时返回非零，不修改现有模型 |
| 语法与文档 | 新转换脚本 Python 语法、主要启动脚本 Bash 语法及新文档本地链接检查通过 |
| ROS 工作区隔离 | `stonefish/COLCON_IGNORE` 存在并随交付跟踪 |

5 个修改的原文件是 `.gitignore`、`README.md`、`环境搭建指南.md`、`scripts/convert_teleh4z_meshes.py` 和 `Tests/Teleh4zGamepadControlTest/main.cpp`；另有新增模型、检查入口与说明。核心控制器及执行器源码使用 main 原内容。

新增 OBJ 是从当前仓库 CAD 重新生成的资源。普通与简化网格的几何结构检查不等价于浮力、惯量、数值稳定性或历史实验等价性验证。

## 2. 未执行的运行验收

本机未安装 CMake、Docker、ROS 2 Humble，且没有本次连接的实体手柄；因此没有在此环境启动整套 Stonefish 图形仿真。

| 项目 | 状态 |
|---|---|
| Ubuntu 22.04 / ROS 2 Humble 完整配置与 CMake 编译 | NOT_RUN |
| Linux NVIDIA/OpenGL 图形窗口与模型加载 | NOT_RUN |
| 真实手柄识别、拔插与轴编号确认 | NOT_RUN |
| 基础水面前进、后退和差动转向 | NOT_RUN |
| Ocean 场景停机、机臂、模式切换、起飞与飞行稳定性 | NOT_RUN |
| 新模型与历史 OBJ 动力学结果等价性 | NOT_VERIFIED |
| Gazebo 工作区副本同步后的重新运行 | NOT_RUN；本次没有修改既有 Gazebo 控制源码 |

不得把源仓库历史 CSV、图表、周报或上面的 CPU 检查写成这些运行项已通过。

## 3. Linux 验收清单

按[手柄使用说明](stonefish_gamepad.md)安装后，记录：

1. `git rev-parse HEAD`、系统版本、GPU/驱动、ROS 2、手柄型号。
2. `bash scripts/check_gamepad_mapper.sh` 和模型检查输出。
3. 基础手柄程序编译日志、设备识别及左右推进指令变化。
4. 静水下实际前进/后退、转向、回中和断开后的响应。
5. 若演示空水切换，分别记录初始模式、机臂状态、启动联锁、切换拒绝条件和飞行响应。
6. 保存短视频或截图和启动日志；对失败项保留原始结果。

只有完成相应步骤后，才将对应 NOT_RUN 项改成实际结果并附证据。
