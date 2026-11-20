# TeleH4Z 仿真仓库总览

本仓库在 `clj` 分支同时保存 Gazebo/PX4/ROS 2 与 Stonefish 两套仿真工程。两套工程使用同一类 TeleH4Z 机器人资源，控制器、物理引擎和手柄输入链路分别实现。

## 1. 从哪里开始

| 目标 | 入口 |
|---|---|
| Stonefish 手柄演示、安装和操作 | [Stonefish 手柄控制使用说明](stonefish_gamepad.md) |
| Stonefish 基线版本、分支选择和导入范围 | [版本整理记录](stonefish_version_resolution.md) |
| Gazebo/PX4 环境、QGC 手柄操作 | [环境搭建指南](../环境搭建指南.md) |
| Gazebo ROS 2 包的两份副本如何使用 | 本文第 4 节 |
| Stonefish 历史工程说明 | [Stonefish README](../stonefish/README.md) |
| 本次交付的检查结果与未验证事项 | [验证记录](stonefish_validation.md) |

## 2. 全部一级目录与职责

```text
TeleaquaH4Z_ros_ws/
├── src/                       ROS 2 工作区源码
│   ├── px4_msgs/               PX4 消息定义
│   └── teleh4z_manager/        模式管理与推进器控制包（注意第 4 节的副本差异）
├── gazebo/         Gazebo/PX4 外部仿真资源
│   ├── models/                H4Z/H8 模型、原始 DAE/STL、纹理
│   ├── worlds/                水池等 Gazebo 世界
│   ├── plugins/               水动力、浮力、混合空气桨、双向水推插件
│   ├── teleai_airframes/      PX4 SITL 的 4024/4026 配置
│   ├── ros2_packages/         含手柄映射和 Z 轴实验的控制包副本
│   ├── scripts/               宿主机启动、手柄及实验入口
│   ├── experiments/           静态自由液面实验和分析脚本
│   └── docs/images/           QGC 操作截图
├── stonefish/                 完整导入的 Stonefish 工程
├── docs/                      仓库总览、手柄说明、版本与验证记录
├── archive/                   历史 Docker/PX4 启动辅助脚本
├── AGENTS.md                  仓库维护约定
├── README.md                  项目入口和既有 Gazebo 说明
├── 环境搭建指南.md              Gazebo 环境与操作说明
├── .gitmodules                既有 Gazebo 插件的来源声明
└── .gitignore                 构建、日志和缓存排除规则
```

Stonefish 内部结构：

| 路径 | 内容 |
|---|---|
| `Library/` | Stonefish 核心、渲染、水动力、执行器及混合推进器修改 |
| `3rdparty/` | 随项目保存的 Bullet 等第三方代码 |
| `Tests/` | 手柄、水下、空中、跨域、静态和动力学校验场景 |
| `Tests/Data/` | OBJ、纹理、SCN 场景；`teleh4z_mesh_manifest.json` 记录新增模型来源 |
| `Tests/common/` | 手柄映射、空桨标定公共实现 |
| `scripts/` | CMake 构建/运行、模型转换、实验与分析脚本 |
| `artifacts/` | 两套仿真器链路分析、模块卡片、证据和结构图 |
| `user/` | 原仓库已跟踪的历史报告、论文、图片、研究材料 |
| `teleaqua_doc_work/` | 旧 Gazebo 文档工作副本；当前部署以仓库根文档为准 |
| `docs/`、`doxygen` | Stonefish 上游文档和 API 文档配置 |
| `ResourceManager/` | 编译时嵌入资源的辅助工具 |
| `.github/` | 原工程的模板、资助等元数据；嵌入子目录后不是根仓库工作流 |
| `Dockerfile`、`docker/`、`.devcontainer/` | Stonefish Linux/ROS 2 开发环境 |
| `COLCON_IGNORE` | 防止根 ROS 2 工作区把 Stonefish 当作 colcon package 扫描 |
| `COPYING.txt`、`README_ORIGIN.md` | 上游来源与 GPLv3 许可证 |
| `IMPORT_PROVENANCE.md`、`source_inventory.tsv` | 导入来源、基线文件清单与 Git blob SHA |
| 根 CMake、配置模板、`requirements.txt`、工作区文件 | 构建、依赖和编辑器配置 |

完整导入保留原仓库已跟踪内容，包括历史实验数据和论文资料；没有复制 `.git/`、本机未跟踪文件、虚拟环境或构建目录。历史报告和 CSV 是原版本记录，不能作为本次运行验收证据。

## 3. 两套手柄链路

| 项目 | Stonefish | Gazebo/PX4 |
|---|---|---|
| 手柄入口 | SDL 直接读取电脑手柄 | QGroundControl 接收手柄输入 |
| 控制路径 | C++ App → Manager → 推进器/刚体 | QGC → PX4 → ROS 2 mapper → Gazebo 插件 |
| 主要源码 | `stonefish/Tests/Teleh4z*ControlTest/` | `gazebo/ros2_packages/teleh4z_manager/` |
| 启动 | 进入 `stonefish/`，使用 `scripts/sim.sh` | 进入 `gazebo/`，使用 `scripts/start_sim_gamepad.sh` |
| 运行依赖 | Stonefish 库、OpenGL/SDL；当前 Tests CMake 配置还要求 ROS 2 | Gazebo、PX4、ROS 2、QGC |

Stonefish 手柄场景不通过 QGC/PX4 接收输入。这里的手柄是电脑识别的游戏手柄，当前说明不包含 315 MHz 实体遥控器接入。

## 4. Gazebo 控制包副本的已知差异

既有工程同时保存 `src/teleh4z_manager/` 和 `gazebo/ros2_packages/teleh4z_manager/`，两者不是自动同步关系。资源目录副本多出：

- `joystick_mapper.py`：按钮请求空/水模式。
- `manual_water_thruster_mapper.py`：摇杆到水推 PWM。
- `z_axis_cross_domain_runner.py` 和对应 launch：Z 轴实验。

两份 `setup.py`、`mode_manager.launch.py`、`mode_manager.py`、`water_thruster_commander.py` 也存在差异。本次导入 Stonefish 保留这些既有文件，不将它们误称为同一版本。

如果在全新环境准备 Gazebo 手柄演示，先在容器内把资源副本同步到 ROS 2 工作区，然后构建（这会覆盖工作区里的同名文件；先保存本地修改）：

```bash
cp -a /home/user/external/ros2_packages/teleh4z_manager/. /home/user/ros2_ws/src/teleh4z_manager/
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select teleh4z_manager --symlink-install
source install/setup.bash
```

之后按根目录环境指南启动 Gazebo。原 `stonefish/teleaqua_doc_work/` 指南也记载了这个复制步骤；不要仅从旧的 `src/` 副本推断手柄功能缺失。

## 5. 版本与维护

Gazebo 资源目录已从 `teleaqua-resources/` 重命名为 `gazebo/`，与 `stonefish/` 对照。当前说明、模型转换入口和 `.gitmodules` 路径已更新。Stonefish 历史报告、来源清单及旧文档副本中的原始仓库名、服务器路径保留用于追溯；它们不表示当前克隆仍采用旧目录结构。已有 Docker 容器的宿主机挂载路径处理见根环境指南第 4 节。

本次 Stonefish 交付以 `L1J11n/stonefish_base` 的 `main@94fb12152d533f579f51344539f2ff788a5d11f9` 为基线，保留功能分支独有的 4 份资料。后续在 `stonefish/` 的修改属于此集成仓库，不会自动同步回个人仓库；更新时按固定提交比较差异，不整目录覆盖。

Stonefish 与其中第三方代码保留原许可证和作者信息；`stonefish/COPYING.txt` 不应被理解为对仓库其他既有代码重新授权。
