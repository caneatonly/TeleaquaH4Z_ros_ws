# Stonefish 导入来源

- 来源：<https://github.com/L1J11n/stonefish_base>
- 代码基线：`main@94fb12152d533f579f51344539f2ff788a5d11f9`
- 文档补充：`feature/teleh4z-gamepad-control@29adb9f54bbb2fa3f8ca4d7ae399b0a1dc7cd990` 的独有 4 个文件
- 目标：`TeleLoong/TeleaquaH4Z_ros_ws` 的 `clj` 分支、`stonefish/` 普通目录
- 导入日期：2026-11-20

保留基线全部 1205 个已跟踪文件，另补 4 个功能分支独有文件。没有嵌套 Git 数据库，没有复制来源工作区未跟踪文件。许可证与上游来源见 `COPYING.txt`、`README_ORIGIN.md`。

精确来源列表见 [source_inventory.tsv](source_inventory.tsv)。这是来源文件的 Git blob SHA，不是对经过集成修改后文件的哈希声明。

## 集成修改

- `scripts/convert_teleh4z_meshes.py`：改成可传参、按相对路径读取同级 CAD 的统一转换入口。
- `Tests/Data/teleh4z_*.obj`：新增从真实 CAD 生成的运行模型，来源/输出 SHA256 见 `teleh4z_mesh_manifest.json`。
- `Tests/Teleh4zGamepadControlTest/main.cpp`：帮助文本默认波高从 0.0 更正为实际的 0.3，不改默认运行行为。
- `.gitignore`：精确允许跟踪交付的 TeleH4Z OBJ 和 `COLCON_IGNORE`。
- `COLCON_IGNORE`：将此 CMake 工程隔离于根 ROS 2 工作区。
- `README.md`、`环境搭建指南.md`：增加集成交付入口并更新模型准备步骤。
- 新增 `requirements-mesh.txt` 和 CPU 手柄映射验收入口。

未回退 main 的核心执行器更新，未重新整定控制参数。新增真实模型与历史未提交 OBJ 的数值等价性没有得到证明。旧环境文档、旧绝对路径分析脚本和历史实验数据保留供追溯，当前操作以 [手柄使用说明](../docs/stonefish_gamepad.md) 为准。

分支分析见 [版本整理记录](../docs/stonefish_version_resolution.md)，实际验证范围见 [验证记录](../docs/stonefish_validation.md)。

## Gazebo 目录命名更新

集成仓库的 Gazebo 资源目录现为 `../gazebo/`；当前转换脚本与使用说明已经同步更新。来源清单和历史研究资料仍保留原始 `teleaqua-resources` 名称和路径，以追溯原始版本。模型内容及哈希没有因目录重命名而改变。
