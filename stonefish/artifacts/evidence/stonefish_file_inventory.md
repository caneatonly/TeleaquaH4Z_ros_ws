# Stonefish File Inventory - Phase A

Scope: Teleh4z Z-axis cross-domain Stonefish chain in this workspace.

| 文件路径 | 类型 | 作用 | 是否关键 | 备注 |
|---|---|---|---|---|
| `scripts/sim.sh` | 启动脚本 | 配置 build dir、构建目标、为 `Teleh4zZAxisCrossDomainTest` 设置 CSV 和默认 duration，然后调用 `scripts/run_test.sh` | 是 | 真实运行入口之一。对该目标默认 `SF_AUTOTEST_DURATION=25`，CSV 默认到 `Tests/Teleh4zZAxisCrossDomainTest/csv`。 |
| `scripts/run_test.sh` | 启动脚本 | 解析 build 下测试 executable，设置 `LD_LIBRARY_PATH`，执行测试程序 | 是 | `scripts/sim.sh` 的最终执行入口。 |
| `Tests/CMakeLists.txt` | 构建配置 | 定义 `Teleh4zZAxisCrossDomainTest`、`Teleh4zStaticFreeSurfaceTest`、`Teleh4zZAxisOpenLoopThrustTest` 等目标 | 是 | 证实 Z-axis cross-domain 是 CMake test executable。 |
| `Tests/Teleh4zZAxisCrossDomainTest/main.cpp` | executable main | 解析 `--headless`、`--duration`，创建 `Teleh4zZAxisCrossDomainTestManager(200.0)` 并运行 graphical/headless app | 是 | 证实 Stonefish 侧 physics/controller manager 频率入口为 200 steps/s。 |
| `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.h` | C++ 声明 | 定义 mission state、PID、HybridPropellerManager、日志字段等成员 | 是 | 证实控制/任务逻辑在 C++ 内部实现。 |
| `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp` | C++ 实现 | 构建场景、生成 z 轴任务、控制器、mixer、推进器、CSV 日志、XY 锁定 | 是 | Phase B 主要 Stonefish 证据文件。 |
| `Library/include/actuators/HybridPropellerManager.h` | C++ actuator API | 暴露 setpoint、omega、thrust、submersion ratio、air/water thrust getter | 是 | Phase D 关键执行器接口。 |
| `Library/src/actuators/HybridPropellerManager.cpp` | C++ actuator 实现 | 计算 propeller submersion、air/water thrust blending、force/torque application | 是 | Phase D/E 关键执行器实现。 |
| `Tests/Data/teleh4z_body.obj` | mesh | Teleh4z body geometry | 是 | `BuildScenario()` 直接读取。 |
| `Tests/Data/teleh4z_buoyancy_shell.obj` | mesh | Teleh4z buoyancy shell geometry | 是 | `BuildScenario()` 作为 external part。 |
| `Tests/Data/teleh4z_arm_left.obj` | mesh | 左臂 geometry | 是 | `BuildScenario()` 直接读取。 |
| `Tests/Data/teleh4z_arm_right.obj` | mesh | 右臂 geometry | 是 | `BuildScenario()` 直接读取。 |
| `Tests/Data/propeller_air.obj` | mesh | 空气旋翼 mesh | 是 | `BuildScenario()` 用于四个 HybridPropellerManager。 |
| `Tests/Teleh4zZAxisCrossDomainTest/csv/` | 数据目录 | Stonefish Z-axis cross-domain CSV 输出目录 | 是 | 真实日志目录，含多次 `teleh4z_z_axis_cross_domain_*.csv`。 |
| `Tests/Teleh4zZAxisCrossDomainTest/pic/` | 数据/图目录 | sim2sim 对齐图和指标表 | 否 | 用于确认历史实验输出，不是运行入口。 |
| `scripts/plot_z_axis_cross_domain.py` | 分析脚本 | 当前 IDE 活动文件，绘制/分析 Z-axis cross-domain 数据 | 待确认 | Phase A 未追踪其输入约定。 |
| `scripts/plot_z_axis_cross_domain_compare.py` | 分析脚本 | 可能用于 Stonefish/Gazebo 对比绘图 | 待确认 | Phase A 未验证实际使用命令。 |
| `user/docs/20260710_teleh4z_z_axis_cross_domain_csv_logging_report.md` | 工作报告 | 记录 Stonefish CSV logging、运行命令和默认路径 | 是 | 作为历史运行证据，但仍以代码为准。 |
| `user/docs/20260710_teleh4z_current_work_summary.md` | 工作总结 | 记录 Stonefish/Gazebo 当前链路和命令 | 是 | 可辅助确认实验对应关系。 |

## Confirmed Stonefish Commands

```bash
scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless --duration 30
```

Evidence:

- `scripts/sim.sh` builds the target and, for `Teleh4zZAxisCrossDomainTest`, exports `SF_ZAXIS_CSV_DIR`, `SF_ZAXIS_CSV_LOG`, and default `SF_AUTOTEST_DURATION`.
- `Tests/Teleh4zZAxisCrossDomainTest/main.cpp` accepts `--headless` and `--duration`, then runs `Teleh4zZAxisCrossDomainTestManager`.
- `user/docs/20260710_teleh4z_z_axis_cross_domain_csv_logging_report.md` records the same command family.

## Phase A Observations

- Stonefish side does not rely on `Tests/Data/teleh4z.scn` for this Z-axis cross-domain test; `BuildScenario()` constructs the robot and environment directly in C++.
- The actual test executable is `build/Tests/Teleh4zZAxisCrossDomainTest` when using the default local build directory.
- CSV outputs are timestamped as `teleh4z_z_axis_cross_domain_YYYYMMDD_HHMMSS.csv`.
