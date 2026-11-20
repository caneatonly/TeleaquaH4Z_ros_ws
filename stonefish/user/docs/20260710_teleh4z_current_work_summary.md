# Teleh4z 当前工作总结报告

生成日期：2026-07-10  
相关仓库：

- Stonefish：`/home/clj/stonefish_base`
- Gazebo / teleaqua resources：`/home/clj/teleaqua-resources`

## 1. 工作概览

本阶段工作围绕 Teleh4z Z 轴跨域实验链路展开，重点从动态跨域任务、Gazebo 约束模型、Stonefish/Gazebo 静态基线、绘图与指标产物四个方向推进。

核心目标是将原先较难稳定比较的 6 自由度跨域问题，收缩为受控 Z 轴跨域实验，并建立可复现、可绘图、可量化的 sim2sim 对比基础。

当前已经完成：

- 优化 Stonefish `Teleh4zZAxisCrossDomainTest` 的跨域任务流程与日志产物。
- 在 Gazebo `teleh4z_zaxis` 模型中实现 X/Y 平移硬物理约束。
- 建立 Stonefish 与 Gazebo 的静态自由液面 Z sweep 对比实验。
- 生成 Z 轴跨域任务与静态自由液面实验的图表和指标表。
- 完成静态自由液面专项报告，作为当前阶段的详细技术记录。

## 2. Z 轴跨域任务优化

### 2.1 Stonefish 动态跨域任务

Stonefish 侧主要测试入口：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest
```

该测试围绕水下保持、跨越液面上升、空中悬停三个阶段组织：

- `S0_UNDERWATER_HOVER`
- `S1_CROSS_DOMAIN_ASCEND`
- `S2_AIR_HOVER`

已完成的关键工作包括：

- 对 Z 轴跨域任务进行脚本化，便于生成可重复 CSV。
- 在控制流程中加入任务阶段切换、PID 参数切换和保护逻辑。
- 对机器人 X/Y 位置进行约束处理，降低水平漂移对 Z 轴分析的干扰。
- 输出包含位置、速度、姿态、推力、任务阶段和事件标签的跨域日志。
- 生成 Stonefish 单次 trial 图、Stonefish-Gazebo 对齐图和 Table 指标。

当前主要输出目录：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/csv
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic
```

### 2.2 HybridPropeller 跨域混合模型

Stonefish 侧核心文件：

```text
/home/clj/stonefish_base/Library/src/actuators/HybridPropellerManager.cpp
```

当前 `HybridPropellerManager` 已不再直接把浸没比例作为最终推力混合系数，而是保留该策略作为对照基线，并引入“气室间接表示”的有效密度模型。

当前思路：

- 先计算推进器几何浸没比例并做一阶滤波。
- 在跨液面出水过程中，根据桨尖速度、深度和 Froude 数估计通气效应。
- 用经验通气系数构造有效密度 `rho_eff`。
- 对 `rho_eff` 进行低通滤波，模拟气室形成和消散的滞后。
- 将有效密度换算为 `effectiveRatio_`，再用于水下推进器与空中螺旋桨推力混合。
- 扭矩混合采用基于功率平衡的方式，减少跨域瞬间扭矩突变。

该改动的目的，是避免“浸没比例一变，推力立刻按同样比例跳变”的过硬过渡，使跨域出水过程更接近气室/通气主导的实际趋势。

## 3. Gazebo Z 轴硬物理约束

Gazebo 侧 Z 轴模型：

```text
/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf
```

已完成对 `teleh4z_zaxis` 的原生 SDF 物理约束设计：

- 新增不可见的 `z_axis_carriage_link` 作为竖直导轨滑块。
- 使用 `z_axis_slider_joint` 将滑块以 prismatic 关节连接到 `world`。
- 关节轴为世界 Z 方向，只允许沿 Z 轴平移。
- 使用 `z_axis_attitude_joint` 将滑块与 `base_link` 通过 ball 关节连接。
- 最终效果是硬锁 X/Y 平移，同时保留 `roll/pitch/yaw` 姿态自由度。

该方案不引入新的自定义 Gazebo 约束插件，也不覆盖模型 pose / velocity，因此不会破坏 PX4 到 `HybridAirPropellerModel` 的电机控制链路。

已完成的校验：

```bash
gz sdf -k /home/user/external/models/teleh4z_zaxis/model.sdf
```

结果：

```text
Valid.
```

## 4. Stonefish-Gazebo 动态 sim2sim 对比产物

当前已经生成 Z 轴跨域任务的主要指标表：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic/table1_z_axis_trial_metrics.csv
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic/table2_z_axis_sim2sim_consistency.csv
```

### 4.1 Table 1 单平台 trial 指标

当前 Table 1 包含 Stonefish 与 Gazebo 各自的单次任务指标。

| Source | tracking RMSE (m) | tracking MAE (m) | exit time (s) | transition duration (s) | peak tilt (deg) | thrust impulse (Ns) |
|---|---:|---:|---:|---:|---:|---:|
| Stonefish | 0.160710 | 0.090675 | 10.87 | 0.155 | 7.828 | 91.176 |
| Gazebo | 0.214681 | 0.141690 | 8.52 | 1.519 | 0.586 | 90.526 |

初步观察：

- 两边推力积分量接近，说明总控制代价处在相近量级。
- Gazebo 的跨界面持续时间更长，过渡更缓。
- Stonefish 的姿态峰值更高，说明当前 Stonefish 动态跨域响应更激烈。

### 4.2 Table 2 sim2sim 一致性指标

当前 Stonefish-Gazebo 对齐窗口采用 `stable_exit_surface` 事件附近 `[-5 s, +5 s]`。

| comparison | exit time error (s) | z RMSE (m) | z MAE (m) | z NRMSE | vz RMSE (m/s) | z Pearson r | z Spearman rho |
|---|---:|---:|---:|---:|---:|---:|---:|
| Stonefish-Gazebo | -2.350 | 0.182108 | 0.150910 | 0.104140 | 0.102179 | 0.984990 | 0.902553 |

初步判断：

- Z 轨迹趋势相关性较高，Pearson 相关系数约为 `0.985`。
- 事件时间仍存在约 `2.35 s` 差异，说明跨液面瞬态建模和控制响应仍需继续对齐。
- 当前动态差异应结合静态自由液面基线一起解释，不宜直接归因于控制器或推进器单一因素。

主要图像产物包括：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic/stonefish_vs_gazebo_aligned_*.png
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic/table1_z_axis_trial_metrics.png
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic/table2_z_axis_sim2sim_consistency.png
```

## 5. 静态自由液面 Z Sweep 基线

静态自由液面工作已经形成独立专项报告：

```text
/home/clj/stonefish_base/user/docs/teleh4z_static_free_surface_z_sweep_report.md
```

该实验的目标，是在无控制器、无推进器推力、准静态条件下，对齐 Stonefish 与 Gazebo 的自由液面基础水动力。

### 5.1 Stonefish 侧

新增测试：

```text
/home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest
```

特性：

- 支持 `--headless`。
- 默认扫掠 `z = -1.0 m` 到 `+1.0 m`。
- 默认步长 `0.01 m`。
- 默认姿态包含 pitch = `0 deg`、`+10 deg`、`-10 deg`。
- 输出与 Gazebo 兼容的静态 sweep CSV。

当前主要 Stonefish 数据：

```text
/home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/csv/teleh4z_static_sweep_20260709_141658.csv
```

### 5.2 Gazebo 侧

主要实验目录：

```text
/home/clj/teleaqua-resources/experiments/static_free_surface
```

主要脚本：

- `run_static_sweep.py`
- `analyze_static_sweep.py`
- `prepare_static_model.py`
- `test_static_sweep.py`
- `README.md`

当前主要 Gazebo 数据：

```text
/home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_deployed_airprops_matched_20260709.csv
```

### 5.3 静态 sweep 关键结论

当前静态 sweep 表明：

- Stonefish 与 Gazebo 的最大浮力已经对齐到约 `15.3779 N`。
- 完全浸没和完全出水区域已经基本匹配。
- 主要差异集中在自由液面部分浸没过渡区。
- Gazebo 的过渡区更宽、更平滑。
- Stonefish 的浸没率与浮力变化更陡。
- 半浸没位置差异通常只有几毫米，说明 Z 原点不是主要问题。

一句话总结：

> 当前 Stonefish 与 Gazebo 在总质量和最大浮力层面已经基本对齐，后续动态跨域误差应重点关注自由液面部分浸没模型、推进器跨域模型和控制响应，而不是继续优先调总质量或最大排水量。

## 6. 绘图与报告产物

### 6.1 动态 Z 轴跨域图表

当前动态跨域图表集中在：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic
```

主要包括：

- Stonefish 单次任务图。
- Gazebo PX4 单次任务图。
- Stonefish-Gazebo 对齐图。
- Table 1 trial metrics。
- Table 2 sim2sim consistency metrics。

### 6.2 静态自由液面图表

当前静态 sweep 最终分析输出：

```text
/home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot
```

包含：

- `fig1_static_sweep_pitch_m10p000.pdf/png`
- `fig1_static_sweep_pitch_p00p000.pdf/png`
- `fig1_static_sweep_pitch_p10p000.pdf/png`
- `table1_static_sweep_consistency.csv/pdf/png`

绘图风格已经向论文图靠拢：

- serif 字体。
- 色盲友好配色。
- Stonefish 为蓝色实线。
- Gazebo 为橙色虚线。
- PDF 与 PNG 同时输出。
- 表格图采用紧凑 IEEE/booktabs 风格。

## 7. 当前总体判断

当前工作已经完成从“单侧任务能跑”到“sim2sim 可比较”的关键转换。

可以认为：

1. Stonefish 侧已经具备可脚本化运行的 Z 轴跨域动态任务。
2. Gazebo 侧已经具备 PX4 offboard 驱动的 Z 轴跨域任务，并完成 X/Y 硬物理约束方案。
3. 静态自由液面实验已经为动态差异分析提供了控制器无关的物理基线。
4. 当前 Stonefish-Gazebo 的最大浮力和质量层面已基本对齐。
5. 剩余主要问题集中在自由液面过渡区、动态跨域事件时间和姿态/速度瞬态响应。

## 8. 后续建议

建议下一阶段按以下顺序推进：

1. 固定当前质量和最大浮力参数，不再优先从总质量方向调参。
2. 继续对齐自由液面部分浸没建模，尤其是 Stonefish 与 Gazebo 的过渡区宽度差异。
3. 在 Gazebo Z 轴硬约束模型上重新运行 PX4 跨域任务，确认 X/Y 漂移被压到数值级别且旋翼链路正常。
4. 用同一套绘图脚本重新生成 Table 1 / Table 2，比较硬约束前后的指标变化。
5. 将静态 sweep 结果作为论文中解释动态差异的物理基线，而不是把动态误差直接归因于控制器。
6. 后续如进入高加速度动态实验，需要进一步检查 Gazebo 模型修改质量后的惯性张量一致性。

## 9. 常用命令

### 9.1 运行 Stonefish Z 轴跨域任务

```bash
cmake --build build --target Teleh4zZAxisCrossDomainTest -j2
./build/Tests/Teleh4zZAxisCrossDomainTest --headless
```

### 9.2 运行 Gazebo / PX4 Z 轴跨域任务

在 `/home/clj/teleaqua-resources` 下：

```bash
./start_zaxis_cross_domain.sh
```

### 9.3 运行 Stonefish 静态自由液面 sweep

```bash
cmake --build build --target Teleh4zStaticFreeSurfaceTest -j2
./build/Tests/Teleh4zStaticFreeSurfaceTest --headless
```

### 9.4 运行 Gazebo 静态自由液面 sweep

在 `/home/clj/teleaqua-resources` 下：

```bash
./experiments/static_free_surface/start_static_free_surface_sweep.sh
```

### 9.5 生成静态 sweep 图表

```bash
python3 /home/clj/teleaqua-resources/experiments/static_free_surface/analyze_static_sweep.py \
  --gazebo /home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_deployed_airprops_matched_20260709.csv \
  --stonefish /home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/csv/teleh4z_static_sweep_20260709_141658.csv \
  --output-dir /home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot
```

## 10. 注意事项

- `/home/clj/teleaqua-resources/plugins/bidir_motor_model` 与 `/home/clj/teleaqua-resources/plugins/hydrodynamics` 当前仍显示为 dirty submodule/外部目录状态，本报告未展开分析其内部差异。
- 动态跨域 Table 1 / Table 2 当前基于已有单次 trial 和对齐结果，后续论文级结论仍需要多 trial 统计。
- Gazebo X/Y 硬约束 SDF 已通过 `gz sdf -k` 校验，但仍建议重新完整运行一次 PX4 跨域任务验证实际运动链路。
- 静态 sweep 专项细节以 `/home/clj/stonefish_base/user/docs/teleh4z_static_free_surface_z_sweep_report.md` 为准。

