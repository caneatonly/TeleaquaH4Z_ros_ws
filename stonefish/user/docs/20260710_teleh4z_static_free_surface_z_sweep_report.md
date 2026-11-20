# Teleh4z 静态自由液面 Z Sweep 工作报告

生成日期：2026-07-10  
相关仓库：

- Stonefish：`/home/clj/stonefish_base`
- Gazebo / teleaqua resources：`/home/clj/teleaqua-resources`

## 1. 工作目标

本阶段工作的核心目标，是建立一个控制器无关的 Teleh4z 自由液面穿越静态基准实验，用来比较 Stonefish 与 Gazebo 在 Z 方向准静态扫掠时的基础水动力一致性。

实验刻意关闭控制器、关闭推进器推力，并固定 XY、yaw、roll 以及指定 pitch，只让机器人模型以离散采样的方式从水下扫到空中。这样可以把“自由液面附近的几何/浮力/质量模型差异”从控制器、推进器响应、速度阻力和瞬态动力学中剥离出来。

因此，这个实验主要回答：

- Stonefish 和 Gazebo 的最大浮力是否一致？
- 完全浸没和完全出水时的竖直净力是否一致？
- 机器人从水下过渡到空气中的浸没率曲线是否一致？
- 自由液面附近的静态平衡点是否一致？
- 差异主要来自质量/体积参数，还是来自部分浸没建模方式？

## 2. 实验定义

默认工况：

- 姿态：
  - roll = 0 deg, pitch = 0 deg
  - roll = 0 deg, pitch = +10 deg
  - roll = 0 deg, pitch = -10 deg
- Z 范围：`-1.0 m` 到 `+1.0 m`
- 步长：`0.01 m`
- 每个姿态：201 个采样点
- 总数据行：3 × 201 = 603 行
- 坐标约定：ENU，Z 轴向上为正

CSV 标准列：

```text
source
roll_deg
pitch_deg
yaw_deg
z_m
submersion_ratio_body
submersion_ratio_propeller_0
submersion_ratio_propeller_1
submersion_ratio_propeller_2
submersion_ratio_propeller_3
buoyancy_z_N
drag_z_N
gravity_z_N
net_force_z_N
center_of_buoyancy_z
```

其中：

```text
net_force_z_N = buoyancy_z_N + drag_z_N + gravity_z_N
```

在当前准静态实验中，`drag_z_N` 理论上应接近 0。

## 3. Gazebo 侧实现

### 3.1 新增静态扫掠实验工具

目录：

```text
/home/clj/teleaqua-resources/experiments/static_free_surface
```

主要文件：

- `run_static_sweep.py`
- `analyze_static_sweep.py`
- `prepare_static_model.py`
- `test_static_sweep.py`
- `README.md`

Gazebo 侧实现了无 PX4、无控制器的准静态 Z sweep：

- 每个 Z 点强制设置模型位姿
- 清零线速度和角速度
- 等待固定仿真步数稳定
- 读取水动力诊断量并写 CSV
- 默认运行 pitch = 0, +10, -10 deg

### 3.2 水动力诊断量扩展

Gazebo 输出了以下关键量：

- 机体浸没率
- 四个推进器位置的浸没率
- 浮力 Z 分量
- 阻力 Z 分量
- 重力 Z 分量
- 竖直净力
- 浮心 Z 坐标

浮心目前采用离散采样点浸没权重计算，是一个诊断用的近似值，不改变实际浮力施力方式。

### 3.3 专用静态模型

新增/使用专用模型：

```text
/home/clj/teleaqua-resources/models/teleh4z_zaxis_static_deployed/model.sdf
```

该模型用于静态扫掠：

- 机臂固定为展开角度
- 移除 Z 轴导轨等对静态力学不必要的约束影响
- 与 Stonefish 使用一致的展开构型

同时，正常模型也被调整为与 Stonefish 的质量/浮力匹配：

```text
/home/clj/teleaqua-resources/models/teleh4z_zaxis/model.sdf
```

关键匹配量：

- 总质量约：`1.48919247401 kg`
- 完全浸没最大浮力：`15.377871758 N`
- 左右机臂质量：`0.03686 kg` / `0.03686 kg`

注意：正常 Gazebo 模型的质量和浮力已匹配 Stonefish，但惯性张量尚未做系统重标定。对当前静态扫掠影响很小；如果后续用于动态高加速度实验，应进一步检查惯性一致性。

## 4. Stonefish 侧实现

新增独立 Test：

```text
/home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest
```

主要文件：

- `main.cpp`
- `Teleh4zStaticFreeSurfaceTestManager.cpp`
- `Teleh4zStaticFreeSurfaceTestManager.h`
- `Teleh4zStaticFreeSurfaceTestApp.cpp`
- `Teleh4zStaticFreeSurfaceTestApp.h`
- `README.md`

注册位置：

```text
/home/clj/stonefish_base/Tests/CMakeLists.txt
```

Stonefish Test 特性：

- 支持图形模式与 `--headless`
- 默认 pitch = 0, +10, -10 deg
- 默认 Z 范围 `-1.0 m` 到 `+1.0 m`
- 默认步长 `0.01 m`
- 输出与 Gazebo 兼容的 CSV
- 机臂显式固定为展开构型
- 四个 `HybridPropellerManager` 保留用于浸没率测量，但 setpoint、转速、推力为零
- 直接输出 `source=Stonefish`

Stonefish 核心接口也做了最小只读扩展，用于静态诊断：

- `HybridPropellerManager` 增加原始浸没率读取接口，避免滤波滞后污染静态数据
- `SolidEntity` / `Compound` 增加当前排水体积质心读取能力，用于输出浮心 Z
- `Compound` 按各部分排水体积加权汇总浮心
- 完全出水时浮心输出 `NaN`

## 5. 分析与绘图工具

主要分析脚本：

```text
/home/clj/teleaqua-resources/experiments/static_free_surface/analyze_static_sweep.py
```

功能：

- 读取 Gazebo CSV
- 可选读取 Stonefish CSV
- 按同一 `z_m` 横轴绘制四联图
- 输出 Table 1 一致性指标 CSV
- 输出 Table 1 的 PDF/PNG 表格图
- 处理缺失列、重复 Z、非单调 Z 和阈值不可达情况

Fig. 1 四个 panel：

1. `submersion_ratio_body` vs `z_m`
2. `buoyancy_z_N` vs `z_m`
3. `net_force_z_N` vs `z_m`
4. `center_of_buoyancy_z` vs `z_m`

Table 1 指标：

- `z_at_ratio_0.99`
- `z_at_ratio_0.50`
- `z_at_ratio_0.01`
- `transition_width_z`
- `max_buoyancy_N`
- `equilibrium_z`
- `smoothness_dFdz`

绘图风格已优化为更接近 ICRA/IEEE 风格：

- serif 字体
- 色盲友好配色
- Stonefish：蓝色实线
- Gazebo：橙色虚线
- Gazebo 绘制在上层
- 图例位于底部中央
- 图例顺序为 Stonefish 左、Gazebo 右
- 图例使用黑色实线外框
- 同时输出 PDF 和 PNG

说明：曾短暂加入过图内 `z0.99/z0.50/z0.01` 标注和 partial-submersion 阴影，后续已按要求撤销。当前版本不包含这些图内标注。

## 6. 已生成的数据与图像

### 6.1 Stonefish CSV

```text
/home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/csv/teleh4z_static_sweep_20260709_141658.csv
```

行数：

```text
604 行 = 603 数据行 + 1 表头
```

### 6.2 Gazebo CSV

当前用于匹配分析的 Gazebo CSV：

```text
/home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_deployed_airprops_matched_20260709.csv
```

行数：

```text
604 行 = 603 数据行 + 1 表头
```

历史 Gazebo 输出还包括：

```text
/home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_20260709_033714.csv
/home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_20260709_034229.csv
/home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_20260709_080028.csv
/home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_deployed_airprops_20260709.csv
```

### 6.3 当前主要分析输出

```text
/home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot
```

包含：

- `fig1_static_sweep_pitch_m10p000.pdf`
- `fig1_static_sweep_pitch_m10p000.png`
- `fig1_static_sweep_pitch_p00p000.pdf`
- `fig1_static_sweep_pitch_p00p000.png`
- `fig1_static_sweep_pitch_p10p000.pdf`
- `fig1_static_sweep_pitch_p10p000.png`
- `table1_static_sweep_consistency.csv`
- `table1_static_sweep_consistency.pdf`
- `table1_static_sweep_consistency.png`

## 7. 当前 Table 1 关键结果

当前 `my_plot/table1_static_sweep_consistency.csv` 的核心数值如下。

| Source | Pitch (deg) | z0.99 (m) | z0.50 (m) | z0.01 (m) | Transition width (m) | Max buoyancy (N) | Equilibrium z (m) | Smoothness dF/dz (N/m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Gazebo | -10 | -0.128867 | -0.033207 | 0.083358 | 0.212226 | 15.377872 | -0.110328 | 20.531654 |
| Stonefish | -10 | -0.100325 | -0.035834 | 0.036532 | 0.136857 | 15.377904 | -0.091149 | 52.507064 |
| Gazebo | 0 | -0.121000 | -0.030000 | 0.081000 | 0.202000 | 15.377872 | -0.098750 | 34.173047 |
| Stonefish | 0 | -0.096251 | -0.035770 | 0.033659 | 0.129911 | 15.377872 | -0.087591 | 74.464356 |
| Gazebo | +10 | -0.119785 | -0.030816 | 0.089216 | 0.209001 | 15.377872 | -0.099100 | 25.629783 |
| Stonefish | +10 | -0.103890 | -0.035565 | 0.034733 | 0.138622 | 15.377993 | -0.094327 | 45.588439 |

## 8. 主要结论

### 8.1 完全浸没与完全出水区域已经基本匹配

两边的最大浮力已经对齐到约：

```text
15.3779 N
```

这说明 Gazebo 与 Stonefish 在总质量和完全浸没浮力层面已经完成主要对齐。之前深水端或空气端的净力偏差，主要来自模型质量/浮力参数不一致，而不是起始位置或控制器问题。

### 8.2 主要差异集中在自由液面过渡区

从 `transition_width_z` 看：

- Gazebo 过渡宽度约为 `0.202–0.212 m`
- Stonefish 过渡宽度约为 `0.130–0.139 m`

Gazebo 的部分浸没过渡区明显更宽、更平滑；Stonefish 的浸没率和浮力变化更陡。

这说明当前最大差异不是完全浸没体积，也不是总质量，而是部分浸没时的自由液面几何切割/离散浮力模型。

### 8.3 半浸没位置较接近，Z 原点不是主要问题

`z_at_ratio_0.50` 在两边之间差异通常只有几毫米量级：

- pitch = -10 deg：约 `2.6 mm`
- pitch = 0 deg：约 `5.8 mm`
- pitch = +10 deg：约 `4.7 mm`

因此，Z 轴零点或整体模型起始高度不是当前主要误差来源。

### 8.4 静态平衡点仍有厘米级以内差异

`equilibrium_z` 两边差异大约为：

- pitch = -10 deg：约 `19.2 mm`
- pitch = 0 deg：约 `11.2 mm`
- pitch = +10 deg：约 `4.8 mm`

这说明两边浮沉趋势基本一致，但自由液面附近的力曲线形状仍会影响最终静态平衡位置。

### 8.5 Stonefish 曲线更陡，Gazebo 曲线更平滑

`smoothness_dFdz` 显示 Stonefish 的浮力斜率跳变量明显大于 Gazebo：

- Gazebo：约 `20.5–34.2 N/m`
- Stonefish：约 `45.6–74.5 N/m`

这与四联图观察一致：Stonefish 的部分浸没区域过渡更集中，Gazebo 的过渡更缓。

## 9. 总体判断

当前 Z sweep 实验已经成功建立了 Stonefish 与 Gazebo 之间的静态自由液面物理基线。

可以认为：

1. 两边在完全浸没/完全出水稳定区已经完成了主要质量与最大浮力匹配。
2. 当前剩余差异主要来自自由液面过渡区的部分浸没建模方式。
3. Gazebo 的自由液面过渡更宽、更平滑；Stonefish 的过渡更窄、更陡。
4. 该静态实验有效排除了控制器、推进器推力和速度阻力对对比结果的干扰。
5. 后续动态 Z-axis cross-domain 差异分析可以基于这个静态基线继续向推进器、阻力、控制器和瞬态响应扩展。

一句话总结：

> Z sweep 实验表明，Stonefish 与 Gazebo 的 Teleh4z 模型在总质量与最大浮力层面已经基本对齐，但在自由液面部分浸没过渡区仍存在系统性差异；后续应重点对齐自由液面切割、浸没率计算与浮力分布模型。

## 10. 后续建议

建议优先级如下：

1. 保持当前质量/最大浮力匹配，不再从总质量或最大排水量方向调参。
2. 对比 Stonefish 与 Gazebo 的机体采样点/浮力壳体/机臂参与浮力计算方式。
3. 明确 Gazebo `submersion_ratio_propeller_0..3` 与 Stonefish 对应的是空气桨还是水推位置，避免逐桨浸没率被错误解释。
4. 若要进一步提高过渡区一致性，优先统一部分浸没几何模型，而不是继续调质量。
5. 如果后续进入动态实验，应检查 Gazebo 正常模型中被修改质量后的惯性张量一致性。
6. 在论文或报告中，建议将该实验定位为“quasi-static free-surface consistency validation”，而不是控制性能实验。

## 11. 常用命令

### 11.1 运行 Stonefish 静态扫掠

```bash
cmake --build build --target Teleh4zStaticFreeSurfaceTest -j2
./build/Tests/Teleh4zStaticFreeSurfaceTest --headless
```

### 11.2 运行 Gazebo 静态扫掠

在 `/home/clj/teleaqua-resources` 下：

```bash
./experiments/static_free_surface/start_static_free_surface_sweep.sh
```

图形界面模式：

```bash
GUI=1 ./experiments/static_free_surface/start_static_free_surface_sweep.sh
```

### 11.3 生成跨域四联图和 Table 1

```bash
python3 /home/clj/teleaqua-resources/experiments/static_free_surface/analyze_static_sweep.py \
  --gazebo /home/clj/teleaqua-resources/experiments/static_free_surface/output/teleh4z_static_sweep_deployed_airprops_matched_20260709.csv \
  --stonefish /home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/csv/teleh4z_static_sweep_20260709_141658.csv \
  --output-dir /home/clj/stonefish_base/Tests/Teleh4zStaticFreeSurfaceTest/analysis/my_plot
```

## 12. 当前注意事项

- `teleaqua-resources` 的 `plugins/bidir_motor_model` 与 `plugins/hydrodynamics` 当前显示为 submodule/外部目录 dirty 状态，但本报告没有进一步分析其内部改动。
- `/tmp/analyze_static_sweep_revert.py` 是撤销图内标注时使用的临时副本，不属于最终代码。
- 当前最终生效的分析脚本是：

```text
/home/clj/teleaqua-resources/experiments/static_free_surface/analyze_static_sweep.py
```

- 本报告保存路径：

```text
/home/clj/stonefish_base/user/docs/teleh4z_static_free_surface_z_sweep_report.md
```
