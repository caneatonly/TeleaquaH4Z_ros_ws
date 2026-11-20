# Teleh4z Ocean 水动力爆冲问题排查与修复工作报告

日期：2026-07-03

## 1. 工作背景

本次工作围绕 `Tests/Teleh4zOceanVelocityControlTest` 中 Teleh4z 机器人在水气界面附近出现的异常动力学问题展开。

早期现象包括：

1. 机器人生成在水下后逐渐上浮，接近水面时出现不稳定。
2. 几秒后机器人突然发生大幅位移，并进入高速漂移状态。
3. 从空中自由落体进入水面时，机器人会被水面“弹飞”。
4. 在波浪环境下，即使未启动旋翼，机器人仍可能在入水或回浮阶段发生抖动和爆冲。
5. 将机臂关节改为 fixed 后，问题仍未完全消失，说明根因并不只是机臂 servo 或旋翼转速异常。

因此，本阶段目标是定位 Teleh4z 在 Stonefish 水动力仿真中的爆冲根因，并完成可复现、可验证的修复。

## 2. 排查思路

本次排查遵循“先观测、再限幅、最后定位根因”的思路：

1. 增加水动力日志，记录仿真中真实施加到机器人上的力、力矩和浸没状态。
2. 分析爆冲前后的 `Vsub`、`Swet`、浮力、阻尼力和力矩变化。
3. 排除机臂 servo、旋翼推力、初始生成高度、配重等干扰因素。
4. 对比 `Teleh4zGamepadControlTest` 与 `Teleh4zOceanVelocityControlTest` 的机器人建模差异。
5. 最终确认水动力物理 mesh 的精细程度是导致界面附近离散跳变的关键因素。

## 3. 主要处理内容

### 3.1 增加水动力 CSV 调试日志

在 `Teleh4zOceanVelocityControlTest` 中增加了水动力调试日志输出功能，用于记录：

- 时间和步数。
- 机器人位置、姿态、线速度、角速度。
- 线加速度和角加速度。
- `body_fluid_position`。
- `depth_at_cg`、`surface_z_at_cg`、`in_water`。
- 外部施加力。
- 浮力和浮力矩。
- 形状阻力和阻力矩。
- 皮肤阻力和阻力矩。
- 总水动力和总水动力矩。
- `wetted_surface`。
- `submerged_volume`。
- 机器人质量、体积和表面积。
- 旋翼 setpoint、thrust 和总推力。

通过环境变量控制日志开关和路径：

```bash
SF_HYDRO_LOG=1
SF_HYDRO_LOG_PATH=/workspace/Tests/Teleh4zOceanVelocityControlTest/csv/xxx.csv
SF_HYDRO_LOG_STRIDE=1
```

随后在 `scripts/sim.sh` 中为 `Teleh4zOceanVelocityControlTest` 固定了默认日志路径和相关调试参数，便于每次仿真自动保存 CSV。

### 3.2 修复 Compound 水动力临时变量未清零问题

排查过程中发现 `Compound::ComputeHydrodynamicForces()` 在遍历各个 part 计算水动力时，临时力、力矩、湿表面积和浸没体积存在跨 part 复用风险。

为避免不同部件之间的水动力累积污染，在每个 part 计算前显式清零：

```cpp
Fbp.setZero();
Tbp.setZero();
Fdqp.setZero();
Tdqp.setZero();
Fdfp.setZero();
Tdfp.setZero();
Swetp = Scalar(0);
Vsubp = Scalar(0);
```

该修复后，机器人从水下生成并缓慢上浮时，早期出现的持续爆速漂移明显缓解。

### 3.3 增加近水面阻尼限幅

在波浪场或高速入水时，近水面阻尼力和阻尼力矩可能在单步内变得过大。为避免入水瞬间产生非物理冲击，在 `SolidEntity.cpp` 和 `Compound.cpp` 中加入近水面阻尼限幅逻辑。

相关环境变量包括：

```bash
SF_SURFACE_DAMPING_FORCE_WEIGHT_LIMIT=10
SF_SURFACE_DAMPING_TORQUE_LEVER_SCALE=0.15
SF_SURFACE_DAMPING_DEPTH_LIMIT=0.5
```

处理后，水面附近由阻尼项引起的爆冲被显著抑制。

### 3.4 编写水动力 CSV 可视化脚本

新增脚本：

```text
Tests/Teleh4zOceanVelocityControlTest/plot_hydro_csv.py
```

该脚本用于自动读取水动力 CSV，并输出：

- `overview.png`：位置、深度、速度、角速度和姿态。
- `forces.png`：浮力、阻尼力、总水动力。
- `torques.png`：浮力矩、阻尼力矩、总水动力矩。
- `submergence.png`：湿表面积、浸没体积及其单步变化。
- `jumps.png`：自动计算的突变评分。
- `summary.txt`：关键最大值和突变帧列表。

该工具帮助确认爆冲前后并不是旋翼产生异常推力，而是 `submerged_volume` 和 `wetted_surface` 在相邻仿真步之间发生跳变。

## 4. 数据分析与根因定位

### 4.1 初始异常数据表现

对异常 CSV 进行分析后发现，在机器人看似已经进入水中的阶段，仍然存在明显的浸没状态跳变。

典型现象包括：

- `submerged_volume` 在约 `0.00068` 和 `0.001516` 之间反复切换。
- `wetted_surface` 在相邻仿真步内出现明显跳变。
- 浮力矩从约 `0.02 Nm` 突然跳到 `0.25~0.37 Nm`。
- 机器人姿态随这些突变出现不自然抽搐。

这说明问题不是单纯的控制器振荡，而是水动力几何量本身发生了离散跳变。

### 4.2 in_water 与完整浸没并不等价

日志中的 `in_water=1` 只表示机器人质心位置的 `depth_at_cg >= 0`，并不代表整个机器人完全浸没。

Stonefish 中真正用于选择水动力分支的是 `CheckBodyFluidPosition()`，该函数通过 AABB 八个角点判断物体状态：

- 8 个角都在水上：`OUTSIDE`
- 8 个角都在水下：`INSIDE`
- 否则：`CROSSING_SURFACE`

在波浪环境下，水面不是平面，仅用 AABB 八个角判断完整浸没并不可靠。AABB 角点、真实网格顶点和波浪面之间可能存在不一致。

### 4.3 对比 Teleh4zGamepadControlTest

`Teleh4zGamepadControlTest` 中机器人能够较稳定漂浮，而 `Teleh4zOceanVelocityControlTest` 存在水面抽搐。对比后发现几个关键差异：

1. Gamepad test 通常不经历高速空中入水过程。
2. Gamepad test 使用完整 `.obj` 作为水动力物理 mesh。
3. Ocean test 使用了 `*_simple.obj` 作为物理 mesh。
4. Ocean test 有四个空气旋翼挂在机臂末端，整体几何范围和惯量分布更复杂。
5. 两个 test 的初始姿态也存在差异。

其中最关键的是物理 mesh 差异。简化 mesh 面片较粗，在波浪水面裁剪时容易造成 `Vsub` 和 `Swet` 的非连续变化。

## 5. 最终修复方案

最终将 `Teleh4zOceanVelocityControlTest` 中用于水动力计算的物理 mesh 从简化模型切换为完整模型。

修改前：

```text
teleh4z_body_simple.obj
teleh4z_buoyancy_shell_simple.obj
teleh4z_arm_left_simple.obj
teleh4z_arm_right_simple.obj
```

修改后：

```text
teleh4z_body.obj
teleh4z_buoyancy_shell.obj
teleh4z_arm_left.obj
teleh4z_arm_right.obj
```

修改位置：

```text
Tests/Teleh4zOceanVelocityControlTest/Teleh4zOceanVelocityControlTestManager.cpp
```

修改后，完整 mesh 同时用于可视模型和物理/水动力模型，使水动力计算中的浸没体积和湿表面积更加连续。

## 6. 验证结果

使用完整 mesh 后重新运行仿真，并分析新的水动力 CSV：

```text
teleh4z_hydro_wave04_limited_20260629_114602.csv
```

分析结果显示：

1. 入水瞬间仍存在合理冲击，这是从空气进入水中的真实瞬态。
2. 入水后不再出现长期反复的 `Vsub/Swet` 大幅跳变。
3. 后续突变评分从旧数据中的 `20+` 降低到约 `2` 左右。
4. 浮力矩最大值从旧数据中反复出现的 `0.25~0.37 Nm` 降低到约 `0.08 Nm`。
5. 机器人回浮过程变得顺滑，不再出现水面附近不自然抽搐和爆冲。

这说明完整 mesh 修复后，水动力状态连续性明显改善，爆冲问题得到解决。

## 7. 当前结论

本次问题的直接原因是水气界面附近水动力计算出现非连续跳变。

根因可以归纳为：

```text
简化物理 mesh 过粗
  -> 波浪水面裁剪时浸没体积和湿表面积离散跳变
  -> 浮力、阻尼力和力矩在相邻仿真步间突变
  -> 机器人在水面附近抽搐、弹飞或爆冲
```

通过以下组合处理，最终解决了该问题：

1. 修复 Compound part 水动力临时变量清零问题。
2. 对近水面阻尼力和阻尼力矩进行限幅。
3. 增加水动力 CSV 日志和可视化分析工具。
4. 将 Ocean test 的水动力物理 mesh 切换为完整 `.obj`。

其中，最终起决定作用的是第 4 项，即使用完整 mesh 进行水动力计算。

## 8. 涉及文件

主要涉及文件包括：

```text
Library/src/entities/solids/Compound.cpp
Library/src/entities/SolidEntity.cpp
Tests/Teleh4zOceanVelocityControlTest/Teleh4zOceanVelocityControlTestManager.cpp
Tests/Teleh4zOceanVelocityControlTest/Teleh4zOceanVelocityControlTestManager.h
Tests/Teleh4zOceanVelocityControlTest/plot_hydro_csv.py
scripts/sim.sh
```

## 9. 后续建议

1. Ocean 类跨介质测试中，应优先使用完整物理 mesh 进行水动力计算。
2. 简化 mesh 可以继续用于地面测试、空中测试或碰撞近似，但不建议用于水气界面附近的浮力/浸没体积计算。
3. 如果后续确实需要使用简化 mesh，应额外检查其封闭性、法向一致性、体积精度和水面裁剪连续性。
4. 对跨域实验中的 CSV 日志和可视化工具予以保留，用作后续异常动力学排查手段。
5. 后续可考虑在 Stonefish 底层增加近水面浸没比例平滑或 hysteresis，进一步降低水面分支切换带来的不连续风险。
