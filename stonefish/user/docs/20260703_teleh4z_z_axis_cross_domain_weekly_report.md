# Teleh4z Z 轴跨域任务周报

日期：2026-07-03

## 1. 本周目标

本周主要围绕 Stonefish 中 Teleh4z 的 Z 轴跨域仿真实验展开。目标是参考 `Tests/FluidDynamicsTest/FluidDynamicsTestManager.cpp` 中已经验证过的跨域控制思路，将原本用于简化模型的水空跨域流程迁移到 Teleh4z 真实模型上，并逐步完成：

1. 新建 `Teleh4zZAxisCrossDomainTest` 测试。
2. 使用 Teleh4z 机体、机臂和四个 HybridPropellerManager 旋翼完成水下生成。
3. 默认展开机臂，不使用手柄控制。
4. 水下保持固定深度，一段时间后沿 Z 轴上升跨域。
5. 出水后进入空中悬停。
6. 在完成六自由度跨域的基础上，逐步加入 XY 控制，抑制空中漂移。

## 2. 主要实现内容

### 2.1 新建 Teleh4z Z 轴跨域测试

新增并完善了 `Tests/Teleh4zZAxisCrossDomainTest`，测试逻辑集中在：

- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp`
- `Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.h`
- `Tests/Teleh4zZAxisCrossDomainTest/main.cpp`

当前测试流程为：

1. Teleh4z 生成在水下，初始姿态采用适配 Stonefish 坐标系的翻转姿态。
2. 左右机臂使用固定关节保持展开状态，不再使用 servo 驱动机臂。
3. 四个 HybridPropellerManager 安装在左右机臂上，旋翼安装位置保持 Teleh4zOceanVelocityControlTest 中的原始布局。
4. 任务状态机包含：
   - `WATER_HOLD`
   - `ASCEND`
   - `AIR_HOVER`
5. `WATER_HOLD` 阶段保持水下目标深度。
6. `ASCEND` 阶段仅做 Z 向跨域和姿态稳定，不做 XY 锁定。
7. 到达空中目标高度附近后进入 `AIR_HOVER`。
8. `AIR_HOVER` 阶段捕获进入悬停时的 XY 位置作为悬停目标，并使用轻量 PD 控制抑制 XY 漂移。

### 2.2 控制逻辑调整

最初直接沿用 Teleh4zOceanVelocityControlTest 的控制逻辑效果不好，因此后续明确改为以 FluidDynamicsTest 的跨域逻辑为主，并逐步替换为适配 Teleh4z 的控制符号和混控。

当前控制结构为：

- 高度控制：Z 向 PID，输出 collective throttle。
- 姿态控制：roll/pitch/yaw 内环 PID。
- XY 控制：
  - `ASCEND` 阶段关闭 XY 控制，避免跨域瞬间横向位置环扰动姿态。
  - `AIR_HOVER` 阶段启用轻量 PD 控制，使用位置误差和水平速度阻尼生成期望 roll/pitch。

重要控制改动包括：

1. 修正 Teleh4z 当前姿态下 Z 向 throttle 符号。
2. 修正 pitch 控制符号。
3. 将前后集体油门比例从不对称缩放恢复为 1:1，避免纯 Z 油门自带 pitch 力矩。
4. 在 `ASCEND` 和 `AIR_HOVER` 阶段关闭 yaw 控制，避免 yaw 混控饱和导致水平力放大。
5. 水下最大 setpoint 默认调至 `700`，使水下跨域上升具有足够推力。
6. 水下和空中的高度 PID 积分限幅分开设置：
   - 水下保持较小积分，避免过冲。
   - 空中允许更大积分，避免出水后卡在 `z ~= -0.5` 无法继续爬升。

### 2.3 HybridPropellerManager 调试接口

为诊断四个 HPM 的实际推力方向和合力方向，给 `HybridPropellerManager` 添加了：

```cpp
Vector3 getWorldForceAxis() const;
```

用途是输出每个 HPM 的世界系推力轴，并在日志中计算合力方向。这个接口帮助定位了早期“集体油门下四桨实际推力不一致”的问题。

### 2.4 日志和 HUD 信息

测试中增加了较详细的运行日志，用于观察：

- 当前任务状态。
- 机器人位置和目标位置。
- roll/pitch/yaw。
- throttle。
- 期望 roll/pitch。
- 控制输出。
- 水下/空中 prop ratio。
- 总推力和合力方向。
- 四个 HPM 的 setpoint、omega 和 thrust。

这对后续标定 HPM 参数、PID 参数和跨域过程很有帮助。

## 3. 关键问题与解决过程

### 3.1 锁住 XY 后跨域速度异常恒定

早期尝试通过外部约束锁住 XY，但发现跨域速度表现不真实。原因是约束直接修改了自由度，破坏了水下阻力和 HPM 推力的自然作用。因此后续改为先实现六自由度跨域，再逐步加入控制层面的 XY 控制。

### 3.2 解锁 XY 后机器人水下爆速飞走

解锁后发现机器人在水下生成后快速飞走。排查后确认原控制并没有形成稳定的跨域 PID 控制链路，同时 servo 机臂控制也会造成异常抖动。因此改为：

- 固定机臂展开角度。
- 禁用 servo。
- 使用独立的高度、姿态、位置控制逻辑。

### 3.3 机臂和旋翼异常抖动

机臂 servo 会导致水下生成后机器人闪现和抽搐。禁用 servo 并使用 fixed joint 后，闪现和抽搐问题消失。

### 3.4 水下旋翼动画和实际旋转不一致

早期观察到水下旋翼旋转很慢、卡顿，但出水后旋转很快。后续通过单桨调试确认：

- 原 HPM 使用的水下 rotor dynamics 不适合当前控制输入。
- 改用 `FirstOrder(0.01875)` 后，水下 setpoint 与 omega 的关系恢复正常。

### 3.5 四个旋翼水下推力方向不一致

通过日志输出每个 HPM 的 setpoint、omega 和 thrust，发现早期在相同集体油门下部分旋翼 thrust 为正、部分为负，导致姿态环无法稳定。

后续修正了 HPM 水下 setpoint 映射和 Teleh4z 混控符号，使四个旋翼在集体油门下产生一致的轴向推力。

### 3.6 Roll/Pitch 控制符号问题

在跨域上升阶段，先后出现 roll 漂移和 pitch 漂移。通过日志观察 `desRP`、`ctrl` 和 `rpy` 后确认：

- roll 输出需要保持当前反向处理。
- pitch 输出需要额外取反。
- 前后 collective scale 不应在负集体油门时保持不对称，否则会在上升阶段引入 pitch 力矩。

### 3.7 出水后高度卡在 -0.5 附近

出水后曾出现高度停在 `z ~= -0.5`，无法到达 `zAir = -0.7` 的问题。原因是空中高度 PID 的积分限幅太小，输出刚好接近悬停油门，没有继续爬升余量。

解决方式：

- 水下高度积分限幅保持小值。
- 空中高度积分限幅放大。

修改后机器人能够继续上升并稳定在 `z ~= -0.7`。

### 3.8 空中 XY 漂移

完成 Z 轴跨域后，空中阶段存在明显 XY 漂移。原因是 `AIR_HOVER` 阶段最初完全关闭 XY 控制，只保持水平姿态和高度。

后续加入 XY 控制时经历了三轮调整：

1. 直接恢复位置 PID：控制过激，姿态被打爆。
2. 反向修正姿态映射：仍容易因为误差微分和大姿态命令产生振荡。
3. 最终采用保守方案：
   - 进入 `AIR_HOVER` 时捕获当前 XY 作为悬停目标。
   - 使用轻量 PD：位置误差 + 水平速度阻尼。
   - 最大期望倾角限制为 `0.05 rad`。

最终可以将空中漂移压制到小范围。

## 4. 当前验证结果

### 4.1 编译验证

命令：

```bash
cmake --build build --target Teleh4zZAxisCrossDomainTest -j4
```

结果：编译通过。

### 4.2 30 秒 headless 验证

命令：

```bash
SF_AUTOTEST_DURATION=30 build/Tests/Teleh4zZAxisCrossDomainTest --headless
```

最新验证结果：

- 成功完成水下保持。
- 成功进入 Z 轴上升跨域。
- 成功出水。
- 成功进入空中 `AIR_HOVER`。
- Z 轴最终稳定在 `z ~= -0.700`。
- AIR_HOVER 捕获目标约为：

```text
target=(-0.00193668, -0.0255114, -0.7)
```

- 30 秒结束时位置约为：

```text
pos=(0.266854, -0.0452376, -0.700041)
```

- 位置误差约为：
  - X 方向：约 `0.27 m`
  - Y 方向：约 `0.02 m`
  - Z 方向：约 `0.00004 m`

- 姿态最终较稳定：

```text
rpy=(1.32702e-06, -2.36426e-06, 3.10389)
```

说明当前已经从“空中完全自由漂移”改为“出水点附近稳定悬停”，XY 漂移被明显抑制。

## 5. 当前代码状态

当前与本任务直接相关的文件包括：

- `Tests/Teleh4zZAxisCrossDomainTest/`
- `Tests/CMakeLists.txt`
- `Library/include/actuators/HybridPropellerManager.h`
- `Library/src/actuators/HybridPropellerManager.cpp`

需要注意：工作区中还存在其他与本任务无关的删除、构建产物修改和未跟踪文件，例如：

- `paper/` 目录下的一批删除。
- `build/` 目录下的生成文件修改。
- 若干脚本迁移或删除。
- `teleh4z_z_axis_cross_domain.csv` 等日志或数据文件。

后续提交时建议只 stage 与本任务直接相关的文件，避免把无关工作混入同一个提交。

## 6. 仍需改进的问题

### 6.1 XY 控制目前是出水点悬停，不是回原点

当前策略是在进入 `AIR_HOVER` 时捕获当前 XY 位置作为目标。这可以避免跨域瞬间位置误差过大导致姿态爆掉，但它不是强制回到世界系 `(0, 0)`。

如果后续实验要求“出水后回到原点悬停”，建议在当前稳定版本基础上加入慢速返航逻辑，而不是直接将目标设为 `(0, 0)`。

### 6.2 yaw 控制暂时关闭

为避免 yaw 混控饱和造成横向力放大，当前在 `ASCEND` 和 `AIR_HOVER` 阶段关闭 yaw 控制。后续如果需要完整六自由度姿态控制，可以重新加入低增益 yaw 控制，并限制 yaw 输出。

### 6.3 HPM 参数仍需进一步标定

当前 `maxSetpointWater = 700` 可以完成跨域，但还需要系统标定：

- 水下 setpoint 与实际推力关系。
- 空中 propeller 推力与油门关系。
- 出水瞬间 HPM 混合区域的推力连续性。
- 不同密度参数下的浮力与推力平衡。

### 6.4 日志输出较多

当前日志适合调试，但正式实验时应减少输出或改为结构化数据记录。建议后续将关键变量写入 CSV，便于绘图和对比。

## 7. 下周计划

1. 将当前 `Teleh4zZAxisCrossDomainTest` 的控制逻辑进一步整理，减少临时调试代码。
2. 增加可配置的实验参数，例如：
   - 水下保持时间。
   - 上升目标高度。
   - 是否锁 XY。
   - XY 目标模式：出水点悬停 / 回原点。
3. 设计自动化数据记录格式，至少记录：
   - time
   - state
   - position
   - velocity
   - rpy
   - target position
   - throttle
   - roll/pitch/yaw control output
   - propeller setpoint / omega / thrust
   - submerged ratio
4. 在 Stonefish 中完成多次重复实验，为后续 sim2sim 对比准备数据。
5. 将 Gazebo / ROS2 侧的 Teleh4z Z 轴跨域任务与 Stonefish 流程对齐。
6. 根据实验数据进一步标定 HPM 参数和 PID 参数。
7. 若 Stonefish 单侧实验稳定，再开展 sim2sim 对比和图表绘制设计。

## 8. 阶段结论

本周已经完成 Teleh4z 在 Stonefish 中的 Z 轴跨域任务主链路：水下生成、固定展开机臂、水下保持、Z 轴上升跨域、出水、空中高度悬停以及初步 XY 漂移抑制。当前版本已经具备继续开展受约束 Z 轴跨域实验、数据记录和后续 sim2sim 对比的基础。
