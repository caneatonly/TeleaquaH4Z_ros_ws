# Teleh4z Z 轴跨域 CSV 记录与复现实验工作报告

生成日期：2026-07-10  
相关仓库：

- Stonefish：`/home/clj/stonefish_base`
- 关联实验资源：`/home/clj/teleaqua-resources`

## 1. 工作背景

本阶段围绕 `Teleh4zZAxisCrossDomainTest` 的实验记录链路进行整理和修正。此前该测试已经能够完成水下保持、跨越自由液面上升、空中悬停的 Z 轴跨域任务，但在后续用于论文实验和 sim2sim 对比时，CSV 产物还存在几个实际使用问题：

- CSV 输出目录不够稳定，容器内 `/workspace` 与宿主 `/home/clj/stonefish_base` 路径容易混淆。
- CSV 表头和 PX4 / Gazebo 侧 Z 轴跨域日志不完全一致，不便直接复用分析脚本。
- 运行时长可能被残留环境变量影响，导致本应记录 25 秒的实验只记录约 0.2 秒。
- 容器时区可能为 UTC，导致 CSV 文件名时间戳比北京时间早 8 小时。
- 大量实验 CSV 和图片产物需要纳入 `.gitignore`，避免污染代码版本管理。

本次工作的目标，是将 Stonefish Z 轴跨域实验的 CSV 记录流程稳定下来，使其可以作为后续论文图表、sim2sim 对比和自动分析脚本的可靠输入。

## 2. 主要修改内容

### 2.1 CSV 输出目录规范化

测试目录：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest
```

CSV 输出目录统一为：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/csv
```

在容器 `/workspace` 下运行时，路径会根据当前源码根目录自动推导为：

```text
/workspace/Tests/Teleh4zZAxisCrossDomainTest/csv
```

同时支持通过环境变量手动覆盖：

```bash
SF_ZAXIS_CSV_DIR=/path/to/csv scripts/sim.sh Teleh4zZAxisCrossDomainTest
```

这样可以避免硬编码 `/home/clj/stonefish_base` 导致容器中找不到或写错路径。

### 2.2 CSV 表头与 PX4 / Gazebo 跨域数据对齐

Stonefish 输出的 CSV 表头已调整为与 PX4 / Gazebo Z 轴跨域日志一致：

```text
time_s,source,trial_id,condition,z_m,z_ref_m,vz_mps,roll_rad,pitch_rad,yaw_rad,command,m0,m1,m2,m3,domain_state,event_label,submersion_ratio,thrust_N,force_z_N,control_source,notes
```

其中：

- `source`：Stonefish 侧输出为 `stonefish_native`
- `condition`：当前为 `stonefish_pid`
- `command`：使用阶段标签，如 `S0_UNDERWATER_HOVER`、`S1_CROSS_DOMAIN_ASCEND`、`S2_AIR_HOVER`
- `m0` 到 `m3`：四个推进器的 setpoint
- `domain_state`：`water`、`transition` 或 `air`
- `event_label`：如 `start`、`fully_submerged`、`contact_surface`、`fully_emerged`、`air_hover`
- `notes`：保留 Stonefish 侧额外调试信息，例如 X/Y 位移、水平速度、姿态控制量和水平力

这样做的好处是，Stonefish 与 PX4 / Gazebo 的 CSV 可以进入同一套后处理流程，而不会因为列名或列数差异导致脚本分支过多。

### 2.3 默认记录时长固定为 25 秒

为了覆盖完整跨域过程，当前默认记录时长设为 25 秒。

涉及两层保护：

1. C++ 测试本体默认启用 25 秒自动结束。
2. `scripts/sim.sh Teleh4zZAxisCrossDomainTest` 在未显式传入 `--duration` 时，会强制设置 `SF_AUTOTEST_DURATION=25`。

这解决了容器 shell 中残留短时长环境变量的问题。例如此前如果存在：

```bash
SF_AUTOTEST_DURATION=0.2
```

旧逻辑会继续沿用该值，导致生成的 CSV 只有约 40 行。现在只要命令中没有显式传入 `--duration`，脚本会覆盖为 25 秒。

仍然可以通过命令行临时指定短测或长测：

```bash
scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless --duration 10
scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless --duration 30
```

### 2.4 文件名时间戳固定为北京时间

CSV 文件名格式：

```text
teleh4z_z_axis_cross_domain_YYYYMMDD_HHMMSS.csv
```

此前文件名时间戳依赖容器本地时区。如果容器时区为 UTC，则会出现比北京时间早 8 小时的文件名，例如 `20260706_12xxxx`。

当前改为固定按北京时间生成：

```text
UTC time + 8 hours
```

再用 `gmtime_r` 格式化，因此不再依赖容器系统时区。后续即使在 `/workspace` 容器中运行，也应生成与北京时间一致的文件名。

### 2.5 `.gitignore` 更新

已将实验数据和图像输出加入 `.gitignore`，避免大量 CSV、图片和论文中间产物进入版本管理。

与本阶段直接相关的规则包括：

```text
Tests/Teleh4zZAxisCrossDomainTest/csv/
Tests/Teleh4zZAxisCrossDomainTest/pic/
```

同时也包含静态自由液面测试和论文结果目录等规则。

## 3. 关键文件

### 3.1 Stonefish Z 轴跨域测试

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.h
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/main.cpp
```

主要功能：

- 构建 Teleh4z Z 轴跨域场景
- 执行水下保持、跨域上升、空中悬停
- 管理任务状态与 PID 控制
- 输出标准化 CSV
- 控制默认运行时长和自动结束

### 3.2 启动脚本

```text
/home/clj/stonefish_base/scripts/sim.sh
```

主要功能：

- 自动选择 `build` 或 `build-docker`
- 编译指定测试目标
- 对 `Teleh4zZAxisCrossDomainTest` 设置 CSV 输出目录
- 在未显式传入 `--duration` 时强制默认 25 秒
- 打印实际使用的 CSV 记录配置

### 3.3 输出目录

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/csv
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic
```

其中 `csv` 存放原始实验日志，`pic` 存放后续分析生成的图和表。

## 4. 验证结果

### 4.1 构建验证

已执行：

```bash
cmake --build build --target Teleh4zZAxisCrossDomainTest -j4
```

结果：构建通过。

### 4.2 25 秒记录验证

已执行：

```bash
SF_AUTOTEST_DURATION=0.2 scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless
```

该命令故意模拟容器中残留 `SF_AUTOTEST_DURATION=0.2` 的情况。修正后，脚本在未显式传入 `--duration` 时会覆盖为 25 秒。

终端显示：

```text
[INFO] Teleh4z Z-axis CSV log=1, dir=..., duration=25s
```

生成样例：

```text
/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/csv/teleh4z_z_axis_cross_domain_20260706_202903.csv
```

验证结果：

```text
CSV 行数：5001
最后时间：25 s
最后阶段：S2_AIR_HOVER
```

这说明记录覆盖了水下保持、跨域上升和空中悬停三个阶段。

### 4.3 时间戳验证

短测生成样例：

```text
teleh4z_z_axis_cross_domain_20260706_203308.csv
```

该文件名与北京时间一致，说明容器 UTC 时区导致的 8 小时偏移问题已修正。

## 5. 当前状态

当前 Stonefish Z 轴跨域 CSV 记录链路已经具备以下能力：

- 默认 25 秒完整记录
- 支持命令行覆盖记录时长
- 支持容器和宿主路径自动适配
- 支持手动指定 CSV 输出目录
- CSV 表头与 PX4 / Gazebo 跨域日志对齐
- 文件名时间戳固定为北京时间
- 实验输出目录已纳入 `.gitignore`

这使得后续工作可以直接围绕 CSV 进行：

- 单次 Stonefish trial 指标计算
- Stonefish 与 Gazebo/PX4 数据对齐
- Z、Vz、姿态、推力和事件时间对比
- 论文图表和表格自动生成

## 6. 使用方式

### 6.1 默认 25 秒记录

```bash
scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless
```

或图形模式：

```bash
scripts/sim.sh Teleh4zZAxisCrossDomainTest
```

### 6.2 指定记录时长

```bash
scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless --duration 30
```

### 6.3 指定 CSV 目录

```bash
SF_ZAXIS_CSV_DIR=/tmp/zaxis_csv scripts/sim.sh Teleh4zZAxisCrossDomainTest --headless
```

### 6.4 检查输出是否完整

25 秒、200 Hz 记录理论上约为：

```text
1 行表头 + 5000 行数据 = 5001 行
```

可检查：

```bash
wc -l Tests/Teleh4zZAxisCrossDomainTest/csv/teleh4z_z_axis_cross_domain_*.csv
```

最后一行 `time_s` 应接近或等于 `25`。

## 7. 注意事项

1. 如果显式传入 `--duration 0.2`，仍会生成约 40 行 CSV，这是预期行为。
2. 如果图形模式中手动提前关闭窗口，CSV 会只记录到关闭时刻。
3. 旧文件名中出现 `12xxxx` 的 CSV 是时区修复前的产物，不代表当前逻辑。
4. `notes` 字段中包含 Stonefish 侧扩展调试信息，但不改变标准列数量。
5. 目前 CSV 记录每个仿真步都写一行，25 秒约 5000 行，数据量可控。

## 8. 后续建议

- 将当前 Stonefish CSV 与 Gazebo/PX4 CSV 统一纳入 Z 轴跨域分析脚本。
- 在后处理阶段自动筛选最新有效 CSV，避免误选短测文件。
- 对 CSV 增加 trial_id / condition 的命令行配置，便于批量实验。
- 在分析报告中区分“短测验证文件”和“正式 25 秒 trial 文件”。
- 如果后续需要大批量实验，可增加 CSV stride 参数，降低记录频率和文件大小。

## 9. 小结

本阶段完成了 Teleh4z Z 轴跨域实验记录链路的工程化整理。现在 Stonefish 侧可以稳定生成与 PX4 / Gazebo 格式对齐的 25 秒跨域 CSV，并解决了容器路径、残留环境变量和时区导致的常见复现实验问题。

该工作为后续 sim2sim 对比、论文图表生成和跨域推进器模型标定提供了更可靠的数据基础。
