# Teleh4z Z 轴受约束跨域实验验收标准

**日期**: 2026-07-02  
**用途**: 在 Stonefish/Gazebo Z 轴约束跨域初步实现后，用本文件验收实验脚本、日志、数据处理、指标和图表是否达到论文实验要求。

## 1. 总体验收目标

验收目标不是证明 Stonefish、Gazebo、实机曲线完全重合，而是确认：

- 跨域任务可重复执行。
- 三方数据格式统一、时间可对齐。
- 处理流程可复现。
- 指标能定量展示趋势一致性和差异来源。
- 图表能支撑论文结论。

最低通过标准：

```text
[ ] Stonefish 完成 Nominal 工况 S0-S5 至少 5 次
[ ] Gazebo 完成 Nominal 工况同输入任务至少 5 次
[ ] 实机完成 Nominal 工况至少 3 次，若风险高可先完成 S0-S3
[ ] 三方日志可转换为统一 CSV schema
[ ] 可生成第一版指标表和核心图
```

## 2. Stonefish 验收

功能验收：

- 能执行统一 S0-S5 脚本：初始化、空中下降、触水/入水、水下保持、出水、空中恢复。
- 跨域过程使用空中旋翼作为主要驱动；若存在辅助水下推进器参与，必须在日志中标注。
- 机器人不得出现数值发散、非物理弹飞、长时间姿态失控。
- 每次 trial 能正常开始、记录、结束，并保存唯一文件名。

日志验收：

- 至少记录 `time_s, z_m, z_ref_m, vz_mps, roll_rad, pitch_rad, yaw_rad, command, m0..m3, domain_state, event_label`。
- 事件标签可自动或半自动提取，至少包含 `contact_surface`、`fully_submerged`、`exit_surface`。
- 记录仿真步长、日志采样率、控制参数、工况参数和 trial 编号。

最低效果：

- Nominal 工况至少 5 次重复。
- 每次 trial 均完成 S0-S5，或失败原因可被日志解释。
- Z 轨迹与 `z_ref(t)` 同向变化，入水/出水事件时刻可识别。

## 3. Gazebo 验收

功能验收：

- 能执行与 Stonefish 相同的 `z_ref(t)` 或同一高层命令表。
- Gazebo/PX4/ROS2 时间戳可导出，并能转换到统一 `time_s`。
- 空中旋翼控制和水下旁路控制来源必须在日志中标注。
- 若使用 ROS2 水推旁路，记录 `control_source=ros2_bypass`；若使用 PX4 原生链路，记录 `control_source=px4_native`。

日志验收：

- 至少导出位姿、姿态、速度或可由位姿计算速度。
- 至少导出高层命令或电机/servo 命令。
- 记录 ROS2 topic/rosbag 名称、Gazebo topic 名称、PX4 模式状态。

最低效果：

- Nominal 工况至少 5 次重复。
- 能与 Stonefish 进入同一数据处理脚本。
- 即使界面瞬态差异明显，也必须能解释差异来自模型、控制链路或参数。

## 4. 实机验收

安全验收：

- 先完成空载或低风险流程检查，再执行有动力跨域实验。
- 有安全绳、急停、人员分工和水池边界保护。
- 若完整出水风险高，实机先执行 S0-S3，不强制 S4-S5。

数据验收：

- 至少记录 Z 位置或可换算深度、姿态、控制输入、时间戳。
- 动捕、压力计、IMU、ROS2 日志之间需说明时间同步方式。
- 视频可作为事件辅助标注，但不能替代主数据。

最低效果：

- Nominal 工况至少 3 次。
- 能识别触水、入水保持、恢复或结束事件。
- 能与仿真数据形成至少一张 Z 轨迹对比图和一张事件时间/稳定性指标图。

## 5. CSV Schema 验收

统一 CSV 最低字段：

```text
time_s,source,trial_id,condition,z_m,z_ref_m,vz_mps,
roll_rad,pitch_rad,yaw_rad,command,m0,m1,m2,m3,
domain_state,event_label
```

推荐字段：

```text
az_mps2,wx_radps,wy_radps,wz_radps,
thrust_N,force_z_N,depth_m,submersion_ratio,
control_source,notes
```

字段要求：

- `time_s` 单位为秒，从脚本开始归零，单调递增。
- `source` 只能为 `stonefish`、`gazebo`、`real`。
- `condition` 至少支持 `nominal`、`buoyancy_shift`、`interface_disturbance`。
- `domain_state` 使用 `air`、`transition`、`water`。
- 缺失值使用空值或 `NaN`，不得用 `0` 伪装缺失。
- 单位不得在同一列中混用。

## 6. 数据处理验收

原始数据：

- 原始日志必须保留，不覆盖。
- 处理后数据单独保存，文件名能追溯到原始 trial。
- 每次处理生成参数记录，包括采样率、滤波参数、插值方法、异常值比例。

时间同步：

- 统一到 command-time：脚本启动为 `t=0`。
- 统一到 event-time：触水事件为 `t_contact_surface=0`。
- 不允许直接比较不同时间戳上的数据点。
- 重采样到 50 Hz 或 100 Hz。

插值规则：

- 位置：线性插值，必要时可比较三次样条但默认固定线性插值。
- 控制命令：零阶保持。
- 力/推力：线性插值。
- 速度/加速度：优先由滤波后位置计算。

异常值规则：

- 时间戳倒退、重复、跳变必须处理。
- 孤立位置尖峰可用中值/Hampel 滤波处理。
- 异常值比例小于 5% 为通过；5%-10% 需说明；超过 10% 的 trial 不作为主结果。
- 所有来源使用同一套滤波和异常值参数，不为某个平台单独调参。

## 7. 指标验收

每个 trial 至少计算：

```text
RMSE_z
MAE_z
NRMSE_z
MaxAE_z
contact_time_error
fully_submerged_time_error
exit_time_error
peak_roll
peak_pitch
settling_time
success
```

推荐额外计算：

```text
Pearson_r
Spearman_rho
cross_correlation_peak
cross_correlation_lag
velocity_drop_ratio
command_integral
thrust_impulse
```

统计要求：

- 指标先按 trial 计算，再对 trial 统计 `mean +/- std`。
- 不得把多个 trial 的所有数据点拼接后直接计算一个总体 RMSE。
- 事件误差同时报告 command-time aligned 和 event-time aligned 情况。
- 对 Stonefish-Gazebo、Stonefish-real、Gazebo-real 分别计算差异。

## 8. 图表验收

必须生成的核心图：

| 图 | 内容 | 验收重点 |
|---|---|---|
| Z 轨迹主图 | `z(t)` 均值 + 误差带 + `z_ref(t)` | 展示主趋势 |
| 界面局部图 | 入水/出水附近放大 | 展示瞬态差异 |
| 事件误差图 | contact/submerged/exit 时间误差 | 展示事件一致性 |
| 稳定性图 | peak roll/pitch 或 settling time | 展示恢复能力 |
| 指标表 | RMSE/NRMSE/success rate 等 | 支撑论文结论 |

绘图规范：

- Real：黑色或深灰。
- Stonefish：蓝色。
- Gazebo：橙色。
- 目标轨迹：灰色虚线。
- 坐标轴必须有单位。
- 同一论文中颜色、线型、字体保持一致。
- 关键事件用竖线标注，并在图注说明。
- 图例不得遮挡关键数据。
- 主图展示均值和误差带，完整 trial 曲线放补充材料。
- 矢量 PDF 优先；PNG 至少 300 dpi。
- 单栏图宽约 85 mm，双栏图宽约 170-180 mm。

## 9. 论文结论验收

允许的结论：

- Stonefish、Gazebo、实机在受约束 Z 轴跨域任务中表现出可比较的主要动力学趋势。
- Stonefish 在气液界面附近的速度衰减、恢复过程或事件时间上更接近实机。
- Gazebo 能作为同输入基线，但其界面瞬态和流体阻尼差异需要明确讨论。

避免的结论：

- 不说 Stonefish 完全精确复现实机。
- 不说一个工况足以证明所有空海跨域场景。
- 不隐藏 Gazebo 水下旁路或模型简化。
- 不用纯视觉相似性代替指标。

建议表述：

> Stonefish、Gazebo 与实机数据在受约束 Z 轴跨介质运动中表现出一致的主要动力学趋势。Stonefish 在界面过渡阶段对速度变化和恢复过程的预测更接近实机结果；Gazebo 能反映整体运动趋势，但在流体阻尼和界面瞬态方面存在可解释偏差。

## 10. 最终检查清单

```text
[ ] Stonefish Nominal 至少 5 次 S0-S5
[ ] Gazebo Nominal 至少 5 次同输入任务
[ ] 实机 Nominal 至少 3 次，或明确风险下的 S0-S3
[ ] 三方 CSV 字段统一
[ ] 时间单位、坐标系、Z 轴方向明确
[ ] 原始数据和处理后数据分开保存
[ ] 采样率记录完整
[ ] 三方数据已重采样到统一时间轴
[ ] 插值方法明确
[ ] 异常值处理规则固定且可复现
[ ] 滤波参数固定且有说明
[ ] 至少计算 RMSE、MAE、NRMSE
[ ] 至少计算相关性或互相关指标
[ ] 至少计算事件时间误差
[ ] 至少计算 peak roll/pitch 或 settling time
[ ] 图中包含均值和误差带
[ ] 图例、单位、字体、线宽符合论文规范
[ ] Stonefish、Gazebo、实机的模型差异有解释
[ ] 结论聚焦“趋势一致”和“事件可比较”
```

