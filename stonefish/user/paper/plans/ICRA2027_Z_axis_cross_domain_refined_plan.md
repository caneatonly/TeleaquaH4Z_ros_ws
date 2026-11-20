# ICRA 2027 Teleh4z Z 轴受约束跨域实验细化计划

**日期**: 2026-07-02  
**目标节点**: 2026-08-15 前完成主要工作闭环  
**投稿假设**: 仍按旧计划中的 2026-09-15 截稿倒排，直到 ICRA 2027 官方 CFP 确认

## 1. 目标收缩与论文定位

当前阶段不再把目标设为完整 6 自由度自由跨域，而是收缩为：

- **受约束 Z 轴跨域**：锁定或强约束 XY/yaw，以 Z 轴穿越水面为主任务。
- **sim2sim 同输入重放**：Stonefish 与 Gazebo 执行同一条脚本化输入，并比较状态响应。
- **有限 sim2real 验证**：实机实验优先验证关键事件、趋势和恢复过程，而不是追求大规模统计。

论文主张应表述为：Stonefish 能在受控空海跨域评测协议下，更合理地复现真实空海界面附近的主要动力学趋势。不要夸大为“完全精确复现实机”。

## 2. 证据链设计

主实验不是“只有一个实验”，而是一个 Z 轴跨域实验族，拆成四层证据：

| 层级 | 目的 | 主要交付物 |
|---|---|---|
| 可控跨域能力 | 证明 Teleh4z 能完成受约束入水/出水任务 | 单次任务视频、日志、轨迹 |
| sim2sim 一致性 | 证明 Stonefish 与 Gazebo 在同输入下有可比较响应 | Z/vz/姿态/事件时间对比图 |
| sim2real 趋势验证 | 证明 Stonefish 与实机关键趋势一致 | 实机 trial 与仿真 envelope 对比 |
| 扰动与边界 | 说明模型适用范围和失败边界 | 浮力偏置、界面扰动、失败案例 |

手柄控制保留为演示能力和调试入口；论文实验必须使用固定脚本控制，以保证可重复、可对齐、可统计。

## 3. 跨域脚本协议

所有平台优先执行同一条时间线。若实机风险较高，实机先执行 S0-S3，仿真保留 S0-S5 完整往返。

| 阶段 | 时间 | 内容 | 目的 |
|---|---:|---|---|
| S0 初始化 | 0-5 s | 水面上方静止或定高 | 估计初始偏差和传感器噪声 |
| S1 空中下降 | 5-15 s | 按 `z_ref(t)` 下降，XY/yaw 保持约束 | 验证空中垂向控制 |
| S2 触水/入水 | 15-25 s | 穿越气液界面 | 观察跨域关键瞬态 |
| S3 水下保持 | 25-40 s | 目标深度保持 | 验证浮力/阻尼/水下稳定性 |
| S4 出水上升 | 40-55 s | 从水下上升穿越界面 | 验证反向跨域 |
| S5 空中恢复 | 55-65 s | 回到水面上方目标高度 | 验证恢复过程 |

同输入重放要求：

- 使用同一条 `z_ref(t)` 或同一高层命令表。
- 控制器参数、初始状态定义、扰动表在 Stonefish/Gazebo 中保持一致。
- 优先记录高层命令；必要时同时记录电机/推力命令，便于解释控制差异。
- Gazebo 当前水下旁路可以用于仿真实验，但日志和论文中必须标注控制注入来源。

## 4. 工况与重复次数

八月中旬前优先完成 **Nominal 全链路**，再扩展到扰动工况。

| 工况 | 含义 | 八月中旬目标 |
|---|---|---|
| Nominal | 标称质量、浮力、控制参数、静水面 | 必须完成 |
| Buoyancy-shift | 浮力或重心轻微偏置 | 仿真优先，可选实机 |
| Interface-disturbance | 入水速度、波面或界面扰动变化 | 仿真优先，可选实机 |

重复次数分层：

| 平台 | 最低验收 | 论文推荐 |
|---|---:|---:|
| Stonefish | 每工况 5 次 | 每工况 10-20 次 |
| Gazebo | 每工况 5 次 | 每工况 10-20 次 |
| 实机 | Nominal 3 次 | 每可行工况 3-5 次 |

所有指标必须按 trial 单独计算，再统计 `mean +/- std`；不要把所有数据点拼接后一次性计算指标。

## 5. 数据协议

统一 CSV 字段至少包含：

```text
time_s,source,trial_id,condition,z_m,z_ref_m,vz_mps,
roll_rad,pitch_rad,yaw_rad,command,m0,m1,m2,m3,
domain_state,event_label
```

推荐扩展字段：

```text
az_mps2,wx_radps,wy_radps,wz_radps,
thrust_N,force_z_N,depth_m,submersion_ratio,
control_source,notes
```

约定：

- `time_s` 从脚本启动归零，单调递增。
- `source` 取值为 `stonefish`、`gazebo`、`real`。
- `domain_state` 取值为 `air`、`transition`、`water`。
- `event_label` 用于标注 `start`、`contact_surface`、`fully_submerged`、`exit_surface`、`end`。
- 坐标系和 Z 轴方向必须在数据 README 中明确；三方数据进入对比脚本前必须统一到同一约定。

## 6. 时间对齐与数据处理

时间对齐采用双锚点：

- **command-time aligned**：`t=0` 为脚本启动，展示完整任务响应。
- **event-time aligned**：`t_contact_surface=0`，展示界面附近瞬态差异。

处理流程：

1. 保留原始日志，不覆盖。
2. 统一字段名、单位和 Z 轴方向。
3. 清理非单调时间戳、重复时间戳和明显断点。
4. 重采样到 50 Hz 或 100 Hz 的统一时间轴。
5. 位置使用线性插值；控制命令使用零阶保持；速度/加速度优先由滤波后位置计算。
6. 异常值处理规则固定，所有平台使用同一套参数。
7. 输出处理后 CSV、指标 JSON/CSV、图表 PDF/PNG。

## 7. 指标体系

| 类别 | 指标 | 目的 |
|---|---|---|
| 轨迹误差 | RMSE、MAE、NRMSE、max error | 衡量 Z 轴轨迹一致性 |
| 事件误差 | contact/submerged/exit time error | 衡量跨界面事件一致性 |
| 稳定性 | peak roll/pitch、settling time、velocity drop | 衡量界面冲击和恢复 |
| 控制代价 | command integral、thrust impulse、success rate | 衡量控制输入是否可比较 |
| 趋势一致性 | Pearson/Spearman 或互相关峰值 | 衡量动态趋势是否一致 |

论文中建议同时报告 Stonefish-Gazebo gap 和 Stonefish-real gap。Gazebo 如果在界面瞬态上误差更大，应作为模型差异讨论，而不是隐藏。

## 8. 图表设计

主论文建议保留 5-6 个核心图表：

| 图表 | 内容 | 目的 |
|---|---|---|
| Fig. 1 | Teleh4z、Z 轴约束装置、空/水/界面任务示意 | 说明实验系统 |
| Fig. 2 | S0-S5 时间线与 Stonefish/Gazebo/Real 重放框架 | 说明协议可复现 |
| Fig. 3 | Z 轨迹均值 + 误差带，含目标轨迹 | 展示主结果 |
| Fig. 4 | 入水/出水局部放大，标注事件竖线 | 展示跨域瞬态 |
| Fig. 5 | 事件时间误差箱线图或柱状图 | 展示统计一致性 |
| Table 1 | RMSE、NRMSE、事件误差、success rate | 汇总定量指标 |

绘图风格固定：

- Real：黑色或深灰。
- Stonefish：蓝色。
- Gazebo：橙色。
- 目标轨迹：灰色虚线。
- 均值用实线，误差带用半透明填充。
- 矢量 PDF 优先；位图至少 300 dpi。
- 图中必须有单位、图例、事件标注；图例不得遮挡关键数据。

## 9. Skills And Tools

不推荐为了“使用 skill”而强行引入不匹配 skill。当前正式可用 skills 中，`imagegen`、`openai-docs`、`plugin-creator`、`skill-creator`、`skill-installer` 与本实验设计/数据处理/绘图任务不直接匹配，因此本阶段不使用专用 skill。

后续实现阶段可以使用 multi-agent 子任务做专项审查，例如：

- 实验设计审查。
- 数据处理审查。
- 绘图规范审查。
- 代码验收审查。

这些属于子代理分工，不是专用 skill。

数据处理与绘图采用成熟公开工具：

- pandas `read_csv`：CSV 读取与表格处理。来源：https://pandas.pydata.org/docs/reference/api/pandas.read_csv.html
- SciPy `signal.correlate`：互相关对齐和趋势延迟分析。来源：https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.correlate.html
- Matplotlib style/rcParams：论文图统一风格。来源：https://matplotlib.org/stable/users/explain/customizing.html

## 10. 2026-08-15 前工作安排

| 时间 | 目标 | 交付物 |
|---|---|---|
| 2026-07-02 至 2026-07-07 | 冻结协议和日志格式 | 脚本阶段、CSV schema、验收标准 |
| 2026-07-08 至 2026-07-18 | Stonefish Z 轴跨域自动任务 | Nominal 单次 S0-S5 成功日志 |
| 2026-07-19 至 2026-07-28 | Gazebo 同输入重放 | Gazebo Nominal 日志与初步对比 |
| 2026-07-29 至 2026-08-06 | 数据处理与图表管线 | 指标表、Z 轨迹图、事件图 |
| 2026-08-07 至 2026-08-12 | 实机最低可行验证 | 3 次 Nominal 或 S0-S3 数据 |
| 2026-08-13 至 2026-08-15 | 结果冻结和导师评审 | 第一版论文实验结果包 |

## 11. 风险与保底

| 风险 | 影响 | 保底策略 |
|---|---|---|
| 实机无法安全出水 | 缺少完整往返 sim2real | 实机只做 S0-S3，仿真做 S0-S5 |
| Gazebo 跨域不稳定 | sim2sim 不完整 | Gazebo 作为同输入基线，明确模型限制 |
| 事件时间难以自动检测 | 指标不稳定 | 允许半自动标注，但规则必须固定 |
| 重复次数不足 | 统计说服力降低 | 至少完成 Nominal 最低验收，再扩展工况 |
| 图表过多过散 | 论文叙事弱 | 主文只放 5-6 张核心图，其余放补充 |

