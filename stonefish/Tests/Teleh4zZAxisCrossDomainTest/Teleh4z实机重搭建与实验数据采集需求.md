# Teleh4z 实机重搭建与 Z 轴跨域实验数据采集需求

**文档状态**：工程实施需求  
**适用对象**：硬件工程师、嵌入式/PX4 工程师、实验与数据处理工程师  
**控制器原则**：PX4 为唯一关键控制器和原始数据记录中心

---

## 1. 需求目标

1. 支持水下保持 → 跨越自由液面上浮 → 空中悬停（`UP`），及反向（`DOWN`）。
2. 空气旋翼、水下推进器和机臂舵机均接入 PX4 主控制链路。
3. PX4 独立完成程序烧录、任务控制、状态记录和 ULog 导出。
4. Arduino 不得承担 PX4 数据转发、关键控制中继或日志汇聚。
5. 每次正式实验产出可追溯的原始 ULog、外部传感器数据、视频、参数和标准化 CSV。

## 2. 仿真基线（摘要）

当前仿真入口：
- `Tests/Teleh4zZAxisCrossDomainTest` — 正向 Z 轴跨域（水下→空中）
- `Tests/Teleh4zZAxisCrossDomainReverseTest` — 反向（空中→水下）
- `Teleh4zZAxisOpenLoopThrustTest` / `Teleh4zStaticFreeSurfaceTest` — 辅助实验

仿真可直接获得的变量（浮力、湿表面积、单桨推力等）不能全部照搬到实机。实机需区分 PX4 原生可记录、需额外传感器、以及只能通过标定/反演获得的三类数据。

## 3. 控制与记录架构（要点）

- PX4 是唯一控制中心和 ULog 记录中心。
- Arduino 如保留，仅作非关键外设，不得在控制闭环内。
- 空气旋翼（`air_0`–`air_3`）、水下推进器（`water_0`–`water_3`）、机臂舵机（`arm_left`/`arm_right`）使用固定编号，变更须同步更新接线图、PX4 参数和数据字典。

---

## 4. 实机正式实验任务

本轮正式任务分为两个独立方向，首轮验收不要求连续往返。

### 4.1 `UP`：水下到空中

| 阶段 | 内容 |
|------|------|
| UP-0 | 上电与 PX4 preflight |
| UP-1 | 水模式确认，机臂收回，水下推进器待命 |
| UP-2 | 水下定深保持 |
| UP-3 | 机臂展开并确认到位 |
| UP-4 | 跨越自由液面，上浮到空中目标高度 |
| UP-5 | 空中悬停 |
| UP-6 | 记录结束、降功率、回收 |

**关键要求：**
- 机臂展开须记录目标角度、实际角度和到位事件。
- 机臂未到位时，空气旋翼不得进入工作状态。
- 跨域期间须记录水下推进器、空气旋翼和机臂的实际命令。
- 展开策略（水下展开 vs 接近液面展开）由工程师评估，但须满足日志和互锁要求。

### 4.2 `DOWN`：空中到水下

| 阶段 | 内容 |
|------|------|
| DOWN-0 | 上电与 PX4 preflight |
| DOWN-1 | 空模式确认，机臂展开，空气旋翼空中悬停 |
| DOWN-2 | 下降接近自由液面 |
| DOWN-3 | 通过自由液面进入水下 |
| DOWN-4 | 水下推进器接管并确认水下模式 |
| DOWN-5 | 水下定深保持 |
| DOWN-6 | 记录结束、降功率、回收 |

**关键要求：**
- 空气/水下推进器交接须有目标模式、实际模式和交接事件。
- 水下推进器接管前须确认水下动力有效且空气旋翼进入安全状态。
- 完全入水、机臂状态和水下保持开始时间须可从日志识别。

### 4.3 低风险前置实验（正式跨域前必须完成）

1. PX4 烧录、参数导出、ULog 写入测试
2. 空气旋翼干式单桨及多桨低速同步测试
3. 水下推进器单桨及混控测试
4. 机臂展开/收回/限位/堵转/断电恢复测试
5. 空气/水下执行器互斥测试
6. 电池、电压、电流、温度和 SD 卡持续写入测试
7. 静态漂浮、自由液面浸没和姿态观测
8. 单推进器空气/水下/跨界推力标定
9. 安全绳、急停、低推力跨域测试

---

## 5. 模式互锁（核心规则）

| 模式 | 允许 | 禁止 | 机臂 |
|------|------|------|------|
| 水模式 | 水下推进器输出 | 空气旋翼须停转 | 应收回 |
| 空模式 | 空气旋翼输出 | 水下推进器须停转 | 应展开 |

每次模式切换须记录：目标/实际模式、机臂角度、执行器命令/输出、切换时间和失败原因。不能仅根据机臂位置或单桨转速推断域状态。

---

## 6. 统一数据协议

### 6.1 坐标和单位（核心约定）

统一采用水面相对坐标：`z=0` 为水面，水下为正、空中为负。三维位置/速度/角速度/加速度均须保留，不能只记录 Z 轴。

| 变量 | 中文名 | 约定/单位 | 主要来源 |
|------|--------|-----------|----------|
| `x_m, y_m, z_m` | 机体三轴位置 | 米；z=0 水面，水下正、空中负 | PX4 状态估计/外部定位 |
| `x_ref_m, y_ref_m, z_ref_m` | 三轴目标位置 | 米；同坐标系 | 任务控制器 |
| `vx_mps, vy_mps, vz_mps` | 三轴线速度 | 米每秒；vz 向下为正 | PX4 状态估计 |
| `roll_rad, pitch_rad, yaw_rad` | 姿态角 | 弧度；同时保留四元数 | PX4 姿态估计 |
| `wx_radps, wy_radps, wz_radps` | 三轴角速度 | 弧度每秒 | PX4 IMU |
| `ax_mps2, ay_mps2, az_mps2` | 三轴线加速度 | 米每二次方秒；须注明坐标系 | PX4 IMU/估计 |
| `alpha_x_radps2, ...` | 三轴角加速度 | 弧度每二次方秒；离线微分 | 高频 IMU 后处理 |
| `depth_m` | 水下深度 | 米；水面以下为正 | 压力传感器/PX4 |
| `current_A` | 电流 | 安培 | 电源/ESC telemetry |
| `voltage_V` | 电压 | 伏特 | 电源/ESC telemetry |
| `temperature_C` | 温度 | 摄氏度 | PX4/电源/ESC |
| `rpm` | 转速 | 每分钟转数 | ESC telemetry/转速传感器 |
| `air_thrust_i_N` | 第 i 个空气旋翼推力 | 牛顿；轴向机械推力 | 台架标定/ESC-RPM 模型 |
| `water_thrust_i_N` | 第 i 个水下推进器推力 | 牛顿；轴向机械推力 | 水下台架/ESC-RPM 模型 |
| `air_thrust_total_N` | 空气总推力 | 牛顿；四桨代数和 | 单桨求合/模型 |
| `water_thrust_total_N` | 水下总推力 | 牛顿；四桨代数和 | 单桨求合/模型 |
| `buoyancy_z_N` | Z 方向浮力 | 牛顿；标定/模型/反演 | 静态标定/排水体积 |
| `drag_z_N` | Z 方向阻力 | 牛顿；拖曳实验/反演 | 拖曳/力传感器 |
| `force_z_N` | 机体 Z 方向合力 | 牛顿；派生量，注明坐标系 | 力传感器/模型/反演 |

**重要说明：**
- 推力指旋翼/螺旋桨对机体产生的机械轴向力，不是电机电流或命令。无实机推力传感器时须标记为 `calibrated`、`model` 或 `inferred`，不能伪装成直接测量值。
- 浮力和阻力在自由动态跨域实验中通常无法分别直接测量，主要来自静态标定或后处理反演。
- 姿态内部优先保留四元数；CSV 输出 RPY 同时在原始文件中保留四元数，避免欧拉角跳变。
- 缺失值留空或用 `NaN`，不能用 0 伪装。

### 6.2 标准化 CSV 核心字段

```text
time_s, source, trial_id, condition,
x_m, y_m, z_m, x_ref_m, y_ref_m, z_ref_m,
vx_mps, vy_mps, vz_mps,
roll_rad, pitch_rad, yaw_rad,
wx_radps, wy_radps, wz_radps,
ax_mps2, ay_mps2, az_mps2,
depth_m,
domain_state, event_label,
px4_nav_state, arming_state, air_water_mode, failsafe,
control_source, notes
```

### 6.3 执行器与电源扩展字段

```text
air_cmd_0..3, water_cmd_0..3,
air_rpm_0..3, water_rpm_0..3,
air_current_0_A..3_A, water_current_0_A..3_A,
arm_left_cmd_rad, arm_right_cmd_rad,
arm_left_pos_rad, arm_right_pos_rad,
arm_left_at_limit, arm_right_at_limit,
battery_voltage_V, battery_current_A, battery_temperature_C,
air_bus_voltage_V, water_bus_voltage_V
```

### 6.4 事件标签

```text
start, preflight_ok, armed,
water_mode_confirmed, air_mode_confirmed,
arm_deploy_start, arm_deployed, arm_retract_start, arm_retracted,
contact_surface, fully_submerged, exit_surface,
handover_to_air, handover_to_water,
hover_stable, failsafe, emergency_stop, end
```

## 7. 采样与时间同步

| 数据组 | 最低频率 | 来源 |
|--------|----------|------|
| IMU/加速度 | 200 Hz | PX4 原生 |
| 姿态/速度/控制目标 | 100 Hz | PX4 |
| 执行器命令/输出 | 50 Hz | PX4 actuator/ESC |
| 深度/压力 | 50 Hz | 压力传感器 |
| 机臂角度 | 50 Hz | PX4/反馈接口 |
| RPM / 电流 | 50 Hz | ESC telemetry |
| 电源/温度 | 10–20 Hz | PX4/电源监测 |
| 外部视频 | 30–60 fps | 外部相机 |

时间同步须记录 PX4 boot time、实验 UTC 起始时间、传感器时间戳和视频同步标记。推荐使用 PX4 可见 LED 作为硬件同步标记。

## 8. 仿真量与实机可测性

- **PX4 可直接记录**：IMU、姿态、速度、控制输出、导航状态、电池、ULog。
- **需额外传感器**：机臂实际角度/到位、单桨 RPM/电流、深度、外部定位、浸没率。
- **不宜直接在线测量**（用标定/反演替代）：真实浮力、湿表面积、六维水动力、单桨真实推力/反扭矩、通气/空化。

## 9. 验收标准

- PX4 独立完成烧录、参数导出和 ULog 记录。
- 执行器编号唯一，空气/水下互斥通过台架测试。
- 每个方向 ≥3 次有效 trial，失败 trial 须能通过日志解释原因。
- 原始 ULog、外部数据、视频、metadata 和标准化 CSV 均可追溯到同一 `trial_id`。
- 能输出 Z 轨迹、速度、姿态、跨域事件时间、执行器输出和能耗。

## 10. 统计指标

每个 trial 至少计算：RMSE_z、MAE_z、MaxAE_z、contact_time、fully_submerged_time、exit_time、peak_roll/pitch、settling_time、XY_drift、transition_duration、thrust_impulse、energy_consumption、mode_switch_latency、success/failure。

## 11. 工程实施顺序

1. 冻结编号 → 2. PX4 通道与供电设计 → 3. 互斥与互锁 → 4. SD 卡/ULog/时间同步测试 → 5. 台架测试 → 6. 静态漂浮与视频采集 → 7. 推力标定 → 8. `UP` 低风险实验 → 9. `DOWN` 低风险实验 → 10. 数据标准化与指标计算 → 11. 双向往返实验

## 12. 关键边界

- PX4 是唯一关键控制器；Arduino 不承担数据汇聚。
- 不要求直接测量完整六维水动力，允许标定和间接估计。
- 初期可使用安全绳/导向装置，但须在 metadata 中标注，结果不能直接宣称自由航行性能。
- 统一字段适配和 PX4 原生水下控制属于后续工程任务。
