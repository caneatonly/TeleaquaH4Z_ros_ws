# Teleh4z 自由漂浮动力学验证实验进度报告 (v1.0)

**项目**: Stonefish仿真框架
**机器人**: Teleh4z (水空跨域机器人)
**日期**: 2026年5月11日
**状态**: 仿真数据采集完成，数据分析工具可用

---

## 一、实验背景与目标

### 1.1 背景

Teleh4z 水空跨域机器人已初步集成到 Stonefish 仿真器中，目前仅机体模型完成集成，推进器等执行器尚未完全部署。在 `Tests/Teleh4zTest/` 中，机器人处于完全自由漂浮状态。

### 1.2 目标

通过对比仿真与实机在相同海况下自由漂浮的动力学参数，验证 Stonefish 仿真器的物理准确性：
- **若参数变化趋势相近** → 仿真器有效，可用于后续控制算法开发
- **若参数变化趋势差异显著** → 需调整仿真器参数（流体动力学系数、质量属性等）

### 1.3 科学价值

- 验证仿真器的流体动力学模型准确性
- 为后续推进器控制和跨介质运动研究奠定基础
- 建立仿真-实机对比验证的方法论框架

---

## 二、实验设计

### 2.1 测试场景

**测试条件：** 自由漂浮（无推进器输入）

### 2.2 采集参数

| 类别 | 参数 | 单位 | Stonefish API |
|------|------|------|---------------|
| 位置 | x, y, z | m | `getCGTransform().getOrigin()` |
| 姿态 | roll, pitch, yaw | rad | `quatToEuler(getTransform().getRotation())` |
| 线速度 | vx, vy, vz | m/s | `getLinearVelocity()` |
| 角速度 | wx, wy, wz | rad/s | `getAngularVelocity()` |
| 线加速度 | ax, ay, az | m/s² | `getLinearAcceleration()` |
| 角加速度 | αx, αy, αz | rad/s² | `getAngularAcceleration()` |
| 流体力 | 浮力、阻力、力矩 | N, Nm | `getHydrodynamicForces()` |
| 浸湿面积 | Swet | m² | `getWettedSurface()` |
| 浸没体积 | Vsub | m³ | `getSubmergedVolume()` |

### 2.3 海况配置（标准 4 级）

| 海况等级 | 波高 (m) | 流速 (m/s) | 说明 |
|----------|----------|------------|------|
| 静水 (calm) | 0.0 | 0.0 | 无波浪、无水流 |
| 微浪 (light) | 0.2 | 0.1 | 轻微波浪、缓慢水流 |
| 中浪 (moderate) | 0.5 | 0.3 | 中等波浪、明显水流 |
| 大浪 (heavy) | 1.0 | 0.5 | 较大波浪、强水流 |

### 2.4 试验配置

- 每级海况：3 次重复试验
- 单次试验时长：60 秒
- 采样频率：20 Hz（可配置）
- 物理仿真频率：200 Hz

---

## 三、实现工作

### 3.1 新增文件

**C++ 源码** (`Tests/Teleh4zDynamicsValidation/`):

| 文件 | 功能 |
|------|------|
| `SeaConditionConfig.h` | 海况配置结构体，含4级预设 |
| `DynamicsLogger.h/cpp` | 数据记录器，CSV格式输出 |
| `DynamicsValidationTestManager.h/cpp` | 测试管理器，场景构建和数据采集 |
| `main.cpp` | 入口点，支持命令行参数和环境变量 |

**Python 脚本** (`scripts/`):

| 文件 | 功能 |
|------|------|
| `BatchTestRunner.py` | 批量测试自动化脚本 |
| `analyze_dynamics_validation.py` | 数据分析和可视化脚本 |
| `plot_experiment_single.py` | 单文件绘图脚本 |

### 3.2 核心类设计

#### SeaConditionConfig

```cpp
struct SeaConditionConfig {
    double waveHeight;        // 波高 (m)
    double currentVelocity;   // 流速 (m/s)
    double currentDirection;  // 流向 (rad)
    double waterTemperature;  // 水温 (°C)
    double waterDensity;      // 水密度 (kg/m³)
    int trialNumber;          // 试验编号
    double duration;          // 持续时间 (s)
    double samplingRate;      // 采样频率 (Hz)
    
    // 预设配置
    static SeaConditionConfig CalmWater();
    static SeaConditionConfig LightWaves();
    static SeaConditionConfig ModerateWaves();
    static SeaConditionConfig HeavyWaves();
};
```

#### DynamicsLogger

```cpp
class DynamicsLogger {
    void logDataPoint(const DynamicsDataPoint& data);
    void writeHeader();  // CSV 头部
    void finalize();     // 完成写入
    
    // 输出格式：dynamics_wave0_curr0_trial1.csv
};
```

#### DynamicsValidationTestManager

```cpp
class DynamicsValidationTestManager : public sf::SimulationManager {
    void BuildScenario() override;           // 构建场景
    void SimulationStepCompleted(dt) override; // 数据采集
    
    // 关键：记录完成后调用 std::exit(0) 退出
    // ConsoleSimulationApp 的主循环不会自动检测停止状态
};
```

### 3.3 关键技术问题解决

#### 问题1：Headless 模式段错误

**原因：** 直接调用 `StepSimulation()` 缺少必要的初始化

**解决：** 使用 `ConsoleSimulationApp` 替代手动调用

```cpp
sf::ConsoleSimulationApp app(
    "Teleh4z Dynamics Validation",
    std::string(DATA_DIR_PATH),
    manager
);
app.Run(true);  // auto-start
```

#### 问题2：仿真不自动退出

**原因：** `ConsoleSimulationApp::Loop()` 检查 `state_ != FINISHED`，但 `StopSimulation()` 只设置 `STOPPED`

**解决：** 在 `SimulationStepCompleted()` 中调用 `std::exit(0)`

```cpp
if (simulationTime_ > logDuration_) {
    logger_->finalize();
    loggingComplete_ = true;
    StopSimulation();
    std::exit(0);  // 强制退出
}
```

---

## 四、数据采集结果

### 4.1 采集完成情况

| 海况 | 试验数 | 数据点数 | 状态 |
|------|--------|----------|------|
| calm (静水) | 3 | 1157 × 3 | ✅ 完成 |
| light (微浪) | 3 | 1157 × 3 | ✅ 完成 |
| moderate (中浪) | 3 | 1157 × 3 | ✅ 完成 |
| heavy (大浪) | 3 | 1157 × 3 | ✅ 完成 |

**总计：** 12 个 CSV 文件，每个 1157 数据点（60秒 × 20Hz ≈ 1200点，去除初始化阶段）

### 4.2 数据文件位置

```
Tests/Teleh4zDynamicsValidation/dynamics_data/
├── calm/
│   ├── dynamics_wave0_curr0_trial1.csv
│   ├── dynamics_wave0_curr0_trial2.csv
│   └── dynamics_wave0_curr0_trial3.csv
├── light/
│   ├── dynamics_wave2_curr1_trial1.csv
│   ├── dynamics_wave2_curr1_trial2.csv
│   └── dynamics_wave2_curr1_trial3.csv
├── moderate/
│   ├── dynamics_wave5_curr3_trial1.csv
│   ├── dynamics_wave5_curr3_trial2.csv
│   └── dynamics_wave5_curr3_trial3.csv
├── heavy/
│   ├── dynamics_wave10_curr5_trial1.csv
│   ├── dynamics_wave10_curr5_trial2.csv
│   └── dynamics_wave10_curr5_trial3.csv
└── experiment_metadata.json
```

### 4.3 数据格式示例

```csv
# Teleh4z Dynamics Validation Data
# Condition: CalmWater
# Wave Height: 0 m
# Current Velocity: 0 m/s
# Trial Number: 1
# Sampling Rate: 20 Hz
# Duration: 60 s
#
timestamp,pos_x,pos_y,pos_z,roll,pitch,yaw,lin_vx,lin_vy,lin_vz,...
0.055000,0.001749,0.000137,-0.032447,3.141417,-0.005851,0.000083,...
```

---

## 五、数据分析工具

### 5.1 批量分析脚本

```bash
cd scripts
python3 analyze_dynamics_validation.py ../Tests/Teleh4zDynamicsValidation/dynamics_data --output ./plots
```

**生成内容：**
- `_timeseries.png` - 时间序列图（12子图）
- `_frequency.png` - FFT频谱分析
- `_stats.png` - 统计摘要表格
- `_stats.json` - 统计数据

### 5.2 单文件绘图

```bash
python3 plot_experiment_single.py /path/to/data.csv
```

### 5.3 浸湿面积和浸没体积计算

Stonefish 使用**基于网格的几何计算**：

**浸没体积：**
- 遍历网格三角面片
- 检查顶点相对于水面的深度
- 使用四面体体积公式：`V = (p01 · (p02 × p03)) / 6`
- 处理水面切割（线性插值找交点）

**浸湿面积：**
- 计算被淹没的三角面片面积
- 使用叉积公式：`A = |cross(p2-p1, p3-p1)| / 2`

**典型值：**
- `wetted_surface` ≈ 0.22 m²
- `submerged_volume` ≈ 0.001 m³ = 1 L

---

## 六、使用方法

### 6.1 单次运行

```bash
cd /home/clj/stonefish_base

# Headless 模式（推荐）
./build/Tests/Teleh4zDynamicsValidation \
    --wave 0.2 --current 0.1 \
    --duration 60 --trial 1 \
    --headless --output ./dynamics_data

# 图形模式
./build/Tests/Teleh4zDynamicsValidation \
    --wave 0.5 --current 0.3 \
    --duration 60 --trial 1
```

### 6.2 批量测试

```bash
cd scripts

# 运行所有4级海况，每级3次试验
python3 BatchTestRunner.py --trials 3 --duration 60 --headless

# 仅测试特定条件
python3 BatchTestRunner.py --conditions moderate --trials 5 --duration 120
```

### 6.3 环境变量配置

```bash
export SF_WAVE_HEIGHT=0.5
export SF_CURRENT_VEL=0.3
export SF_DURATION=60
export SF_TRIAL=1
export SF_SAMPLING_RATE=20
export SF_OUTPUT_DIR=./dynamics_data
```

---

## 七、修改的文件汇总

### 7.1 新增文件

| 文件 | 说明 |
|------|------|
| `Tests/Teleh4zDynamicsValidation/*.h/cpp` | 仿真数据采集系统 |
| `Tests/CMakeLists.txt` | 添加新编译目标 |
| `scripts/BatchTestRunner.py` | 批量测试脚本 |
| `scripts/analyze_dynamics_validation.py` | 数据分析脚本 |
| `scripts/plot_experiment_single.py` | 单文件绘图脚本 |

### 7.2 CMakeLists.txt 修改

```cmake
# Teleh4zDynamicsValidation - Free-Floating Dynamics Validation Experiment
add_executable(Teleh4zDynamicsValidation
    Teleh4zDynamicsValidation/main.cpp
    Teleh4zDynamicsValidation/DynamicsValidationTestManager.cpp
    Teleh4zDynamicsValidation/DynamicsLogger.cpp
)
target_link_libraries(Teleh4zDynamicsValidation ${CORE_LIB})
```

---

## 八、当前状态

### 8.1 已完成功能

| 功能 | 状态 |
|------|------|
| 海况配置系统 | ✅ 完成 |
| 数据记录器 | ✅ 完成 |
| 测试管理器 | ✅ 完成 |
| Headless 模式 | ✅ 完成 |
| 批量测试脚本 | ✅ 完成 |
| 数据分析脚本 | ✅ 完成 |
| 仿真数据采集 | ✅ 完成（4级海况 × 3试验） |

### 8.2 待完成工作

| 任务 | 说明 | 优先级 |
|------|------|--------|
| 实机数据采集 | 需另行安排 | 高 |
| 仿真-实机对比分析 | 需实机数据 | 高 |
| 仿真器参数调整 | 根据对比结果 | 中 |
| 验证报告撰写 | 总结实验结论 | 中 |

---

## 九、技术总结

### 9.1 ConsoleSimulationApp 特性

1. **主循环不自动退出**：`Loop()` 检查 `state_ != FINISHED`，但 `StopSimulation()` 只设置 `STOPPED`
2. **解决方案**：在仿真完成时调用 `std::exit(0)` 强制退出
3. **Quit() 是 protected**：无法从 SimulationManager 直接调用

### 9.2 数据采集要点

1. **采样频率选择**：20 Hz 足够捕捉低频系统（波浪 0.1-0.3 Hz，机器人响应 0.2-2 Hz）
2. **物理仿真频率**：200 Hz，远高于采样频率，确保数据准确
3. **CSV 格式**：包含注释行记录实验元数据

### 9.3 浸湿面积/体积计算

1. **精确几何计算**：使用实际网格面片，而非近似几何体
2. **水面切割处理**：线性插值计算被淹没部分
3. **波浪影响**：`GetDepth()` 考虑波浪高度

---

## 十、下一步计划

### 10.1 实机实验准备

1. 确定测试场地（水池/湖泊）
2. 配置传感器数据记录系统
3. 统一数据格式与仿真数据

### 10.2 对比分析方法

1. 时间对齐和插值
2. RMSE、相关系数计算
3. FFT 频谱对比
4. 生成验证报告

---

**报告生成时间**: 2026年5月11日
**报告版本**: v1.0
**实验阶段**: 仿真数据采集完成