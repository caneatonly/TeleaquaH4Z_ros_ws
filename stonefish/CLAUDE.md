# Stonefish Base 项目

## 项目简介

Stonefish Base 是基于 [Stonefish](https://github.com/patrykcieslak/stonefish) 海洋机器人仿真框架的修改版本，专注于**空海跨域策略研究**。项目新增了跨介质（空气/水）推进系统的仿真能力。

**核心特性：**
- 真实的流体动力学仿真（水下和空中）
- HybridPropellerManager：跨介质推进管理器
- 支持铰接式机器人（Featherstone 算法）
- ROS2 集成
- OpenGL 4.3+ 可视化渲染

## 目录结构

```
stonefish_base/
├── Library/                 # 核心仿真库
│   ├── include/            # 头文件（按模块组织）
│   │   ├── actuators/      # 执行器：Thruster, Propeller, HybridPropellerManager
│   │   ├── core/           # 核心：SimulationManager, SimulationApp, Robot
│   │   ├── entities/       # 实体：SolidEntity, Ocean, Atmosphere
│   │   ├── sensors/        # 传感器：IMU, DVL, GPS, Camera, Sonar
│   │   ├── joints/         # 关节：Revolute, Prismatic, Fixed, Spherical
│   │   ├── graphics/       # OpenGL 渲染管线
│   │   └── comms/          # 通信设备：AcousticModem, USBL
│   ├── src/                # 源代码实现
│   └── shaders/            # GLSL 着色器
├── Tests/                   # 测试程序和场景
│   ├── Data/               # 模型、纹理、场景文件
│   ├── FluidDynamicsTest/  # 跨域流体动力学测试（ROS2）
│   ├── Teleh4zTest/        # Teleh4z 机器人测试
│   ├── Teleh4zDynamicsValidation/  # 动力学验证实验
│   └── [其他测试]/
├── scripts/                 # Python 分析脚本
├── 3rdparty/               # 第三方库（Bullet Physics 等）
├── build/                   # 构建输出
└── user/                    # 用户文档和论文材料
```

## 构建系统

**依赖：**
- CMake 3.10+
- C++20
- OpenGL 4.3+
- libglm-dev (>= 0.9.9.0)
- libsdl2-dev
- libfreetype6-dev
- OpenMP
- ROS2（可选）

**构建命令：**
```bash
cd stonefish_base
mkdir -p build && cd build
cmake -DBUILD_TESTS=ON ..
make -j$(nproc)
sudo make install
```

**运行测试：**
```bash
./build/Tests/FluidDynamicsTest
# 使用 NVIDIA GPU：
./run_with_nvidia.sh
```

## 核心类

### SimulationManager
- 物理世界管理器，所有测试管理器继承此类
- 关键方法：`BuildScenario()`, `SimulationStepCompleted(Scalar dt)`
- 文件：`Library/include/core/SimulationManager.h`

### SolidEntity
- 动态刚体，支持流体动力学计算
- 物理模式：DISABLED, SURFACE, FLOATING, SUBMERGED, AERODYNAMIC
- 几何近似：球体、圆柱体、椭球体
- 文件：`Library/include/entities/SolidEntity.h`

### HybridPropellerManager（自定义）
- 跨介质推进管理器，核心创新点
- 自动检测螺旋桨浸没比例
- 空气/水之间平滑过渡
- 文件：`Library/include/actuators/HybridPropellerManager.h`

### Ocean / Atmosphere
- 环境力场：波浪、水流、风
- 文件：`Library/include/entities/forcefields/`

## 场景文件 (.scn)

XML 格式，定义仿真环境：

```xml
<scenario>
    <environment>
        <ned latitude="41.77737" longitude="3.03376"/>
        <ocean>
            <water density="1025.0" jerlov="0.25"/>
            <waves height="0.5"/>
        </ocean>
        <atmosphere>
            <sun azimuth="120.0" elevation="50.0"/>
        </atmosphere>
    </environment>
    <materials>...</materials>
    <looks>...</looks>
    <robot name="teleh4z" fixed="false">
        <base_link name="base_link" type="compound" physics="submerged">
            <!-- 机器人定义 -->
        </base_link>
    </robot>
</scenario>
```

**场景文件位置：** `Tests/Data/`
- `teleh4z.scn` - 完整 Teleh4z 机器人
- `underwater_test.scn` - 水下环境测试

## 测试程序

| 程序 | 用途 |
|------|------|
| FluidDynamicsTest | 跨域流体动力学测试，ROS2 集成 |
| FlyingTest | 空中飞行测试 |
| UnderwaterTest | 水下导航测试 |
| Teleh4zTest | Teleh4z 机器人测试（4水+4空推进器） |
| Teleh4zDynamicsValidation | 动力学验证实验 |
| CameraTest | 相机传感器测试 |

## ROS2 集成

**发布话题：**
- `/position` (geometry_msgs/Vector3)
- `/linear_velocity` (geometry_msgs/Vector3)
- `/buoyancy_force` (geometry_msgs/Vector3)
- `/submerged_volume` (std_msgs/Float64)

**订阅话题：**
- 控制指令 (geometry_msgs/Twist)

## 批量测试

```bash
# 动力学验证批量测试
python3 scripts/BatchTestRunner.py --trials 3 --duration 60 --headless

# 海况预设：calm, light, moderate, heavy
```

**数据输出：** `Tests/Teleh4zDynamicsValidation/dynamics_data/`

## 分析脚本

```bash
# 分析实验数据
python3 scripts/analyze_dynamics_validation.py <data_dir>

# 绘图脚本
python3 scripts/plot_experiment_single.py
python3 scripts/plot_energy_heatmap.py
```

## 关键算法

1. **流体动力学**：浮力、形阻、摩擦阻力、附加质量
2. **推力模型**：QuadraticThrust, FDThrust（流体动力学）
3. **转子动力学**：Yoerger, Bessa, MechanicalPI 模型
4. **波浪仿真**：可配置波高，Jerlov 水类型

## 与原版 Stonefish 的差异

1. **HybridPropellerManager** - 新增跨介质推进管理
2. **ROS2 集成** - 原生 ROS2 支持
3. **Teleh4z 机器人** - 自定义跨域机器人模型
4. **批量测试框架** - 自动化实验执行
5. **动力学验证工具** - CSV 日志和分析脚本

## 许可证

GPL v3.0（继承自原 Stonefish 项目）

## 引用

```bibtex
@inproceedings{stonefish,
   author = {Cie{\'s}lak, Patryk},
   booktitle = {Proceedings of MTS/IEEE OCEANS 2019},
   title = {{Stonefish: An Advanced Open-Source Simulation Tool Designed for Marine Robotics, With a ROS Interface}},
   year = {2019},
   doi={10.1109/OCEANSE.2019.8867434}}
```
