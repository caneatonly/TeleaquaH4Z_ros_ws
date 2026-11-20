> 集成仓库入口：本目录以 `main@94fb1215` 为代码基线，保留原仓库全部已跟踪内容及功能分支独有资料。
>
> - [手柄控制使用说明](../docs/stonefish_gamepad.md)
> - [仓库总览](../docs/repository_overview.md)
> - [版本整理记录](../docs/stonefish_version_resolution.md)
> - [验证范围](../docs/stonefish_validation.md)
>
> 下方保留历史项目介绍。当前手柄演示请使用 `scripts/sim.sh`（启用 `BUILD_TESTS=ON`），不需要系统级安装；模型资源与本次检查状态以上方使用说明为准。

# 基于Stonefish仿真工具的空海跨域策略研究

基于 [Stonefish](https://github.com/patrykcieslak/stonefish) 海洋机器人仿真库的个人修改版本，增加了混合推进器管理和流体动力学测试功能。

## 主要修改内容

### 1. 混合推进器管理器 (HybridPropellerManager)

新增 `HybridPropellerManager` 类，实现跨介质（空气/水）推进器的统一管理：

- **自动环境检测**：根据螺旋桨浸没比例自动切换空气/水动力模型
- **平滑过渡**：在气水界面实现推力的平滑过渡，避免突变
- **双向支持**：同时支持空中螺旋桨和水下推进器的动力学特性
- **实时状态查询**：提供推力、扭矩、转速、浸没比例等状态接口

### 2. 流体动力学测试场景 (FluidDynamicsTest)

新增完整的跨介质飞行器测试场景：

- **ROS2 集成**：通过 ROS2 话题接收控制指令，发布状态信息
- **PID 控制器**：实现位置、高度、姿态的闭环控制
- **参数自适应**：根据当前环境（空气/水/过渡）自动调整 PID 参数
- **数据记录**：支持 CSV 格式记录仿真数据

### 3. 其他测试场景

- **FlyingTest**：空中飞行测试场景
- **UnderwaterTest**：水下航行测试场景
- **Teleh4zTest**：Teleh4z 机器人测试场景

## 编译安装

### 依赖

- OpenGL 4.3+
- libglm-dev (>= 0.9.9.0)
- libsdl2-dev
- libfreetype6-dev
- ROS2 (可选，用于 ROS2 集成)

### 编译步骤

```bash
cd stonefish_base
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
```

### 运行测试

```bash
# 流体动力学测试
cd build
./FluidDynamicsTest

# 飞行测试
./FlyingTest

# 水下测试
./UnderwaterTest
```

## 项目结构

```
stonefish_base/
├── Library/                    # 核心库
│   ├── include/actuators/      # 执行器（含 HybridPropellerManager）
│   ├── include/entities/       # 实体定义
│   ├── include/graphics/       # 图形渲染
│   └── src/                    # 源代码
├── Tests/                      # 测试场景
│   ├── FluidDynamicsTest/      # 流体动力学测试
│   ├── FlyingTest/             # 飞行测试
│   ├── UnderwaterTest/         # 水下测试
│   └── Data/                   # 模型和资源文件
└── build/                      # 编译输出（已忽略）
```

## 关键文件说明

| 文件 | 说明 |
|------|------|
| `HybridPropellerManager.h/cpp` | 混合推进器管理器实现 |
| `FluidDynamicsTestManager.h/cpp` | 流体动力学测试场景管理器 |
| `Ocean.h/cpp` | 海洋环境（含波浪模型） |
| `ActuatorDynamics.h` | 执行器动力学定义 |

## Git 工作流

本项目使用 Git 进行版本控制：

```bash
# 查看修改状态
git status

# 提交修改
git add <文件>
git commit -m "修改说明"
git push

# 拉取最新代码
git pull
```

## 原始项目

本项目基于 Stonefish 原始项目修改：

- **原作者**：Patryk Cieślak
- **原项目地址**：https://github.com/patrykcieslak/stonefish
- **许可证**：GPL v3.0

如果原始项目对你的研究有帮助，请引用：

```bibtex
@inproceedings{stonefish,
   author = {Cie{\'s}lak, Patryk},
   booktitle = {Proceedings of MTS/IEEE OCEANS 2019},
   title = {{Stonefish: An Advanced Open-Source Simulation Tool Designed for Marine Robotics, With a ROS Interface}},
   month = jun,
   year = {2019},
   doi={10.1109/OCEANSE.2019.8867434}}
```

## 许可证

本项目继承原始项目的 GPL v3.0 许可证。
