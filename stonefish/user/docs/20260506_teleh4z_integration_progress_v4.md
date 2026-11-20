# Teleh4z 水空跨域机器人模型集成报告 (续 v4.0)

**项目**: Stonefish仿真框架
**机器人**: Teleh4z (水空跨域机器人)
**日期**: 2026年5月6日
**状态**: 关节控制调试完成，浮力参数配置中

---

## 一、本次进展概述

上一版本报告（v3.0）记录了物理仿真启用后的性能优化工作。本报告记录了**关节控制调试**和**浮力参数配置**的相关工作。

---

## 二、关节抖动问题分析与解决

### 2.1 问题描述

在 teleh4z 仿真中，两个折叠支架（arm_left_link 和 arm_right_link）在设定好关节角度后出现持续微小抖动，导致整个机体震动。

### 2.2 根本原因分析

#### 位置控制机制

Stonefish 的 Servo 执行器使用**速度控制型电机**来维持位置，而非直接的位置控制。

**关键代码路径：**
- `Library/src/actuators/Servo.cpp:206-212`: 位置模式下计算速度设定点
- `Library/src/joints/RevoluteJoint.cpp:128-132`: `setMotorVelocity()` 将速度除以 4

```cpp
// Servo::Update() 中的位置控制逻辑
Scalar err = pSetpoint - getPosition();
vSetpoint2 = Kp * err;  // Kp = position_gain
((RevoluteJoint*)j)->setMotorVelocity(vSetpoint2);

// RevoluteJoint::setMotorVelocity()
hinge->setMotorTargetVelocity(av/Scalar(4));  // 速度被除以4！
```

#### 抖动的物理机制

1. **重力/浮力作用**：折叠臂在水中受到浮力和重力，产生绕关节的力矩
2. **位置误差产生**：外力矩导致关节偏离目标位置
3. **速度控制响应**：Servo 计算速度修正 `v = Kp * error`，但被除以 4
4. **响应不足或过度**：增益设置不当导致振荡

### 2.3 解决方案

#### 方案测试结果

| position_gain | 效果 |
|---------------|------|
| 5.0 (原始) | 关节抖动 |
| 30.0 | **机器人弹飞** - 初始误差产生冲击性力矩 |
| **1.0** | **稳定** - 柔性位置保持 |

#### 最终配置

修改 `Tests/Data/teleh4z_simple.scn` 和 `Tests/Data/teleh4z.scn`：

```xml
<actuator name="arm_left_servo" type="servo">
    <joint name="arm_left_joint"/>
    <controller position_gain="1.0" velocity_gain="1.0" max_torque="50.0"/>
</actuator>

<actuator name="arm_right_servo" type="servo">
    <joint name="arm_right_joint"/>
    <controller position_gain="1.0" velocity_gain="1.0" max_torque="50.0"/>
</actuator>
```

#### 关键发现

**高增益会导致机器人弹飞！**

原因分析：
1. 高增益在初始位置误差较大时产生冲击性修正力矩
2. 两个折叠臂同时产生大力矩，形成弹射效应
3. 低增益提供"柔性"位置保持，类似弹簧阻尼系统

---

## 三、Show Internals 显示问题分析

### 3.1 问题描述

在图形化界面选中 buoyancy_shell 后，选择 "Show internals"：
1. teleh4z 外壳（external_part）消失
2. 机器人底部出现一个长立方体

### 3.2 根本原因

#### 渲染逻辑

Compound 实体的渲染采用**互斥模式**（`Library/src/entities/solids/Compound.cpp:470-547`）：

```cpp
if((parts.at(partId).isExternal && !displayInternals)   // 条件1
    || (!parts.at(partId).isExternal && displayInternals) // 条件2
    || (parts.at(partId).alwaysVisible))                  // 条件3
{
    // 渲染该零件
}
```

| 零件类型 | displayInternals=false | displayInternals=true |
|---------|----------------------|----------------------|
| external_part | **显示** | **不显示** |
| internal_part | 不显示 | **显示** |
| alwaysVisible=true | 显示 | 显示 |

#### internal_part ballast 的来源

场景文件中的 `internal_part` ballast 尺寸与 Gazebo model.sdf 中 `base_buoyancy_collision` 完全一致：

**Stonefish 场景文件：**
```xml
<internal_part name="ballast" type="box" physics="submerged" buoyant="true">
    <dimensions xyz="0.375 0.08 0.03"/>
    <origin xyz="0.0 0.0 -0.05"/>
</internal_part>
```

**Gazebo model.sdf：**
```xml
<collision name="base_buoyancy_collision">
    <pose>0 0 -0.0497833333 0 0 0</pose>
    <geometry>
        <box><size>0.375 0.080 0.0304333333</size></box>
    </geometry>
</collision>
```

**设计意图：** Gazebo 中用简化 box 替代复杂 mesh 进行浮力计算，避免三角面片过多。Stonefish 场景文件沿用了这个设计。

### 3.3 解决方案

移除 `internal_part` ballast，使用原始机体形状进行浮力计算：

**修改文件：** `Tests/Data/teleh4z_simple.scn` 和 `Tests/Data/teleh4z.scn`

移除以下内容：
```xml
<!-- 移除 internal_part ballast -->
```

---

## 四、浮力参数配置

### 4.1 目标

让机器人能够漂浮在水面。

### 4.2 浮力平衡原理

```
总浮力 = 总重力
ρ_water × V_submerged × g = m_total × g
ρ_water × V_submerged = m_total
```

### 4.3 三种调整方案对比

| 方案 | 优点 | 缺点 | 适用场景 |
|------|------|------|----------|
| **调整材料密度** | 物理意义明确，自动计算质量 | 需要知道目标密度值 | 设计阶段，整体调整 |
| **直接设置质量** | 精确控制质量 | 可能与体积不匹配 | 已知目标质量 |
| **增加浮力块** | 可独立调节，不影响主体 | 增加复杂度 | 需要额外浮力补偿 |

### 4.4 实施方案：调整材料密度

#### 重要发现

在 `Teleh4zTestManager.cpp` 中直接创建了材料，会覆盖场景文件中的定义：

```cpp
void Teleh4zTestManager::BuildScenario()
{
    // ====== Materials ======
    CreateMaterial("CarbonFiber", 800.0, 0.3);
    CreateMaterial("Plastic", 500.0, 0.5);
    // ...
}
```

因此，密度调整需要在 `Teleh4zTestManager.cpp` 中进行，而非场景文件。

#### 密度调整

| 材料 | 原密度 | 新密度 | 效果 |
|------|--------|--------|------|
| CarbonFiber | 1600 kg/m³ | **800 kg/m³** | 比水轻，上浮 |
| Plastic | 1200 kg/m³ | **500 kg/m³** | 比水轻，提供浮力 |

水密度：1025 kg/m³（海水）

#### 修改文件

`Tests/Teleh4zTest/Teleh4zTestManager.cpp`:

```cpp
// ====== Materials ======
CreateMaterial("CarbonFiber", 800.0, 0.3);
CreateMaterial("Plastic", 500.0, 0.5);
CreateMaterial("Aluminium", 2700.0, 0.7);
CreateMaterial("Neutral", 1000.0, 0.5);
```

---

## 五、折叠臂角度设置

### 5.1 实现方式

在 `Teleh4zTestManager.cpp` 的 `BuildScenario()` 中添加：

```cpp
// ====== Set Arm Angles to 45 degrees ======
const sf::Scalar ARM_ANGLE_45_DEG = 0.7854;  // 45 degrees in radians
setArmAngle(true, ARM_ANGLE_45_DEG);   // Left arm
setArmAngle(false, ARM_ANGLE_45_DEG);  // Right arm
std::cout << "Arm angles set to 45 degrees (" << ARM_ANGLE_45_DEG << " rad)" << std::endl;
```

---

## 六、修改的文件汇总

### 6.1 场景文件

| 文件 | 修改内容 |
|------|----------|
| `Tests/Data/teleh4z_simple.scn` | Servo 参数调整，移除 internal_part ballast |
| `Tests/Data/teleh4z.scn` | Servo 参数调整，移除 internal_part ballast |

### 6.2 源代码文件

| 文件 | 修改内容 |
|------|----------|
| `Tests/Teleh4zTest/Teleh4zTestManager.cpp` | 材料密度调整，折叠臂角度设置 |

---

## 七、当前状态

### 7.1 已验证功能

| 功能 | 状态 |
|------|------|
| 网格加载 | ✅ 正常 |
| 流体动力学计算 | ✅ 优化完成 |
| 碰撞形状构建 | ✅ 优化完成 |
| 物理仿真 | ✅ 启用 |
| 关节控制 | ✅ 稳定 |
| IMU传感器 | ✅ 正常 |
| Pressure传感器 | ✅ 正常 |
| 浮力参数 | 🔄 调整中 |

### 7.2 当前配置

**场景文件：** `Tests/Data/teleh4z_simple.scn`

```xml
<robot name="teleh4z" fixed="false" self_collisions="false">
    <base_link name="base_link" type="compound" physics="submerged">
        <external_part name="body_main" type="model" physics="submerged" buoyant="true">
            <physical>
                <mesh filename="teleh4z_body.obj" scale="1.0"/>
                ...
            </physical>
            <material name="CarbonFiber"/>
        </external_part>
        <external_part name="buoyancy_shell" type="model" physics="submerged" buoyant="true">
            <physical>
                <mesh filename="teleh4z_buoyancy_shell.obj" scale="1.0"/>
                ...
            </physical>
            <material name="Plastic"/>
        </external_part>
    </base_link>
    ...
    <actuator name="arm_left_servo" type="servo">
        <joint name="arm_left_joint"/>
        <controller position_gain="1.0" velocity_gain="1.0" max_torque="50.0"/>
    </actuator>
    ...
</robot>
```

---

## 八、技术总结

### 8.1 Servo 控制器特性

1. **速度控制型**：使用速度电机维持位置，非刚性锁定
2. **增益敏感性**：高增益在初始误差大时会产生冲击力矩
3. **柔性控制**：低增益提供类似弹簧阻尼的柔性保持

### 8.2 Compound 实体显示逻辑

1. **互斥显示**：external_part 和 internal_part 互斥显示
2. **alwaysVisible 属性**：可设置零件始终可见
3. **设计意图**：避免空间重叠的零件同时显示造成视觉混乱

### 8.3 材料密度设置优先级

1. **代码中定义** > **场景文件定义**
2. 如果 `BuildScenario()` 中调用了 `CreateMaterial()`，会覆盖场景文件中的定义

---

## 九、待完成任务

### 9.1 高优先级

| 任务 | 说明 |
|------|------|
| 浮力测试 | 验证密度调整后机器人是否能漂浮在水面 |
| 添加推进器 | 配置 HybridPropellerManager 实现跨域推进 |
| 添加 DVL 传感器 | 在场景文件中添加 DVL 传感器定义 |

### 9.2 中优先级

| 任务 | 说明 |
|------|------|
| 跨域过渡测试 | 测试从水下到空中的过渡 |
| 控制器实现 | 实现飞行和水下控制逻辑 |
| 参数标定 | 根据实际物理参数调整仿真参数 |

---

**报告生成时间**: 2026年5月6日
**报告版本**: v4.0
**上一版本**: v3.0 (性能优化完成)
