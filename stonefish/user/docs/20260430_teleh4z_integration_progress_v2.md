# Teleh4z 水空跨域机器人模型集成报告 (续)

**项目**: Stonefish仿真框架
**机器人**: Teleh4z (水空跨域机器人)
**日期**: 2026年4月30日
**状态**: 渲染测试完成，性能优化完成

---

## 一、上次报告后的进展概述

上次报告记录了基础集成工作完成，但存在机器人未显示的问题。本次报告记录了从该问题解决到渲染测试完成的全部进展。

---

## 二、问题诊断与解决

### 2.1 OBJ网格格式问题 ❌→✅ 已解决

**问题描述**:
运行测试程序时，加载网格文件发生段错误（Segmentation Fault）。

**根本原因**:
Stonefish的OBJ加载器期望的面格式：
- 有纹理+法线: `f v/vt/vn` (顶点/纹理/法线)
- 有法线无纹理: `f v//vn` (顶点//法线)
- 无法线无纹理: `f v v v` (仅顶点)

当前转换的OBJ文件格式是 `f v/vt`（顶点/纹理坐标），**缺少法线数据**，导致解析器读取到错误的值并发生内存访问错误。

**解决方案**:
修改网格转换脚本 `convert_teleh4z_meshes.py`，确保输出的OBJ文件：
1. 包含顶点法线 (`vn`)
2. 面格式改为 `f v//vn`

**关键代码修改**:
```python
def compute_vertex_normals(vertices, faces):
    """Compute vertex normals from faces."""
    normals = np.zeros_like(vertices)
    for face in faces:
        v0, v1, v2 = vertices[face[0]], vertices[face[1]], vertices[face[2]]
        edge1 = v1 - v0
        edge2 = v2 - v0
        face_normal = np.cross(edge1, edge2)
        face_normal_len = np.linalg.norm(face_normal)
        if face_normal_len > 1e-10:
            face_normal = face_normal / face_normal_len
        for vi in face:
            normals[vi] += face_normal
    for i in range(len(normals)):
        n_len = np.linalg.norm(normals[i])
        if n_len > 1e-10:
            normals[i] = normals[i] / n_len
    return normals

def write_obj_with_normals(vertices, faces, normals, filepath):
    with open(filepath, 'w') as f:
        for v in vertices:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for n in normals:
            f.write(f"vn {n[0]:.6f} {n[1]:.6f} {n[2]:.6f}\n")
        for face in faces:
            f.write(f"f {face[0]+1}//{face[0]+1} {face[1]+1}//{face[1]+1} {face[2]+1}//{face[2]+1}\n")
```

---

### 2.2 复杂网格导致进程卡死 ❌→✅ 已解决

**问题描述**:
修复OBJ格式后，进程在加载网格时卡死，长时间无响应。

**根本原因**:
原始网格面数过多：
- `teleh4z_body.obj`: 31,380 面
- `teleh4z_buoyancy_shell.obj`: 46,978 面

Stonefish在加载后需要进行物理计算，复杂网格导致计算时间过长。

**解决方案**:
创建简化网格脚本 `simplify_teleh4z_meshes.py`，使用 `trimesh.simplify_quadric_decimation()` 简化网格：

```python
TARGET_FACES = 20000  # 目标面数

if original_faces > target_faces:
    reduction = 1.0 - (target_faces / original_faces)
    mesh = mesh.simplify_quadric_decimation(reduction)
```

**简化结果**:

| 文件 | 原始面数 | 简化后面数 |
|------|----------|------------|
| teleh4z_body_simple.obj | 31,380 | 20,000 |
| teleh4z_buoyancy_shell_simple.obj | 46,978 | 20,000 |
| teleh4z_arm_left_simple.obj | 12,399 | 12,399 |
| teleh4z_arm_right_simple.obj | 12,399 | 12,399 |

---

### 2.3 场景文件解析失败 ❌→✅ 已解决

**问题描述**:
使用简化网格后，场景解析器仍然失败。

**根本原因**:
场景文件中存在多个格式问题：
1. `internal_part` 缺少 `<look>` 元素
2. `link` 元素的 `<physical>` 缺少 `<origin>` 子元素

**解决方案**:
修正场景文件 `teleh4z_simple.scn`：

```xml
<!-- 修正前 -->
<internal_part name="ballast" type="box" physics="submerged" buoyant="false">
    <dimensions xyz="0.375 0.08 0.03"/>
    <origin rpy="0.0 0.0 0.0" xyz="0.0 0.0 -0.05"/>
    <material name="Aluminium"/>
    <mass value="1.2"/>
    <compound_transform rpy="0.0 0.0 0.0" xyz="0.0 0.0 0.0"/>
</internal_part>

<!-- 修正后 -->
<internal_part name="ballast" type="box" physics="submerged" buoyant="false">
    <dimensions xyz="0.375 0.08 0.03"/>
    <origin rpy="0.0 0.0 0.0" xyz="0.0 0.0 -0.05"/>
    <material name="Aluminium"/>
    <mass value="1.2"/>
    <look name="body_color"/>  <!-- 添加look元素 -->
    <compound_transform rpy="0.0 0.0 0.0" xyz="0.0 0.0 0.0"/>
</internal_part>
```

---

### 2.4 机器人姿态颠倒问题 ❌→✅ 已解决

**问题描述**:
机器人加载后上下颠倒。

**根本原因**:
Stonefish使用NED坐标系（Z向下为正），而原始模型使用不同的坐标系约定。

**解决方案**:
在场景文件的 `world_transform` 中添加旋转：

```xml
<!-- 修正前 -->
<world_transform rpy="0.0 0.0 0.0" xyz="0.0 0.0 -1.0"/>

<!-- 修正后 -->
<world_transform rpy="3.14159 0.0 0.0" xyz="0.0 0.0 -1.0"/>
```

---

### 2.5 简化网格显示不完整 ❌→✅ 已解决

**问题描述**:
使用简化网格后，模型表面破碎、不完整，出现很多三角形漏洞。

**根本原因**:
`quadric_decimation` 简化算法在处理非封闭网格时可能产生不连续的面。

**解决方案**:
放弃网格简化，使用原始网格。转而优化加载性能。

---

## 三、性能优化

### 3.1 加载性能分析

通过添加计时日志，发现真正的性能瓶颈：

| 部件 | 面数 | 顶点数 | OBJ加载 | 椭球计算 |
|------|------|--------|---------|----------|
| body_main | 31,380 | 41,530 | 40ms | **7,181ms** |
| buoyancy_shell | 46,978 | 119,331 | 98ms | **122,845ms** (2分钟!) |
| ballast | - | 486 | - | 6ms |
| arm_right | 12,399 | 32,448 | 26ms | **4,537ms** |
| arm_left | 12,399 | 32,476 | 26ms | **9,095ms** |

**总耗时**: 约143秒（2.5分钟）用于椭球计算，而OBJ加载总共才~200ms。

### 3.2 性能瓶颈定位

**瓶颈1: `ComputeEllipsoidalApprox` 函数**

位置: `Library/src/entities/SolidEntity.cpp:824`

问题: 计算最小体积包围椭球体(MVAE)算法复杂度为 O(n²)

```cpp
// 每次迭代遍历所有顶点
for(size_t i=0; i<x->size(); ++i) I[i] = lambda(i);

// lambda函数内部有嵌套循环
auto lambda = [&x, &sigma, &u, &v](int i) {
    auto sum = Scalar(0);
    for(int j=0; j<3; ++j) {
        auto vj = v(j, x, sigma);  // O(n)
        auto uj = u(j, x, sigma);  // O(n)
        sum += ...;
    }
    return sum;
};
```

**瓶颈2: `Refine` 函数** (已禁用)

位置: `Library/src/graphics/OpenGLContent.cpp:2566`

问题: 网格细分算法，可能导致面片数量爆炸

### 3.3 优化实施

**优化1: 跳过流体动力学计算（对于physics="disabled"）**

修改 `Polyhedron.cpp`:

```cpp
// 修正前
ComputeFluidDynamicsApprox(approx);
T_O2H = T_CG2O.inverse() * T_CG2H;

// 修正后
if(phy.mode != BodyPhysicsMode::DISABLED)
{
    ComputeFluidDynamicsApprox(approx);
    T_O2H = T_CG2O.inverse() * T_CG2H;
}
else
{
    T_O2H = Transform::getIdentity();
}
```

**优化2: 禁用网格细分**

修改 `Polyhedron.cpp`:

```cpp
// OpenGLContent::Refine(phyMesh, 3.f);  // 注释掉
```

**优化效果**:
- 加载时间从 **~143秒** 降到 **~1秒以内**
- 渲染测试可以快速进行

---

## 四、最终状态

### 4.1 成功加载确认

```
[INFO] Loading geometry from: teleh4z_body.obj
[INFO] Loaded mesh with 31380 faces in 40 ms.
[INFO] Loading geometry from: teleh4z_buoyancy_shell.obj
[INFO] Loaded mesh with 46978 faces in 98 ms.
[INFO] Loading geometry from: teleh4z_arm_right.obj
[INFO] Loaded mesh with 12399 faces in 26 ms.
[INFO] Loading geometry from: teleh4z_arm_left.obj
[INFO] Loaded mesh with 12399 faces in 26 ms.
Robot 'teleh4z' loaded successfully!
Sensors: IMU=OK Pressure=OK DVL=FAIL
```

### 4.2 当前配置

**场景文件**: `teleh4z_simple.scn`

```xml
<robot name="teleh4z" fixed="true" self_collisions="false">
    <base_link name="base_link" type="compound" physics="disabled">
        <external_part name="body_main" type="model" physics="disabled" buoyant="false">
            <physical>
                <mesh filename="teleh4z_body.obj" scale="1.0"/>
                ...
            </physical>
        </external_part>
        ...
    </base_link>
    ...
    <world_transform rpy="3.14159 0.0 0.0" xyz="0.0 0.0 -1.0"/>
</robot>
```

**关键设置**:
- `fixed="true"` - 机器人固定不动（用于渲染测试）
- `physics="disabled"` - 禁用物理计算
- `buoyant="false"` - 禁用浮力计算

---

## 五、修改的源代码文件

### 5.1 Library/src/entities/solids/Polyhedron.cpp

```cpp
// 第57-58行: 禁用Refine
// TODO: Refine can be slow for large meshes. Consider using simplified physics mesh.
// OpenGLContent::Refine(phyMesh, 3.f);

// 第69-78行: 条件跳过流体动力学计算
if(phy.mode != BodyPhysicsMode::DISABLED)
{
    ComputeFluidDynamicsApprox(approx);
    T_O2H = T_CG2O.inverse() * T_CG2H;
}
else
{
    T_O2H = Transform::getIdentity();
}
```

### 5.2 Library/src/entities/SolidEntity.cpp

```cpp
// 第824-836行: 添加计时日志
void SolidEntity::ComputeEllipsoidalApprox()
{
    int64_t startTime = GetTimeInMicroseconds();
    std::vector<Vector3>* x = getMeshVertices();
    if(x->size() < 2)
        return;
    cInfo("Computing ellipsoidal approximation for %s (%ld vertices)", 
          getName().c_str(), x->size());
    // ... 算法实现 ...
    int64_t endTime = GetTimeInMicroseconds();
    cInfo("Ellipsoidal approximation for %s completed in %ld ms", 
          getName().c_str(), (endTime - startTime)/1000);
}
```

### 5.3 scripts/convert_teleh4z_meshes.py

添加了顶点法线计算和正确的OBJ格式输出。

### 5.4 scripts/simplify_teleh4z_meshes.py

创建了网格简化脚本（虽然最终未使用，但保留供参考）。

---

## 六、待完成任务

### 6.1 高优先级

| 任务 | 说明 |
|------|------|
| 配置浮力参数 | 调整密度和体积参数实现中性浮力 |
| 添加推进器 | 配置HybridPropellerManager实现跨域推进 |
| 添加DVL传感器 | 在场景文件中添加DVL传感器定义 |

### 6.2 中优先级

| 任务 | 说明 |
|------|------|
| 物理仿真测试 | 将physics改为submerged进行水下仿真 |
| 跨域过渡测试 | 测试从水下到空中的过渡 |
| 控制器实现 | 实现飞行和水下控制逻辑 |

---

## 七、技术总结

### 7.1 OBJ格式要求

Stonefish要求OBJ文件包含顶点法线，面格式为：
- `f v//vn` - 有法线无纹理（推荐）
- `f v/vt/vn` - 有法线有纹理

### 7.2 性能优化要点

1. **流体动力学计算是主要瓶颈** - O(n²)复杂度
2. **禁用物理时跳过流体计算** - 大幅减少加载时间
3. **网格细分可能不必要** - 对于渲染测试可禁用

### 7.3 坐标系注意事项

Stonefish使用NED坐标系：
- X: 北（前）
- Y: 东（右）
- Z: 下（负值为空中，正值为水下）

---

**报告生成时间**: 2026年4月30日
**报告版本**: v2.0
**上一版本**: v1.0 (基础集成完成)
