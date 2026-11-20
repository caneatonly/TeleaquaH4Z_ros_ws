# ICRA 2027 论文投稿 Todo 清单

**项目**: 空海跨域策略研究
**截稿日期**: 2026年9月15日
**当前日期**: 2026年5月7日
**剩余时间**: 131天

---

## 最新规划更新 (2026年5月7日)

### 与导师交流确认的关键信息

**实机实验要求**:
- ✅ **必须进行跨域实验**（非单域验证）
- 可固定机器人自由度：锁定 XY 轴，仅保留 Z 轴自由度
- 实验方案：机器人中部穿孔，垂直杆穿过并固定在水池中

**当前 Teleh4z 仿真状态**:
- ✅ 模型已导入 Stonefish
- ❌ 推进器尚未配置
- ⚠️ 物理模式问题：`submerged` 模式正常，切换为 `floating` 模式时机器人会弹飞

**近期工作重点**:
1. 配置 Teleh4z 推进器（参考前期四旋翼跨域仿真）
2. 在 Teleh4z 上跑通跨域实验
3. 采集仿真数据

---

## 一、近期紧急任务 (第1-2周: 5月7日-21日)

### 1.1 Teleh4z 推进器配置 ⚠️ 核心任务

- [ ] 参考 FluidDynamicsTest 四旋翼跨域仿真实现
- [ ] 在 Teleh4z 场景文件中添加 HybridPropeller
- [ ] 配置空中推进器参数
- [ ] 配置水下推进器参数
- [ ] 实现推进器控制接口

### 1.2 解决 floating 模式弹飞问题 ⚠️ 技术难点

- [ ] 分析弹飞原因（初始碰撞/浮力计算/物理参数）
- [ ] 调整物理参数或初始位置
- [ ] 验证 floating 模式稳定性

### 1.3 跨域仿真跑通

- [ ] 在 Teleh4z 上实现跨域控制策略
- [ ] 测试 Z 轴跨域轨迹
- [ ] 采集仿真数据

### 1.4 实机实验准备

- [ ] 设计机器人穿孔方案
- [ ] 准备垂直杆固定装置
- [ ] 确认水池实验条件

---

## 二、论文撰写任务

### 2.1 已完成 ✅

- [x] 引言框架 (sections/introduction.tex)
- [x] 相关工作初稿 (sections/related_work.tex)
- [x] HybridPropeller 模型章节 (sections/hybrid_propeller_model.tex)
- [x] 跨域控制策略章节 (sections/control_strategy.tex)
- [x] 结论章节 (sections/conclusion.tex)
- [x] 参考文献 BibTeX 文件 (references.bib)

### 2.2 待完成

- [ ] **验证结果章节** - 需实验数据后补充
  - [ ] 具体验证指标数值
  - [ ] 仿真-实机对比图
  - [ ] 误差分析表格

### 2.3 图表制作

- [ ] HybridPropeller 概念图
- [ ] 基于 mesh 的浸没计算示意图
- [ ] 推力-浸没比曲线图
- [ ] 通气效应示意图
- [ ] 跨域轨迹示例（3D 图）
- [ ] 仿真-实机数据对比图
- [ ] 控制架构框图
- [ ] 算法伪代码

### 2.4 表格制作

- [ ] 机器人参数表（质量、惯性、推进器规格）
- [ ] PID 控制增益表
- [ ] 与现有模型对比表
- [ ] 定量验证指标表

---

## 三、实验任务

### 3.1 仿真实验 (5月)

- [ ] Teleh4z 推进器配置
- [ ] 跨域仿真跑通
- [ ] 采集仿真数据

### 3.2 实机实验 (6月)

- [ ] 准备实验装置（垂直杆固定）
- [ ] Z 轴跨域实验（锁定 XY）
- [ ] 数据采集与记录

### 3.3 仿真对比实验 (6月)

- [ ] 参数标定
- [ ] 指令重放对比
- [ ] 数据同步与误差分析

---

## 四、里程碑节点

| 里程碑 | 目标日期 | 状态 |
|--------|----------|------|
| M1: 推进器配置完成 | 5月14日 | ⏳ 进行中 |
| M2: 跨域仿真跑通 | 5月21日 | 待开始 |
| M3: 仿真数据采集 | 5月31日 | 待开始 |
| M4: 实机实验完成 | 6月14日 | 待开始 |
| M5: 对比分析完成 | 6月30日 | 待开始 |
| M6: 论文初稿完成 | 7月31日 | 待开始 |
| M7: 内部评审完成 | 8月15日 | 待开始 |
| M8: 最终修订完成 | 9月7日 | 待开始 |
| M9: 论文投稿 | 9月15日 | 待开始 |

---

## 五、仿真开发任务

### 5.1 Teleh4z HybridPropeller 集成

- [ ] 在场景文件中添加 HybridPropeller 定义
- [ ] 配置空中推进器参数
- [ ] 配置水下推进器参数
- [ ] 测试跨域过渡

### 5.2 物理模式调试

- [ ] 分析 floating 模式弹飞原因
- [ ] 解决弹飞问题
- [ ] 验证稳定性

### 5.3 DVL 传感器配置（可选）

- [ ] 在场景文件中添加 DVL 传感器
- [ ] 验证 DVL 数据输出

---

## 六、实机实验设计

### 6.1 实验方案（已与导师确认）

- **自由度限制**: 锁定 XY 轴，仅保留 Z 轴自由度
- **实现方式**: 机器人中部穿孔，垂直杆穿过并固定在水池中
- **实验类型**: Z 轴跨域实验（空中→水下→空中）

### 6.2 实验步骤

1. 准备实验装置
2. 固定机器人（保留 Z 轴自由度）
3. 执行跨域轨迹
4. 采集数据

---

## 七、风险与备选方案

### 7.1 主要风险

| 风险 | 概率 | 缓解措施 |
|------|------|----------|
| floating 模式弹飞问题难解决 | 中 | 使用 submerged 模式，调整初始位置 |
| 推进器配置复杂 | 中 | 参考已有四旋翼实现 |
| 实机装置制作困难 | 中 | 提前准备，预留时间 |
| 仿真-实机差距大 | 中 | 迭代标定；诚实记录局限性 |

### 7.2 备选方案

- **Plan B**: 若实机跨域困难，先完成仿真部分，实机验证作为 future work

---

## 八、文件位置索引

### 论文文件

```
/home/clj/stonefish_base/paper/
├── main.tex                    # 主文件
├── plans/ICRA2027_plan.md      # 计划文件
├── plans/ICRA2027_todos.md     # 本文件
├── references.bib              # 参考文献
├── sections/
│   ├── introduction.tex
│   ├── related_work.tex
│   ├── hybrid_propeller_model.tex
│   ├── control_strategy.tex
│   ├── validation.tex
│   └── conclusion.tex
└── figures/                    # 图表目录
```

### 关键代码文件

```
Library/src/actuators/HybridPropellerManager.cpp
Library/include/actuators/HybridPropellerManager.h
Tests/FluidDynamicsTest/FluidDynamicsTestManager.cpp  # 参考实现
Tests/Teleh4zTest/Teleh4zTestManager.cpp              # 待修改
Tests/Data/teleh4z_simple.scn                         # 场景配置
```

### 实验数据

```
Tests/FluidDynamicsTest/experiment_log/Phase0/
Tests/FluidDynamicsTest/experiment_log/OCEANS/
```

---

**最后更新**: 2026年5月7日
