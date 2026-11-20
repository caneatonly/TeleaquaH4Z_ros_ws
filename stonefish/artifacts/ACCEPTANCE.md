# Teleh4z 仿真链路梳理交付物验收记录

验收日期：2026-07-13

## 验收结论

当前 Phase A-G 交付物验收通过。

本次验收范围是：基于真实代码、配置、现有 CSV、现有表格和本地分析产物完成的链路梳理文档。该结论不表示所有外部源码边界或未采集运行时信号已经闭合；这些内容已保留在 `evidence/unresolved_items.md`。

## 验收范围

已验收内容：

- Phase A：仓库盘点、运行入口和关键文件确认。
- Phase B：`z_ref` 主闭环链路确认。
- Phase C：静态 Z sweep 支路确认。
- Phase D：执行器、RPM、推力支路确认。
- Phase E：姿态反馈、姿态力矩和 `peak_tilt_deg` 指标确认。
- Phase F：Stonefish 与 Gazebo/PX4 模块卡片整理。
- Phase G：基于现有运行 CSV 和表格的运行时验证。

验收产物：

- `README.md`
- `stonefish_chain_engineering.md`
- `gazebo_chain_engineering.md`
- `module_cards/README.md`
- `module_cards/stonefish/*.md`
- `module_cards/gazebo/*.md`
- `evidence/stonefish_file_inventory.md`
- `evidence/gazebo_file_inventory.md`
- `evidence/stonefish_code_evidence.md`
- `evidence/gazebo_code_evidence.md`
- `evidence/runtime_validation.md`
- `evidence/unresolved_items.md`

## 验收依据

- 所有确认结论均指向真实代码、配置、CSV、表格或本地复算结果。
- 无法确认的链路均以 TBD、部分解决或运行时待验证形式记录。
- Phase G 已用现有主闭环 CSV 复算日志 cadence、`z_ref`、domain 标签、`T_sum_N`、Gazebo RPM/omega 和 `peak_tilt_deg`。
- 未修改控制器或动力学实现；本次交付只创建和更新 `artifacts/` 下文档。

## 已知边界

以下内容不阻塞当前交付物验收，但不应被视为已闭合：

- PX4 内部 position/yaw setpoint 到 attitude/rate/actuator output 的源码或 uORB 运行时链路。
- ROS2 bridge、runner、PX4 controller、Gazebo physics 之间的精确 timestamp 对齐和延迟。
- 主闭环中的完整力矩归因日志，包括 pre/post saturation、per-motor reaction torque、buoyancy torque、hydrodynamic drag、net force/net torque。
- Gazebo arm joint runtime state。

后续若需要论文级或工程归因级闭环，应作为新的诊断 Phase 处理，并按 Phase G3 要求使用默认关闭、独立记录 diff 的 diagnostic-only 日志或 topic trace。
