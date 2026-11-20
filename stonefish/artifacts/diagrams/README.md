# Mermaid 图说明

当前目录包含两张工程级结构图的 Mermaid 源文件：

- `stonefish_chain.mmd`
- `gazebo_px4_chain.mmd`

## 先看执行器主链

两张图都把“控制命令”和“物理推力”分开表示：

```text
高度目标 -> 高度控制器 -> 电机/推进器命令 -> omega（转速） -> 推力模型 -> 施加到刚体的力
```

因此，Stonefish 当前实现不是“目标高度直接得到推力”，也不是“先得到推力再反算 RPM”。更准确地说：控制器输出归一化 `setpoint`，`HybridPropellerManager` 先驱动水下/空气执行器得到 `omega`，再由对应推力模型计算 `thrust`；最终的 RPM 是由 `omega` 换算出来的日志量。跨域时，空气和水下两支推力/力矩再按浸没状态混合。

Gazebo/PX4 的接口略有不同：PX4 最终输出的是每个电机的角速度命令，`HybridAirPropellerModel` 对其滤波得到 `omega` 后计算推力。

## 打开方式

可用支持 Mermaid 的 Markdown/IDE 插件直接预览，也可使用 Mermaid CLI 导出 SVG：

```bash
mmdc -i artifacts/diagrams/stonefish_chain.mmd -o artifacts/diagrams/stonefish_chain.svg
mmdc -i artifacts/diagrams/gazebo_px4_chain.mmd -o artifacts/diagrams/gazebo_px4_chain.svg
```

如果本机未安装 `mmdc`，也可以直接使用支持 Mermaid 的 IDE/Markdown 预览器导出 SVG 或 PDF。
