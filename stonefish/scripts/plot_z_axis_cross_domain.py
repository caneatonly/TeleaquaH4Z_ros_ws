#!/usr/bin/env python3
"""
Plot Teleh4z Z-axis cross-domain test physical metrics.

Usage:
    cd /home/clj/stonefish_base
    python scripts/plot_z_axis_cross_domain.py
    python scripts/plot_z_axis_cross_domain.py /path/to/your.csv

    NOTE: The project .venv has a broken numpy install.
    Use system Python: /usr/bin/python3 scripts/plot_z_axis_cross_domain.py

Plotted metrics:
    - z_m / z_ref_m       : Z position & reference (m)
    - vz_mps              : Z velocity (m/s)
    - roll_rad / pitch_rad: roll / pitch angle (deg)
    - yaw_rad             : yaw angle (deg)
    - m0~m3               : four thruster commands
    - submersion_ratio    : submersion ratio (1=fully submerged, 0=airborne)
    - thrust_N            : thrust force (N)
    - force_z_N           : Z-axis net force (N)
    - domain_state        : water / transition / air (background shading)
"""

import math
import sys
from pathlib import Path
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# ── 1. 读取数据 ──────────────────────────────────────────────
if len(sys.argv) > 1:
    csv_path = sys.argv[1]
else:
    csv_path = "/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/csv/teleh4z_z_axis_cross_domain_20260707_114838.csv"

df = pd.read_csv(csv_path)

# Compatibility aliases for the open-loop constant-thrust CSV schema.
if "submersion_ratio" not in df.columns and "submersion_ratio_body" in df.columns:
    df["submersion_ratio"] = df["submersion_ratio_body"]
if "thrust_N" not in df.columns:
    if "thrust_z_N" in df.columns:
        df["thrust_N"] = df["thrust_z_N"]
    elif "T_sum" in df.columns:
        df["thrust_N"] = df["T_sum"]
if "force_z_N" not in df.columns and "net_force_z_N" in df.columns:
    df["force_z_N"] = df["net_force_z_N"]
for old, new in (("T1", "m0"), ("T2", "m1"), ("T3", "m2"), ("T4", "m3")):
    if new not in df.columns and old in df.columns:
        df[new] = df[old]

print(f"CSV columns: {list(df.columns)}")
print(f"Data shape: {df.shape}")
print(f"Time range: {df['time_s'].min():.2f}s ~ {df['time_s'].max():.2f}s")

# ── 2. 时间轴 ────────────────────────────────────────────────
t = df["time_s"]

# ── 3. 构建域切换区间（用于背景色） ────────────────────────
# 找出 domain_state 发生变化的时间点
domain = df["domain_state"].values
change_idx = np.where(domain[:-1] != domain[1:])[0]
change_times = [t.iloc[0]] + [t.iloc[i + 1] for i in change_idx] + [t.iloc[-1]]
change_states = [domain[0]] + [domain[i + 1] for i in change_idx]

# 定义各域的背景颜色
domain_colors = {
    "water":      (0.4, 0.7, 1.0, 0.12),   # 淡蓝
    "transition": (1.0, 0.85, 0.4, 0.18),  # 淡橙
    "air":        (1.0, 1.0, 1.0, 0.0),    # 透明（白色背景）
}


def add_domain_background(ax, t_min, t_max):
    """在子图背景上绘制域切换的色带。"""
    for i, state in enumerate(change_states):
        t_start = change_times[i]
        t_end = change_times[i + 1]
        color = domain_colors.get(state, (0.9, 0.9, 0.9, 0.1))
        ax.axvspan(t_start, t_end, facecolor=color, edgecolor='none', zorder=0)


# ── 4. 定义要绘制的子图 ──────────────────────────────────────
# 每个元素: (列名, y轴标签, 是否弧度转角度, 是否翻转Y轴)
plot_specs = [
    # ── 位置 ──
    ("z_m",        "z_m (m)",       False, True),
    ("z_ref_m",    "z_ref_m (m)",   False, True),
    # ── 速度 ──
    ("vz_mps",     "vz (m/s)",      False, False),
    ("az_mps2",    "az (m/s²)",     False, False),
    # ── 姿态（弧度 → 度） ──
    ("roll_rad",   "roll (°)",      True,  False),
    ("pitch_rad",  "pitch (°)",     True,  False),
    ("yaw_rad",    "yaw (°)",       True,  False),
    # ── 推进器指令 ──
    ("m0",         "m0",            False, False),
    ("m1",         "m1",            False, False),
    ("m2",         "m2",            False, False),
    ("m3",         "m3",            False, False),
    # ── submersion & forces ──
    ("submersion_ratio", "Submersion",   False, False),
    ("thrust_N",   "Thrust (N)",   False, False),
    ("buoyancy_z_N", "Buoyancy z (N)", False, False),
    ("force_z_N",  "Fz Net (N)",   False, False),
]

# 过滤掉 CSV 中不存在的列
plot_specs = [s for s in plot_specs if s[0] in df.columns]
n = len(plot_specs)
print(f"Plotting {n} metrics")

# ── 5. 创建子图网格 ──────────────────────────────────────────
ncols = 4
nrows = math.ceil(n / ncols)
fig, axes = plt.subplots(nrows, ncols,
                         figsize=(ncols * 3.5, nrows * 2.5),
                         sharex=True)
axes = axes.ravel() if nrows * ncols > 1 else [axes]

# ── 6. 绘制每个子图 ──────────────────────────────────────────
for i, (col, ylabel, to_deg, invert_y) in enumerate(plot_specs):
    ax = axes[i]

    # 添加域背景
    add_domain_background(ax, t.iloc[0], t.iloc[-1])

    if to_deg:
        data = df[col] * 180.0 / math.pi
    else:
        data = df[col]

    # 推力子图按约定取反显示。
    if col == "thrust_N":
        data = -data

    ax.plot(t, data,
            marker='.', linestyle='-',
            markersize=0.8, linewidth=0.6, alpha=0.9,
            color='#1f77b4')

    ax.set_title(col, fontsize=8, fontweight='bold')
    ax.set_ylabel(ylabel, fontsize=7)
    ax.grid(True, linewidth=0.3, alpha=0.6)
    ax.tick_params(labelsize=6)

    if invert_y:
        ax.invert_yaxis()

# ── 7. 清理多余子图 ──────────────────────────────────────────
for j in range(n, len(axes)):
    fig.delaxes(axes[j])

# 为最后一行的每个子图添加 x 轴标签
# 计算最后一行起始索引
last_row_start = (nrows - 1) * ncols
for j in range(last_row_start, min(last_row_start + ncols, n)):
    if j < len(axes) and axes[j] in fig.axes:
        axes[j].set_xlabel("Time (s)", fontsize=8)

# ── 8. 图例说明域颜色 ────────────────────────────────────────
from matplotlib.patches import Patch
legend_elements = [
    Patch(facecolor=domain_colors["water"],      label="Water"),
    Patch(facecolor=domain_colors["transition"], label="Transition"),
    Patch(facecolor=(0.9, 0.9, 0.9, 0.2),       label="Air (no shading)"),
]
fig.legend(handles=legend_elements, loc='upper center',
           ncol=3, fontsize=8, framealpha=0.7)

# ── 9. 总标题 ────────────────────────────────────────────────
fig.suptitle(f"Teleh4z Z-Axis Cross-Domain Test\n{csv_path.split('/')[-1]}",
             fontsize=11, fontweight='bold', y=1.01)

plt.tight_layout()

# ── 10. 保存图像 ─────────────────────────────────────────────
save_dir = Path("/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic")
save_dir.mkdir(parents=True, exist_ok=True)
save_path = save_dir / f"{Path(csv_path).stem}_single_plot.png"
plt.savefig(save_path, dpi=300, bbox_inches='tight')
print(f"Image saved to: {save_path}")

# plt.show()
