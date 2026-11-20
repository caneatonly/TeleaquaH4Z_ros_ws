# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python plot_experiment_single.py
#   python plot_experiment_single.py /path/to/your.csv

import math
import sys
import pandas as pd
import matplotlib.pyplot as plt

# 1. 读取数据（跳过注释行）
if len(sys.argv) > 1:
    csv_path = sys.argv[1]
else:
    csv_path = "/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/csv/teleh4z_z_axis_cross_domain_20260720_145816.csv"

# 使用 comment='#' 跳过以 # 开头的注释行
df = pd.read_csv(csv_path, comment='#')

# 打印列名以便调试
print(f"CSV columns: {list(df.columns)}")

# 限制时间窗口从0秒到5秒（如果数据足够长）
if df['t'].max() > 5:
    df = df[(df["t"] >= 5.0) & (df["t"] <= 20)]

# 2. 选时间作为横坐标
t = df["t"]

# 3. 需要绘制的所有列（使用正确的列名）
# 根据实际 CSV 列名调整
cols = [
    "pos_x", "pos_y", "pos_z",
    "roll", "pitch", "yaw",
    "lin_vx", "lin_vy", "lin_vz",
    "ang_vx", "ang_vy", "ang_vz",
    "lin_ax", "lin_ay", "lin_az",
    "ang_ax", "ang_ay", "ang_az",
    "buoy_x", "buoy_y", "buoy_z",
    "Swet", "wave_z",
    "T1", "T2", "T3", "T4", "T_sum",
    "RPM1", "RPM2", "RPM3", "RPM4",
    "submersion_ratio",
]

# 过滤一下，防止有没写进 CSV 的列名
cols = [c for c in cols if c in df.columns]
n = len(cols)
if n == 0:
    raise RuntimeError("没有找到可绘制的列，请检查 CSV 表头")

print(f"Plotting {n} columns")

# 4. 自动排布子图，点画得小一点
ncols = 4                         # 每行 4 张图
nrows = math.ceil(n / ncols)
fig, axes = plt.subplots(nrows, ncols,
                         figsize=(ncols*3, nrows*2.2),
                         sharex=True)

axes = axes.ravel() if nrows*ncols > 1 else [axes]

for i, col in enumerate(cols):
    ax = axes[i]

    # 对于角度列，转换为度数显示
    if col in ['roll', 'pitch', 'yaw', 'ang_vx', 'ang_vy', 'ang_vz', 'ang_ax', 'ang_ay', 'ang_az']:
        data = df[col] * 180 / 3.14159  # 转换为度
        ylabel = 'deg' if col in ['roll', 'pitch', 'yaw'] else 'deg/s' if col.startswith('ang_v') else 'deg/s²'
    else:
        data = df[col]
        if col.startswith('pos'):
            ylabel = 'm'
        elif col.startswith('lin_v'):
            ylabel = 'm/s'
        elif col.startswith('lin_a'):
            ylabel = 'm/s²'
        elif col.startswith('buoy_') or col.startswith('T'):
            ylabel = 'N'
        elif col.startswith('RPM'):
            ylabel = 'RPM'
        elif col == 'Swet':
            ylabel = 'm²'
        elif col == 'wave_z':
            ylabel = 'm'
        elif col == 'submersion_ratio':
            ylabel = ''
        else:
            ylabel = ''

    # T 推力和 RPM 子图按约定取反显示。
    if col.startswith('T') or col.startswith('RPM'):
        data = -data

    ax.plot(t, data,
            marker='.', linestyle='-',
            markersize=1.5, linewidth=0.5, alpha=0.9)
    ax.set_title(col, fontsize=8)
    ax.set_ylabel(ylabel, fontsize=6)
    ax.grid(True, linewidth=0.3)
    ax.tick_params(labelsize=6)

    # 针对与z相关的变量，将Y轴反转（正方向向下）
    if col.endswith('z') and col.startswith('pos'):
        ax.invert_yaxis()

# 把多余的空子图删掉
for j in range(len(cols), len(axes)):
    fig.delaxes(axes[j])

axes[max(0, len(cols)-1)].set_xlabel("Time (s)", fontsize=8)

plt.tight_layout()

# 生成和 CSV 同名的图像（增加时间戳），保存到 pic 目录
import os
from datetime import datetime
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
csv_basename = os.path.basename(csv_path).replace(".csv", f"_single_plot_{timestamp}.png")
pic_dir = "/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic"
os.makedirs(pic_dir, exist_ok=True)
save_path = os.path.join(pic_dir, csv_basename)
plt.savefig(save_path, dpi=300, bbox_inches='tight')
print(f"图像已保存至: {save_path}")

# plt.show()  # 注释掉以便批量运行时自动完成
