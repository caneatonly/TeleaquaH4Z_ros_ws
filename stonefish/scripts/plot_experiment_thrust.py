# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python plot_experiment_single.py

import math
import sys
import os
import pandas as pd
import matplotlib.pyplot as plt

# 1. 读取数据（使用你当前的绝对路径）
# Fiberglass_z1_to_z2, Fiberglass_z2_to_z1, Fiberglass_z1_to_z3
# WaterLike_z1_to_z2, WaterLike_z2_to_z1, WaterLike_z1_to_z3
# Foam_z1_to_z2, Foam_z2_to_z1, Foam_z1_to_z3
if len(sys.argv) > 1:
    csv_path = sys.argv[1]
else:
    csv_path = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Thrust_test/thrust_test_20260421.csv"
df = pd.read_csv(csv_path)

# 限制时间窗口从2秒到4秒
# df = df[(df["t"] >= 2.8) & (df["t"] <= 3.0)]
df = df[(df["t"] >= 2) & (df["t"] <= 2.5)]

# 2. 选时间作为横坐标
t = df["t"]

# 3. 需要绘制的所有列（除了 t）
cols = [
    "T1","T2","T3","T4","T_sum",
    "RPM1","RPM2","RPM3","RPM4",
    "rho_eff_1","rho_eff_2","rho_eff_3","rho_eff_4",
    # "rho_ratio_1","rho_ratio_2","rho_ratio_3","rho_ratio_4",
    # "eff_ratio_1","eff_ratio_2","eff_ratio_3","eff_ratio_4",
    # "raw_T1","raw_T2","raw_T3","raw_T4",
    # "water_T1","water_T2","water_T3","water_T4",
    # "air_T1","air_T2","air_T3","air_T4",
    "pos_z",
    # "pos_x","pos_y","pos_z",
    # "roll","pitch","yaw",
    # "lin_vx","lin_vy",
    "lin_vz","lin_az",
    # "ang_vx","ang_vy","ang_vz",
    # "lin_ax","lin_ay","lin_az",
    # "ang_ax","ang_ay","ang_az",
    # "buoy_x","buoy_y",
    # "buoy_z",
    # "Swet",
]

# 过滤一下，防止有没写进 CSV 的列名
cols = [c for c in cols if c in df.columns]
n = len(cols)
if n == 0:
    raise RuntimeError("没有找到可绘制的列，请检查 CSV 表头")

# 4. 自动排布子图，点画得小一点
ncols = 4                         # 每行 4 张图
nrows = math.ceil(n / ncols)
fig, axes = plt.subplots(nrows, ncols,
                         figsize=(ncols*3, nrows*2.2),
                         sharex=True)

axes = axes.ravel() if nrows*ncols > 1 else [axes]

for i, col in enumerate(cols):
    ax = axes[i]
    data = df[col]
    # T 推力和 RPM 子图按约定取反显示。
    if col.startswith("T") or col.startswith("RPM"):
        data = -data

    ax.plot(t, data,
            marker='.', linestyle='-',
            markersize=1.5, linewidth=0.5, alpha=0.9)
    ax.set_title(col, fontsize=8)
    ax.grid(True, linewidth=0.3)
    ax.tick_params(labelsize=6)
    
    # 针对与z相关的变量，将Y轴反转（正方向向下）
    if col.endswith('z'):
        ax.invert_yaxis()

# 把多余的空子图删掉
for j in range(len(cols), len(axes)):
    fig.delaxes(axes[j])

axes[max(0, len(cols)-1)].set_xlabel("Time (s)", fontsize=8)

plt.tight_layout()

# 生成和 CSV 取名相同的图像保存路径并保存
csv_dir, csv_filename = os.path.split(csv_path)
pic_dir = csv_dir.replace("csv", "pic")
if not os.path.exists(pic_dir):
    os.makedirs(pic_dir)
save_path = os.path.join(pic_dir, csv_filename.replace(".csv", ".png"))
plt.savefig(save_path, dpi=300, bbox_inches='tight')
print(f"图像已保存至: {save_path}")

plt.show()
