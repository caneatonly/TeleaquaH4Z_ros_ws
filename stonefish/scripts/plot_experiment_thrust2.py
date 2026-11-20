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
# df = df[(df["t"] >= 2) & (df["t"] <= 3)]  # 注释掉这行以使用全部数据

# 2. 选时间作为横坐标
t = df["t"]

# 3. 准备绘图，4个子图对应4个推力器
fig, axes = plt.subplots(2, 2, figsize=(12, 10))
axes = axes.ravel()

# 使用点图绘制，不连线以反映z轴往复的情况
for i in range(1, 5):
    ax1 = axes[i-1]
    z = df["pos_z"]
    # RPM 子图按约定取反显示。
    rpm = -df[f"RPM{i}"]
    rho = df[f"rho_eff_{i}"]
    
    # 绘制 RPM (蓝色, 左侧Y轴)
    ax1.plot(z, rpm, color="blue", marker=".", markersize=2.0, linestyle="-", linewidth=0.5, alpha=0.8)
    ax1.set_ylabel(f"RPM {i}", color="blue", fontsize=10)
    ax1.tick_params(axis="y", labelsize=8, labelcolor="blue")
    ax1.set_ylim(bottom=-5000)  # 设置RPM下限为-5000
    ax1.grid(True, linewidth=0.3)
    
    # 绘制 rho_eff (红色, 右侧Y轴)
    ax2 = ax1.twinx()
    ax2.plot(z, rho, color="red", marker=".", markersize=2.0, linestyle="-", linewidth=0.5, alpha=0.8)
    ax2.set_ylabel(f"rho_eff {i}", color="red", fontsize=10)
    ax2.tick_params(axis="y", labelsize=8, labelcolor="red")
    ax2.set_ylim(top=1500)  # 设置rho_eff上限为1500
    
    # X轴设置: 范围 -0.5 到 0.5，反向显示（0.5在左侧，-0.5在右侧）
    ax1.set_xlim(0.05, -0.05)
    ax1.set_xlabel("z", fontsize=10)
    
    # 标注 Water (z>0) 和 Air (z<0)
    yrange = ax1.get_ylim()
    y_pos = yrange[0] + (yrange[1] - yrange[0]) * 0.95
    # 因为 x 已经反转，因此 0.25 偏左放置 water，-0.25 偏右放置 air
    ax1.text(0.25, y_pos, "water", color="black", ha="center", va="top", bbox=dict(facecolor='white', alpha=0.7, edgecolor='none'))
    ax1.text(-0.25, y_pos, "air", color="black", ha="center", va="top", bbox=dict(facecolor='white', alpha=0.7, edgecolor='none'))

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
