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
if len(sys.argv) > 2:
    csv_path1 = sys.argv[1]
    csv_path2 = sys.argv[2]
elif len(sys.argv) > 1:
    csv_path1 = sys.argv[1]
    csv_path2 = sys.argv[1] # 如果只传了一个，则第二个默认一样，或者你可以修改默认路径
else:
    csv_path1 = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Thrust_test/csv/thrust_test_20260423_160321.csv"
    csv_path2 = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Thrust_test/csv/thrust_test_20260423_160201.csv"

df1 = pd.read_csv(csv_path1)
df2 = pd.read_csv(csv_path2)

# 限制时间窗口从2秒到4秒
# df1 = df1[(df1["t"] >= 2) & (df1["t"] <= 3)]
# df2 = df2[(df2["t"] >= 2) & (df2["t"] <= 3)]

# 3. 准备绘图，仅绘制第2个推力器
fig, ax1 = plt.subplots(figsize=(8, 6))

i = 2
z1, rpm1, rho1 = df1["pos_z"], -df1[f"RPM{i}"], df1[f"rho_eff_{i}"]
z2, rpm2, rho2 = df2["pos_z"], -df2[f"RPM{i}"], df2[f"rho_eff_{i}"]

# 绘制 RPM (蓝色, 左侧Y轴)
ax1.plot(z1, rpm1, color="blue", marker=".", markersize=1.5, linestyle="-.", linewidth=0.8, alpha=0.8, label="RPM out")
ax1.plot(z2, rpm2, color="blue", marker="", markersize=1.5, linestyle="-", linewidth=0.8, alpha=0.8, label="RPM in")
ax1.set_ylabel(f"RPM {i}", color="blue", fontsize=10)
ax1.tick_params(axis="y", labelsize=8, labelcolor="blue")
ax1.set_ylim(bottom=-5000)  # 设置RPM下限为-5000
ax1.grid(True, linewidth=0.3)
ax1.legend(loc="upper left", fontsize=7)

# 绘制 rho_eff (红色, 右侧Y轴1)
ax2 = ax1.twinx()
ax2.plot(z1, rho1, color="red", marker=".", markersize=1.5, linestyle="-.", linewidth=0.8, alpha=0.8, label="rho_eff out")
ax2.plot(z2, rho2, color="red", marker="", markersize=1.5, linestyle="-", linewidth=0.8, alpha=0.8, label="rho_eff in")
ax2.set_ylabel(f"rho_eff {i}", color="red", fontsize=10)
ax2.tick_params(axis="y", labelsize=8, labelcolor="red")
ax2.set_ylim(top=1500)  # 设置rho_eff上限为1500
ax2.legend(loc="upper right", fontsize=7)

# X轴设置: 范围 -0.5 到 0.5，反向显示（0.5在左侧，-0.5在右侧）
ax1.set_xlim(0.05, -0.05)
ax1.set_xlabel("z", fontsize=10)

# 标注 Water (z>0) 和 Air (z<0)
yrange = ax1.get_ylim()
y_pos = yrange[0] + (yrange[1] - yrange[0]) * 0.95
# 因为 x 已经反转，因此 0.025 偏左放置 water，-0.025 偏右放置 air
ax1.text(0.025, y_pos, "water", color="black", ha="center", va="top", bbox=dict(facecolor='white', alpha=0.7, edgecolor='none'))
ax1.text(-0.025, y_pos, "air", color="black", ha="center", va="top", bbox=dict(facecolor='white', alpha=0.7, edgecolor='none'))

plt.tight_layout()

# 生成和 CSV1 取名相同的图像保存路径并保存
csv_dir, csv_filename = os.path.split(csv_path1)
pic_dir = csv_dir.replace("csv", "pic")
if not os.path.exists(pic_dir):
    os.makedirs(pic_dir)
save_path = os.path.join(pic_dir, csv_filename.replace(".csv", ".png"))
plt.savefig(save_path, dpi=300, bbox_inches='tight')
print(f"图像已保存至: {save_path}")

plt.show()
