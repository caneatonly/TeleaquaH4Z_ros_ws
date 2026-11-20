# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python plot_experiment_abstract.py

import math
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np  # 新增

# 1. 想要对比的多个实验文件：名称 -> 路径
base = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log"
# datasets = {
#     "WaterLike_z1_to_z2": f"{base}/WaterLike_z1_to_z2.csv",
#     " ": f"{base}/Fiberglass_z1_to_z2.csv",
#     "Foam_z1_to_z2": f"{base}/Foam_z1_to_z2.csv",
#     # z1_to_z2
# }
# datasets = {
#     "WaterLike_z2_to_z1": f"{base}/WaterLike_z2_to_z1.csv",
#     "Fiberglass_z2_to_z1": f"{base}/Fiberglass_z2_to_z1.csv",
#     "Foam_z2_to_z1": f"{base}/Foam_z2_to_z1.csv",
#     # z2_to_z1
# }
# datasets = {
#     "WaterLike_z1_to_z3": f"{base}/WaterLike_z1_to_z3.csv",
#     "Fiberglass_z1_to_z3": f"{base}/Fiberglass_z1_to_z3.csv",
#     "Foam_z1_to_z3": f"{base}/Foam_z1_to_z3.csv",
#     # z1_to_z3
# }
datasets = {
    "WaterLike": f"{base}/WaterLike_z1_to_z2.csv",
    "Fiberglass": f"{base}/Fiberglass_z1_to_z2.csv",
    "Foam": f"{base}/Foam_z1_to_z2.csv",
}

# 2. 读入所有数据
dfs = {}
for name, path in datasets.items():
    dfs[name] = pd.read_csv(path)

# 3. 所有数据共同拥有的列，防止有的文件缺某些列
'''cols_candidate = [
    "pos_x","pos_y","pos_z",
    "roll","pitch","yaw",
    "lin_vx","lin_vy","lin_vz",
    "ang_vx","ang_vy","ang_vz",
    "lin_ax","lin_ay","lin_az",
    "ang_ax","ang_ay","ang_az",
    "buoy_x","buoy_y","buoy_z",
    "Swet",
    "T1","T2","T3","T4","T_sum"
]'''
cols_candidate = ["pos_z", "lin_vz", "lin_az"]

# 求交集：只画所有 df 都有的列
common_cols = set(cols_candidate)
for df in dfs.values():
    common_cols &= set(df.columns)

cols = [c for c in cols_candidate if c in common_cols]
n = len(cols)
if n == 0:
    raise RuntimeError("没有找到所有数据共同拥有的可绘制列，请检查 CSV 表头")

# --- 用于裁剪收敛尾部的辅助函数 ---
def trim_converged_tail(t_series, y_series, tol=1e-4, margin_ratio=0.05):
    """
    根据数据自动裁掉“很早就收敛”的尾部：
    以最后一个点为参照，只要 |y - y_last| > tol 的点都认为还在变化，
    找到最后一个还在变化的索引，再向后保留一点 margin。
    """
    y = np.asarray(y_series)
    if y.size < 5:
        return t_series, y_series

    last = y[-1]
    diff = np.abs(y - last)
    idx = np.where(diff > tol)[0]
    if idx.size == 0:
        # 全程几乎是常数，直接不裁剪
        return t_series, y_series

    last_change = idx[-1]
    margin = int(len(y) * margin_ratio)
    end = min(len(y), last_change + margin)

    return t_series.iloc[:end], y_series.iloc[:end]

# 4. 自动排布子图
n = len(cols)
ncols = 4                   # 3 个量，刚好一行 3 张
nrows = math.ceil(n / ncols)
fig, axes = plt.subplots(
    nrows, ncols,
    figsize=(ncols * 4.2, nrows * 2.4),
    sharex=False
)

axes = axes.ravel() if nrows * ncols > 1 else [axes]

for i, col in enumerate(cols):
    ax = axes[i]
    for j, (name, df) in enumerate(dfs.items()):
        t = df["t"]
        y = df[col]

        # 对不同列使用不同的裁剪阈值
        if col == "lin_vz":
            # 速度量级较小，用更严格的 tol
            t_plot, y_plot = trim_converged_tail(
                t, y,
                tol=0.025,        # 可根据实际曲线微调
                margin_ratio=0.1
            )
        elif col == "lin_az":
            # 加速度一般抖动大一些，用稍大的 tol
            t_plot, y_plot = trim_converged_tail(
                t, y,
                tol=1.5,        # 比 lin_vz 松很多
                margin_ratio=0.1
            )
        else:
            # pos_z 不裁剪
            t_plot, y_plot = t, y

        # T 推力和 RPM 子图按约定取反显示。
        if col.startswith("T") or col.startswith("RPM"):
            y_plot = -y_plot

        ax.plot(
            t_plot, y_plot,
            marker='.', linestyle='-',
            markersize=1.5, linewidth=0.6, alpha=0.9,
            label=name
        )

    ax.set_title(col, fontsize=8)
    ax.grid(True, linewidth=0.3)
    ax.tick_params(labelsize=6)

# 删掉多余子图
for j in range(len(cols), len(axes)):
    fig.delaxes(axes[j])

# 只在最后一个子图标注 x 轴
axes[max(0, len(cols) - 1)].set_xlabel("Time (s)", fontsize=8)

# 统一图例：放在整张图外侧，避免每个子图都重复
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(
    handles, labels,
    loc="upper right",
    bbox_to_anchor=(0.83, 0.39),
    fontsize=10
)

plt.tight_layout()
plt.show()
