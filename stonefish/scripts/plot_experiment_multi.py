# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python plot_experiment_multi.py

import os
import math
import pandas as pd
import matplotlib.pyplot as plt

# 1. 想要对比的多个实验文件：名称 -> 路径
# base = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Ventilation"
base = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/Phase0"
# datasets = {
#     "WaterLike": f"{base}/WaterLike_z1_to_z2.csv",
#     "Fiberglass": f"{base}/Fiberglass_z1_to_z2.csv",
#     "Foam": f"{base}/Foam_z1_to_z2.csv",
#     # z1_to_z2
# }
# datasets = {
#     "WaterLike": f"{base}/WaterLike_z2_to_z1.csv",
#     "Fiberglass": f"{base}/Fiberglass_z2_to_z1.csv",
#     "Foam": f"{base}/Foam_z2_to_z1.csv",
#     # z2_to_z1
# }
# datasets = {
#     "WaterLike": f"{base}/WaterLike_z1_to_z3.csv",
#     "Fiberglass": f"{base}/Fiberglass_z1_to_z3.csv",
#     "Foam": f"{base}/Foam_z1_to_z3.csv",
#     # z1_to_z3
# }
# datasets = {
#     "colinear": f"{base}/colinear.csv",
#     "cross": f"{base}/cross.csv",
#     "opposing": f"{base}/opposing.csv",
# }
datasets = {
    "original": f"{base}/HybridPropeller_z1_z2_original.csv",
    "filtered": f"{base}/HybridPropeller_z1_z2_submergedRatioFiltered.csv",
}
# datasets = {
#     "original": f"{base}/HybridPropeller_z2_z1_original.csv",
#     # "submerged": f"{base}/HybridPropeller_z2_z1_submergedRatio.csv",
#     "filtered": f"{base}/HybridPropeller_z2_z1_submergedRatioFiltered.csv",
# }

# 2. 读入所有数据
max_time = 15.0  # 设置你想绘制的最大时间，如果不限制可设为 None (例如：max_time = 2.0)

dfs = {}
for name, path in datasets.items():
    df = pd.read_csv(path, low_memory=False)
    if len(df) > 0:
        first_col = df.columns[0]
        # 查找重复表头的位置（若数据等于列名，说明出现了新的表头）
        repeats = df[df[first_col].astype(str).str.strip() == str(first_col).strip()].index
        if len(repeats) > 0:
            df = df.iloc[:repeats[0]]  # 仅保留第一次试验的数据
        # 因为中间可能夹杂字符串，pandas 会将列解析为 object，需要转回数值型
        df = df.apply(pd.to_numeric, errors='coerce')
        
        # --- 仅保留指定时间以内的数据 ---
        if max_time is not None and "t" in df.columns:
            df = df[df["t"] <= max_time]
            
    dfs[name] = df

# 3. 指定想要绘制的列（只需保留你想要绘制的列名即可）
cols_candidate = [
    "pos_z",
    "lin_ay",
    "buoy_y",
    "T_sum",
    # "pos_x", "pos_y",
    # "roll", "yaw",
    # "lin_vx", "lin_vy",
    # "ang_vx","ang_vy","ang_vz",
    # "lin_ax","lin_ay","lin_az",
    # "ang_ax","ang_ay","ang_az",
    # "buoy_x","buoy_y","buoy_z",
    # "Swet",
    # "T1","T2","T3","T4","T_sum"
]

# 求交集：只画所有 df 都有的列
common_cols = set(cols_candidate)
for df in dfs.values():
    common_cols &= set(df.columns)

cols = [c for c in cols_candidate if c in common_cols]
n = len(cols)
if n == 0:
    raise RuntimeError("没有找到所有数据共同拥有的可绘制列，请检查 CSV 表头")

# 4. 自动排布子图
ncols = 2                    # 每行 4 张图
nrows = math.ceil(n / ncols)
fig, axes = plt.subplots(
    nrows, ncols,
    figsize=(ncols * 3, nrows * 2.2)
)

axes = axes.ravel() if nrows * ncols > 1 else [axes]

# matplotlib 会自动循环颜色，也可以自己指定颜色列表
# colors = ["C0", "C1", "C2", "C3", ...]

for i, col in enumerate(cols):
    ax = axes[i]
    for j, (name, df) in enumerate(dfs.items()):
        t = df["t"]
        data = df[col]
        # T 推力和 RPM 子图按约定取反显示。
        if col.startswith("T") or col.startswith("RPM"):
            data = -data
        ax.plot(
            t, data,
            # color=colors[j % len(colors)],  # 如需固定颜色可打开这一行
            marker='.', linestyle='-',
            markersize=0.5, linewidth=0.3, alpha=0.9,
            label=name
        )

    ax.set_title(col, fontsize=8)
    ax.grid(True, linewidth=0.3)
    ax.tick_params(labelsize=6)
    
    # 在每个子图下都加上 x 轴标注
    ax.set_xlabel("Time (s)", fontsize=8)
    
    # 当绘制 pos_z 时，反转 y 轴（负值在上，正值在下）
    if col == "pos_z":
        ax.invert_yaxis()

# 删掉多余子图
for j in range(len(cols), len(axes)):
    fig.delaxes(axes[j])

# 将图例放在第一个子图内部，loc="best" 会自动寻找不遮挡数据的最佳位置
axes[1].legend(loc="best", fontsize=5)
axes[3].legend(loc="best", fontsize=5)

plt.tight_layout()

# --- 5. 保存图片 ---
output_dir = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/pics"
os.makedirs(output_dir, exist_ok=True)  # 若文件夹不存在则自动创建
output_filename = "exp2_z1_to_z2.png"  # exp1_z1_to_z2, exp1_z2_to_z1, exp1_z1_to_z3
output_path = os.path.join(output_dir, output_filename)
plt.savefig(output_path, dpi=300, bbox_inches='tight')
print(f"图片已保存至: {output_path}")

# plt.show()
