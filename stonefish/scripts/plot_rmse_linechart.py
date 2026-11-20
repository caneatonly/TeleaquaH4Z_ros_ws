# 用法示例：
#   cd /home/clj/stonefish_base/scripts
#   python plot_rmse_linechart.py

import csv
import os
import matplotlib.pyplot as plt
import numpy as np
import warnings
from scipy.interpolate import PchipInterpolator

PICS_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/pics"
DATA_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/data"
os.makedirs(PICS_DIR, exist_ok=True)

def plot_linecharts_grouped():
    csv_file = os.path.join(DATA_DIR, "attitude_rmse_summary.csv")
    if not os.path.exists(csv_file):
        print(f"找不到汇总数据文件: {csv_file}")
        return

    conditions = ["Baseline (No Wind)", "Colinear", "Opposing", "Cross"]
    angles = ["0°", "45°", "90°", "135°", "180°", "225°", "270°", "315°"]
    waves = [f"Wave_{i/10.0:.1f}" for i in range(13)]
    
    # 预先分配数据结构 parsed_data[condition][angle_index, wave_index]
    parsed_data = {cond: np.full((8, 13), np.nan) for cond in conditions}
    
    with open(csv_file, 'r', newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            cond = row['Condition']
            ang = row['Angle']
            if cond in parsed_data and ang in angles:
                a_idx = angles.index(ang)
                for w_idx, w in enumerate(waves):
                    val_str = row.get(w, "NaN")
                    parsed_data[cond][a_idx, w_idx] = float(val_str) if val_str != "NaN" else np.nan

    # 准备 2x2 子图
    fig, axes = plt.subplots(2, 2, figsize=(14, 10), sharex=True, sharey=True)
    axes = axes.flatten()
    
    # 定义 3 个宏观等级组
    groups = {
        "Low Disturbance (Lv 0-4)": {"indices": [0, 1, 2, 3, 4], "color": "#2ca02c", "marker": "o"},     # 绿
        "Medium Disturbance (Lv 4-9)": {"indices": [4, 5, 6, 7, 8, 9], "color": "#ff7f0e", "marker": "o"},  # 橘
        "High Disturbance (Lv 10-12)": {"indices": [10, 11, 12], "color": "#d62728", "marker": "o"} # 红
    }
    
    for i, cond in enumerate(conditions):
        ax = axes[i]
        
        for g_name, g_info in groups.items():
            # 提取本组包含的所有波浪等级列
            subset_data = parsed_data[cond][:, g_info["indices"]]
            
            # 沿着波浪维度(axis=1)求平均、最小、最大，忽略 NaN
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", category=RuntimeWarning)
                y_mean = np.nanmean(subset_data, axis=1)
                y_min = np.nanmin(subset_data, axis=1)
                y_max = np.nanmax(subset_data, axis=1)
                
            x_vals = np.arange(8)
            valid_mask = ~np.isnan(y_mean)
            
            # 如果存在有效数据，进行平滑插值和填充
            if valid_mask.any():
                x_val_clean = x_vals[valid_mask]
                y_min_clean = y_min[valid_mask]
                y_max_clean = y_max[valid_mask]
                
                # 当数据点 >= 2 时启用平滑填充
                if len(x_val_clean) >= 2:
                    x_smooth = np.linspace(x_val_clean.min(), x_val_clean.max(), 300)
                    # PchipInterpolator 可以保证插值不会产生多余的上下越调(overshoot)
                    interp_min = PchipInterpolator(x_val_clean, y_min_clean)
                    interp_max = PchipInterpolator(x_val_clean, y_max_clean)
                    
                    y_min_smooth = interp_min(x_smooth)
                    y_max_smooth = interp_max(x_smooth)
                    
                    # 绘制平滑的上下限轮廓线，使用较淡的颜色
                    ax.plot(x_smooth, y_min_smooth, color=g_info["color"], alpha=0.3, linewidth=1.0)
                    ax.plot(x_smooth, y_max_smooth, color=g_info["color"], alpha=0.3, linewidth=1.0)
                    
                    # 在上下限之间进行半透明填充
                    ax.fill_between(x_smooth, y_min_smooth, y_max_smooth, color=g_info["color"], alpha=0.15)
            
            # 绘制均值主折线
            ax.plot(x_vals, y_mean, marker=g_info["marker"], markersize=5, linewidth=1.5,
                    label=g_name, color=g_info["color"])
            
        ax.set_title(f"Condition: {cond}", fontsize=14, pad=10, fontweight='bold')
        ax.set_xticks(range(8))
        ax.set_xticklabels(angles)
        
        # 增加背板辅助线
        ax.grid(True, linestyle='--', alpha=0.6)
        
        # 添加一条 25 度的安全阈值虚线 (可根据需要修改或删除)
        ax.axhline(25, color='gray', linestyle='-.', alpha=0.8, linewidth=1.5, zorder=0, label="Safety Threshold (25°)")
        
        # 坐标轴标签
        if i % 2 == 0:
            ax.set_ylabel('Attitude RMSE (deg)', fontsize=12)
        if i >= 2:
            ax.set_xlabel('Relative Heading Angle', fontsize=12)

    # 提取第一张图的图例（低中高三组 + 阈值线）
    handles, labels = axes[0].get_legend_handles_labels()
    # 因为四个子图都会画 Safety Threshold，去重一下
    unique_labels = dict(zip(labels, handles))
    fig.legend(unique_labels.values(), unique_labels.keys(), 
               loc='upper center', bbox_to_anchor=(0.5, 1.05), ncol=4, fontsize=12)
    
    fig.suptitle('Attitude Degradation Trends by Disturbance Level', fontsize=18, y=1.1)
    
    plt.tight_layout()
    output_png = os.path.join(PICS_DIR, 'attitude_rmse_linecharts_grouped.png')
    plt.savefig(output_png, dpi=300, bbox_inches='tight')
    print(f"[OK] 成功生成高清分组折线图: {output_png}")

if __name__ == "__main__":
    plot_linecharts_grouped()
