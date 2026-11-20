# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts

import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
from matplotlib.collections import LineCollection
import numpy as np
import os
import csv
import math
import glob

# ================= 全局路径配置 =================
PICS_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/pics"
DATA_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/data"
os.makedirs(PICS_DIR, exist_ok=True)
os.makedirs(DATA_DIR, exist_ok=True)

# ================= 真实数据解析部分 =================

def extract_rmse_from_csv(csv_path, t_start=None, t_end=None):
    """
    从单个 CSV 文件计算指定时间区间内的姿态 RMSE
    如果未指定 t_start/t_end，则统计全局。
    """
    if not os.path.exists(csv_path):
        return None
        
    squared_error_sum = 0.0
    count = 0
    
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t_val = float(row["t"])
                # 过滤时间区间
                if t_start is not None and t_val < t_start:
                    continue
                if t_end is not None and t_val > t_end:
                    continue
                    
                # 提取 roll和pitch，C++ 记录为弧度，转换为角度
                roll_deg = math.degrees(float(row["roll"]))
                pitch_deg = math.degrees(float(row["pitch"]))
                
                # 目标是0度，平方面值直接累加
                squared_error_sum += (roll_deg**2 + pitch_deg**2)
                count += 1
            except (ValueError, KeyError):
                continue
                
    if count == 0:
        return None
        
    # 计算均方根
    return math.sqrt(squared_error_sum / count)

def load_real_attitude_data(base_dir):
    """遍历指定实验总目录下的所有 EXP_* 文件夹，对多轮实验的 RMSE 进行平均统计"""
    angles = ["0", "45", "90", "135", "180", "225", "270", "315"]
    
    # 特殊处理：如果路径中包含 fluid_only，则文件名使用 _v 且范围为 0.0~12.0(步长1.0)
    if "fluid_only" in base_dir:
        file_prefix = "v"
        query_waves = [f"{float(i):.1f}" for i in range(13)]  # ['0.0', '1.0', '2.0' ... '12.0']
    else:
        file_prefix = "w"
        query_waves = ["0.0", "0.1", "0.2", "0.3", "0.4", "0.5", "0.6", "0.7", "0.8", "0.9", "1.0", "1.1", "1.2"]

    # 查找所有格式为 EXP_ 的文件夹
    search_pattern = os.path.join(base_dir, "EXP_*")
    exp_dirs = [d for d in glob.glob(search_pattern) if os.path.isdir(d)]
    
    if not exp_dirs:
        print(f"[严重警告] 没有在 {base_dir} 下找到任何的 EXP_* 实验数据集！该组将在图中留白。")
        return [[] for _ in range(8)]
        
    print(f"\n--- 在 {base_dir} 下找到 {len(exp_dirs)} 组多轮实验开始平均 ---")

    # 按照角度组织的数组列表: 包含 8 个子数组
    data_by_angle = []
    
    for a in angles:
        angle_rmse_list = []
        for w in query_waves:
            # 用于收集不同轮次同一工况下的 RMSE
            runs_rmse = []
            
            for exp_dir in exp_dirs:
                # 使用动态前缀拼接文件名
                csv_file = os.path.join(exp_dir, f"robust_a{a}_{file_prefix}{w}.csv")
                
                # =============== 在这里设置你想截取的时间区间 ===============
                # 假设跨域核心挣扎发生在前 5 秒的 1.0s ~ 4.0s 之间
                rmse_val = extract_rmse_from_csv(csv_file, t_start=0.0, t_end=5.0)
                # ==========================================================
                
                if rmse_val is not None:
                    runs_rmse.append(rmse_val)
            
            # 如果存在有效的实验数据则取平均，不存在则精确填入 np.nan 占位以保证列对齐
            if runs_rmse:
                avg_rmse = sum(runs_rmse) / len(runs_rmse)
                angle_rmse_list.append(avg_rmse)
            else:
                angle_rmse_list.append(np.nan)
        
        data_by_angle.append(angle_rmse_list)
        
    return data_by_angle

def plot_attitude_boxplot(datasets, angles_labels):
    """绘制不同洋流/风视角下，姿态 RMSE 的分组箱线图 (体现侧风/迎风的不对称性)"""
    # 创建 2x2 网格子图
    fig, axes = plt.subplots(2, 2, figsize=(14, 10), sharex=True, sharey=True)
    axes = axes.flatten()

    positions = np.arange(len(angles_labels))
    width = 0.5

    for i, (title, data, facecolor, edgecolor) in enumerate(datasets):
        ax = axes[i]
        
        # 过滤 NaN 值，防止 Matplotlib 无法处理包含 NaN 的数组
        clean_data = [[val for val in row if not np.isnan(val)] for row in data]

        # 绘制当前子图的箱线图
        ax.boxplot(clean_data, positions=positions, widths=width, 
                   patch_artist=True, showfliers=False, 
                   boxprops=dict(facecolor=facecolor, color=edgecolor))

        # 设置子图标题
        ax.set_title(title, fontsize=14, pad=10, fontweight='bold')
        ax.set_xticks(positions)
        ax.set_xticklabels(angles_labels)
        ax.grid(axis='y', linestyle='--', alpha=0.7)

        # 添加网格坐标的标签
        if i >= 2:
            ax.set_xlabel('Relative Heading Angle (0° = Head Flow, 90° = Cross Flow)', fontsize=11)
        if i % 2 == 0:
            ax.set_ylabel('Attitude RMSE (deg)', fontsize=11)

    fig.suptitle('Attitude Stability vs. Relative Heading Angle under Different Wind-Current Fields', fontsize=18, y=1.02)
    
    plt.tight_layout()
    out_png = os.path.join(PICS_DIR, 'attitude_boxplot.png')
    plt.savefig(out_png, dpi=300, bbox_inches='tight')
    print(f"Saved {out_png}")

def extract_energy_from_csv(csv_path, int_t_start=0.0, int_t_end=2.0):
    """提取成功的起飞能耗（推力指定时间段内积分）；失败则返回 None"""
    if not os.path.exists(csv_path):
        return None
        
    t_list_all, z_list_all = [], []
    t_list_int, tsum_list_int = [], []
    
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t = float(row["t"])
                z = float(row["pos_z"])
                
                t_list_all.append(t)
                z_list_all.append(z)
                
                # 仅在 0~2s 区间内累计用于推力积分的数据
                if int_t_start <= t <= int_t_end:
                    t_list_int.append(t)
                    tsum_list_int.append(abs(float(row["T_sum"])))
                    
            except (ValueError, KeyError):
                continue
                
    if len(t_list_all) < 2: return None
        
    # 判断是否成功跨越：全局时间的最后0.5秒平均z轴是否在空中(目标为-1.0，设阈值为-0.5)
    t_max = t_list_all[-1]
    tail_z = [z for t, z in zip(t_list_all, z_list_all) if t >= t_max - 0.5]
    if not tail_z or sum(tail_z) / len(tail_z) > -0.5:
        return None # 未离开水面，跨越失败
        
    if len(t_list_int) < 2: return 0.0
    
    # 推力积分作为能耗度量 (修复 DeprecationWarning，并锁定积分时间窗 0~2s)
    energy = np.trapezoid(tsum_list_int, x=t_list_int)
    
    # === 新增：异常大值过滤。一般 2 秒内推力积分在 180~250 之间，若超过极大值（如1000）视为判定逃逸的异常失败 ===
    if energy > 1000.0:
        return None
        
    return energy

def load_real_energy_data(base_dir):
    """加载提取指定目录下所有工况的能耗真实数据，失败为NaN"""
    angles = ["0", "45", "90", "135", "180", "225", "270", "315"]
    if "fluid_only" in base_dir:
        file_prefix = "v"
        query_waves = [f"{float(i):.1f}" for i in range(13)]
    else:
        file_prefix = "w"
        query_waves = ["0.0", "0.1", "0.2", "0.3", "0.4", "0.5", "0.6", "0.7", "0.8", "0.9", "1.0", "1.1", "1.2"]

    search_pattern = os.path.join(base_dir, "EXP_*")
    exp_dirs = [d for d in glob.glob(search_pattern) if os.path.isdir(d)]
    
    # 初始化为全 NaN，行列对应 13 波高 x 8 角度
    data = np.full((13, 8), np.nan)
    if not exp_dirs: return data

    for w_idx, w in enumerate(query_waves):
        for a_idx, a in enumerate(angles):
            energies = []
            for exp_dir in exp_dirs:
                csv_file = os.path.join(exp_dir, f"robust_a{a}_{file_prefix}{w}.csv")
                eng = extract_energy_from_csv(csv_file)
                if eng is not None:
                    energies.append(eng)
            if energies:
                data[w_idx, a_idx] = sum(energies) / len(energies)
                
    return data

def plot_energy_heatmap_masked(base_dirs):
    """绘制仅包含成功案例的能耗热力图 (2x2 四个工况子图对比)"""
    if not base_dirs:
        return
        
    angles_labels = ["0°", "45°", "90°", "135°", "180°", "225°", "270°", "315°"]
    waves_labels = [f"{i/10.0:.1f}" for i in range(13)]
    
    # 提取四个工况的数据
    heatmaps_data = []
    print("\n>>> 开始提取提取真实能耗热力图数据...")
    for cond, dpath in base_dirs.items():
        hdata = load_real_energy_data(dpath)
        heatmaps_data.append((cond, hdata))
        
    # 获取全局最大最小值，用于统一颜色带跨度
    valid_vals = []
    for _, hd in heatmaps_data:
        valid_vals.extend(hd[~np.isnan(hd)])
    vmin = min(valid_vals) if valid_vals else 0.0
    vmax = max(valid_vals) if valid_vals else 1.0

    fig, axes = plt.subplots(2, 2, figsize=(14, 10), sharex=True, sharey=True)
    axes = axes.flatten()
    
    cmap = plt.cm.viridis
    cmap.set_bad(color='lightgray') # 失败区域(NaN)设为灰色
    
    for i, (cond, hdata) in enumerate(heatmaps_data):
        ax = axes[i]
        cax = ax.imshow(hdata, cmap=cmap, aspect='auto', origin='lower', vmin=vmin, vmax=vmax)
        
        ax.set_title(cond, fontsize=14, fontweight='bold')
        ax.set_xticks(np.arange(len(angles_labels)))
        ax.set_xticklabels(angles_labels)
        ax.set_yticks(np.arange(len(waves_labels)))
        ax.set_yticklabels(waves_labels)
        
        if i >= 2:
            ax.set_xlabel('Relative Heading Angle', fontsize=12)
        if i % 2 == 0:
            ax.set_ylabel('Disturbance Level (Lv. 0 ~ 12)', fontsize=12)

    # 抽取出来添加全局 colorbar
    fig.subplots_adjust(right=0.88, hspace=0.15)
    cbar_ax = fig.add_axes([0.90, 0.15, 0.02, 0.7])
    fig.colorbar(cax, cax=cbar_ax, label='Cumulative Energy (Sum of |Thrust| * dt)')
    
    fig.suptitle('Cumulative Energy Heatmap (Successful Crossings Only)', fontsize=18, y=0.96)
    
    out_png = os.path.join(PICS_DIR, 'energy_heatmap_masked.png')
    plt.savefig(out_png, dpi=300, bbox_inches='tight')
    print(f"Saved {out_png}")

    # ================= 新增：汇总能耗数据到 CSV =================
    energy_csv = os.path.join(DATA_DIR, "energy_summary.csv")
    try:
        with open(energy_csv, "w", newline="") as f:
            writer = csv.writer(f)
            # 写入表头
            waves_headers = [f"Wave_{w/10.0:.1f}" for w in range(13)]
            writer.writerow(["Condition", "Angle"] + waves_headers)
            
            for cond, hdata in heatmaps_data:
                # hdata 结构是 13(波高) x 8(角度)，我们需要按角度输出(按列提取)
                for a_idx, ang_label in enumerate(angles_labels):
                    row_vals = hdata[:, a_idx]
                    row_str = [f"{val:.3f}" if not np.isnan(val) else "NaN" for val in row_vals]
                    writer.writerow([cond, ang_label] + row_str)

        print(f"[OK] 已将四种工况的能耗统计导出至: {os.path.abspath(energy_csv)}")
    except Exception as e:
        print(f"[错误] 导出能耗 CSV 失败: {e}")
    # ==========================================================

def extract_trajectory_from_csv(csv_path):
    """从 CSV 文件提取坐标轨迹 (t, x, y, z)"""
    if not os.path.exists(csv_path):
        return None, None, None, None
        
    t_list, x_list, y_list, z_list = [], [], [], []
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t_list.append(float(row["t"]))
                x_list.append(float(row["pos_x"]))
                y_list.append(float(row["pos_y"]))
                z_list.append(float(row["pos_z"]))
            except (ValueError, KeyError):
                continue
    return np.array(t_list), np.array(x_list), np.array(y_list), np.array(z_list)

def plot_trajectory_2d_projections(base_dirs):
    """绘制真实轨迹的顶视图 (仅保留特定 4 个角度横向排列)"""
    if not base_dirs:
        return

    # ============== 选取 4 种过渡角度，固定典型海浪/流速 ==============
    target_angles = ["90", "135", "180", "225"]
    target_wave_idx = 4
    # =============================================================

    # 创建 1 行 4 列的画幅
    fig, axes = plt.subplots(1, 4, figsize=(24, 6))
    
    # 配色字典，设定各工况基础颜色和对应的渐变光谱
    colors = {
        "Colinear": "red",
        "Opposing": "green",
        "Cross": "purple"
    }
    cmaps = {
        "Colinear": plt.cm.Reds,
        "Opposing": plt.cm.Greens,
        "Cross": plt.cm.Purples
    }

    print(f"\n>>> 开始提取特性切片轨迹 (Level={target_wave_idx}, Angles={target_angles})...")
    
    for col_idx, target_angle in enumerate(target_angles):
        ax_top = axes[col_idx]
        
        # 预设底图/原点
        ax_top.plot(0, 0, marker='*', color='black', markersize=12, label='Start Point', zorder=5)

        for cond_name, dpath in base_dirs.items():
            # 我们在此不再绘制 Baseline，只对比复合流场
            if "Baseline" in cond_name or "fluid_only" in dpath:
                continue
                
            file_prefix = "w"
            query_w = f"{target_wave_idx/10.0:.1f}"

            # 寻找第一个存在的实验目录
            search_pattern = os.path.join(dpath, "EXP_*")
            exp_dirs = [d for d in glob.glob(search_pattern) if os.path.isdir(d)]
            
            if not exp_dirs:
                continue
                
            target_csv = os.path.join(exp_dirs[0], f"robust_a{target_angle}_{file_prefix}{query_w}.csv")
            t, x, y, z = extract_trajectory_from_csv(target_csv)
            
            if x is not None and len(x) > 0:
                c = colors.get(cond_name, "black")
                cmap_base = cmaps.get(cond_name, plt.cm.Blues)
                
                # 截断渐变色
                cmap_trunc = mcolors.LinearSegmentedColormap.from_list(
                    f'trunc_{cond_name}', cmap_base(np.linspace(0.3, 1.0, 256))
                )
                norm = plt.Normalize(t.min(), t.max())

                # 顶视图 (x, y)
                points_top = np.array([x, y]).T.reshape(-1, 1, 2)
                segments_top = np.concatenate([points_top[:-1], points_top[1:]], axis=1)
                
                lc_top = LineCollection(segments_top, cmap=cmap_trunc, norm=norm, linewidth=2.5)
                lc_top.set_array(t)
                ax_top.add_collection(lc_top)
                
                ax_top.plot(x, y, alpha=0.0)
                # 图例代理
                ax_top.plot([], [], color=c, linestyle='-', linewidth=3.0, label=cond_name)
                
                if len(x) > 10:
                    idx_prev = max(0, len(x) - 10)
                    ax_top.annotate('', xy=(x[-1], y[-1]), xytext=(x[idx_prev], y[idx_prev]),
                                    arrowprops=dict(arrowstyle="-|>,head_width=0.4,head_length=0.6", 
                                                    color=c, lw=2.0))

        # 格式化
        ax_top.set_xlabel('X Position (m)', fontsize=14)
        if col_idx == 0:
            ax_top.set_ylabel('Y Position (m)', fontsize=14)
            
        # 设置方正的比例
        ax_top.set_aspect('equal', adjustable='datalim')
        
        ax_top.set_title(f'Heading: {target_angle}°', fontsize=16, fontweight='bold')
        ax_top.grid(True, linestyle='--', alpha=0.6)
        
        if col_idx == 3:
            ax_top.legend(loc='lower right', fontsize=12)

    fig.suptitle(f'Horizontal Drift Comparison under Coupling Fields (Wave {target_wave_idx/10.0:.1f}m / Current {target_wave_idx/10.0:.1f}m/s)', fontsize=20, y=1.05)
    
    plt.tight_layout()
    out_png = os.path.join(PICS_DIR, 'trajectory_projections.png')
    plt.savefig(out_png, dpi=300, bbox_inches='tight')
    print(f"Saved {out_png}")

def plot_x_drift_linechart(base_dirs):
    """绘制随 Level 递增的 X 轴偏移量折线图 (包含均值主线与全角度上下限平滑包络)，并导出 CSV"""
    import warnings
    from scipy.interpolate import PchipInterpolator
    
    if not base_dirs:
        return

    # 这里我们需拉取 "所有4种" 工况用于 CSV 存储
    all_conditions = ["Baseline (No Wind)", "Colinear", "Opposing", "Cross"]
    
    # 仅绘制这三种风流耦合工况
    plot_conditions = ["Colinear", "Opposing", "Cross"]
        
    angles_labels = ["0", "45", "90", "135", "180", "225", "270", "315"]
    levels = list(range(13))
    
    # 为所有4种工况记录数据
    drift_data = {cond: np.full((13, 8), np.nan) for cond in all_conditions}
    
    print(f"\n>>> 开始提取X轴漂移量数据用于绘制折线包络图及 CSV 导出...")
    for cond in all_conditions:
        dpath = base_dirs.get(cond)
        if not dpath:
            continue

        file_prefix = "v" if "fluid_only" in dpath else "w"
        search_pattern = os.path.join(dpath, "EXP_*")
        exp_dirs = [d for d in glob.glob(search_pattern) if os.path.isdir(d)]
        
        if not exp_dirs:
            continue
        exp_dir = exp_dirs[0]
        
        for w_idx in levels:
            query_w = f"{w_idx/10.0:.1f}"
            for a_idx, ang in enumerate(angles_labels):
                csv_file = os.path.join(exp_dir, f"robust_a{ang}_{file_prefix}{query_w}.csv")
                t, x, y, z = extract_trajectory_from_csv(csv_file)
                if x is not None and len(x) > 0:
                    max_x_drift = np.nanmax(np.abs(x))
                    # 异常大值过滤：如果超过10米则视为数值发散(异常失效)，记为NaN忽略该点
                    if max_x_drift > 10.0:
                        drift_data[cond][w_idx, a_idx] = np.nan
                    else:
                        drift_data[cond][w_idx, a_idx] = max_x_drift

    # ================= 新增：汇总 X轴漂移 数据到 CSV =================
    drift_csv = os.path.join(DATA_DIR, "x_drift_summary.csv")
    try:
        with open(drift_csv, "w", newline="") as f:
            writer = csv.writer(f)
            waves_headers = [f"Wave_{w/10.0:.1f}" for w in levels]
            writer.writerow(["Condition", "Angle"] + waves_headers)
            
            for cond in all_conditions:
                for a_idx, ang_label in enumerate(angles_labels):
                    # 取出当前工况、当前角度下的全部13个波浪等级的漂移值
                    row_vals = drift_data[cond][:, a_idx] 
                    row_str = [f"{val:.3f}" if not np.isnan(val) else "NaN" for val in row_vals]
                    writer.writerow([cond, f"{ang_label}°"] + row_str)

        print(f"[OK] 已将四种工况的 最大X轴偏移 统计导出至: {os.path.abspath(drift_csv)}")
    except Exception as e:
        print(f"[错误] 导出 CSV 失败: {e}")
    # ==========================================================
                    
    # ================= 以下为绘图部分 (仅绘制 3 种工况) =================
    fig, ax = plt.subplots(figsize=(12, 7))
    
    colors = {
        "Colinear": "#d62728",
        "Opposing": "#2ca02c",
        "Cross": "#9467bd"
    }
    markers = {
        "Colinear": "o",
        "Opposing": "o",
        "Cross": "o"
    }
    
    for cond in plot_conditions:
        data = drift_data[cond]
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", category=RuntimeWarning)
            # 跨 8 个角度求统计量
            y_mean = np.nanmean(data, axis=1)
            y_min = np.nanmin(data, axis=1)
            y_max = np.nanmax(data, axis=1)
        
        x_vals = np.array(levels)
        valid_mask = ~np.isnan(y_mean)
        
        if valid_mask.any():
            x_val_clean = x_vals[valid_mask]
            y_mean_clean = y_mean[valid_mask]
            y_min_clean = y_min[valid_mask]
            y_max_clean = y_max[valid_mask]
            
            # 使用 Pchip 防止平滑插值的下冲/上调越界现象
            if len(x_val_clean) >= 2:
                x_smooth = np.linspace(x_val_clean.min(), x_val_clean.max(), 300)
                interp_min = PchipInterpolator(x_val_clean, y_min_clean)
                interp_max = PchipInterpolator(x_val_clean, y_max_clean)
                
                y_min_smooth = interp_min(x_smooth)
                y_max_smooth = interp_max(x_smooth)
                
                # 绘制淡色上下边界线及半透明填充
                ax.plot(x_smooth, y_min_smooth, color=colors[cond], alpha=0.3, linewidth=1.0)
                ax.plot(x_smooth, y_max_smooth, color=colors[cond], alpha=0.3, linewidth=1.0)
                ax.fill_between(x_smooth, y_min_smooth, y_max_smooth, color=colors[cond], alpha=0.12)
            
            # 绘制主刻度的均值连线
            ax.plot(x_vals, y_mean, marker=markers[cond], markersize=7, linewidth=1.5, 
                    label=cond, color=colors[cond])

    ax.set_title("X-axis Drift Progression across Disturbance Levels\n(Envelopes mark the Min/Max bounds across all 8 headings)", 
                 fontsize=16, fontweight='bold', pad=15)
    ax.set_xlabel('Disturbance Level (Lv. 0.0 ~ 1.2)', fontsize=14)
    ax.set_ylabel('Absolute X-axis Drift (m)', fontsize=14)
    ax.set_xticks(levels)
    ax.set_xticklabels([f"{x/10.0:.1f}" for x in levels])
    
    ax.grid(True, linestyle='--', alpha=0.6)
    ax.legend(loc='upper left', fontsize=12)
    
    plt.tight_layout()
    out_png = os.path.join(PICS_DIR, 'x_drift_envelope_linechart.png')
    plt.savefig(out_png, dpi=300, bbox_inches='tight')
    print(f"Saved {out_png}")

def plot_y_drift_linechart(base_dirs):
    """绘制随 Level 递增的 Y 轴偏移量折线图 (包含均值主线与全角度上下限平滑包络)，并导出 CSV"""
    import warnings
    from scipy.interpolate import PchipInterpolator
    
    if not base_dirs: return
    all_conditions = ["Baseline (No Wind)", "Colinear", "Opposing", "Cross"]
    plot_conditions = ["Colinear", "Opposing", "Cross"]
    angles_labels = ["0", "45", "90", "135", "180", "225", "270", "315"]
    levels = list(range(13))
    
    drift_data = {cond: np.full((13, 8), np.nan) for cond in all_conditions}
    
    print(f"\n>>> 开始提取Y轴漂移量数据用于绘制折线包络图及 CSV 导出...")
    for cond in all_conditions:
        dpath = base_dirs.get(cond)
        if not dpath: continue
        file_prefix = "v" if "fluid_only" in dpath else "w"
        search_pattern = os.path.join(dpath, "EXP_*")
        exp_dirs = [d for d in glob.glob(search_pattern) if os.path.isdir(d)]
        if not exp_dirs: continue
        exp_dir = exp_dirs[0]
        
        for w_idx in levels:
            query_w = f"{w_idx/10.0:.1f}"
            for a_idx, ang in enumerate(angles_labels):
                csv_file = os.path.join(exp_dir, f"robust_a{ang}_{file_prefix}{query_w}.csv")
                t, x, y, z = extract_trajectory_from_csv(csv_file)
                if y is not None and len(y) > 0:
                    max_y_drift = np.nanmax(np.abs(y))
                    if max_y_drift > 10.0:
                        drift_data[cond][w_idx, a_idx] = np.nan
                    else:
                        drift_data[cond][w_idx, a_idx] = max_y_drift

    drift_csv = os.path.join(DATA_DIR, "y_drift_summary.csv")
    try:
        with open(drift_csv, "w", newline="") as f:
            writer = csv.writer(f)
            waves_headers = [f"Wave_{w/10.0:.1f}" for w in levels]
            writer.writerow(["Condition", "Angle"] + waves_headers)
            for cond in all_conditions:
                for a_idx, ang_label in enumerate(angles_labels):
                    row_vals = drift_data[cond][:, a_idx] 
                    row_str = [f"{val:.3f}" if not np.isnan(val) else "NaN" for val in row_vals]
                    writer.writerow([cond, f"{ang_label}°"] + row_str)
    except Exception as e:
        print(f"[错误] 导出 CSV 失败: {e}")
                    
    fig, ax = plt.subplots(figsize=(12, 7))
    colors = {"Colinear": "#d62728", "Opposing": "#2ca02c", "Cross": "#9467bd"}
    markers = {"Colinear": "o", "Opposing": "o", "Cross": "o"}
    
    for cond in plot_conditions:
        data = drift_data[cond]
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", category=RuntimeWarning)
            y_mean = np.nanmean(data, axis=1)
            y_min = np.nanmin(data, axis=1)
            y_max = np.nanmax(data, axis=1)
        
        x_vals = np.array(levels)
        valid_mask = ~np.isnan(y_mean)
        if valid_mask.any():
            x_val_clean = x_vals[valid_mask]
            y_mean_clean = y_mean[valid_mask]
            y_min_clean = y_min[valid_mask]
            y_max_clean = y_max[valid_mask]
            
            if len(x_val_clean) >= 2:
                x_smooth = np.linspace(x_val_clean.min(), x_val_clean.max(), 300)
                interp_min = PchipInterpolator(x_val_clean, y_min_clean)
                interp_max = PchipInterpolator(x_val_clean, y_max_clean)
                ax.plot(x_smooth, interp_min(x_smooth), color=colors[cond], alpha=0.3, linewidth=1.0)
                ax.plot(x_smooth, interp_max(x_smooth), color=colors[cond], alpha=0.3, linewidth=1.0)
                ax.fill_between(x_smooth, interp_min(x_smooth), interp_max(x_smooth), color=colors[cond], alpha=0.12)
            
            ax.plot(x_vals, y_mean, marker=markers[cond], markersize=7, linewidth=1.5, label=cond, color=colors[cond])

    ax.set_title("Y-axis Drift Progression across Disturbance Levels\n(Envelopes mark the Min/Max bounds across all 8 headings)", fontsize=16, fontweight='bold', pad=15)
    ax.set_xlabel('Disturbance Level (Lv. 0.0 ~ 1.2)', fontsize=14)
    ax.set_ylabel('Absolute Y-axis Drift (m)', fontsize=14)
    ax.set_xticks(levels)
    ax.set_xticklabels([f"{x/10.0:.1f}" for x in levels])
    ax.grid(True, linestyle='--', alpha=0.6)
    ax.legend(loc='upper left', fontsize=12)
    plt.tight_layout()
    out_png = os.path.join(PICS_DIR, 'y_drift_envelope_linechart.png')
    plt.savefig(out_png, dpi=300, bbox_inches='tight')
    print(f"Saved {out_png}")

def plot_xy_drift_linechart(base_dirs):
    """绘制随 Level 递增的 XY综合偏移量(欧氏距离)折线图"""
    import warnings
    from scipy.interpolate import PchipInterpolator
    
    if not base_dirs: return
    all_conditions = ["Baseline (No Wind)", "Colinear", "Opposing", "Cross"]
    plot_conditions = ["Colinear", "Opposing", "Cross"]
    angles_labels = ["0", "45", "90", "135", "180", "225", "270", "315"]
    levels = list(range(13))
    
    drift_data = {cond: np.full((13, 8), np.nan) for cond in all_conditions}
    
    print(f"\n>>> 开始提取 XY 综合漂移量数据用于绘制折线包络图及 CSV 导出...")
    for cond in all_conditions:
        dpath = base_dirs.get(cond)
        if not dpath: continue
        file_prefix = "v" if "fluid_only" in dpath else "w"
        search_pattern = os.path.join(dpath, "EXP_*")
        exp_dirs = [d for d in glob.glob(search_pattern) if os.path.isdir(d)]
        if not exp_dirs: continue
        exp_dir = exp_dirs[0]
        
        for w_idx in levels:
            query_w = f"{w_idx/10.0:.1f}"
            for a_idx, ang in enumerate(angles_labels):
                csv_file = os.path.join(exp_dir, f"robust_a{ang}_{file_prefix}{query_w}.csv")
                t, x, y, z = extract_trajectory_from_csv(csv_file)
                if x is not None and y is not None and len(x) > 0:
                    xy_dist = np.sqrt(x**2 + y**2)
                    max_xy_drift = np.nanmax(xy_dist)
                    if max_xy_drift > 10.0:
                        drift_data[cond][w_idx, a_idx] = np.nan
                    else:
                        drift_data[cond][w_idx, a_idx] = max_xy_drift

    drift_csv = os.path.join(DATA_DIR, "xy_drift_summary.csv")
    try:
        with open(drift_csv, "w", newline="") as f:
            writer = csv.writer(f)
            waves_headers = [f"Wave_{w/10.0:.1f}" for w in levels]
            writer.writerow(["Condition", "Angle"] + waves_headers)
            for cond in all_conditions:
                for a_idx, ang_label in enumerate(angles_labels):
                    row_vals = drift_data[cond][:, a_idx] 
                    row_str = [f"{val:.3f}" if not np.isnan(val) else "NaN" for val in row_vals]
                    writer.writerow([cond, f"{ang_label}°"] + row_str)
    except Exception as e:
        print(f"[错误] 导出 CSV 失败: {e}")
                    
    fig, ax = plt.subplots(figsize=(12, 7))
    colors = {"Colinear": "#d62728", "Opposing": "#2ca02c", "Cross": "#9467bd"}
    markers = {"Colinear": "o", "Opposing": "o", "Cross": "o"}
    
    for cond in plot_conditions:
        data = drift_data[cond]
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", category=RuntimeWarning)
            y_mean = np.nanmean(data, axis=1)
            y_min = np.nanmin(data, axis=1)
            y_max = np.nanmax(data, axis=1)
        
        x_vals = np.array(levels)
        valid_mask = ~np.isnan(y_mean)
        if valid_mask.any():
            x_val_clean = x_vals[valid_mask]
            y_mean_clean = y_mean[valid_mask]
            y_min_clean = y_min[valid_mask]
            y_max_clean = y_max[valid_mask]
            
            if len(x_val_clean) >= 2:
                x_smooth = np.linspace(x_val_clean.min(), x_val_clean.max(), 300)
                interp_min = PchipInterpolator(x_val_clean, y_min_clean)
                interp_max = PchipInterpolator(x_val_clean, y_max_clean)
                ax.plot(x_smooth, interp_min(x_smooth), color=colors[cond], alpha=0.3, linewidth=1.0)
                ax.plot(x_smooth, interp_max(x_smooth), color=colors[cond], alpha=0.3, linewidth=1.0)
                ax.fill_between(x_smooth, interp_min(x_smooth), interp_max(x_smooth), color=colors[cond], alpha=0.12)
            
            ax.plot(x_vals, y_mean, marker=markers[cond], markersize=7, linewidth=1.5, label=cond, color=colors[cond])

    ax.set_title("XY Distance Drift Progression across Disturbance Levels\n(Envelopes mark the Min/Max bounds across all 8 headings)", fontsize=16, fontweight='bold', pad=15)
    ax.set_xlabel('Disturbance Level (Lv. 0.0 ~ 1.2)', fontsize=14)
    ax.set_ylabel('Max XY Origin Distance Drift (m)', fontsize=14)
    ax.set_xticks(levels)
    ax.set_xticklabels([f"{x/10.0:.1f}" for x in levels])
    ax.grid(True, linestyle='--', alpha=0.6)
    ax.legend(loc='upper left', fontsize=12)
    plt.tight_layout()
    out_png = os.path.join(PICS_DIR, 'xy_drift_envelope_linechart.png')
    plt.savefig(out_png, dpi=300, bbox_inches='tight')
    print(f"Saved {out_png}")

if __name__ == "__main__":
    # ========== 全局实验数据路径配置 ==========
    DIR_BASELINE = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/baseline/fluid_only"
    DIR_COUPLED = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_smooth"
    DIR_OPPOSING = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_rough"
    DIR_CROSS = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_side"
    
    base_dirs = {
        "Baseline (No Wind)": DIR_BASELINE,
        "Colinear": DIR_COUPLED,
        "Opposing": DIR_OPPOSING,
        "Cross": DIR_CROSS
    }

    angles_labels = ["0°", "45°", "90°", "135°", "180°", "225°", "270°", "315°"]
    
    # 1. ==== 统一提取数据（RMSE） ====
    print("\n>>> 开始进行全局数据提取与缓存...")
    data_baseline = load_real_attitude_data(DIR_BASELINE)
    data_coupled = load_real_attitude_data(DIR_COUPLED)
    data_opposing = load_real_attitude_data(DIR_OPPOSING)
    data_cross = load_real_attitude_data(DIR_CROSS)

    # 2. ==== 汇总输出 CSV (一次分析，全图通用) ====
    summary_csv = os.path.join(DATA_DIR, "attitude_rmse_summary.csv")
    try:
        with open(summary_csv, "w", newline="") as f:
            writer = csv.writer(f)
            waves_headers = [f"Wave_{w/10.0:.1f}" for w in range(13)]
            writer.writerow(["Condition", "Angle"] + waves_headers)
            
            conditions_map = [
                ("Baseline (No Wind)", data_baseline),
                ("Colinear", data_coupled),
                ("Opposing", data_opposing),
                ("Cross", data_cross)
            ]
            
            for cond_name, d_list in conditions_map:
                for idx, ang_label in enumerate(angles_labels):
                    row_data = d_list[idx] if len(d_list[idx]) > 0 else ["NaN"] * 13
                    row_data_str = [f"{val:.3f}" if isinstance(val, float) else val for val in row_data]
                    row_data_str = (row_data_str + ["NaN"] * 13)[:13]
                    writer.writerow([cond_name, ang_label] + row_data_str)
        print(f"[OK] 已将四种工况的 RMSE 统计导出至: {os.path.abspath(summary_csv)}")
    except Exception as e:
        print(f"[错误] 导出 CSV 失败: {e}")

    # 3. ==== 容错处理 (如果均为无效数据则填充模拟数据) ====
    if sum(sum(b) for b in data_baseline if not np.isnan(sum(b))) == 0.0:
        print("\n[警告] 未找到所有真实数据，部分转为模拟数据以供演示图表！")
        data_baseline = [np.random.normal(2.0, 0.3, 13) for _ in range(8)]
        data_coupled = [np.random.normal(5.0, 1.2, 13) for _ in range(8)]
        data_opposing = [np.random.normal(4.0, 0.8, 13) for _ in range(8)]
        data_cross = [np.random.normal(6.5, 1.8, 13) for _ in range(8)]

    # 组织供姿态箱线图使用的数据集
    datasets = [
        ("Baseline (No Wind)", data_baseline, 'lightblue', 'blue'),
        ("Colinear", data_coupled, 'lightcoral', 'red'),
        ("Opposing", data_opposing, 'lightgreen', 'green'),
        ("Cross", data_cross, 'plum', 'purple')
    ]

    print("\n>>> 开始分发数据至各绘图子模块...")
    # 4. ==== 统一分发调用各实验图脚本 ====
    # ① 箱线图可直接使用我们预存的 datasets 和 labels
    plot_attitude_boxplot(datasets, angles_labels)
    # ② 后续热力图和轨迹绘图可以直接用传入的 base_dirs 路径字典，在其内部做自定义的数据读取策略
    #plot_energy_heatmap_masked(base_dirs)
    plot_trajectory_2d_projections(base_dirs)
    # ③ 绘制 X 轴漂移随 Level 演化的均值+包络折线图
    plot_x_drift_linechart(base_dirs)
    # ④ 绘制 Y 轴漂移随 Level 演化的均值+包络折线图
    plot_y_drift_linechart(base_dirs)
    # ⑤ 绘制 XY 复合距离随 Level 演化的均值+包络折线图
    plot_xy_drift_linechart(base_dirs)
