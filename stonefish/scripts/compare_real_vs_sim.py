#!/usr/bin/env python3
"""
compare_real_vs_sim.py
实机数据与仿真数据对齐比较分析脚本

功能：
1. 加载实机CSV数据和仿真CSV数据
2. 数据列对齐和单位转换
3. 低通滤波处理实机数据
4. 时间对齐和重采样
5. 统计分析（RMSE、相关系数等）
6. 生成对比可视化图表

用法：
    python3 scripts/compare_real_vs_sim.py
    python3 scripts/compare_real_vs_sim.py --output /path/to/output
"""

import os
import sys
import argparse
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from pathlib import Path
from scipy import signal
from scipy.interpolate import interp1d
import json

# 数据列映射：实机列名 -> 仿真列名
COLUMN_MAPPING = {
    't': 'timestamp',
    'phi': 'roll',      # 度 → 弧度
    'theta': 'pitch',   # 度 → 弧度
    'psi': 'yaw',       # 度 → 弧度
    'depth': 'pos_z',
    'u': 'lin_vx',
    'w': 'lin_vz',
    'q': 'ang_vy',
    'r': 'ang_vz',
    'du': 'lin_ax',
    'dw': 'lin_az',
    'dq': 'ang_ay',
    'dr': 'ang_az'
}

# 需要从度转换为弧度的列（实机数据）
# 包括：欧拉角(phi, theta, psi)、角速度(q, r)、角加速度(dq, dr)
DEG_TO_RAD_COLS = ['phi', 'theta', 'psi', 'q', 'r', 'dq', 'dr']

# 实验条件映射
CONDITION_MAPPING = {
    'FR11487': 'calm',
    'FR32870': 'light',
    'FR56135': 'moderate'
}

# 条件描述（使用英文避免字体问题）
CONDITION_INFO = {
    'calm': {'wave_height': 0.0, 'current_velocity': 0.0, 'desc': 'Calm Water'},
    'light': {'wave_height': 0.2, 'current_velocity': 0.1, 'desc': 'Light Disturbance'},
    'moderate': {'wave_height': 0.5, 'current_velocity': 0.3, 'desc': 'Moderate Disturbance'}
}

# 仿真数据采样率
SIM_SAMPLING_RATE = 20.0  # Hz

# 默认时间范围（秒）
DEFAULT_TIME_RANGE = (0.0, 60.0)


def parse_args():
    parser = argparse.ArgumentParser(
        description='Compare real robot data with simulation data'
    )
    parser.add_argument('--real-dir', type=str,
                        default='/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/data/real',
                        help='Directory containing real experiment data')
    parser.add_argument('--sim-dir', type=str,
                        default='/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/data',
                        help='Directory containing simulation data')
    parser.add_argument('--output', type=str,
                        default='/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/comparison_plots',
                        help='Output directory for plots')
    parser.add_argument('--cutoff-freq', type=float, default=None,
                        help='Lowpass filter cutoff frequency (Hz), auto-determined if None')
    parser.add_argument('--format', type=str, default='png',
                        choices=['png', 'pdf', 'svg'],
                        help='Plot format')
    parser.add_argument('--time-start', type=float, default=5.0,
                        help='Start time for comparison (seconds)')
    parser.add_argument('--time-end', type=float, default=60.0,
                        help='End time for comparison (seconds)')
    return parser.parse_args()


def load_real_data(csv_path):
    """加载实机CSV数据"""
    df = pd.read_csv(csv_path)
    print(f"  Loaded real data: {len(df)} samples")
    return df


def load_sim_data(csv_path):
    """加载仿真CSV数据（跳过注释行）"""
    df = pd.read_csv(csv_path, comment='#')
    print(f"  Loaded sim data: {len(df)} samples")
    return df


def convert_real_to_sim_format(df_real):
    """将实机数据转换为仿真数据格式（列名和单位）"""
    df_converted = pd.DataFrame()

    for real_col, sim_col in COLUMN_MAPPING.items():
        if real_col in df_real.columns:
            values = df_real[real_col].values.copy()

            # 角度列：度 → 弧度
            if real_col in DEG_TO_RAD_COLS:
                values = np.radians(values)

            df_converted[sim_col] = values

    return df_converted


def butter_lowpass_filter(data, cutoff, fs, order=4):
    """Butterworth低通滤波"""
    nyq = 0.5 * fs
    normal_cutoff = cutoff / nyq
    b, a = signal.butter(order, normal_cutoff, btype='low', analog=False)
    y = signal.filtfilt(b, a, data)
    return y


def auto_determine_cutoff(df, fs):
    """自动确定滤波截止频率"""
    # 使用FFT分析信号频谱
    # 找到主要能量集中的频率范围
    n = len(df)
    dt = 1.0 / fs

    # 对所有数值列进行频谱分析
    all_freqs = []
    for col in df.columns:
        if col == 'timestamp':
            continue
        y = df[col].values
        if np.std(y) < 1e-10:
            continue

        # 计算FFT
        yf = np.abs(np.fft.rfft(y - np.mean(y)))
        freqs = np.fft.rfftfreq(n, dt)

        # 找到包含90%能量的频率
        cumsum = np.cumsum(yf**2)
        total = cumsum[-1]
        if total > 0:
            idx_90 = np.searchsorted(cumsum, 0.9 * total)
            if idx_90 < len(freqs):
                all_freqs.append(freqs[idx_90])

    if all_freqs:
        # 使用中位数作为截止频率的参考
        cutoff = np.median(all_freqs)
        # 限制在合理范围内
        cutoff = max(0.5, min(cutoff, fs / 4))
    else:
        cutoff = 2.0  # 默认2Hz

    return cutoff


def filter_real_data(df, fs, cutoff=None):
    """对实机数据进行低通滤波"""
    if cutoff is None:
        cutoff = auto_determine_cutoff(df, fs)
        print(f"  Auto-determined cutoff frequency: {cutoff:.2f} Hz")

    df_filtered = df.copy()
    for col in df.columns:
        if col == 'timestamp':
            continue
        df_filtered[col] = butter_lowpass_filter(df[col].values, cutoff, fs)

    return df_filtered, cutoff


def resample_data(df, original_fs, target_fs):
    """重采样数据到目标频率"""
    if abs(original_fs - target_fs) / target_fs < 0.01:
        # 采样率接近，无需重采样
        return df

    t_original = df['timestamp'].values
    duration = t_original[-1] - t_original[0]
    n_new = int(duration * target_fs) + 1
    t_new = np.linspace(t_original[0], t_original[-1], n_new)

    df_resampled = pd.DataFrame({'timestamp': t_new})

    for col in df.columns:
        if col == 'timestamp':
            continue
        # 使用三次样条插值
        f = interp1d(t_original, df[col].values, kind='cubic',
                     bounds_error=False, fill_value='extrapolate')
        df_resampled[col] = f(t_new)

    print(f"  Resampled: {len(df)} -> {len(df_resampled)} samples ({original_fs:.1f}Hz -> {target_fs:.1f}Hz)")

    return df_resampled


def compute_sampling_rate(df, time_col='timestamp'):
    """计算数据采样率"""
    if time_col not in df.columns:
        # 尝试其他可能的时间列名
        for alt_col in ['t', 'time', 'Time']:
            if alt_col in df.columns:
                time_col = alt_col
                break
    dt = np.median(np.diff(df[time_col].values))
    return 1.0 / dt


def compute_statistics(real_data, sim_data, col):
    """计算统计指标"""
    real_vals = real_data[col].values
    sim_vals = sim_data[col].values

    # 对齐长度
    n = min(len(real_vals), len(sim_vals))
    real_vals = real_vals[:n]
    sim_vals = sim_vals[:n]

    # RMSE
    rmse = np.sqrt(np.mean((real_vals - sim_vals)**2))

    # 相关系数
    if np.std(real_vals) > 1e-10 and np.std(sim_vals) > 1e-10:
        corr = np.corrcoef(real_vals, sim_vals)[0, 1]
    else:
        corr = 0.0

    # 均值和标准差
    real_mean = np.mean(real_vals)
    sim_mean = np.mean(sim_vals)
    real_std = np.std(real_vals)
    sim_std = np.std(sim_vals)

    # 平均绝对误差
    mae = np.mean(np.abs(real_vals - sim_vals))

    return {
        'rmse': rmse,
        'mae': mae,
        'correlation': corr,
        'real_mean': real_mean,
        'sim_mean': sim_mean,
        'real_std': real_std,
        'sim_std': sim_std,
        'mean_error': real_mean - sim_mean
    }


def find_sim_files(sim_dir, condition):
    """查找对应条件的仿真数据文件"""
    sim_path = Path(sim_dir) / condition
    if not sim_path.exists():
        print(f"  Warning: Simulation data directory not found: {sim_path}")
        return []

    csv_files = list(sim_path.glob('*.csv'))
    return sorted(csv_files)


def plot_comparison(real_data, sim_data, stats_dict, output_path, title, time_range=(5.0, 10.0)):
    """生成对比图（双Y轴）"""
    # 确定要绘制的列（排除timestamp、pos_z和lin_vx）
    exclude_cols = ['timestamp', 'pos_z', 'lin_vx']
    cols = [c for c in real_data.columns if c not in exclude_cols]
    n = len(cols)

    if n == 0:
        print("  No columns to plot")
        return

    # 限制时间范围
    t_min, t_max = time_range
    real_mask = (real_data['timestamp'] >= t_min) & (real_data['timestamp'] <= t_max)
    sim_mask = (sim_data['timestamp'] >= t_min) & (sim_data['timestamp'] <= t_max)

    real_data_filtered = real_data[real_mask].copy()
    sim_data_filtered = sim_data[sim_mask].copy()

    if len(real_data_filtered) == 0 or len(sim_data_filtered) == 0:
        print(f"  Warning: No data in time range {t_min}-{t_max}s")
        return

    # 创建子图
    ncols = 3
    nrows = (n + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows, ncols, figsize=(ncols * 5, nrows * 3.5),
                              sharex=False)
    axes = axes.ravel() if nrows * ncols > 1 else [axes]

    for i, col in enumerate(cols):
        ax1 = axes[i]

        t_real = real_data_filtered['timestamp'].values
        t_sim = sim_data_filtered['timestamp'].values
        real_vals = real_data_filtered[col].values
        sim_vals = sim_data_filtered[col].values

        # 左Y轴：实机数据（蓝色）
        color_real = '#1f77b4'
        ax1.plot(t_real, real_vals, color=color_real, linestyle='-',
                 label='Real', linewidth=1.2, alpha=0.9)
        ax1.set_xlabel('Time (s)', fontsize=9)
        ax1.set_ylabel('Real', color=color_real, fontsize=9)
        ax1.tick_params(axis='y', labelcolor=color_real, labelsize=8)
        ax1.tick_params(axis='x', labelsize=8)

        # 右Y轴：仿真数据（红色）
        color_sim = '#d62728'
        ax2 = ax1.twinx()
        ax2.plot(t_sim, sim_vals, color=color_sim, linestyle='--',
                 label='Sim', linewidth=1.2, alpha=0.9)
        ax2.set_ylabel('Sim', color=color_sim, fontsize=9)
        ax2.tick_params(axis='y', labelcolor=color_sim, labelsize=8)

        # 设置标题
        ax1.set_title(col, fontsize=10, fontweight='bold')
        ax1.grid(True, alpha=0.3)

        # 添加图例
        lines1, labels1 = ax1.get_legend_handles_labels()
        lines2, labels2 = ax2.get_legend_handles_labels()
        ax1.legend(lines1 + lines2, labels1 + labels2, loc='upper right', fontsize=7)

        # 添加统计信息
        if col in stats_dict:
            stats = stats_dict[col]
            text = f"Corr: {stats['correlation']:.3f}"
            ax1.text(0.02, 0.98, text, transform=ax1.transAxes,
                    fontsize=8, verticalalignment='top',
                    bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.7))

    # 删除多余子图
    for j in range(n, len(axes)):
        fig.delaxes(axes[j])

    fig.suptitle(f"{title} (t={t_min}-{t_max}s)", fontsize=12, fontweight='bold')
    plt.tight_layout()

    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"  Saved: {output_path}")


def plot_error_analysis(real_data, sim_data, stats_dict, output_path, title, time_range=(5.0, 10.0)):
    """生成误差分析图"""
    # 排除timestamp、pos_z和lin_vx
    exclude_cols = ['timestamp', 'pos_z', 'lin_vx']
    cols = [c for c in real_data.columns if c not in exclude_cols]
    n = len(cols)

    if n == 0:
        return

    # 限制时间范围
    t_min, t_max = time_range
    real_mask = (real_data['timestamp'] >= t_min) & (real_data['timestamp'] <= t_max)
    sim_mask = (sim_data['timestamp'] >= t_min) & (sim_data['timestamp'] <= t_max)

    real_data_filtered = real_data[real_mask].copy()
    sim_data_filtered = sim_data[sim_mask].copy()

    if len(real_data_filtered) == 0 or len(sim_data_filtered) == 0:
        return

    ncols = 3
    nrows = (n + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows, ncols, figsize=(ncols * 4, nrows * 3),
                              sharex=False)
    axes = axes.ravel() if nrows * ncols > 1 else [axes]

    for i, col in enumerate(cols):
        ax = axes[i]

        t = real_data_filtered['timestamp'].values
        n_pts = min(len(t), len(sim_data_filtered[col].values))
        t = t[:n_pts]

        error = real_data_filtered[col].values[:n_pts] - sim_data_filtered[col].values[:n_pts]

        ax.plot(t, error, 'g-', linewidth=1.0, alpha=0.8)
        ax.axhline(y=0, color='k', linestyle='--', linewidth=0.5)
        ax.fill_between(t, 0, error, alpha=0.3, color='green')

        ax.set_title(f"{col} Error", fontsize=10)
        ax.set_xlabel('Time (s)', fontsize=8)
        ax.set_ylabel('Error', fontsize=8)
        ax.grid(True, alpha=0.3)

        # 添加统计信息
        if col in stats_dict:
            stats = stats_dict[col]
            text = f"MAE: {stats['mae']:.4f}\nMean Err: {stats['mean_error']:.4f}"
            ax.text(0.02, 0.98, text, transform=ax.transAxes,
                    fontsize=7, verticalalignment='top',
                    bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))

    for j in range(n, len(axes)):
        fig.delaxes(axes[j])

    fig.suptitle(f"{title} - Error Analysis (t={t_min}-{t_max}s)", fontsize=12, fontweight='bold')
    plt.tight_layout()

    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"  Saved: {output_path}")


def plot_statistics_summary(all_stats, output_path, title):
    """生成统计汇总表"""
    fig, ax = plt.subplots(figsize=(14, max(8, len(all_stats) * 0.5)))
    ax.axis('off')

    # 创建表格数据
    headers = ['Variable', 'Real Mean', 'Sim Mean', 'Mean Err', 'Real Std', 'Sim Std', 'RMSE', 'MAE', 'Corr']
    table_data = []

    for col, stats in all_stats.items():
        row = [
            col,
            f"{stats['real_mean']:.4f}",
            f"{stats['sim_mean']:.4f}",
            f"{stats['mean_error']:.4f}",
            f"{stats['real_std']:.4f}",
            f"{stats['sim_std']:.4f}",
            f"{stats['rmse']:.4f}",
            f"{stats['mae']:.4f}",
            f"{stats['correlation']:.4f}"
        ]
        table_data.append(row)

    table = ax.table(cellText=table_data, colLabels=headers,
                     loc='center', cellLoc='center')
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    table.scale(1.2, 1.5)

    ax.set_title(title, fontsize=12, fontweight='bold', pad=20)

    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"  Saved: {output_path}")


def process_experiment(real_file, sim_dir, output_dir, args):
    """处理单个实验对比"""
    real_path = Path(real_file)
    file_stem = real_path.stem

    # 确定实验条件
    condition = None
    for key, cond in CONDITION_MAPPING.items():
        if key in file_stem:
            condition = cond
            break

    if condition is None:
        print(f"  Warning: Cannot determine condition for {file_stem}")
        return None

    print(f"\nProcessing: {file_stem} -> {condition}")

    # 加载实机数据
    print("  Loading real data...")
    df_real = load_real_data(real_path)

    # 计算实机数据采样率（实机数据时间列名为 't'）
    real_fs = compute_sampling_rate(df_real, time_col='t')
    print(f"  Real data sampling rate: {real_fs:.1f} Hz")

    # 转换列名和单位
    df_real_converted = convert_real_to_sim_format(df_real)

    # 滤波处理
    print("  Filtering real data...")
    df_real_filtered, cutoff = filter_real_data(df_real_converted, real_fs, args.cutoff_freq)

    # 重采样到仿真采样率
    print("  Resampling real data...")
    df_real_resampled = resample_data(df_real_filtered, real_fs, SIM_SAMPLING_RATE)

    # 查找仿真数据
    sim_files = find_sim_files(sim_dir, condition)
    if not sim_files:
        print(f"  No simulation data found for condition: {condition}")
        return None

    # 使用第一个成功的trial
    df_sim = None
    for sim_file in sim_files:
        try:
            df_sim = load_sim_data(sim_file)
            break
        except Exception as e:
            print(f"  Failed to load {sim_file}: {e}")
            continue

    if df_sim is None:
        print(f"  Failed to load any simulation data")
        return None

    # 对仿真数据也进行滤波
    print("  Filtering simulation data...")
    sim_fs = compute_sampling_rate(df_sim, time_col='timestamp')
    df_sim_filtered, _ = filter_real_data(df_sim, sim_fs, cutoff)

    # 计算统计指标
    print("  Computing statistics...")
    stats_dict = {}
    for col in df_real_resampled.columns:
        if col == 'timestamp':
            continue
        if col in df_sim_filtered.columns:
            stats_dict[col] = compute_statistics(df_real_resampled, df_sim_filtered, col)

    # 时间范围
    time_range = (args.time_start, args.time_end)

    # 生成图表
    condition_info = CONDITION_INFO[condition]
    title = f"{file_stem} ({condition_info['desc']}) - Real vs Simulation"

    plot_comparison(
        df_real_resampled, df_sim_filtered, stats_dict,
        Path(output_dir) / f"{file_stem}_comparison.{args.format}",
        title,
        time_range=time_range
    )

    return stats_dict


def main():
    args = parse_args()

    # 创建输出目录
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)

    # 查找实机数据文件
    real_dir = Path(args.real_dir)
    real_files = list(real_dir.glob('*.CSV')) + list(real_dir.glob('*.csv'))
    real_files = sorted(real_files)

    if not real_files:
        print(f"No real data files found in: {real_dir}")
        sys.exit(1)

    print(f"Found {len(real_files)} real data files:")
    for f in real_files:
        print(f"  {f}")

    # 处理每个实验
    all_results = {}
    for real_file in real_files:
        result = process_experiment(real_file, args.sim_dir, output_dir, args)
        if result:
            all_results[real_file.stem] = result

    print(f"\nAnalysis complete. Output saved to: {output_dir}")


if __name__ == '__main__':
    main()
