#!/usr/bin/env python3
"""
interactive_compare.py
交互式实机与仿真数据对比分析脚本

功能：
1. 列出可用的实机和仿真CSV文件
2. 交互式选择要对比的文件
3. 分别设置实机和仿真的时间范围
4. 自动对齐时间轴进行对比
5. 生成双Y轴对比图

用法：
    python3 scripts/interactive_compare.py
"""

import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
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
DEG_TO_RAD_COLS = ['phi', 'theta', 'psi']

# 默认路径
DEFAULT_REAL_DIR = '/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/data/real'
DEFAULT_SIM_DIR = '/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/data'
DEFAULT_OUTPUT_DIR = '/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/comparison_plots'

# 仿真数据采样率
SIM_SAMPLING_RATE = 20.0


def clear_screen():
    """清屏"""
    os.system('clear' if os.name == 'posix' else 'cls')


def print_header(title):
    """打印标题头"""
    print("\n" + "=" * 60)
    print(f"  {title}")
    print("=" * 60)


def print_separator():
    """打印分隔线"""
    print("-" * 60)


def list_files(directory, pattern='*.csv'):
    """列出目录中的文件"""
    path = Path(directory)
    if not path.exists():
        return []

    # 不区分大小写匹配
    files = list(path.glob(pattern)) + list(path.glob(pattern.upper()))
    return sorted(set(files), key=lambda x: x.name)


def list_sim_condition_dirs(sim_dir):
    """列出仿真数据目录下的条件文件夹"""
    path = Path(sim_dir)
    if not path.exists():
        return []

    dirs = [d for d in path.iterdir() if d.is_dir() and not d.name.startswith('.')]
    return sorted(dirs, key=lambda x: x.name)


def load_real_data(csv_path):
    """加载实机CSV数据"""
    df = pd.read_csv(csv_path)
    return df


def load_sim_data(csv_path):
    """加载仿真CSV数据（跳过注释行）"""
    df = pd.read_csv(csv_path, comment='#')
    return df


def get_data_info(df, time_col='timestamp'):
    """获取数据基本信息"""
    if time_col not in df.columns:
        # 尝试其他时间列名
        for alt_col in ['t', 'time', 'Time']:
            if alt_col in df.columns:
                time_col = alt_col
                break

    time_vals = df[time_col].values
    info = {
        'samples': len(df),
        'time_start': time_vals.min(),
        'time_end': time_vals.max(),
        'duration': time_vals.max() - time_vals.min(),
        'columns': list(df.columns),
        'time_col': time_col
    }
    return info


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


def filter_data(df, fs, cutoff=2.0):
    """对数据进行低通滤波"""
    df_filtered = df.copy()
    for col in df.columns:
        if col == 'timestamp':
            continue
        df_filtered[col] = butter_lowpass_filter(df[col].values, cutoff, fs)
    return df_filtered


def compute_sampling_rate(df, time_col='timestamp'):
    """计算数据采样率"""
    dt = np.median(np.diff(df[time_col].values))
    return 1.0 / dt


def align_time_series(df_real, df_sim, real_time_range, sim_time_range):
    """
    对齐实机和仿真数据的时间序列

    参数:
        df_real: 实机数据DataFrame
        df_sim: 仿真数据DataFrame
        real_time_range: (start, end) 实机时间范围
        sim_time_range: (start, end) 仿真时间范围

    返回:
        对齐后的实机和仿真数据，以及统一的时间轴
    """
    real_start, real_end = real_time_range
    sim_start, sim_end = sim_time_range

    # 提取时间范围内的数据
    real_mask = (df_real['timestamp'] >= real_start) & (df_real['timestamp'] <= real_end)
    sim_mask = (df_sim['timestamp'] >= sim_start) & (df_sim['timestamp'] <= sim_end)

    df_real_subset = df_real[real_mask].copy()
    df_sim_subset = df_sim[sim_mask].copy()

    if len(df_real_subset) == 0 or len(df_sim_subset) == 0:
        return None, None, None

    # 取较短的长度作为对齐长度
    n = min(len(df_real_subset), len(df_sim_subset))

    # 截取到相同长度
    df_real_subset = df_real_subset.iloc[:n].copy()
    df_sim_subset = df_sim_subset.iloc[:n].copy()

    # 创建统一的时间轴（从0开始，表示相对时间）
    duration = min(real_end - real_start, sim_end - sim_start)
    t_aligned = np.linspace(0, duration, n)

    # 添加对齐时间列
    df_real_subset['t_aligned'] = t_aligned
    df_sim_subset['t_aligned'] = t_aligned

    return df_real_subset, df_sim_subset, t_aligned


def compute_statistics(real_vals, sim_vals):
    """计算统计指标"""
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


def plot_comparison_dual_axis(df_real, df_sim, output_path, title, time_range_label):
    """生成双Y轴对比图"""
    cols = [c for c in df_real.columns if c not in ['timestamp', 't_aligned']]
    n = len(cols)

    if n == 0:
        print("  No columns to plot")
        return

    ncols = 3
    nrows = (n + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows, ncols, figsize=(ncols * 5, nrows * 3.5),
                              sharex=False)
    axes = axes.ravel() if nrows * ncols > 1 else [axes]

    stats_dict = {}

    for i, col in enumerate(cols):
        ax1 = axes[i]

        t_real = df_real['t_aligned'].values if 't_aligned' in df_real.columns else df_real['timestamp'].values
        t_sim = df_sim['t_aligned'].values if 't_aligned' in df_sim.columns else df_sim['timestamp'].values

        real_vals = df_real[col].values
        sim_vals = df_sim[col].values

        # 确保长度一致
        n_pts = min(len(t_real), len(t_sim), len(real_vals), len(sim_vals))
        t_real = t_real[:n_pts]
        t_sim = t_sim[:n_pts]
        real_vals = real_vals[:n_pts]
        sim_vals = sim_vals[:n_pts]

        # 计算统计指标
        stats_dict[col] = compute_statistics(real_vals, sim_vals)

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
        stats = stats_dict[col]
        text = f"Corr: {stats['correlation']:.3f}"
        ax1.text(0.02, 0.98, text, transform=ax1.transAxes,
                fontsize=8, verticalalignment='top',
                bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.7))

    # 删除多余子图
    for j in range(n, len(axes)):
        fig.delaxes(axes[j])

    fig.suptitle(f"{title}\n{time_range_label}", fontsize=12, fontweight='bold')
    plt.tight_layout()

    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"\n  Saved: {output_path}")

    return stats_dict


def plot_statistics_summary(stats_dict, output_path, title):
    """生成统计汇总表"""
    fig, ax = plt.subplots(figsize=(14, max(8, len(stats_dict) * 0.5)))
    ax.axis('off')

    headers = ['Variable', 'Real Mean', 'Sim Mean', 'Mean Err', 'Real Std', 'Sim Std', 'RMSE', 'MAE', 'Corr']
    table_data = []

    for col, stats in stats_dict.items():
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


def input_float(prompt, default=None, min_val=None, max_val=None):
    """输入浮点数，带验证"""
    while True:
        try:
            value_str = input(prompt).strip()
            if value_str == '' and default is not None:
                return default
            value = float(value_str)
            if min_val is not None and value < min_val:
                print(f"  错误: 值不能小于 {min_val}")
                continue
            if max_val is not None and value > max_val:
                print(f"  错误: 值不能大于 {max_val}")
                continue
            return value
        except ValueError:
            print("  错误: 请输入有效的数字")
        except EOFError:
            if default is not None:
                return default
            raise


def input_int(prompt, default=None, min_val=None, max_val=None):
    """输入整数，带验证"""
    while True:
        try:
            value_str = input(prompt).strip()
            if value_str == '' and default is not None:
                return default
            value = int(value_str)
            if min_val is not None and value < min_val:
                print(f"  错误: 值不能小于 {min_val}")
                continue
            if max_val is not None and value > max_val:
                print(f"  错误: 值不能大于 {max_val}")
                continue
            return value
        except ValueError:
            print("  错误: 请输入有效的整数")
        except EOFError:
            if default is not None:
                return default
            raise


def select_file_from_list(files, prompt_title):
    """从文件列表中选择文件"""
    if not files:
        print(f"  没有找到文件")
        return None

    print(f"\n  {prompt_title}:")
    for i, f in enumerate(files, 1):
        print(f"    [{i}] {f.name}")

    print()
    choice = input_int(f"  请选择文件编号 [1-{len(files)}]: ",
                       min_val=1, max_val=len(files))

    return files[choice - 1]


def interactive_main():
    """交互式主函数"""
    clear_screen()
    print_header("实机与仿真数据交互式对比分析")

    # ========== 第一步：列出实机文件 ==========
    print_separator()
    print("\n[步骤 1] 选择实机数据文件")
    print_separator()

    real_dir = Path(DEFAULT_REAL_DIR)
    real_files = list_files(real_dir)

    if not real_files:
        print(f"  错误: 在 {real_dir} 中没有找到CSV文件")
        return

    print(f"\n  实机数据目录: {real_dir}")
    print(f"  找到 {len(real_files)} 个文件:")
    for i, f in enumerate(real_files, 1):
        print(f"    [{i}] {f.name}")

    # 选择实机文件
    real_choice = input_int(f"\n  请选择实机文件编号 [1-{len(real_files)}]: ",
                            min_val=1, max_val=len(real_files))
    real_file = real_files[real_choice - 1]

    # 加载实机数据并显示信息
    print(f"\n  加载实机数据: {real_file.name}")
    df_real_raw = load_real_data(real_file)
    real_info = get_data_info(df_real_raw, time_col='t')

    print(f"    - 样本数: {real_info['samples']}")
    print(f"    - 时间范围: {real_info['time_start']:.2f}s - {real_info['time_end']:.2f}s")
    print(f"    - 持续时间: {real_info['duration']:.2f}s")

    # ========== 第二步：列出仿真文件 ==========
    print_separator()
    print("\n[步骤 2] 选择仿真数据文件")
    print_separator()

    sim_dir = Path(DEFAULT_SIM_DIR)

    # 列出条件目录
    condition_dirs = list_sim_condition_dirs(sim_dir)
    if not condition_dirs:
        print(f"  错误: 在 {sim_dir} 中没有找到条件目录")
        return

    print(f"\n  仿真数据目录: {sim_dir}")
    print(f"  找到 {len(condition_dirs)} 个条件目录:")
    for i, d in enumerate(condition_dirs, 1):
        print(f"    [{i}] {d.name}")

    # 选择条件目录
    cond_choice = input_int(f"\n  请选择条件目录编号 [1-{len(condition_dirs)}]: ",
                            min_val=1, max_val=len(condition_dirs))
    selected_cond_dir = condition_dirs[cond_choice - 1]

    # 列出该条件下的仿真文件
    sim_files = list_files(selected_cond_dir)
    if not sim_files:
        print(f"  错误: 在 {selected_cond_dir} 中没有找到CSV文件")
        return

    print(f"\n  条件: {selected_cond_dir.name}")
    print(f"  找到 {len(sim_files)} 个仿真文件:")
    for i, f in enumerate(sim_files, 1):
        print(f"    [{i}] {f.name}")

    # 选择仿真文件
    sim_choice = input_int(f"\n  请选择仿真文件编号 [1-{len(sim_files)}]: ",
                           min_val=1, max_val=len(sim_files))
    sim_file = sim_files[sim_choice - 1]

    # 加载仿真数据并显示信息
    print(f"\n  加载仿真数据: {sim_file.name}")
    df_sim_raw = load_sim_data(sim_file)
    sim_info = get_data_info(df_sim_raw, time_col='timestamp')

    print(f"    - 样本数: {sim_info['samples']}")
    print(f"    - 时间范围: {sim_info['time_start']:.2f}s - {sim_info['time_end']:.2f}s")
    print(f"    - 持续时间: {sim_info['duration']:.2f}s")

    # ========== 第三步：设置时间范围 ==========
    print_separator()
    print("\n[步骤 3] 设置对比时间范围")
    print_separator()

    print(f"\n  实机数据时间范围: {real_info['time_start']:.2f}s - {real_info['time_end']:.2f}s (共 {real_info['duration']:.2f}s)")
    print(f"  仿真数据时间范围: {sim_info['time_start']:.2f}s - {sim_info['time_end']:.2f}s (共 {sim_info['duration']:.2f}s")

    print("\n  请分别设置实机和仿真的时间范围进行对齐对比")

    # 输入实机时间范围
    while True:
        print(f"\n  --- 实机时间范围 ---")
        real_start = input_float(f"  起始时间 (s) [{real_info['time_start']:.2f}]: ",
                                 default=real_info['time_start'],
                                 min_val=real_info['time_start'],
                                 max_val=real_info['time_end'])
        real_end = input_float(f"  结束时间 (s) [{real_info['time_end']:.2f}]: ",
                              default=real_info['time_end'],
                              min_val=real_start,
                              max_val=real_info['time_end'])
        real_duration = real_end - real_start
        print(f"  实机时间范围: {real_start:.2f}s - {real_end:.2f}s (共 {real_duration:.2f}s)")

        # 输入仿真时间范围
        print(f"\n  --- 仿真时间范围 ---")
        sim_start = input_float(f"  起始时间 (s) [{sim_info['time_start']:.2f}]: ",
                               default=sim_info['time_start'],
                               min_val=sim_info['time_start'],
                               max_val=sim_info['time_end'])
        sim_end = input_float(f"  结束时间 (s) [{sim_info['time_end']:.2f}]: ",
                              default=sim_info['time_end'],
                              min_val=sim_start,
                              max_val=sim_info['time_end'])
        sim_duration = sim_end - sim_start
        print(f"  仿真时间范围: {sim_start:.2f}s - {sim_end:.2f}s (共 {sim_duration:.2f}s)")

        # 检查时间范围长度是否一致（允许小误差）
        duration_diff = abs(real_duration - sim_duration)
        if duration_diff > 0.5:  # 允许0.5秒误差
            print(f"\n  ⚠️  警告: 时间范围长度不一致!")
            print(f"      实机: {real_duration:.2f}s")
            print(f"      仿真: {sim_duration:.2f}s")
            print(f"      差异: {duration_diff:.2f}s")
            print("\n  请重新输入时间范围，确保两者长度一致")

            retry = input("  是否重新输入? (Y/n): ").strip().lower()
            if retry == 'n':
                print("  将使用较短的时间范围进行对比")
                break
            continue
        else:
            print(f"\n  ✓ 时间范围长度一致 ({real_duration:.2f}s)")
            break

    # ========== 第四步：数据处理 ==========
    print_separator()
    print("\n[步骤 4] 数据处理与对齐")
    print_separator()

    # 转换实机数据格式
    print("\n  转换实机数据格式...")
    df_real_converted = convert_real_to_sim_format(df_real_raw)

    # 滤波处理
    print("  应用低通滤波...")
    real_fs = compute_sampling_rate(df_real_raw, time_col='t')
    df_real_filtered = filter_data(df_real_converted, real_fs, cutoff=2.0)

    # 对仿真数据也进行滤波
    sim_fs = compute_sampling_rate(df_sim_raw, time_col='timestamp')
    df_sim_filtered = filter_data(df_sim_raw, sim_fs, cutoff=2.0)

    # 对齐时间序列
    print("  对齐时间序列...")
    df_real_aligned, df_sim_aligned, t_aligned = align_time_series(
        df_real_filtered, df_sim_filtered,
        (real_start, real_end),
        (sim_start, sim_end)
    )

    if df_real_aligned is None:
        print("  错误: 时间范围对齐失败")
        return

    print(f"  对齐后数据点数: {len(t_aligned)}")

    # ========== 第五步：生成对比图 ==========
    print_separator()
    print("\n[步骤 5] 生成对比分析图")
    print_separator()

    # 创建输出目录
    output_dir = Path(DEFAULT_OUTPUT_DIR)
    output_dir.mkdir(parents=True, exist_ok=True)

    # 生成文件名
    real_stem = real_file.stem
    sim_stem = sim_file.stem
    output_base = f"{real_stem}_vs_{sim_stem}"

    time_range_label = f"Real: {real_start:.1f}-{real_end:.1f}s | Sim: {sim_start:.1f}-{sim_end:.1f}s"
    title = f"{real_stem} vs {sim_stem}"

    # 绘制对比图
    print(f"\n  生成双Y轴对比图...")
    stats_dict = plot_comparison_dual_axis(
        df_real_aligned, df_sim_aligned,
        output_dir / f"{output_base}_comparison.png",
        title,
        time_range_label
    )

    # 绘制统计汇总表
    print(f"  生成统计汇总表...")
    plot_statistics_summary(
        stats_dict,
        output_dir / f"{output_base}_stats.png",
        f"Statistics Summary - {title}"
    )

    # 保存统计数据到JSON
    stats_json = output_dir / f"{output_base}_stats.json"
    with open(stats_json, 'w') as f:
        json.dump(stats_dict, f, indent=2)
    print(f"  Saved: {stats_json}")

    # ========== 完成 ==========
    print_separator()
    print("\n✓ 分析完成!")
    print_separator()

    print(f"\n  输出目录: {output_dir}")
    print(f"  生成的文件:")
    print(f"    - {output_base}_comparison.png")
    print(f"    - {output_base}_stats.png")
    print(f"    - {output_base}_stats.json")

    print("\n  统计摘要:")
    print("  " + "-" * 50)
    print(f"  {'变量':<12} {'相关系数':<12} {'RMSE':<12}")
    print("  " + "-" * 50)
    for col, stats in stats_dict.items():
        print(f"  {col:<12} {stats['correlation']:<12.4f} {stats['rmse']:<12.4f}")

    print("\n" + "=" * 60)


if __name__ == '__main__':
    try:
        interactive_main()
    except KeyboardInterrupt:
        print("\n\n  用户取消操作")
        sys.exit(0)
    except Exception as e:
        print(f"\n  错误: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
