#!/usr/bin/env python3
"""
analyze_dynamics_validation.py
Data analysis and visualization for Teleh4z dynamics validation experiment.

Loads CSV data from simulation runs and provides:
- Time series visualization
- Statistical summaries
- Frequency analysis (FFT)
- Comparison plots

Usage:
    python3 analyze_dynamics_validation.py <data_dir> [options]

Options:
    --condition <name>   Filter by condition name
    --trial <num>        Filter by trial number
    --output <dir>       Output directory for plots (default: ./plots)
    --format <type>      Plot format: png, pdf, svg (default: png)
    --help               Show this help message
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
from scipy.fft import fft, fftfreq
import json


def parse_args():
    parser = argparse.ArgumentParser(
        description='Analyze Teleh4z dynamics validation data'
    )
    parser.add_argument('data_dir', type=str,
                        help='Directory containing CSV data files')
    parser.add_argument('--condition', type=str, default=None,
                        help='Filter by condition name')
    parser.add_argument('--trial', type=int, default=None,
                        help='Filter by trial number')
    parser.add_argument('--output', type=str, default='/home/clj/stonefish_base/Tests/Teleh4zDynamicsValidation/plots',
                        help='Output directory for plots')
    parser.add_argument('--format', type=str, default='png',
                        choices=['png', 'pdf', 'svg'],
                        help='Plot format')
    return parser.parse_args()


def load_csv_data(csv_path):
    """Load a single CSV file and return as DataFrame."""
    # Skip comment lines
    with open(csv_path, 'r') as f:
        lines = f.readlines()

    # Find header line (starts with 'timestamp')
    header_line = None
    data_start = 0
    for i, line in enumerate(lines):
        if line.startswith('timestamp'):
            header_line = line.strip().split(',')
            data_start = i
            break
        elif line.startswith('#'):
            continue
        else:
            header_line = line.strip().split(',')
            data_start = i
            break

    # Load data
    df = pd.read_csv(csv_path, comment='#', skipinitialspace=True)

    return df


def find_data_files(data_dir, condition=None, trial=None):
    """Find all CSV data files in the directory."""
    data_path = Path(data_dir)

    if not data_path.exists():
        print(f"ERROR: Data directory not found: {data_dir}")
        return []

    csv_files = list(data_path.glob('**/*.csv'))

    # Filter by condition
    if condition:
        csv_files = [f for f in csv_files if condition in str(f)]

    # Filter by trial
    if trial:
        csv_files = [f for f in csv_files if f'trial{trial}' in str(f)]

    return sorted(csv_files)


def compute_statistics(df):
    """Compute statistical summaries for the data."""
    stats = {}

    # Position statistics
    for col in ['pos_x', 'pos_y', 'pos_z']:
        stats[col] = {
            'mean': df[col].mean(),
            'std': df[col].std(),
            'min': df[col].min(),
            'max': df[col].max(),
        }

    # Orientation statistics
    for col in ['roll', 'pitch', 'yaw']:
        stats[col] = {
            'mean': np.degrees(df[col].mean()),
            'std': np.degrees(df[col].std()),
            'min': np.degrees(df[col].min()),
            'max': np.degrees(df[col].max()),
        }

    # Velocity statistics
    lin_vel_mag = np.sqrt(df['lin_vx']**2 + df['lin_vy']**2 + df['lin_vz']**2)
    stats['lin_vel_mag'] = {
        'mean': lin_vel_mag.mean(),
        'std': lin_vel_mag.std(),
        'max': lin_vel_mag.max(),
    }

    ang_vel_mag = np.sqrt(df['ang_vx']**2 + df['ang_vy']**2 + df['ang_vz']**2)
    stats['ang_vel_mag'] = {
        'mean': np.degrees(ang_vel_mag.mean()),
        'std': np.degrees(ang_vel_mag.std()),
        'max': np.degrees(ang_vel_mag.max()),
    }

    # Hydrodynamic statistics
    stats['wetted_surface'] = {
        'mean': df['wetted_surface'].mean(),
        'std': df['wetted_surface'].std(),
    }

    stats['submerged_volume'] = {
        'mean': df['submerged_volume'].mean(),
        'std': df['submerged_volume'].std(),
    }

    return stats


def compute_fft(df, column, sampling_rate):
    """Compute FFT for a column."""
    n = len(df)
    y = df[column].values

    # Remove DC component
    y = y - np.mean(y)

    # Apply Hanning window
    y = y * np.hanning(n)

    # Compute FFT
    yf = fft(y)
    xf = fftfreq(n, 1/sampling_rate)

    # Return positive frequencies only
    positive_mask = xf >= 0
    return xf[positive_mask], np.abs(yf[positive_mask])


def plot_time_series(df, output_path, title='Dynamics Data'):
    """Create time series plots for all major parameters."""
    fig = plt.figure(figsize=(16, 12))
    gs = GridSpec(4, 3, figure=fig, hspace=0.3, wspace=0.3)

    # Position
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(df['timestamp'], df['pos_x'], label='X', linewidth=0.8)
    ax1.plot(df['timestamp'], df['pos_y'], label='Y', linewidth=0.8)
    ax1.plot(df['timestamp'], df['pos_z'], label='Z', linewidth=0.8)
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('Position (m)')
    ax1.set_title('Position')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # Orientation
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(df['timestamp'], np.degrees(df['roll']), label='Roll', linewidth=0.8)
    ax2.plot(df['timestamp'], np.degrees(df['pitch']), label='Pitch', linewidth=0.8)
    ax2.plot(df['timestamp'], np.degrees(df['yaw']), label='Yaw', linewidth=0.8)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Angle (deg)')
    ax2.set_title('Orientation')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    # Linear velocity
    ax3 = fig.add_subplot(gs[0, 2])
    ax3.plot(df['timestamp'], df['lin_vx'], label='Vx', linewidth=0.8)
    ax3.plot(df['timestamp'], df['lin_vy'], label='Vy', linewidth=0.8)
    ax3.plot(df['timestamp'], df['lin_vz'], label='Vz', linewidth=0.8)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Velocity (m/s)')
    ax3.set_title('Linear Velocity')
    ax3.legend()
    ax3.grid(True, alpha=0.3)

    # Angular velocity
    ax4 = fig.add_subplot(gs[1, 0])
    ax4.plot(df['timestamp'], np.degrees(df['ang_vx']), label='Wx', linewidth=0.8)
    ax4.plot(df['timestamp'], np.degrees(df['ang_vy']), label='Wy', linewidth=0.8)
    ax4.plot(df['timestamp'], np.degrees(df['ang_vz']), label='Wz', linewidth=0.8)
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Angular Velocity (deg/s)')
    ax4.set_title('Angular Velocity')
    ax4.legend()
    ax4.grid(True, alpha=0.3)

    # Linear acceleration
    ax5 = fig.add_subplot(gs[1, 1])
    ax5.plot(df['timestamp'], df['lin_ax'], label='Ax', linewidth=0.8)
    ax5.plot(df['timestamp'], df['lin_ay'], label='Ay', linewidth=0.8)
    ax5.plot(df['timestamp'], df['lin_az'], label='Az', linewidth=0.8)
    ax5.set_xlabel('Time (s)')
    ax5.set_ylabel('Acceleration (m/s²)')
    ax5.set_title('Linear Acceleration')
    ax5.legend()
    ax5.grid(True, alpha=0.3)

    # Angular acceleration
    ax6 = fig.add_subplot(gs[1, 2])
    ax6.plot(df['timestamp'], np.degrees(df['ang_ax']), label='αx', linewidth=0.8)
    ax6.plot(df['timestamp'], np.degrees(df['ang_ay']), label='αy', linewidth=0.8)
    ax6.plot(df['timestamp'], np.degrees(df['ang_az']), label='αz', linewidth=0.8)
    ax6.set_xlabel('Time (s)')
    ax6.set_ylabel('Angular Accel (deg/s²)')
    ax6.set_title('Angular Acceleration')
    ax6.legend()
    ax6.grid(True, alpha=0.3)

    # Buoyancy force
    ax7 = fig.add_subplot(gs[2, 0])
    ax7.plot(df['timestamp'], df['buoy_fx'], label='Fx', linewidth=0.8)
    ax7.plot(df['timestamp'], df['buoy_fy'], label='Fy', linewidth=0.8)
    ax7.plot(df['timestamp'], df['buoy_fz'], label='Fz', linewidth=0.8)
    ax7.set_xlabel('Time (s)')
    ax7.set_ylabel('Force (N)')
    ax7.set_title('Buoyancy Force')
    ax7.legend()
    ax7.grid(True, alpha=0.3)

    # Drag force
    ax8 = fig.add_subplot(gs[2, 1])
    ax8.plot(df['timestamp'], df['drag_fx'], label='Fx', linewidth=0.8)
    ax8.plot(df['timestamp'], df['drag_fy'], label='Fy', linewidth=0.8)
    ax8.plot(df['timestamp'], df['drag_fz'], label='Fz', linewidth=0.8)
    ax8.set_xlabel('Time (s)')
    ax8.set_ylabel('Force (N)')
    ax8.set_title('Drag Force')
    ax8.legend()
    ax8.grid(True, alpha=0.3)

    # Hydrodynamic state
    ax9 = fig.add_subplot(gs[2, 2])
    ax9.plot(df['timestamp'], df['wetted_surface'], label='Swet', linewidth=0.8)
    ax9_twin = ax9.twinx()
    ax9_twin.plot(df['timestamp'], df['submerged_volume'], 'r',
                  label='Vsub', linewidth=0.8, alpha=0.7)
    ax9.set_xlabel('Time (s)')
    ax9.set_ylabel('Wetted Surface (m²)', color='blue')
    ax9_twin.set_ylabel('Submerged Volume (m³)', color='red')
    ax9.set_title('Hydrodynamic State')
    ax9.legend(loc='upper left')
    ax9_twin.legend(loc='upper right')
    ax9.grid(True, alpha=0.3)

    # Wave height
    ax10 = fig.add_subplot(gs[3, 0])
    ax10.plot(df['timestamp'], df['wave_height'], linewidth=0.8)
    ax10.set_xlabel('Time (s)')
    ax10.set_ylabel('Wave Height (m)')
    ax10.set_title('Wave Height at Position')
    ax10.grid(True, alpha=0.3)

    # Fluid velocity
    ax11 = fig.add_subplot(gs[3, 1])
    ax11.plot(df['timestamp'], df['fluid_vx'], label='Vx', linewidth=0.8)
    ax11.plot(df['timestamp'], df['fluid_vy'], label='Vy', linewidth=0.8)
    ax11.plot(df['timestamp'], df['fluid_vz'], label='Vz', linewidth=0.8)
    ax11.set_xlabel('Time (s)')
    ax11.set_ylabel('Velocity (m/s)')
    ax11.set_title('Fluid Velocity')
    ax11.legend()
    ax11.grid(True, alpha=0.3)

    # Arm angles
    ax12 = fig.add_subplot(gs[3, 2])
    ax12.plot(df['timestamp'], np.degrees(df['arm_left']), label='Left', linewidth=0.8)
    ax12.plot(df['timestamp'], np.degrees(df['arm_right']), label='Right', linewidth=0.8)
    ax12.set_xlabel('Time (s)')
    ax12.set_ylabel('Angle (deg)')
    ax12.set_title('Arm Angles')
    ax12.legend()
    ax12.grid(True, alpha=0.3)

    fig.suptitle(title, fontsize=14, fontweight='bold')
    plt.tight_layout()

    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()

    print(f"Saved: {output_path}")


def plot_frequency_analysis(df, output_path, sampling_rate, title='Frequency Analysis'):
    """Create frequency analysis plots."""
    fig, axes = plt.subplots(2, 2, figsize=(12, 10))

    # Roll frequency
    ax1 = axes[0, 0]
    freq, mag = compute_fft(df, 'roll', sampling_rate)
    ax1.plot(freq, mag, linewidth=0.8)
    ax1.set_xlabel('Frequency (Hz)')
    ax1.set_ylabel('Magnitude')
    ax1.set_title('Roll Angle Spectrum')
    ax1.set_xlim(0, 2)
    ax1.grid(True, alpha=0.3)

    # Pitch frequency
    ax2 = axes[0, 1]
    freq, mag = compute_fft(df, 'pitch', sampling_rate)
    ax2.plot(freq, mag, linewidth=0.8)
    ax2.set_xlabel('Frequency (Hz)')
    ax2.set_ylabel('Magnitude')
    ax2.set_title('Pitch Angle Spectrum')
    ax2.set_xlim(0, 2)
    ax2.grid(True, alpha=0.3)

    # Z position frequency
    ax3 = axes[1, 0]
    freq, mag = compute_fft(df, 'pos_z', sampling_rate)
    ax3.plot(freq, mag, linewidth=0.8)
    ax3.set_xlabel('Frequency (Hz)')
    ax3.set_ylabel('Magnitude')
    ax3.set_title('Z Position Spectrum')
    ax3.set_xlim(0, 2)
    ax3.grid(True, alpha=0.3)

    # Yaw frequency
    ax4 = axes[1, 1]
    freq, mag = compute_fft(df, 'yaw', sampling_rate)
    ax4.plot(freq, mag, linewidth=0.8)
    ax4.set_xlabel('Frequency (Hz)')
    ax4.set_ylabel('Magnitude')
    ax4.set_title('Yaw Angle Spectrum')
    ax4.set_xlim(0, 2)
    ax4.grid(True, alpha=0.3)

    fig.suptitle(title, fontsize=14, fontweight='bold')
    plt.tight_layout()

    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()

    print(f"Saved: {output_path}")


def plot_statistics_summary(stats, output_path, title='Statistics Summary'):
    """Create a statistics summary table as an image."""
    fig, ax = plt.subplots(figsize=(10, 8))
    ax.axis('off')

    # Create table data
    table_data = []
    headers = ['Parameter', 'Mean', 'Std', 'Min', 'Max']

    for key, values in stats.items():
        if 'mean' in values:
            row = [key]
            for col in headers[1:]:
                if col.lower() in values:
                    row.append(f"{values[col.lower()]:.4f}")
                else:
                    row.append('-')
            table_data.append(row)

    table = ax.table(cellText=table_data, colLabels=headers,
                     loc='center', cellLoc='center')
    table.auto_set_font_size(False)
    table.set_fontsize(10)
    table.scale(1.2, 1.5)

    ax.set_title(title, fontsize=14, fontweight='bold', pad=20)

    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close()

    print(f"Saved: {output_path}")


def main():
    args = parse_args()

    # Find data files
    csv_files = find_data_files(args.data_dir, args.condition, args.trial)

    if not csv_files:
        print("No CSV files found matching criteria.")
        sys.exit(1)

    print(f"Found {len(csv_files)} CSV files:")
    for f in csv_files:
        print(f"  {f}")

    # Create output directory
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)

    # Process each file
    for csv_path in csv_files:
        print(f"\nProcessing: {csv_path}")

        # Load data
        df = load_csv_data(csv_path)

        if df.empty:
            print(f"  Skipping empty file")
            continue

        # Determine sampling rate from timestamp column
        if 'timestamp' in df.columns:
            dt = np.diff(df['timestamp'].values)
            sampling_rate = 1.0 / np.median(dt) if len(dt) > 0 else 20.0
        else:
            sampling_rate = 20.0

        print(f"  Data points: {len(df)}")
        print(f"  Sampling rate: {sampling_rate:.1f} Hz")
        print(f"  Duration: {df['timestamp'].max():.1f} s")

        # Generate output filename base
        file_stem = csv_path.stem

        # Compute statistics
        stats = compute_statistics(df)
        print(f"  Statistics computed")

        # Create plots
        plot_time_series(
            df,
            output_dir / f"{file_stem}_timeseries.{args.format}",
            title=f"Dynamics Data - {file_stem}"
        )

        plot_frequency_analysis(
            df,
            output_dir / f"{file_stem}_frequency.{args.format}",
            sampling_rate,
            title=f"Frequency Analysis - {file_stem}"
        )

        plot_statistics_summary(
            stats,
            output_dir / f"{file_stem}_stats.{args.format}",
            title=f"Statistics - {file_stem}"
        )

        # Save statistics to JSON
        stats_json = output_dir / f"{file_stem}_stats.json"
        with open(stats_json, 'w') as f:
            json.dump(stats, f, indent=2)
        print(f"  Saved: {stats_json}")

    print(f"\nAnalysis complete. Output saved to: {output_dir}")


if __name__ == '__main__':
    main()
