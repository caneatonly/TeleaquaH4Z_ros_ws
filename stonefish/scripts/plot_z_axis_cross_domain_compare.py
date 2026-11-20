#!/usr/bin/env python3
"""
Plot aligned Stonefish vs Gazebo Teleh4z Z-axis cross-domain metrics.

Usage:
    cd /home/clj/stonefish_base
    python3 scripts/plot_z_axis_cross_domain_compare.py
"""

from __future__ import annotations

import argparse
import math
import os
import warnings
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib-stonefish")

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D


DEFAULT_STONEFISH = Path(
    "/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/csv/"
    "teleh4z_z_axis_cross_domain_20260708_152307.csv"
)
DEFAULT_GAZEBO = Path(
    "/home/clj/teleaqua-resources/experiments/zaxis/src/"
    "teleh4z_z_axis_cross_domain_px4_20260709_161912.csv"
)
DEFAULT_OUTPUT_DIR = Path(
    "/home/clj/stonefish_base/Tests/Teleh4zZAxisCrossDomainTest/pic"
)

STONEFISH_COLOR = "#0072B2"
GAZEBO_COLOR = "#D55E00"
STONEFISH_INVERT_COLS = {
    "pos_z",
    "pitch",
    "lin_vz",
    "T_sum",
    "RPM1",
    "RPM2",
    "RPM3",
    "RPM4",
}
# Plot-only sign convention: T/RPM subplots are displayed with the Y values
# negated after source-specific coordinate normalization.
PLOT_NEGATE_COLS = {"T_sum", "RPM1", "RPM2", "RPM3", "RPM4"}
ANGLE_COLS = {"roll", "pitch", "yaw"}


@dataclass(frozen=True)
class MetricSpec:
    col: str
    title: str
    ylabel: str


METRICS = [
    MetricSpec("pos_z", "(a) Vertical position", r"$z$ (m)"),
    MetricSpec("RPM1", "(d) Rotor 1 speed", r"$n_1$ (RPM)"),
    MetricSpec("lin_vz", "(b) Vertical velocity", r"$v_z$ (m s$^{-1}$)"),
    MetricSpec("RPM2", "(e) Rotor 2 speed", r"$n_2$ (RPM)"),
    MetricSpec("T_sum", "(c) Total thrust", r"$T_{\Sigma}$ (N)"),
    MetricSpec("RPM3", "(f) Rotor 3 speed", r"$n_3$ (RPM)"),
    MetricSpec("submersion_ratio", "(h) Submersion ratio", r"$r_b$"),
    MetricSpec("RPM4", "(g) Rotor 4 speed", r"$n_4$ (RPM)"),
]

# Map metric column → subplot letter
METRIC_LETTER = {spec.col: spec.title[1] for spec in METRICS}

# Per-subplot default window parameters
DEFAULT_WINDOW_S = {
    "a": 16.0,  # pos_z
    "b": 16.0,  # lin_vz
    "c": 16.0,  # T_sum
    "d": 15.0,  # RPM1
    "e": 15.0,  # RPM2
    "f": 15.0,  # RPM3
    "g": 15.0,  # RPM4
    "h": 16.0,  # submersion_ratio
}
DEFAULT_PRE_TRIGGER_S = {
    "a": 8.0,
    "b": 8.0,
    "c": 8.0,
    "d": 4.0,
    "e": 4.0,
    "f": 4.0,
    "g": 4.0,
    "h": 8.0,
}


def configure_publication_style() -> None:
    """Configure an IEEE/ICRA-friendly, colorblind-safe plotting style."""
    plt.rcParams.update(
        {
            "font.family": "serif",
            "font.serif": [
                "Times New Roman",
                "Times",
                "Nimbus Roman",
                "STIXGeneral",
                "DejaVu Serif",
            ],
            "mathtext.fontset": "stix",
            "font.size": 8.0,
            "axes.labelsize": 8.0,
            "axes.titlesize": 8.5,
            "axes.titleweight": "semibold",
            "axes.linewidth": 0.8,
            "axes.edgecolor": "#333333",
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "xtick.direction": "in",
            "ytick.direction": "in",
            "xtick.major.size": 3.0,
            "ytick.major.size": 3.0,
            "xtick.major.width": 0.7,
            "ytick.major.width": 0.7,
            "legend.fontsize": 8.0,
            "legend.frameon": False,
            "lines.solid_capstyle": "round",
            "grid.color": "#B8B8B8",
            "grid.linewidth": 0.45,
            "grid.alpha": 0.32,
            "figure.facecolor": "white",
            "axes.facecolor": "white",
            "savefig.facecolor": "white",
            "savefig.dpi": 400,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot aligned Stonefish vs Gazebo Z-axis cross-domain CSV data."
    )
    parser.add_argument("--stonefish", type=Path, default=DEFAULT_STONEFISH)
    parser.add_argument("--gazebo", type=Path, default=DEFAULT_GAZEBO)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    window_group = parser.add_argument_group("Per-subplot time windows")
    for letter in ["a", "b", "c", "d", "e", "f", "g", "h"]:
        window_group.add_argument(
            f"--window-s-{letter}",
            type=float,
            default=DEFAULT_WINDOW_S[letter],
            help=(
                f"Window size for subplot {letter.upper()}"
                f" (default: {DEFAULT_WINDOW_S[letter]:.1f})."
            ),
        )
        window_group.add_argument(
            f"--pre-trigger-s-{letter}",
            type=float,
            default=DEFAULT_PRE_TRIGGER_S[letter],
            help=(
                f"Pre-trigger time for subplot {letter.upper()}"
                f" (default: {DEFAULT_PRE_TRIGGER_S[letter]:.1f})."
            ),
        )
    parser.add_argument(
        "--zero-threshold",
        type=float,
        default=1e-4,
        help=(
            "Detect the alignment trigger as the first time from which "
            "submersion_ratio stays at or below this value."
        ),
    )
    parser.add_argument(
        "--force-dual-axis",
        action="store_true",
        help="Use left/right Y axes for every metric.",
    )
    parser.add_argument(
        "--rpm-mean-window-s",
        type=float,
        default=0.5,
        help="Centered moving-mean window for Gazebo RPM curves (default: 0.5s).",
    )
    parser.add_argument(
        "--metrics-pre-exit-s",
        type=float,
        default=5.0,
        help="Pre-exit duration used for event-aligned consistency metrics.",
    )
    parser.add_argument(
        "--metrics-post-exit-s",
        type=float,
        default=5.0,
        help="Post-exit duration used for event-aligned consistency metrics.",
    )
    parser.add_argument(
        "--metrics-rate-hz",
        type=float,
        default=50.0,
        help="Resampling rate for pairwise metrics (default: 50 Hz).",
    )
    parser.add_argument(
        "--settling-position-tol-m",
        type=float,
        default=0.05,
        help="Position-error tolerance used for settling time.",
    )
    parser.add_argument(
        "--settling-velocity-tol-mps",
        type=float,
        default=0.05,
        help="Vertical-speed tolerance used for settling time.",
    )
    parser.add_argument(
        "--settling-hold-s",
        type=float,
        default=1.0,
        help="Continuous in-tolerance duration required for settling.",
    )
    parser.add_argument(
        "--table-row-height",
        type=float,
        default=0.12,
        help=(
            "Table body row height in axes coordinates (default: 0.16). "
            "Increase for looser spacing or decrease for tighter spacing."
        ),
    )
    return parser.parse_args()


def load_csv(path: Path, label: str) -> pd.DataFrame:
    if not path.exists():
        raise FileNotFoundError(f"{label} CSV not found: {path}")

    df = pd.read_csv(path, comment="#")
    required = {"t", "pos_z", "submersion_ratio"}
    missing = sorted(required - set(df.columns))
    if missing:
        raise ValueError(f"{label} CSV missing required columns: {missing}")

    df = df.copy()
    df["t"] = pd.to_numeric(df["t"], errors="coerce")
    df = df.dropna(subset=["t", "pos_z", "submersion_ratio"]).sort_values("t")
    df = df.drop_duplicates(subset=["t"], keep="first").reset_index(drop=True)
    if df.empty:
        raise ValueError(f"{label} CSV has no valid rows after loading: {path}")
    return df


def find_stable_zero_submersion_trigger(
    df: pd.DataFrame, zero_threshold: float
) -> float:
    zeroish = pd.to_numeric(df["submersion_ratio"], errors="coerce").to_numpy(
        dtype=float
    ) <= zero_threshold
    stable_zero_from_here = np.logical_and.accumulate(zeroish[::-1])[::-1]
    if not stable_zero_from_here.any():
        raise ValueError(
            "submersion_ratio never stayed at or below "
            f"{zero_threshold:.6g} through the end of the log"
        )
    trigger_idx = int(np.argmax(stable_zero_from_here))
    return float(df["t"].iloc[trigger_idx])


def prepare_window(
    df: pd.DataFrame,
    label: str,
    trigger_time: float,
    pre_trigger_s: float,
    window_s: float,
) -> tuple[pd.DataFrame, float, float]:
    start_time = max(float(df["t"].min()), trigger_time - pre_trigger_s)
    end_time = start_time + window_s
    window = df[(df["t"] >= start_time) & (df["t"] <= end_time)].copy()
    if window.empty:
        raise ValueError(
            f"{label} has no rows in plot window {start_time:.3f}-{end_time:.3f}s"
        )
    window["t_aligned"] = window["t"] - trigger_time
    return window, start_time, float(window["t"].max())


def metric_values(df: pd.DataFrame, col: str, source: str) -> np.ndarray:
    values = pd.to_numeric(df[col], errors="coerce").to_numpy(dtype=float)
    if source == "stonefish" and col in STONEFISH_INVERT_COLS:
        values = -values
    if col in ANGLE_COLS:
        values = np.rad2deg(values)
    if col in PLOT_NEGATE_COLS:
        values = -values
    return values


def finite_range(values: np.ndarray) -> tuple[float, float] | None:
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return None
    return float(np.min(finite)), float(np.max(finite))


def should_use_dual_axis(
    stone_vals: np.ndarray, gazebo_vals: np.ndarray, force_dual_axis: bool
) -> tuple[bool, str]:
    if force_dual_axis:
        return True, "forced"

    stone_range = finite_range(stone_vals)
    gazebo_range = finite_range(gazebo_vals)
    if stone_range is None or gazebo_range is None:
        return False, "missing finite values"

    stone_span = max(stone_range[1] - stone_range[0], 1e-12)
    gazebo_span = max(gazebo_range[1] - gazebo_range[0], 1e-12)
    span_ratio = max(stone_span, gazebo_span) / min(stone_span, gazebo_span)

    combined_min = min(stone_range[0], gazebo_range[0])
    combined_max = max(stone_range[1], gazebo_range[1])
    combined_span = max(combined_max - combined_min, 1e-12)
    center_distance = abs(
        ((stone_range[0] + stone_range[1]) * 0.5)
        - ((gazebo_range[0] + gazebo_range[1]) * 0.5)
    )

    if span_ratio > 3.0:
        return True, f"span ratio {span_ratio:.2f}"
    if center_distance > 0.75 * combined_span and combined_span > 1e-9:
        return True, f"center offset {center_distance:.3g}"
    return False, f"shared axis, span ratio {span_ratio:.2f}"


def set_axis_padding(ax: plt.Axes, values: np.ndarray) -> None:
    value_range = finite_range(values)
    if value_range is None:
        return
    ymin, ymax = value_range
    if math.isclose(ymin, ymax):
        pad = max(abs(ymin) * 0.05, 1.0)
    else:
        pad = (ymax - ymin) * 0.08
    ax.set_ylim(ymin - pad, ymax + pad)


def centered_time_mean(
    times: np.ndarray, values: np.ndarray, window_s: float
) -> np.ndarray:
    if window_s <= 0:
        raise ValueError("--rpm-mean-window-s must be greater than zero")
    series = pd.Series(
        values,
        index=pd.to_timedelta(times - times[0], unit="s"),
    )
    return (
        series.rolling(
            pd.to_timedelta(window_s, unit="s"),
            center=True,
            min_periods=1,
        )
        .mean()
        .to_numpy()
    )


def normalized_series(df: pd.DataFrame, col: str, source: str) -> np.ndarray:
    """Return a signal in the common world-Z-up comparison convention."""
    values = pd.to_numeric(df[col], errors="coerce").to_numpy(dtype=float)
    if col == "z_ref_m":
        return -values
    if source == "stonefish" and col in STONEFISH_INVERT_COLS:
        return -values
    return values


def first_stable_true_time(
    times: np.ndarray, mask: np.ndarray, hold_s: float
) -> float:
    if len(times) == 0:
        return math.nan
    start_idx: int | None = None
    for index, valid in enumerate(mask):
        if valid:
            if start_idx is None:
                start_idx = index
            if times[index] - times[start_idx] >= hold_s:
                return float(times[start_idx])
        else:
            start_idx = None
    return math.nan


def safe_integral(times: np.ndarray, values: np.ndarray) -> float:
    finite = np.isfinite(times) & np.isfinite(values)
    if np.count_nonzero(finite) < 2:
        return math.nan
    return float(np.trapezoid(values[finite], times[finite]))


def safe_correlation(a: np.ndarray, b: np.ndarray, method: str) -> float:
    finite = np.isfinite(a) & np.isfinite(b)
    if np.count_nonzero(finite) < 3:
        return math.nan
    left = pd.Series(a[finite])
    right = pd.Series(b[finite])
    return float(left.corr(right, method=method))


def trial_metrics(
    df: pd.DataFrame,
    source: str,
    exit_time: float,
    position_tol_m: float,
    velocity_tol_mps: float,
    settling_hold_s: float,
) -> dict[str, float | int | str]:
    times = df["t"].to_numpy(dtype=float)
    z = normalized_series(df, "pos_z", source)
    ratio = pd.to_numeric(df["submersion_ratio"], errors="coerce").to_numpy(float)
    vz = (
        normalized_series(df, "lin_vz", source)
        if "lin_vz" in df
        else np.gradient(z, times)
    )
    z_ref = (
        normalized_series(df, "z_ref_m", source)
        if "z_ref_m" in df
        else np.full_like(z, math.nan)
    )
    error = z - z_ref
    finite_error = np.isfinite(error)

    transition = np.isfinite(ratio) & (ratio > 0.05) & (ratio < 0.95)
    transition_times = times[transition]
    transition_duration = (
        float(transition_times[-1] - transition_times[0])
        if len(transition_times) >= 2
        else math.nan
    )
    transition_vz = vz[transition & np.isfinite(vz)]
    pre_transition = np.isfinite(vz) & (ratio >= 0.95)
    pre_vz = vz[pre_transition]
    velocity_drop = math.nan
    if len(transition_vz) and len(pre_vz):
        velocity_drop = max(0.0, float(np.nanmax(pre_vz) - np.nanmin(transition_vz)))

    roll = (
        np.rad2deg(pd.to_numeric(df["roll"], errors="coerce").to_numpy(float))
        if "roll" in df
        else np.full_like(z, math.nan)
    )
    pitch = (
        np.rad2deg(pd.to_numeric(df["pitch"], errors="coerce").to_numpy(float))
        if "pitch" in df
        else np.full_like(z, math.nan)
    )
    attitude_mask = transition & np.isfinite(roll) & np.isfinite(pitch)
    peak_tilt = (
        float(np.nanmax(np.maximum(np.abs(roll[attitude_mask]), np.abs(pitch[attitude_mask]))))
        if attitude_mask.any()
        else math.nan
    )

    settled = (
        (times >= exit_time)
        & np.isfinite(error)
        & np.isfinite(vz)
        & (np.abs(error) <= position_tol_m)
        & (np.abs(vz) <= velocity_tol_mps)
    )
    settle_abs_time = first_stable_true_time(times, settled, settling_hold_s)
    settling_time = (
        settle_abs_time - exit_time if np.isfinite(settle_abs_time) else math.nan
    )

    thrust_impulse = math.nan
    if "T_sum" in df:
        thrust = np.abs(normalized_series(df, "T_sum", source))
        metric_window = (times >= exit_time - 5.0) & (times <= exit_time + 5.0)
        thrust_impulse = safe_integral(times[metric_window], thrust[metric_window])

    exit_index = int(np.searchsorted(times, exit_time, side="left"))
    reentry_depth = (
        max(0.0, -float(np.nanmin(z[exit_index:])))
        if exit_index < len(z)
        else math.nan
    )

    return {
        "source": "Stonefish" if source == "stonefish" else "Gazebo",
        "trial_id": str(df["trial_id"].iloc[0]) if "trial_id" in df else "0",
        "condition": str(df["condition"].iloc[0]) if "condition" in df else "",
        "tracking_rmse_m": (
            float(np.sqrt(np.nanmean(error[finite_error] ** 2)))
            if finite_error.any()
            else math.nan
        ),
        "tracking_mae_m": (
            float(np.nanmean(np.abs(error[finite_error])))
            if finite_error.any()
            else math.nan
        ),
        "tracking_max_error_m": (
            float(np.nanmax(np.abs(error[finite_error])))
            if finite_error.any()
            else math.nan
        ),
        "exit_time_s": exit_time,
        "transition_duration_s": transition_duration,
        "min_transition_vz_mps": (
            float(np.nanmin(transition_vz)) if len(transition_vz) else math.nan
        ),
        "velocity_drop_mps": velocity_drop,
        "peak_tilt_deg": peak_tilt,
        "settling_time_s": settling_time,
        "thrust_impulse_Ns": thrust_impulse,
        "max_reentry_depth_m": reentry_depth,
    }


def interpolate_aligned(
    df: pd.DataFrame,
    source: str,
    col: str,
    exit_time: float,
    grid: np.ndarray,
) -> np.ndarray:
    times = df["t"].to_numpy(dtype=float) - exit_time
    values = normalized_series(df, col, source)
    finite = np.isfinite(times) & np.isfinite(values)
    if np.count_nonzero(finite) < 2:
        return np.full_like(grid, math.nan)
    return np.interp(grid, times[finite], values[finite], left=np.nan, right=np.nan)


def pairwise_metrics(
    stone: pd.DataFrame,
    gazebo: pd.DataFrame,
    stone_exit: float,
    gazebo_exit: float,
    pre_exit_s: float,
    post_exit_s: float,
    rate_hz: float,
) -> dict[str, float | str]:
    if rate_hz <= 0:
        raise ValueError("--metrics-rate-hz must be greater than zero")
    grid = np.arange(-pre_exit_s, post_exit_s + 0.5 / rate_hz, 1.0 / rate_hz)
    sz = interpolate_aligned(stone, "stonefish", "pos_z", stone_exit, grid)
    gz = interpolate_aligned(gazebo, "gazebo", "pos_z", gazebo_exit, grid)
    sv = interpolate_aligned(stone, "stonefish", "lin_vz", stone_exit, grid)
    gv = interpolate_aligned(gazebo, "gazebo", "lin_vz", gazebo_exit, grid)

    def errors(left: np.ndarray, right: np.ndarray) -> tuple[float, float, float]:
        finite = np.isfinite(left) & np.isfinite(right)
        if not finite.any():
            return math.nan, math.nan, math.nan
        delta = left[finite] - right[finite]
        return (
            float(np.sqrt(np.mean(delta**2))),
            float(np.mean(np.abs(delta))),
            float(np.max(np.abs(delta))),
        )

    z_rmse, z_mae, z_max = errors(sz, gz)
    vz_rmse, _, _ = errors(sv, gv)
    finite_z = np.isfinite(sz) & np.isfinite(gz)
    z_span = (
        float(np.nanmax(sz[finite_z]) - np.nanmin(sz[finite_z]))
        if finite_z.any()
        else math.nan
    )
    z_nrmse = z_rmse / z_span if np.isfinite(z_span) and z_span > 1e-9 else math.nan

    return {
        "comparison": "Stonefish-Gazebo",
        "alignment": "stable_exit_surface",
        "window_pre_s": pre_exit_s,
        "window_post_s": post_exit_s,
        "exit_time_error_s": gazebo_exit - stone_exit,
        "z_rmse_m": z_rmse,
        "z_mae_m": z_mae,
        "z_nrmse": z_nrmse,
        "z_max_error_m": z_max,
        "vz_rmse_mps": vz_rmse,
        "z_pearson_r": safe_correlation(sz, gz, "pearson"),
        "z_spearman_rho": safe_correlation(sz, gz, "spearman"),
        "vz_pearson_r": safe_correlation(sv, gv, "pearson"),
    }


def format_table_value(value: object, decimals: int = 3) -> str:
    if pd.isna(value):
        return "\N{EM DASH}"
    if isinstance(value, (int, np.integer)):
        return str(value)
    return f"{float(value):.{decimals}f}"


def plot_compact_table(
    table: pd.DataFrame,
    title: str,
    columns: list[str],
    headers: list[str],
    output_stem: Path,
    widths: list[float] | None = None,
    row_height: float = 0.16,
) -> None:
    """Render a compact booktabs-style table matching the static-sweep output."""
    display = table.loc[:, columns].copy()
    if widths is None:
        widths_array = np.ones(len(columns), dtype=float)
    else:
        if len(widths) != len(columns):
            raise ValueError("Table width count must match the number of columns")
        widths_array = np.asarray(widths, dtype=float)
    widths_array /= widths_array.sum()
    edges = np.concatenate(([0.0], np.cumsum(widths_array)))
    centers = 0.5 * (edges[:-1] + edges[1:])

    if row_height <= 0.0:
        raise ValueError("--table-row-height must be greater than zero")
    row_count = len(display)
    table_bottom = 0.08
    header_bottom = table_bottom + row_height * max(row_count, 1)
    table_top = header_bottom + 0.15
    title_y = table_top + 0.11
    canvas_top = title_y + 0.05
    fig_height = max(1.35, 2.9 * canvas_top)

    fig, ax = plt.subplots(figsize=(7.16, fig_height))
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.0, canvas_top)
    ax.axis("off")

    ax.text(
        0.5,
        title_y,
        title,
        ha="center",
        va="center",
        fontsize=9.0,
        fontweight="semibold",
    )
    for x, label in zip(centers, headers):
        ax.text(
            x,
            0.5 * (table_top + header_bottom),
            label,
            ha="center",
            va="center",
            fontsize=7.0,
            fontweight="semibold",
            linespacing=1.15,
        )

    for row_index, (_, row) in enumerate(display.iterrows()):
        row_top = header_bottom - row_index * row_height
        row_bottom = row_top - row_height
        y = 0.5 * (row_top + row_bottom)
        for x, column in zip(centers, columns):
            value = row[column]
            text = (
                str(value)
                if column in {"source", "comparison"}
                else format_table_value(value)
            )
            ax.text(
                x,
                y,
                text,
                ha="center",
                va="center",
                fontsize=7.0,
                fontweight="semibold" if column == "source" else "normal",
            )

    ax.hlines(table_top, 0.0, 1.0, color="black", linewidth=1.05)
    ax.hlines(header_bottom, 0.0, 1.0, color="black", linewidth=0.72)
    ax.hlines(table_bottom, 0.0, 1.0, color="black", linewidth=1.05)
    fig.subplots_adjust(left=0.02, right=0.98, bottom=0.03, top=0.98)
    fig.savefig(output_stem.with_suffix(".pdf"), bbox_inches="tight", pad_inches=0.02)
    fig.savefig(
        output_stem.with_suffix(".png"),
        dpi=400,
        bbox_inches="tight",
        pad_inches=0.02,
    )
    plt.close(fig)


def plot_gazebo_curve(
    ax: plt.Axes,
    times: np.ndarray,
    values: np.ndarray,
    spec: MetricSpec,
    rpm_mean_window_s: float,
) -> None:
    if spec.col.startswith("RPM"):
        ax.plot(
            times,
            values,
            color=GAZEBO_COLOR,
            linestyle="-",
            linewidth=0.6,
            alpha=0.18,
            zorder=1,
            label="Gazebo raw",
        )
        ax.plot(
            times,
            centered_time_mean(times, values, rpm_mean_window_s),
            color=GAZEBO_COLOR,
            linestyle="-",
            linewidth=1.4,
            zorder=3,
            label=f"Gazebo mean ({rpm_mean_window_s:g}s)",
        )
        return

    ax.plot(
        times,
        values,
        color=GAZEBO_COLOR,
        linestyle="--",
        linewidth=1.4,
        zorder=3,
        label="Gazebo",
    )


def plot_metric(
    ax: plt.Axes,
    spec: MetricSpec,
    stone: pd.DataFrame,
    gazebo: pd.DataFrame,
    force_dual_axis: bool,
    rpm_mean_window_s: float,
) -> bool:
    stone_t = stone["t_aligned"].to_numpy(dtype=float)
    gazebo_t = gazebo["t_aligned"].to_numpy(dtype=float)
    stone_vals = metric_values(stone, spec.col, "stonefish")
    gazebo_vals = metric_values(gazebo, spec.col, "gazebo")

    dual_axis, reason = should_use_dual_axis(stone_vals, gazebo_vals, force_dual_axis)

    if dual_axis:
        ax.plot(
            stone_t,
            stone_vals,
            color=STONEFISH_COLOR,
            linestyle="-",
            linewidth=1.4,
            zorder=2,
            label="Stonefish",
        )
        ax.set_ylabel(spec.ylabel, color="#000000")
        ax.tick_params(axis="y", labelcolor="#000000")
        set_axis_padding(ax, stone_vals)
        if spec.col.startswith("RPM"):
            ax.set_ylim(-50000, 0)

        ax2 = ax.twinx()
        plot_gazebo_curve(
            ax2,
            gazebo_t,
            gazebo_vals,
            spec,
            rpm_mean_window_s,
        )
        ax2.set_ylabel(spec.ylabel, color="#000000")
        ax2.tick_params(axis="y", labelcolor="#000000")
        set_axis_padding(ax2, gazebo_vals)
    else:
        ax.plot(
            stone_t,
            stone_vals,
            color=STONEFISH_COLOR,
            linestyle="-",
            linewidth=1.4,
            zorder=2,
            label="Stonefish",
        )
        plot_gazebo_curve(
            ax,
            gazebo_t,
            gazebo_vals,
            spec,
            rpm_mean_window_s,
        )
        ax.set_ylabel(spec.ylabel)
        combined = np.concatenate([stone_vals, gazebo_vals])
        set_axis_padding(ax, combined)
        if spec.col.startswith("RPM"):
            ax.set_ylim(-60000, 0)

    ax.set_title(spec.title, loc="left", pad=4.0)
    ax.grid(True, which="major")
    ax.tick_params(top=True, right=not dual_axis)
    ax.margins(x=0.0)
    if spec.col != "submersion_ratio":
        ax.axhline(
            0.0,
            color="#777777",
            linewidth=0.55,
            alpha=0.4,
            zorder=0,
        )
    print(f"  {spec.col}: {'dual axis' if dual_axis else 'shared axis'} ({reason})")
    return dual_axis


def print_dataset_summary(label: str, path: Path, df: pd.DataFrame) -> None:
    print(f"{label}:")
    print(f"  path: {path}")
    print(f"  rows: {len(df)}")
    print(f"  time range: {df['t'].min():.3f}s to {df['t'].max():.3f}s")


def main() -> None:
    args = parse_args()
    configure_publication_style()

    # Per-metric window parameters (read from per-letter CLI args)
    def _window_params(col: str) -> tuple[float, float, float]:
        """Return (pre_trigger_s, window_s, post_trigger_s) for a metric column."""
        letter = METRIC_LETTER[col]
        pt = getattr(args, f"pre_trigger_s_{letter}")
        ws = getattr(args, f"window_s_{letter}")
        return pt, ws, ws - pt

    stone_raw = load_csv(args.stonefish, "Stonefish")
    gazebo_raw = load_csv(args.gazebo, "Gazebo")

    print_dataset_summary("Stonefish raw", args.stonefish, stone_raw)
    print_dataset_summary("Gazebo raw", args.gazebo, gazebo_raw)

    stone_trigger = find_stable_zero_submersion_trigger(
        stone_raw, args.zero_threshold
    )
    gazebo_trigger = find_stable_zero_submersion_trigger(
        gazebo_raw, args.zero_threshold
    )

    # Prepare per-metric windowed data
    stone_windows: dict[str, pd.DataFrame] = {}
    gazebo_windows: dict[str, pd.DataFrame] = {}
    xlim_map: dict[str, tuple[float, float]] = {}

    for spec in METRICS:
        pt, ws, post = _window_params(spec.col)
        stone_windows[spec.col], _, _ = prepare_window(
            stone_raw, "Stonefish", stone_trigger, pt, ws
        )
        gazebo_windows[spec.col], _, _ = prepare_window(
            gazebo_raw, "Gazebo", gazebo_trigger, pt, ws
        )
        xlim_map[spec.col] = (-pt, post)

    print("Alignment:")
    print(
        "  trigger rule: first time from which "
        f"submersion_ratio <= {args.zero_threshold:.6g} through log end"
    )
    print(f"  Stonefish trigger: {stone_trigger:.3f}s")
    print(f"  Gazebo trigger: {gazebo_trigger:.3f}s")
    print("  Per-subplot aligned windows:")
    for spec in METRICS:
        letter = METRIC_LETTER[spec.col]
        pt, ws, post = _window_params(spec.col)
        print(f"    {letter.upper()} ({spec.col}): [{-pt:.1f}, {post:.1f}] s")

    # Use any windowed frame for column presence check (all have same columns)
    first_col = METRICS[0].col
    available_specs = [
        spec
        for spec in METRICS
        if spec.col in stone_windows[first_col].columns
        and spec.col in gazebo_windows[first_col].columns
    ]
    missing = [
        spec.col
        for spec in METRICS
        if spec.col not in stone_windows[first_col].columns
        or spec.col not in gazebo_windows[first_col].columns
    ]
    if missing:
        print(f"Warning: skipping missing metrics: {', '.join(missing)}")
    if not available_specs:
        raise ValueError("No requested metrics are present in both CSV files")

    ncols = 2
    nrows = math.ceil(len(available_specs) / ncols)
    fig, axes = plt.subplots(
        nrows,
        ncols,
        figsize=(7.16, 8.2),
        squeeze=False,
    )
    flat_axes = list(axes.ravel())

    print("Y-axis decisions:")
    for ax, spec in zip(flat_axes, available_specs):
        plot_metric(
            ax,
            spec,
            stone_windows[spec.col],
            gazebo_windows[spec.col],
            args.force_dual_axis,
            args.rpm_mean_window_s,
        )
        ax.axvline(
            0.0,
            color="#333333",
            linestyle=":",
            linewidth=0.75,
            alpha=0.8,
            zorder=0,
            label="_alignment_trigger",
        )
        ax.set_xlim(*xlim_map[spec.col])

    for ax in flat_axes[len(available_specs) :]:
        fig.delaxes(ax)

    for idx in range(len(available_specs)):
        flat_axes[idx].set_xlabel(r"Aligned time, $t-t_{\mathrm{exit}}$ (s)")

    legend_handles = [
        Line2D(
            [0],
            [0],
            color=STONEFISH_COLOR,
            linestyle="-",
            linewidth=1.4,
            label="Stonefish",
        ),
        Line2D(
            [0],
            [0],
            color=GAZEBO_COLOR,
            linestyle="--",
            linewidth=1.4,
            label="Gazebo",
        ),
        Line2D(
            [0],
            [0],
            color=GAZEBO_COLOR,
            linestyle="-",
            linewidth=0.8,
            alpha=0.22,
            label="Gazebo RPM raw",
        ),
        Line2D(
            [0],
            [0],
            color=GAZEBO_COLOR,
            linestyle="-",
            linewidth=1.4,
            label=f"Gazebo mean ({args.rpm_mean_window_s:g} s)",
        ),
    ]
    legend = fig.legend(
        handles=legend_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.01),
        ncol=4,
        borderaxespad=0.0,
        handlelength=2.8,
        columnspacing=1.2,
        handletextpad=0.55,
        frameon=True,
        fancybox=False,
        framealpha=1.0,
        facecolor="white",
        edgecolor="black",
    )
    legend.get_frame().set_linewidth(0.8)
    fig.suptitle(
        "Aligned vertical transition response: Stonefish vs. Gazebo",
        x=0.5,
        y=0.985,
        fontsize=9.5,
        fontweight="semibold",
    )
    fig.subplots_adjust(
        left=0.105,
        right=0.91,
        bottom=0.085,
        top=0.945,
        wspace=0.36,
        hspace=0.34,
    )

    args.output_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_base = args.output_dir / f"stonefish_vs_gazebo_aligned_{timestamp}"
    png_path = out_base.with_suffix(".png")
    fig.savefig(
        png_path,
        dpi=400,
        bbox_inches="tight",
        pad_inches=0.02,
    )
    plt.close(fig)

    trial_table = pd.DataFrame(
        [
            trial_metrics(
                stone_raw,
                "stonefish",
                stone_trigger,
                args.settling_position_tol_m,
                args.settling_velocity_tol_mps,
                args.settling_hold_s,
            ),
            trial_metrics(
                gazebo_raw,
                "gazebo",
                gazebo_trigger,
                args.settling_position_tol_m,
                args.settling_velocity_tol_mps,
                args.settling_hold_s,
            ),
        ]
    )
    pair_table = pd.DataFrame(
        [
            pairwise_metrics(
                stone_raw,
                gazebo_raw,
                stone_trigger,
                gazebo_trigger,
                args.metrics_pre_exit_s,
                args.metrics_post_exit_s,
                args.metrics_rate_hz,
            )
        ]
    )
    for _, row in trial_table.iterrows():
        if pd.isna(row["settling_time_s"]):
            warnings.warn(
                f"{row['source']} did not satisfy the configured settling criterion"
            )

    trial_csv = args.output_dir / "table1_z_axis_trial_metrics.csv"
    pair_csv = args.output_dir / "table2_z_axis_sim2sim_consistency.csv"
    trial_table.to_csv(trial_csv, index=False)
    pair_table.to_csv(pair_csv, index=False)
    plot_compact_table(
        trial_table,
        "TABLE 2. Z-axis cross-domain trial metrics",
        [
            "source",
            "tracking_rmse_m",
            "tracking_max_error_m",
            "transition_duration_s",
            "velocity_drop_mps",
            "peak_tilt_deg",
            "settling_time_s",
            "thrust_impulse_Ns",
        ],
        [
            "Source",
            "Track RMSE\n(m)",
            "Max error\n(m)",
            "Transition\n(s)",
            r"$\Delta v_z$" + "\n(m/s)",
            "Peak tilt\n(deg)",
            "Settling\n(s)",
            "Impulse\n(N s)",
        ],
        args.output_dir / "table1_z_axis_trial_metrics",
        widths=[1.05, 0.92, 0.92, 0.90, 0.84, 0.84, 0.84, 0.92],
        row_height=args.table_row_height,
    )
    plot_compact_table(
        pair_table,
        "TABLE 3. Event-aligned sim2sim consistency",
        [
            "comparison",
            "exit_time_error_s",
            "z_rmse_m",
            "z_nrmse",
            "z_max_error_m",
            "vz_rmse_mps",
            "z_pearson_r",
            "z_spearman_rho",
        ],
        [
            "Comparison",
            r"$\Delta t_{\rm exit}$" + "\n(s)",
            r"$z$ RMSE" + "\n(m)",
            r"$z$ NRMSE",
            r"$z$ max error" + "\n(m)",
            r"$v_z$ RMSE" + "\n(m/s)",
            r"$r_P(z)$",
            r"$\rho_S(z)$",
        ],
        args.output_dir / "table2_z_axis_sim2sim_consistency",
        widths=[1.22, 0.86, 0.78, 0.72, 0.88, 0.88, 0.70, 0.70],
        row_height=args.table_row_height,
    )

    print("Output:")
    print(f"  PNG: {png_path}")
    print(f"  Trial metrics: {trial_csv}")
    print(f"  Sim2sim metrics: {pair_csv}")
    print("  Metric tables: PDF + PNG")


if __name__ == "__main__":
    main()
