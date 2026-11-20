#!/usr/bin/env python3
"""Validate, normalize, plot, and tabulate Teleh4z Z-axis cross-domain logs."""

from __future__ import annotations

import argparse
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

os.environ.setdefault("MPLCONFIGDIR", str(Path("/tmp") / "matplotlib-stonefish"))

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_STONEFISH_CSV = (
    REPO_ROOT
    / "Tests/Teleh4zZAxisCrossDomainTest/csv/teleh4z_z_axis_cross_domain_20260707_114838.csv"
)
DEFAULT_GAZEBO_CSV = Path(
    "/home/clj/teleaqua-resources/experiments/zaxis/src/"
    "teleh4z_z_axis_cross_domain_px4_20260706_194544.csv"
)
DEFAULT_PROTOCOL = REPO_ROOT / "user/paper/protocols/z_axis_cross_domain_protocol.json"
DEFAULT_OUTPUT_DIR = REPO_ROOT / "user/paper/results/zaxis_cross_domain_20260706"

STYLE = {
    "stonefish": "#1f77b4",
    "gazebo": "#ff7f0e",
    "real": "#222222",
    "target": "#6f6f6f",
}
SOURCE_LABEL = {"stonefish": "Stonefish", "gazebo": "Gazebo", "real": "Real"}
EVENT_LABELS = {
    "start": "Start",
    "contact_surface": "Contact",
    "fully_submerged": "Submerged",
    "exit_surface": "Exit",
    "end": "End",
}
EVENT_ALIAS = {
    "": "",
    "start": "start",
    "contact_surface": "contact_surface",
    "surface_contact": "contact_surface",
    "touch_surface": "contact_surface",
    "fully_submerged": "fully_submerged",
    "submerged": "fully_submerged",
    "fully_emerged": "exit_surface",
    "fully_emergent": "exit_surface",
    "exit_surface": "exit_surface",
    "surface_exit": "exit_surface",
    "air_hover": "",
    "end": "end",
}
EVENT_KEEP = {
    "start": "first",
    "contact_surface": "first",
    "fully_submerged": "first",
    "exit_surface": "first",
    "end": "last",
}
NUMERIC_COLUMNS = [
    "time_s",
    "z_m",
    "z_ref_m",
    "vz_mps",
    "roll_rad",
    "pitch_rad",
    "yaw_rad",
    "m0",
    "m1",
    "m2",
    "m3",
    "az_mps2",
    "wx_radps",
    "wy_radps",
    "wz_radps",
    "thrust_N",
    "force_z_N",
    "depth_m",
    "submersion_ratio",
]


@dataclass
class SourceSpec:
    path: Path
    source: Optional[str] = None
    condition: Optional[str] = None
    trial_id: Optional[str] = None


def parse_source_spec(text: str) -> SourceSpec:
    parts = text.split(":")
    path = Path(parts[0]).expanduser()
    return SourceSpec(
        path=path,
        source=parts[1] if len(parts) > 1 and parts[1] else None,
        condition=parts[2] if len(parts) > 2 and parts[2] else None,
        trial_id=parts[3] if len(parts) > 3 and parts[3] else None,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--input",
        action="append",
        type=parse_source_spec,
        help=(
            "CSV path, optionally path:source:condition:trial_id. "
            "May be repeated. Defaults to the current Stonefish and Gazebo logs."
        ),
    )
    parser.add_argument("--protocol", type=Path, default=DEFAULT_PROTOCOL)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--resample-hz", type=float, default=50.0)
    parser.add_argument("--reference-source", default="stonefish")
    parser.add_argument(
        "--keep-time-duplicate",
        choices=["first", "last"],
        default="first",
        help="Which row to keep when one source/trial has repeated time stamps.",
    )
    return parser.parse_args()


def canonical_source(raw: object, override: Optional[str]) -> str:
    if override:
        return override
    value = str(raw or "").strip().lower()
    if value.startswith("stonefish"):
        return "stonefish"
    if value.startswith("gazebo"):
        return "gazebo"
    if value.startswith("real"):
        return "real"
    return value or "unknown"


def canonical_condition(raw: object, override: Optional[str]) -> str:
    if override:
        return override
    value = str(raw or "").strip()
    if value in {"", "stonefish_pid", "px4_offboard", "gazebo_px4"}:
        return "nominal"
    return value


def canonical_event_label(raw: object) -> str:
    value = str(raw or "").strip().lower()
    return EVENT_ALIAS.get(value, value)


def load_protocol(path: Path) -> Dict[str, object]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def read_csv(spec: SourceSpec) -> pd.DataFrame:
    df = pd.read_csv(spec.path, dtype=str, keep_default_na=False)
    df["__input_path"] = str(spec.path)
    for column in NUMERIC_COLUMNS:
        if column in df.columns:
            df[column] = pd.to_numeric(df[column], errors="coerce")
    df["source_raw"] = df.get("source", "")
    df["condition_raw"] = df.get("condition", "")
    df["source"] = df.get("source", "").map(lambda value: canonical_source(value, spec.source))
    df["condition"] = df.get("condition", "").map(lambda value: canonical_condition(value, spec.condition))
    if spec.trial_id is not None:
        df["trial_id"] = spec.trial_id
    if "trial_id" not in df.columns:
        df["trial_id"] = "0"
    df["trial_id"] = df["trial_id"].astype(str)
    for column in ["domain_state", "event_label", "command", "control_source", "notes"]:
        if column not in df.columns:
            df[column] = ""
        df[column] = df[column].astype(str).str.strip()
    df["event_label_raw"] = df["event_label"]
    df["event_label"] = df["event_label"].map(canonical_event_label)
    return df


def source_specs(args: argparse.Namespace) -> List[SourceSpec]:
    if args.input:
        return args.input
    return [
        SourceSpec(DEFAULT_STONEFISH_CSV, source="stonefish", condition="nominal", trial_id="0"),
        SourceSpec(DEFAULT_GAZEBO_CSV, source="gazebo", condition="nominal", trial_id="0"),
    ]


def validate_schema(df: pd.DataFrame, protocol: Dict[str, object]) -> Tuple[pd.DataFrame, List[str]]:
    required = list(protocol["canonical_csv_columns"])
    present = set(df.columns)
    rows: List[Dict[str, object]] = []
    warnings: List[str] = []
    for source, source_df in df.groupby("source", sort=False):
        input_paths = sorted(set(source_df["__input_path"]))
        missing = [column for column in required if column not in present]
        extra = [column for column in source_df.columns if column not in required and not column.startswith("__")]
        event_values = sorted(set(source_df["event_label"]) - {""})
        domain_values = sorted(set(source_df["domain_state"]) - {""})
        duplicate_times = int(
            source_df.duplicated(["source", "trial_id", "time_s"], keep=False).sum()
        )
        nonmonotonic = 0
        for _, trial in source_df.groupby("trial_id", sort=False):
            times = trial["time_s"].to_numpy()
            nonmonotonic += int(np.sum(np.diff(times) <= 0)) if len(times) > 1 else 0
        repeated_events = {
            event: int(count)
            for event, count in source_df["event_label"].value_counts().items()
            if event and count > 1
        }
        if missing:
            warnings.append(f"{source}: missing canonical columns: {', '.join(missing)}")
        invalid_domain = sorted(set(domain_values) - set(protocol["domain_state_values"]))
        invalid_events = sorted(set(event_values) - set(protocol["event_label_values"]))
        if invalid_domain:
            warnings.append(f"{source}: invalid domain_state values: {', '.join(invalid_domain)}")
        if invalid_events:
            warnings.append(f"{source}: invalid event_label values: {', '.join(invalid_events)}")
        if duplicate_times:
            warnings.append(f"{source}: {duplicate_times} rows share duplicate source/trial/time_s keys")
        if nonmonotonic:
            warnings.append(f"{source}: {nonmonotonic} non-increasing time steps before cleanup")
        rows.append(
            {
                "source": source,
                "input_paths": "; ".join(input_paths),
                "rows_raw": len(source_df),
                "missing_required_columns": ", ".join(missing),
                "extra_columns": ", ".join(extra),
                "time_min_s": source_df["time_s"].min(),
                "time_max_s": source_df["time_s"].max(),
                "duplicate_time_rows": duplicate_times,
                "non_increasing_time_steps": nonmonotonic,
                "domain_states": ", ".join(domain_values),
                "event_labels": ", ".join(event_values),
                "repeated_event_labels": json.dumps(repeated_events, ensure_ascii=False),
            }
        )
    return pd.DataFrame(rows), warnings


def normalize(df: pd.DataFrame, protocol: Dict[str, object], keep_duplicate: str) -> pd.DataFrame:
    columns = list(protocol["canonical_csv_columns"])
    command_map = protocol.get("legacy_command_map", {})
    clean = df.copy()
    clean = clean.dropna(subset=["time_s"])
    clean = clean.sort_values(["source", "trial_id", "time_s", "__input_path"]).reset_index(drop=True)
    clean = clean.drop_duplicates(["source", "trial_id", "time_s"], keep=keep_duplicate)
    clean["command"] = clean["command"].replace(command_map)
    clean["domain_state"] = clean["domain_state"].str.lower()
    clean["event_label"] = clean["event_label"].map(canonical_event_label)
    clean = collapse_repeated_events(clean)
    if "depth_m" not in clean.columns:
        clean["depth_m"] = np.nan
    clean.loc[clean["depth_m"].isna() & (clean["domain_state"] == "water"), "depth_m"] = clean["z_m"]
    for column in columns:
        if column not in clean.columns:
            clean[column] = np.nan if column in NUMERIC_COLUMNS else ""
    return clean[columns].sort_values(["source", "trial_id", "time_s"]).reset_index(drop=True)


def collapse_repeated_events(df: pd.DataFrame) -> pd.DataFrame:
    clean = df.copy()
    clean["event_label"] = clean["event_label"].fillna("").astype(str)
    for _, trial in clean.groupby(["source", "trial_id"], sort=False):
        for event, keep in EVENT_KEEP.items():
            idx = trial.index[trial["event_label"] == event].tolist()
            if len(idx) <= 1:
                continue
            keep_idx = idx[-1] if keep == "last" else idx[0]
            drop_idx = [i for i in idx if i != keep_idx]
            clean.loc[drop_idx, "event_label"] = ""
    return clean


def resample_trial(trial: pd.DataFrame, hz: float) -> pd.DataFrame:
    trial = trial.sort_values("time_s").drop_duplicates("time_s", keep="first")
    if hz <= 0 or len(trial) < 2:
        return trial.copy()
    start = math.ceil(float(trial["time_s"].min()) * hz) / hz
    end = math.floor(float(trial["time_s"].max()) * hz) / hz
    if end <= start:
        return trial.copy()
    times = np.round(np.arange(start, end + 0.5 / hz, 1.0 / hz), 9)
    out = pd.DataFrame({"time_s": times})
    numeric = [column for column in NUMERIC_COLUMNS if column in trial.columns and column != "time_s"]
    for column in numeric:
        valid = trial[["time_s", column]].dropna()
        if len(valid) >= 2:
            out[column] = np.interp(times, valid["time_s"], valid[column])
        else:
            out[column] = np.nan
    zoh = [c for c in trial.columns if c not in numeric and c != "time_s"]
    indexed = trial.set_index("time_s").sort_index()
    zoh_values = indexed[zoh].reindex(times, method="ffill").reset_index(drop=True)
    out = pd.concat([out, zoh_values], axis=1)
    out["event_label"] = ""
    event_rows = trial[trial["event_label"].astype(str) != ""]
    for _, event in event_rows.iterrows():
        idx = int(np.argmin(np.abs(times - float(event["time_s"]))))
        if abs(times[idx] - float(event["time_s"])) <= (0.5 / hz + 1e-9):
            out.loc[idx, "event_label"] = event["event_label"]
    for column in trial.columns:
        if column not in out.columns:
            out[column] = np.nan if column in NUMERIC_COLUMNS else ""
    return out[trial.columns]


def resample_all(df: pd.DataFrame, hz: float) -> pd.DataFrame:
    pieces = [resample_trial(trial, hz) for _, trial in df.groupby(["source", "trial_id"], sort=False)]
    return pd.concat(pieces, ignore_index=True) if pieces else df.copy()


def rmse(values: pd.Series) -> float:
    arr = values.dropna().to_numpy(dtype=float)
    return float(np.sqrt(np.mean(arr * arr))) if len(arr) else np.nan


def safe_integral(y: pd.Series, x: pd.Series) -> float:
    valid = pd.DataFrame({"x": x, "y": y}).dropna()
    if len(valid) < 2:
        return np.nan
    return float(np.trapezoid(np.abs(valid["y"]), valid["x"]))


def event_times(df: pd.DataFrame) -> pd.DataFrame:
    rows: List[Dict[str, object]] = []
    events = df[df["event_label"].astype(str) != ""]
    for keys, group in events.groupby(["source", "trial_id", "condition", "event_label"], sort=False):
        source, trial_id, condition, event = keys
        rows.append(
            {
                "source": source,
                "trial_id": trial_id,
                "condition": condition,
                "event_label": event,
                "time_s": float(group["time_s"].min()),
                "count_raw_or_resampled": int(len(group)),
            }
        )
    return pd.DataFrame(rows)


def metrics_table(
    df: pd.DataFrame,
    reference_source: str,
    event_df: Optional[pd.DataFrame] = None,
) -> Tuple[pd.DataFrame, pd.DataFrame]:
    event_source = event_df if event_df is not None else df
    rows: List[Dict[str, object]] = []
    for keys, trial in df.groupby(["source", "trial_id", "condition"], sort=False):
        source, trial_id, condition = keys
        error = trial["z_m"] - trial["z_ref_m"]
        z_ref_range = float(trial["z_ref_m"].max() - trial["z_ref_m"].min())
        if z_ref_range <= 1e-9:
            z_ref_range = max(abs(float(trial["z_ref_m"].mean())), 1.0)
        trial_events = set(
            event_source[
                (event_source["source"] == source)
                & (event_source["trial_id"].astype(str) == str(trial_id))
                & (event_source["condition"] == condition)
            ]["event_label"].astype(str)
        ) - {""}
        success = int(
            {"start", "contact_surface", "fully_submerged"}.issubset(
                trial_events
            )
        )
        rows.append(
            {
                "source": source,
                "trial_id": trial_id,
                "condition": condition,
                "duration_s": float(trial["time_s"].max() - trial["time_s"].min()),
                "samples": int(len(trial)),
                "z_rmse_m": rmse(error),
                "z_mae_m": float(np.nanmean(np.abs(error))),
                "z_nrmse": rmse(error) / z_ref_range,
                "z_max_abs_error_m": float(np.nanmax(np.abs(error))),
                "peak_abs_vz_mps": float(np.nanmax(np.abs(trial["vz_mps"]))),
                "peak_abs_roll_deg": float(np.nanmax(np.abs(np.rad2deg(trial["roll_rad"])))),
                "peak_abs_pitch_deg": float(np.nanmax(np.abs(np.rad2deg(trial["pitch_rad"])))),
                "thrust_impulse_Ns": safe_integral(trial["thrust_N"], trial["time_s"]),
                "force_z_impulse_Ns": safe_integral(trial["force_z_N"], trial["time_s"]),
                "success_contact_and_submerged": success,
            }
        )
    metrics = pd.DataFrame(rows)

    events = event_times(event_source)
    if not events.empty:
        ref = events[events["source"] == reference_source][["event_label", "time_s"]].rename(
            columns={"time_s": "reference_time_s"}
        )
        events = events.merge(ref, on="event_label", how="left")
        events["event_time_error_vs_reference_s"] = events["time_s"] - events["reference_time_s"]
    return metrics, events


def overlap_metrics(df: pd.DataFrame, reference_source: str) -> pd.DataFrame:
    sources = sorted(set(df["source"]))
    if reference_source not in sources or len(sources) < 2:
        return pd.DataFrame()
    ref = df[df["source"] == reference_source].sort_values("time_s")
    rows: List[Dict[str, object]] = []
    for source in sources:
        if source == reference_source:
            continue
        other = df[df["source"] == source].sort_values("time_s")
        start = max(float(ref["time_s"].min()), float(other["time_s"].min()))
        end = min(float(ref["time_s"].max()), float(other["time_s"].max()))
        if end <= start:
            continue
        times = np.linspace(start, end, int(max(2, round((end - start) * 50))) + 1)
        ref_z = np.interp(times, ref["time_s"], ref["z_m"])
        other_z = np.interp(times, other["time_s"], other["z_m"])
        diff = other_z - ref_z
        rows.append(
            {
                "source": source,
                "reference_source": reference_source,
                "overlap_start_s": start,
                "overlap_end_s": end,
                "overlap_duration_s": end - start,
                "z_gap_rmse_m": float(np.sqrt(np.mean(diff * diff))),
                "z_gap_mae_m": float(np.mean(np.abs(diff))),
                "z_gap_max_abs_m": float(np.max(np.abs(diff))),
                "pearson_z": float(np.corrcoef(ref_z, other_z)[0, 1])
                if np.std(ref_z) > 0 and np.std(other_z) > 0
                else np.nan,
            }
        )
    return pd.DataFrame(rows)


def configure_matplotlib() -> None:
    plt.rcParams.update(
        {
            "font.size": 9,
            "axes.labelsize": 9,
            "axes.titlesize": 10,
            "legend.fontsize": 8,
            "figure.dpi": 150,
            "savefig.dpi": 300,
            "axes.grid": True,
            "grid.alpha": 0.25,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )


def phase_regions(ax: plt.Axes, protocol: Dict[str, object], ymin: float, ymax: float) -> None:
    for phase in protocol.get("phases", []):
        start = float(phase["start_s"])
        end = float(phase["end_s"])
        if end < ax.get_xlim()[0] or start > ax.get_xlim()[1]:
            continue
        ax.axvspan(start, end, color="#000000", alpha=0.025, linewidth=0)
        mid = 0.5 * (start + end)
        ax.text(mid, ymax, str(phase["id"]).split("_")[0], ha="center", va="top", color="#555555", fontsize=7)


def plot_trajectory(df: pd.DataFrame, protocol: Dict[str, object], outdir: Path) -> None:
    configure_matplotlib()
    fig, ax = plt.subplots(figsize=(7.2, 3.2))
    for source, group in df.groupby("source", sort=False):
        color = STYLE.get(source, "#444444")
        label = SOURCE_LABEL.get(source, source)
        ax.plot(group["time_s"], group["z_m"], color=color, linewidth=1.4, label=label)
    ref_groups = df.groupby("source", sort=False)
    first = next(iter(ref_groups))[1]
    ax.plot(first["time_s"], first["z_ref_m"], color=STYLE["target"], linestyle="--", linewidth=1.0, label="Target")
    for _, event in event_times(df).iterrows():
        color = STYLE.get(event["source"], "#555555")
        ax.axvline(event["time_s"], color=color, linestyle=":", alpha=0.45, linewidth=0.9)
    ax.axhline(0.0, color="#222222", linewidth=0.8, alpha=0.35)
    ymin, ymax = ax.get_ylim()
    phase_regions(ax, protocol, ymin, ymax)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Z position (m, positive downward)")
    ax.set_title("Teleh4z Z-axis cross-domain replay")
    ax.legend(loc="best", frameon=True)
    fig.tight_layout()
    save_figure(fig, outdir / "fig_z_trajectory")


def plot_interface_zoom(df: pd.DataFrame, outdir: Path, event_name: str, window_s: float = 2.0) -> None:
    events = event_times(df)
    if events.empty or event_name not in set(events["event_label"]):
        return
    configure_matplotlib()
    fig, ax = plt.subplots(figsize=(5.8, 3.0))
    center = float(events.loc[events["event_label"] == event_name, "time_s"].median())
    start, end = center - window_s, center + window_s
    for source, group in df.groupby("source", sort=False):
        local = group[(group["time_s"] >= start) & (group["time_s"] <= end)]
        if local.empty:
            continue
        ax.plot(local["time_s"] - center, local["z_m"], color=STYLE.get(source), linewidth=1.4, label=SOURCE_LABEL.get(source, source))
    ax.axvline(0.0, color="#333333", linestyle=":", linewidth=1.0)
    ax.axhline(0.0, color="#222222", linewidth=0.8, alpha=0.35)
    ax.set_xlabel(f"Time from {EVENT_LABELS.get(event_name, event_name)} (s)")
    ax.set_ylabel("Z position (m)")
    ax.set_title(f"Interface zoom: {EVENT_LABELS.get(event_name, event_name)}")
    ax.legend(loc="best")
    fig.tight_layout()
    save_figure(fig, outdir / f"fig_zoom_{event_name}")


def plot_event_times(events: pd.DataFrame, outdir: Path) -> None:
    if events.empty:
        return
    configure_matplotlib()
    ordered_events = [event for event in EVENT_LABELS if event in set(events["event_label"])]
    x = np.arange(len(ordered_events))
    sources = list(dict.fromkeys(events["source"]))
    width = 0.8 / max(1, len(sources))
    fig, ax = plt.subplots(figsize=(6.4, 3.1))
    for i, source in enumerate(sources):
        values = []
        for event in ordered_events:
            row = events[(events["source"] == source) & (events["event_label"] == event)]
            values.append(float(row["time_s"].iloc[0]) if not row.empty else np.nan)
        ax.bar(x + (i - (len(sources) - 1) / 2) * width, values, width=width, color=STYLE.get(source), label=SOURCE_LABEL.get(source, source))
    ax.set_xticks(x)
    ax.set_xticklabels([EVENT_LABELS[event] for event in ordered_events])
    ax.set_ylabel("Event time (s)")
    ax.set_title("Detected event timing")
    ax.legend(loc="best")
    fig.tight_layout()
    save_figure(fig, outdir / "fig_event_times")


def plot_attitude_and_control(df: pd.DataFrame, outdir: Path) -> None:
    configure_matplotlib()
    fig, axes = plt.subplots(2, 1, figsize=(7.2, 4.3), sharex=True)
    for source, group in df.groupby("source", sort=False):
        color = STYLE.get(source)
        label = SOURCE_LABEL.get(source, source)
        axes[0].plot(group["time_s"], np.rad2deg(group["roll_rad"]), color=color, linestyle="-", linewidth=1.1, label=f"{label} roll")
        axes[0].plot(group["time_s"], np.rad2deg(group["pitch_rad"]), color=color, linestyle="--", linewidth=1.1, label=f"{label} pitch")
        # 推力子图按约定对所有数据源取反显示。
        thrust = -group["thrust_N"]
        axes[1].plot(group["time_s"], thrust, color=color, linewidth=1.1, label=label)
    axes[0].set_ylabel("Attitude (deg)")
    axes[1].set_ylabel("Thrust magnitude (N)")
    axes[1].set_xlabel("Time (s)")
    axes[0].set_title("Attitude and thrust response")
    axes[0].legend(loc="best", ncol=2)
    axes[1].legend(loc="best")
    fig.tight_layout()
    save_figure(fig, outdir / "fig_attitude_thrust")


def save_figure(fig: plt.Figure, stem: Path) -> None:
    stem.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(stem.with_suffix(".pdf"), bbox_inches="tight")
    fig.savefig(stem.with_suffix(".png"), bbox_inches="tight")
    plt.close(fig)


def write_tables(outdir: Path, tables: Dict[str, pd.DataFrame]) -> None:
    outdir.mkdir(parents=True, exist_ok=True)
    for name, table in tables.items():
        csv_path = outdir / f"{name}.csv"
        table.to_csv(csv_path, index=False)
        if not table.empty:
            (outdir / f"{name}.md").write_text(markdown_table(table), encoding="utf-8")
            (outdir / f"{name}.tex").write_text(latex_table(table), encoding="utf-8")


def format_cell(value: object) -> str:
    if pd.isna(value):
        return ""
    if isinstance(value, (float, np.floating)):
        return f"{float(value):.6g}"
    text = str(value).replace("\n", " ").replace("|", "\\|")
    return text


def markdown_table(table: pd.DataFrame) -> str:
    columns = [str(column) for column in table.columns]
    lines = [
        "| " + " | ".join(columns) + " |",
        "| " + " | ".join(["---"] * len(columns)) + " |",
    ]
    for _, row in table.iterrows():
        lines.append("| " + " | ".join(format_cell(row[column]) for column in table.columns) + " |")
    return "\n".join(lines) + "\n"


def latex_escape(text: str) -> str:
    replacements = {
        "\\": r"\textbackslash{}",
        "&": r"\&",
        "%": r"\%",
        "$": r"\$",
        "#": r"\#",
        "_": r"\_",
        "{": r"\{",
        "}": r"\}",
        "~": r"\textasciitilde{}",
        "^": r"\textasciicircum{}",
    }
    return "".join(replacements.get(char, char) for char in text)


def latex_cell(value: object) -> str:
    return latex_escape(format_cell(value))


def latex_table(table: pd.DataFrame) -> str:
    align = "l" * len(table.columns)
    lines = [
        rf"\begin{{tabular}}{{{align}}}",
        r"\toprule",
        " & ".join(latex_escape(str(column)) for column in table.columns) + r" \\",
        r"\midrule",
    ]
    for _, row in table.iterrows():
        lines.append(" & ".join(latex_cell(row[column]) for column in table.columns) + r" \\")
    lines.extend([r"\bottomrule", r"\end{tabular}", ""])
    return "\n".join(lines)


def summary_report(
    outdir: Path,
    schema: pd.DataFrame,
    warnings: Sequence[str],
    metrics: pd.DataFrame,
    events: pd.DataFrame,
    overlap: pd.DataFrame,
) -> None:
    lines = [
        "# Teleh4z Z-axis cross-domain data report",
        "",
        "## Format check",
        "",
        markdown_table(schema),
        "",
        "## Warnings",
        "",
    ]
    if warnings:
        lines.extend([f"- {warning}" for warning in warnings])
    else:
        lines.append("- No schema warnings.")
    lines.extend(["", "## Trial metrics", "", markdown_table(metrics)])
    if not events.empty:
        lines.extend(["", "## Event times", "", markdown_table(events)])
    if not overlap.empty:
        lines.extend(["", "## Overlap comparison", "", markdown_table(overlap)])
    lines.append("")
    (outdir / "README.md").write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    args = parse_args()
    protocol = load_protocol(args.protocol)
    specs = source_specs(args)
    raw = pd.concat([read_csv(spec) for spec in specs], ignore_index=True)
    schema, warnings = validate_schema(raw, protocol)
    normalized = normalize(raw, protocol, args.keep_time_duplicate)
    resampled = resample_all(normalized, args.resample_hz)
    metrics, events = metrics_table(resampled, args.reference_source, event_df=normalized)
    overlap = overlap_metrics(resampled, args.reference_source)

    outdir = args.output_dir
    data_dir = outdir / "data"
    table_dir = outdir / "tables"
    figure_dir = outdir / "figures"
    data_dir.mkdir(parents=True, exist_ok=True)
    normalized.to_csv(data_dir / "zaxis_normalized.csv", index=False)
    resampled.to_csv(data_dir / f"zaxis_resampled_{args.resample_hz:g}hz.csv", index=False)
    write_tables(
        table_dir,
        {
            "schema_check": schema,
            "metrics_by_trial": metrics,
            "event_times": events,
            "overlap_metrics": overlap,
        },
    )
    plot_trajectory(resampled, protocol, figure_dir)
    plot_interface_zoom(resampled, figure_dir, "contact_surface")
    plot_interface_zoom(resampled, figure_dir, "exit_surface")
    plot_event_times(events, figure_dir)
    plot_attitude_and_control(resampled, figure_dir)
    summary_report(outdir, schema, warnings, metrics, events, overlap)
    manifest = {
        "inputs": [str(spec.path) for spec in specs],
        "protocol": str(args.protocol),
        "output_dir": str(outdir),
        "resample_hz": args.resample_hz,
        "reference_source": args.reference_source,
        "warnings": list(warnings),
    }
    (outdir / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote report: {outdir / 'README.md'}")
    print(f"Wrote figures: {figure_dir}")
    print(f"Wrote tables: {table_dir}")
    if warnings:
        print("Warnings:")
        for warning in warnings:
            print(f"  - {warning}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
