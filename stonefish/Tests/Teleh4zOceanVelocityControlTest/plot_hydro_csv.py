#!/usr/bin/env python3
"""Visualize Teleh4z hydrodynamics debug CSV files."""

from __future__ import annotations

import argparse
import csv
import math
import os
import tempfile
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


TEST_DIR = Path(__file__).resolve().parent
DEFAULT_CSV_DIR = TEST_DIR / "csv"


def find_latest_csv() -> Path:
    files = sorted(DEFAULT_CSV_DIR.glob("teleh4z_hydro_wave04_limited_*.csv"))
    if not files:
        raise FileNotFoundError(f"No hydro CSV files found in {DEFAULT_CSV_DIR}")
    return files[-1]


def load_rows(path: Path) -> list[dict[str, float]]:
    lines = path.read_text(errors="replace").splitlines()
    headers = [line for line in lines if line.startswith("time,step")]
    if not headers:
        raise ValueError(f"No CSV header found in {path}")

    header = headers[0]
    data = [line for line in lines if line and not line.startswith("time,step")]
    rows: list[dict[str, float]] = []
    for raw in csv.DictReader([header] + data):
        row: dict[str, float] = {}
        for key, value in raw.items():
            if key is None:
                continue
            try:
                row[key] = float(value)
            except (TypeError, ValueError):
                row[key] = math.nan
        rows.append(row)
    return rows


def col(rows: list[dict[str, float]], name: str) -> list[float]:
    return [row.get(name, math.nan) for row in rows]


def mag3(rows: list[dict[str, float]], prefix: str) -> list[float]:
    return [
        math.sqrt(
            row.get(f"{prefix}x", 0.0) ** 2
            + row.get(f"{prefix}y", 0.0) ** 2
            + row.get(f"{prefix}z", 0.0) ** 2
        )
        for row in rows
    ]


def diff_abs(values: list[float]) -> list[float]:
    if not values:
        return []
    return [0.0] + [abs(values[i] - values[i - 1]) for i in range(1, len(values))]


def save(fig: plt.Figure, path: Path) -> None:
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def plot_overview(rows: list[dict[str, float]], out: Path) -> None:
    t = col(rows, "time")
    speed = mag3(rows, "v")
    omega = mag3(rows, "w")

    fig, axes = plt.subplots(4, 1, figsize=(13, 11), sharex=True)
    axes[0].plot(t, col(rows, "z"), label="z")
    axes[0].plot(t, col(rows, "surface_z_at_cg"), label="surface_z_at_cg", alpha=0.8)
    axes[0].plot(t, col(rows, "depth_at_cg"), label="depth_at_cg", alpha=0.8)
    axes[0].set_ylabel("m")
    axes[0].legend(loc="best")
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, col(rows, "body_fluid_position"), label="body_fluid_position")
    axes[1].plot(t, col(rows, "in_water"), label="in_water", alpha=0.8)
    axes[1].set_ylabel("state")
    axes[1].legend(loc="best")
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, speed, label="linear speed")
    axes[2].plot(t, omega, label="angular speed")
    axes[2].set_ylabel("m/s or rad/s")
    axes[2].legend(loc="best")
    axes[2].grid(True, alpha=0.3)

    axes[3].plot(t, col(rows, "roll"), label="roll")
    axes[3].plot(t, col(rows, "pitch"), label="pitch")
    axes[3].plot(t, col(rows, "yaw"), label="yaw")
    axes[3].set_ylabel("rad")
    axes[3].set_xlabel("time (s)")
    axes[3].legend(loc="best")
    axes[3].grid(True, alpha=0.3)
    save(fig, out / "overview.png")


def plot_forces(rows: list[dict[str, float]], out: Path) -> None:
    t = col(rows, "time")
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    for name, prefix in [
        ("hydro", "hydro_f"),
        ("buoy", "buoy_f"),
        ("form_drag", "form_drag_f"),
        ("skin_drag", "skin_drag_f"),
        ("applied", "applied_f"),
    ]:
        axes[0].plot(t, mag3(rows, prefix), label=f"|{name}|")
        axes[1].plot(t, col(rows, f"{prefix}z"), label=f"{name}_z")
    axes[0].set_ylabel("N")
    axes[1].set_ylabel("N")
    axes[1].set_xlabel("time (s)")
    for ax in axes:
        ax.legend(loc="best")
        ax.grid(True, alpha=0.3)
    save(fig, out / "forces.png")


def plot_torques(rows: list[dict[str, float]], out: Path) -> None:
    t = col(rows, "time")
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    for name, prefix in [
        ("hydro", "hydro_t"),
        ("buoy", "buoy_t"),
        ("form_drag", "form_drag_t"),
        ("skin_drag", "skin_drag_t"),
    ]:
        axes[0].plot(t, mag3(rows, prefix), label=f"|{name}|")
        axes[1].plot(t, col(rows, f"{prefix}x"), label=f"{name}_x")
        axes[1].plot(t, col(rows, f"{prefix}y"), label=f"{name}_y", alpha=0.75)
        axes[1].plot(t, col(rows, f"{prefix}z"), label=f"{name}_z", alpha=0.55)
    axes[0].set_ylabel("N m")
    axes[1].set_ylabel("N m")
    axes[1].set_xlabel("time (s)")
    for ax in axes:
        ax.legend(loc="best", ncol=2)
        ax.grid(True, alpha=0.3)
    save(fig, out / "torques.png")


def plot_submergence(rows: list[dict[str, float]], out: Path) -> None:
    t = col(rows, "time")
    volume = col(rows, "volume")
    vsub = col(rows, "submerged_volume")
    ratio = [
        (vsub[i] / volume[i]) if volume[i] and not math.isnan(volume[i]) else math.nan
        for i in range(len(rows))
    ]

    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    axes[0].plot(t, col(rows, "wetted_surface"), label="wetted_surface")
    axes[0].set_ylabel("m^2")
    axes[1].plot(t, vsub, label="submerged_volume")
    axes[1].plot(t, ratio, label="submerged_ratio")
    axes[1].set_ylabel("m^3 / ratio")
    axes[2].plot(t, diff_abs(vsub), label="abs d(submerged_volume)")
    axes[2].plot(t, diff_abs(col(rows, "wetted_surface")), label="abs d(wetted_surface)")
    axes[2].set_ylabel("per step")
    axes[2].set_xlabel("time (s)")
    for ax in axes:
        ax.legend(loc="best")
        ax.grid(True, alpha=0.3)
    save(fig, out / "submergence.png")


def jump_scores(rows: list[dict[str, float]]) -> list[tuple[float, int]]:
    vsub = col(rows, "submerged_volume")
    swet = col(rows, "wetted_surface")
    hydro_t = mag3(rows, "hydro_t")
    buoy_t = mag3(rows, "buoy_t")
    hydro_f = mag3(rows, "hydro_f")
    scores: list[tuple[float, int]] = []
    for i in range(1, len(rows)):
        score = (
            abs(vsub[i] - vsub[i - 1]) * 20000.0
            + abs(swet[i] - swet[i - 1]) * 100.0
            + abs(hydro_t[i] - hydro_t[i - 1]) * 5.0
            + abs(buoy_t[i] - buoy_t[i - 1]) * 5.0
            + abs(hydro_f[i] - hydro_f[i - 1]) * 0.1
        )
        scores.append((score, i))
    return scores


def plot_jumps(rows: list[dict[str, float]], out: Path) -> None:
    t = col(rows, "time")
    scores = [0.0 for _ in rows]
    for score, i in jump_scores(rows):
        scores[i] = score

    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    axes[0].plot(t, scores, label="jump_score")
    axes[0].set_ylabel("score")
    axes[1].plot(t, mag3(rows, "hydro_t"), label="|hydro_t|")
    axes[1].plot(t, mag3(rows, "buoy_t"), label="|buoy_t|")
    axes[1].set_ylabel("N m")
    axes[2].plot(t, col(rows, "submerged_volume"), label="submerged_volume")
    axes[2].plot(t, col(rows, "wetted_surface"), label="wetted_surface")
    axes[2].set_ylabel("m^3 / m^2")
    axes[2].set_xlabel("time (s)")
    for ax in axes:
        ax.legend(loc="best")
        ax.grid(True, alpha=0.3)
    save(fig, out / "jumps.png")


def write_summary(rows: list[dict[str, float]], csv_path: Path, out: Path) -> None:
    def max_line(label: str, values: list[float]) -> str:
        idx = max(range(len(values)), key=lambda i: values[i])
        row = rows[idx]
        return (
            f"{label}: max={values[idx]:.6g}, i={idx}, t={row.get('time', math.nan):.6f}, "
            f"z={row.get('z', math.nan):.6f}, depth={row.get('depth_at_cg', math.nan):.6f}, "
            f"bfp={row.get('body_fluid_position', math.nan):.0f}, "
            f"swet={row.get('wetted_surface', math.nan):.6g}, "
            f"vsub={row.get('submerged_volume', math.nan):.6g}"
        )

    speed = mag3(rows, "v")
    omega = mag3(rows, "w")
    hydro_f = mag3(rows, "hydro_f")
    hydro_t = mag3(rows, "hydro_t")
    buoy_f = mag3(rows, "buoy_f")
    buoy_t = mag3(rows, "buoy_t")
    form_f = mag3(rows, "form_drag_f")
    form_t = mag3(rows, "form_drag_t")
    skin_f = mag3(rows, "skin_drag_f")
    skin_t = mag3(rows, "skin_drag_t")

    lines = [
        f"csv: {csv_path}",
        f"rows: {len(rows)}",
        f"time_range: {rows[0].get('time', math.nan):.6f} -> {rows[-1].get('time', math.nan):.6f}",
        max_line("speed", speed),
        max_line("omega", omega),
        max_line("hydro_force", hydro_f),
        max_line("hydro_torque", hydro_t),
        max_line("buoy_force", buoy_f),
        max_line("buoy_torque", buoy_t),
        max_line("form_drag_force", form_f),
        max_line("form_drag_torque", form_t),
        max_line("skin_drag_force", skin_f),
        max_line("skin_drag_torque", skin_t),
        "",
        "top_jump_rows:",
    ]

    for score, i in sorted(jump_scores(rows), reverse=True)[:20]:
        a = rows[i - 1]
        b = rows[i]
        lines.append(
            "i={i}, t={ta:.6f}->{tb:.6f}, score={score:.3f}, "
            "z={za:.6f}->{zb:.6f}, depth={da:.6f}->{db:.6f}, "
            "bfp={bfpa:.0f}->{bfpb:.0f}, swet={swa:.6g}->{swb:.6g}, "
            "vsub={vsa:.6g}->{vsb:.6g}, |hydroF|={hfa:.3f}->{hfb:.3f}, "
            "|hydroT|={hta:.3f}->{htb:.3f}, |buoyT|={bta:.3f}->{btb:.3f}".format(
                i=i,
                ta=a.get("time", math.nan),
                tb=b.get("time", math.nan),
                score=score,
                za=a.get("z", math.nan),
                zb=b.get("z", math.nan),
                da=a.get("depth_at_cg", math.nan),
                db=b.get("depth_at_cg", math.nan),
                bfpa=a.get("body_fluid_position", math.nan),
                bfpb=b.get("body_fluid_position", math.nan),
                swa=a.get("wetted_surface", math.nan),
                swb=b.get("wetted_surface", math.nan),
                vsa=a.get("submerged_volume", math.nan),
                vsb=b.get("submerged_volume", math.nan),
                hfa=hydro_f[i - 1],
                hfb=hydro_f[i],
                hta=hydro_t[i - 1],
                htb=hydro_t[i],
                bta=buoy_t[i - 1],
                btb=buoy_t[i],
            )
        )

    summary = "\n".join(lines) + "\n"
    (out / "summary.txt").write_text(summary)
    print(summary)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=Path, help="CSV file to visualize")
    parser.add_argument("-o", "--output", type=Path, help="Output plot directory")
    args = parser.parse_args()

    csv_path = args.csv or find_latest_csv()
    csv_path = csv_path.expanduser().resolve()
    out = args.output or csv_path.with_suffix("").parent / f"{csv_path.stem}_plots"
    out.mkdir(parents=True, exist_ok=True)

    rows = load_rows(csv_path)
    if not rows:
        raise ValueError(f"No data rows found in {csv_path}")

    plot_overview(rows, out)
    plot_forces(rows, out)
    plot_torques(rows, out)
    plot_submergence(rows, out)
    plot_jumps(rows, out)
    write_summary(rows, csv_path, out)
    print(f"plots: {out}")


if __name__ == "__main__":
    main()
