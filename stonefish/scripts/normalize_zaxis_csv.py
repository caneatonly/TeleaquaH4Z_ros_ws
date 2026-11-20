#!/usr/bin/env python3
"""Normalize Teleh4z Z-axis cross-domain CSV logs.

The script intentionally uses only the Python standard library so it can run
in the Stonefish and Gazebo workspaces without extra package setup.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROTOCOL = REPO_ROOT / "user/paper/protocols/z_axis_cross_domain_protocol.json"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path, help="Raw Stonefish/Gazebo CSV file")
    parser.add_argument("--output", required=True, type=Path, help="Normalized CSV output path")
    parser.add_argument("--protocol", default=DEFAULT_PROTOCOL, type=Path, help="Protocol JSON path")
    parser.add_argument("--source", choices=["stonefish", "gazebo", "real"], help="Override canonical source")
    parser.add_argument("--condition", help="Override condition, e.g. nominal")
    parser.add_argument("--trial-id", help="Override trial_id")
    parser.add_argument(
        "--keep-duplicate-events",
        action="store_true",
        help="Keep repeated event labels within the same trial instead of clearing duplicates",
    )
    parser.add_argument(
        "--resample-hz",
        type=float,
        default=0.0,
        help="Optional uniform resampling rate. Disabled by default for schema-only normalization.",
    )
    return parser.parse_args()


def load_protocol(path: Path) -> Dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def clean_float(value: object) -> str:
    if value is None:
        return ""
    text = str(value).strip()
    if not text:
        return ""
    try:
        number = float(text)
    except ValueError:
        return text
    if math.isnan(number) or math.isinf(number):
        return ""
    return f"{number:.9g}"


def canonical_source(raw: str, override: Optional[str]) -> str:
    if override:
        return override
    value = (raw or "").strip().lower()
    if value.startswith("stonefish"):
        return "stonefish"
    if value.startswith("gazebo"):
        return "gazebo"
    if value.startswith("real"):
        return "real"
    return value


def canonical_condition(raw: str, override: Optional[str]) -> str:
    if override:
        return override
    value = (raw or "").strip()
    if value in {"", "px4_offboard", "gazebo_px4"}:
        return "nominal"
    return value


def canonical_command(raw: str, command_map: Dict[str, str]) -> str:
    value = (raw or "").strip()
    return command_map.get(value, value)


def read_rows(path: Path) -> List[Dict[str, str]]:
    with path.open("r", newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def to_float(row: Dict[str, str], key: str) -> Optional[float]:
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return None


def normalize_rows(rows: Iterable[Dict[str, str]], protocol: Dict, args: argparse.Namespace) -> Tuple[List[Dict[str, str]], Dict]:
    columns = protocol["canonical_csv_columns"]
    command_map = protocol.get("legacy_command_map", {})
    normalized: List[Dict[str, str]] = []
    seen_events = set()
    dropped_nonmonotonic = 0
    last_time_by_trial: Dict[str, float] = {}

    for raw in rows:
        trial_id = str(args.trial_id if args.trial_id is not None else raw.get("trial_id", "")).strip() or "0"
        time_s = to_float(raw, "time_s")
        if time_s is None:
            dropped_nonmonotonic += 1
            continue
        last_time = last_time_by_trial.get(trial_id)
        if last_time is not None and time_s <= last_time:
            dropped_nonmonotonic += 1
            continue
        last_time_by_trial[trial_id] = time_s

        out = {name: "" for name in columns}
        for name in columns:
            if name in raw:
                out[name] = clean_float(raw.get(name))

        out["time_s"] = f"{time_s:.9g}"
        out["source"] = canonical_source(raw.get("source", ""), args.source)
        out["trial_id"] = trial_id
        out["condition"] = canonical_condition(raw.get("condition", ""), args.condition)
        out["command"] = canonical_command(raw.get("command", ""), command_map)
        out["domain_state"] = (raw.get("domain_state", "") or "").strip().lower()

        event = (raw.get("event_label", "") or "").strip()
        if event and not args.keep_duplicate_events:
            event_key = (trial_id, event)
            if event_key in seen_events:
                event = ""
            else:
                seen_events.add(event_key)
        out["event_label"] = event

        if not out.get("depth_m") and out.get("z_m") and out["domain_state"] == "water":
            out["depth_m"] = out["z_m"]

        notes = (raw.get("notes", "") or "").strip()
        raw_source = (raw.get("source", "") or "").strip()
        raw_condition = (raw.get("condition", "") or "").strip()
        additions = []
        if raw_source and raw_source != out["source"]:
            additions.append(f"raw_source={raw_source}")
        if raw_condition and raw_condition != out["condition"]:
            additions.append(f"raw_condition={raw_condition}")
        if additions:
            notes = "; ".join([notes] + additions) if notes else "; ".join(additions)
        out["notes"] = notes

        normalized.append(out)

    manifest = {
        "input_rows": len(list(rows)) if not isinstance(rows, list) else len(rows),
        "output_rows": len(normalized),
        "dropped_nonmonotonic_or_invalid_time": dropped_nonmonotonic,
        "resample_hz": args.resample_hz or None,
    }
    return normalized, manifest


def zoh_value(rows: List[Dict[str, str]], idx: int, key: str) -> str:
    while idx >= 0:
        value = rows[idx].get(key, "")
        if value != "":
            return value
        idx -= 1
    return ""


def resample_rows(rows: List[Dict[str, str]], hz: float, columns: List[str]) -> List[Dict[str, str]]:
    if hz <= 0 or len(rows) < 2:
        return rows
    numeric_linear = {
        "z_m", "z_ref_m", "vz_mps", "roll_rad", "pitch_rad", "yaw_rad",
        "az_mps2", "wx_radps", "wy_radps", "wz_radps", "thrust_N",
        "force_z_N", "depth_m", "submersion_ratio", "m0", "m1", "m2", "m3",
    }
    zoh_columns = {"source", "trial_id", "condition", "command", "domain_state", "control_source", "notes"}
    by_trial: Dict[str, List[Dict[str, str]]] = {}
    for row in rows:
        by_trial.setdefault(row["trial_id"], []).append(row)

    output: List[Dict[str, str]] = []
    dt = 1.0 / hz
    for trial_rows in by_trial.values():
        times = [float(row["time_s"]) for row in trial_rows]
        start, end = times[0], times[-1]
        i = 0
        t = start
        event_by_time = {row["time_s"]: row.get("event_label", "") for row in trial_rows if row.get("event_label")}
        while t <= end + 1e-9:
            while i + 1 < len(trial_rows) and float(trial_rows[i + 1]["time_s"]) < t:
                i += 1
            row = {name: "" for name in columns}
            row["time_s"] = f"{t:.9g}"
            left = trial_rows[i]
            right = trial_rows[min(i + 1, len(trial_rows) - 1)]
            t0 = float(left["time_s"])
            t1 = float(right["time_s"])
            alpha = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
            for key in columns:
                if key == "time_s":
                    continue
                if key in numeric_linear:
                    v0 = to_float(left, key)
                    v1 = to_float(right, key)
                    if v0 is not None and v1 is not None:
                        row[key] = f"{(v0 + alpha * (v1 - v0)):.9g}"
                elif key in zoh_columns:
                    row[key] = zoh_value(trial_rows, i, key)
            exact_key = f"{t:.9g}"
            row["event_label"] = event_by_time.get(exact_key, "")
            output.append(row)
            t += dt
    return output


def write_csv(path: Path, columns: List[str], rows: List[Dict[str, str]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    args = parse_args()
    protocol = load_protocol(args.protocol)
    raw_rows = read_rows(args.input)
    normalized, manifest = normalize_rows(raw_rows, protocol, args)
    if args.resample_hz:
        normalized = resample_rows(normalized, args.resample_hz, protocol["canonical_csv_columns"])
        manifest["output_rows_after_resample"] = len(normalized)

    write_csv(args.output, protocol["canonical_csv_columns"], normalized)

    manifest.update({
        "protocol_id": protocol["protocol_id"],
        "input": str(args.input),
        "output": str(args.output),
        "source_override": args.source,
        "condition_override": args.condition,
        "trial_id_override": args.trial_id,
    })
    manifest_path = args.output.with_suffix(args.output.suffix + ".manifest.json")
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote {args.output} ({len(normalized)} rows)")
    print(f"Wrote {manifest_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
