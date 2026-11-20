#!/usr/bin/env python3
"""Closed-loop Teleh4z PID optimizer.

This script performs black-box optimization over the headless Teleh4z
simulation. It generates candidates, evaluates each candidate across multiple
scenarios, scores the CSV logs, keeps the best candidates, and refines the
search range around them.

The intent is to remove the slow loop of:
  AI proposes params -> run sim -> AI reads metrics -> AI proposes params.

Instead:
  script proposes params -> runs sim -> scores metrics -> refines params.
"""

import argparse
import csv
import json
import math
import os
import random
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path


BASE_PARAMS = {
    "alt_kp": 45.0,
    "alt_ki": 0.0,
    "alt_kd": 15.0,
    "hover": 9.0,
    "damping": 14.0,
    "damping_band": 0.30,
    "target_rate": 1.2,
    "roll_kp": 6.0,
    "roll_ki": 0.0,
    "roll_kd": 3.0,
    "pitch_kp": 6.0,
    "pitch_ki": 0.0,
    "pitch_kd": 3.0,
    "yaw_kp": 0.55,
    "yaw_ki": 0.0,
    "yaw_kd": 0.0,
    "yaw_rate_kp": 1.1,
    "yaw_rate_ki": 0.0,
    "yaw_rate_kd": 0.12,
    "pos_x_kp": 0.16,
    "pos_x_ki": 0.0,
    "pos_x_kd": 0.0,
    "pos_y_kp": 0.16,
    "pos_y_ki": 0.0,
    "pos_y_kd": 0.0,
    "xy_damping_x": 0.18,
    "xy_damping_y": 0.18,
    "xy_pos_assist_x": 0.04,
    "xy_pos_assist_y": 0.04,
    "xy_target_rate": 0.50,
    "yaw_target_rate": 0.35,
    "max_tilt_deg": 8.0,
    "max_attitude_cmd": 0.15,
    "attitude_deadband_deg": 0.10,
    "attitude_output_filter": 0.0,
    "max_yaw_rate": 0.35,
    "max_yaw_cmd": 0.03,
}


ENV_MAP = {
    "alt_kp": "SF_ALT_KP",
    "alt_ki": "SF_ALT_KI",
    "alt_kd": "SF_ALT_KD",
    "hover": "SF_HOVER_SETPOINT",
    "damping": "SF_VERTICAL_DAMPING",
    "damping_band": "SF_VERTICAL_DAMPING_BAND",
    "target_rate": "SF_ALTITUDE_TARGET_RATE",
    "roll_kp": "SF_ROLL_KP",
    "roll_ki": "SF_ROLL_KI",
    "roll_kd": "SF_ROLL_KD",
    "pitch_kp": "SF_PITCH_KP",
    "pitch_ki": "SF_PITCH_KI",
    "pitch_kd": "SF_PITCH_KD",
    "yaw_kp": "SF_YAW_KP",
    "yaw_ki": "SF_YAW_KI",
    "yaw_kd": "SF_YAW_KD",
    "yaw_rate_kp": "SF_YAW_RATE_KP",
    "yaw_rate_ki": "SF_YAW_RATE_KI",
    "yaw_rate_kd": "SF_YAW_RATE_KD",
    "pos_x_kp": "SF_POS_X_KP",
    "pos_x_ki": "SF_POS_X_KI",
    "pos_x_kd": "SF_POS_X_KD",
    "pos_y_kp": "SF_POS_Y_KP",
    "pos_y_ki": "SF_POS_Y_KI",
    "pos_y_kd": "SF_POS_Y_KD",
    "xy_damping_x": "SF_XY_VEL_DAMPING_X",
    "xy_damping_y": "SF_XY_VEL_DAMPING_Y",
    "xy_pos_assist_x": "SF_XY_POS_ASSIST_X",
    "xy_pos_assist_y": "SF_XY_POS_ASSIST_Y",
    "xy_target_rate": "SF_XY_TARGET_RATE",
    "yaw_target_rate": "SF_YAW_TARGET_RATE",
    "max_tilt_deg": "SF_MAX_TILT_DEG",
    "max_attitude_cmd": "SF_MAX_ATTITUDE_CMD",
    "attitude_deadband_deg": "SF_ATTITUDE_DEADBAND_DEG",
    "attitude_output_filter": "SF_ATTITUDE_OUTPUT_FILTER",
    "max_yaw_rate": "SF_MAX_YAW_RATE",
    "max_yaw_cmd": "SF_MAX_YAW_CMD",
}


PARAM_SPACES = {
    "xy": {
        "pos_x_kp": (0.08, 0.40),
        "pos_y_kp": (0.08, 0.40),
        "xy_damping_x": (0.10, 0.45),
        "xy_damping_y": (0.10, 0.45),
        "xy_target_rate": (0.30, 1.20),
        "max_tilt_deg": (6.0, 20.0),
        "max_attitude_cmd": (0.12, 0.35),
    },
    "yaw": {
        "yaw_kp": (0.35, 1.00),
        "yaw_rate_kp": (0.80, 1.80),
        "yaw_rate_kd": (0.05, 0.25),
        "yaw_target_rate": (0.25, 0.80),
        "max_yaw_rate": (0.25, 0.80),
        "max_yaw_cmd": (0.02, 0.08),
    },
    "altitude": {
        "alt_kp": (30.0, 70.0),
        "alt_kd": (8.0, 25.0),
        "damping": (8.0, 22.0),
        "damping_band": (0.15, 0.60),
        "target_rate": (0.60, 2.00),
    },
    "full": {
        "pos_x_kp": (0.08, 0.40),
        "pos_y_kp": (0.08, 0.40),
        "xy_damping_x": (0.10, 0.45),
        "xy_damping_y": (0.10, 0.45),
        "xy_target_rate": (0.30, 1.20),
        "max_tilt_deg": (6.0, 20.0),
        "max_attitude_cmd": (0.12, 0.35),
        "yaw_kp": (0.35, 0.90),
        "yaw_rate_kp": (0.80, 1.60),
        "yaw_rate_kd": (0.05, 0.22),
        "yaw_target_rate": (0.25, 0.70),
        "max_yaw_rate": (0.25, 0.70),
        "max_yaw_cmd": (0.02, 0.06),
    },
}


@dataclass(frozen=True)
class Scenario:
    name: str
    duration: float
    control_mode: str
    target_height: float = 0.5
    target_x: float = 0.0
    target_y: float = 0.0
    target_yaw_deg: float | None = None
    env: dict | None = None
    weight: float = 1.0


SCENARIO_SETS = {
    "xy": [
        Scenario("hover", 12.0, "FULL_POSITION", weight=0.8),
        Scenario("large_xy", 18.0, "FULL_POSITION", target_x=1.24, target_y=-0.36, weight=1.8),
        Scenario("large_xy_yaw90", 18.0, "FULL_POSITION", target_x=1.24, target_y=-0.36,
                 target_yaw_deg=90.0, weight=1.8),
        Scenario("reverse_xy", 18.0, "FULL_POSITION", target_x=-0.8, target_y=0.6, weight=1.2),
    ],
    "yaw": [
        Scenario("yaw90", 12.0, "ALT_ATTITUDE_XY_YAW", target_yaw_deg=90.0, weight=1.0),
        Scenario("yaw170", 12.0, "ALT_ATTITUDE_XY_YAW", target_yaw_deg=170.0, weight=1.0),
        Scenario("large_xy_yaw90", 18.0, "FULL_POSITION", target_x=1.24, target_y=-0.36,
                 target_yaw_deg=90.0, weight=1.4),
    ],
    "altitude": [
        Scenario("hover", 12.0, "FULL_POSITION", weight=1.0),
        Scenario("alt_up", 18.0, "FULL_POSITION", target_height=0.5,
                 env={"SF_TARGET_STEP_TIME": "6.0", "SF_TARGET_STEP_HEIGHT": "2.0"}, weight=1.2),
        Scenario("alt_down", 12.0, "FULL_POSITION", target_height=0.8,
                 env={"SF_TARGET_STEP_TIME": "6.0", "SF_TARGET_STEP_HEIGHT": "0.35"}, weight=1.2),
        Scenario("large_xy", 18.0, "FULL_POSITION", target_x=1.24, target_y=-0.36, weight=1.0),
    ],
    "full": [
        Scenario("hover", 12.0, "FULL_POSITION", weight=0.8),
        Scenario("large_xy", 18.0, "FULL_POSITION", target_x=1.24, target_y=-0.36, weight=1.6),
        Scenario("large_xy_yaw90", 18.0, "FULL_POSITION", target_x=1.24, target_y=-0.36,
                 target_yaw_deg=90.0, weight=1.6),
        Scenario("yaw90", 12.0, "ALT_ATTITUDE_XY_YAW", target_yaw_deg=90.0, weight=1.0),
        Scenario("alt_down", 12.0, "FULL_POSITION", target_height=0.8,
                 env={"SF_TARGET_STEP_TIME": "6.0", "SF_TARGET_STEP_HEIGHT": "0.35"}, weight=1.0),
    ],
}


def wrap_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def read_csv(path):
    with path.open(newline="") as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def rms(values):
    if not values:
        return 1e9
    return math.sqrt(sum(v * v for v in values) / len(values))


def percentile(values, q):
    if not values:
        return 1e9
    ordered = sorted(values)
    idx = int(round((len(ordered) - 1) * q))
    return ordered[clamp(idx, 0, len(ordered) - 1)]


def env_from_params(params, csv_path):
    env = os.environ.copy()
    env["SF_ALTITUDE_LOG"] = "1"
    env["SF_ALTITUDE_LOG_PATH"] = str(csv_path)
    for key, env_name in ENV_MAP.items():
        env[env_name] = str(params[key])
    return env


def command_for_scenario(executable, scenario):
    cmd = [
        str(executable),
        "--headless",
        "--duration",
        str(scenario.duration),
        "--target-height",
        str(scenario.target_height),
        "--target-x",
        str(scenario.target_x),
        "--target-y",
        str(scenario.target_y),
        "--control-mode",
        scenario.control_mode,
    ]
    if scenario.target_yaw_deg is not None:
        cmd.extend(["--target-yaw-deg", str(scenario.target_yaw_deg)])
    return cmd


def settling_time(active, xy_tolerance=0.15, height_tolerance=0.04):
    fallback = active[-1]["time"] - active[0]["time"]
    for i, row in enumerate(active):
        tail = active[i:]
        ok = True
        for r in tail:
            xy_err = math.hypot(r["target_x"] - r["x"], r["target_y"] - r["y"])
            h_err = abs(r["height"] - r["target_height"])
            if xy_err > xy_tolerance or h_err > height_tolerance:
                ok = False
                break
        if ok:
            return row["time"] - active[0]["time"]
    return fallback


def score_scenario(rows, scenario):
    if not rows:
        return {"score": 1e9, "failed": 1, "reason": "empty_csv"}

    active = [r for r in rows if r["time"] >= 3.0]
    if not active:
        return {"score": 1e9, "failed": 1, "reason": "no_active_rows"}

    last = active[-1]
    xy_errors = [math.hypot(r["target_x"] - r["x"], r["target_y"] - r["y"]) for r in active]
    height_errors = [abs(r["height"] - r["target_height"]) for r in active]
    yaw_errors = [abs(wrap_pi(r["target_yaw"] - r["yaw"])) for r in active]
    vxy = [math.hypot(r["vx"], r["vy"]) for r in active]
    roll_pitch = [math.hypot(r["roll"], r["pitch"]) for r in active]
    roll_pitch_out = [max(abs(r["roll_out"]), abs(r["pitch_out"])) for r in active]
    tilt = [r["tilt_angle"] for r in active]
    saturation = [r["saturation"] for r in active]

    final_xy = xy_errors[-1]
    final_height = height_errors[-1]
    final_yaw = abs(wrap_pi(last["target_yaw"] - last["yaw"]))
    max_height = max(height_errors)
    max_tilt = max(tilt)
    max_vxy = max(vxy)
    sat_mean = sum(saturation) / len(saturation)
    sat_p95 = percentile(saturation, 0.95)
    killed = max(r["killed"] for r in active)
    settle = settling_time(active)

    failed = False
    reason = "ok"
    if killed > 0:
        failed, reason = True, "killed"
    elif max_tilt > math.radians(25.0):
        failed, reason = True, "tilt"
    elif max_height > 0.60:
        failed, reason = True, "height"
    elif max(xy_errors) > 4.0:
        failed, reason = True, "xy_drift"
    elif sat_p95 > 0.50:
        failed, reason = True, "saturation"
    elif any(not math.isfinite(v) for v in xy_errors + height_errors + yaw_errors):
        failed, reason = True, "nan"

    is_hover = abs(scenario.target_x) < 1e-6 and abs(scenario.target_y) < 1e-6
    is_xy_move = abs(scenario.target_x) > 0.05 or abs(scenario.target_y) > 0.05
    is_yaw_move = scenario.target_yaw_deg is not None and abs(scenario.target_yaw_deg) > 1.0

    score = 0.0
    score += 14.0 * final_xy
    score += 3.0 * rms(xy_errors)
    score += 12.0 * final_height
    score += 3.0 * rms(height_errors)
    score += 1.5 * settle
    score += 6.0 * sat_mean
    score += 5.0 * rms(roll_pitch)
    score += 1.5 * math.degrees(max_tilt) / 10.0

    if is_yaw_move:
        score += 0.18 * math.degrees(final_yaw)
        score += 0.06 * math.degrees(rms(yaw_errors))

    if is_xy_move:
        # Reward useful speed, but avoid encouraging aggressive overspeed.
        desired_speed = 0.55
        if max_vxy < desired_speed:
            score += 8.0 * (desired_speed - max_vxy)
        elif max_vxy > 1.50:
            score += 4.0 * (max_vxy - 1.50)
    if is_hover:
        score += 8.0 * rms(vxy)
        score += 12.0 * final_xy

    # Penalize controllers that spend most of their time at attitude output
    # limits even if the body tilt stays small. This tends to feel twitchy.
    score += 2.0 * percentile(roll_pitch_out, 0.95)

    if failed:
        score += 1e6

    return {
        "score": score,
        "failed": 1 if failed else 0,
        "reason": reason,
        "final_xy": final_xy,
        "rms_xy": rms(xy_errors),
        "max_xy": max(xy_errors),
        "settle": settle,
        "final_height": final_height,
        "rms_height": rms(height_errors),
        "max_height": max_height,
        "final_yaw_deg": math.degrees(final_yaw),
        "rms_yaw_deg": math.degrees(rms(yaw_errors)),
        "max_vxy": max_vxy,
        "rms_vxy": rms(vxy),
        "max_tilt_deg": math.degrees(max_tilt),
        "rms_rp_deg": math.degrees(rms(roll_pitch)),
        "sat_mean": sat_mean,
        "sat_p95": sat_p95,
    }


def run_scenario(executable, output_dir, params, candidate_id, iteration, scenario, timeout):
    case_dir = output_dir / f"iter_{iteration:02d}" / f"cand_{candidate_id:04d}"
    case_dir.mkdir(parents=True, exist_ok=True)
    csv_path = case_dir / f"{scenario.name}.csv"
    stdout_path = case_dir / f"{scenario.name}.log"

    env = env_from_params(params, csv_path)
    if scenario.env:
        env.update(scenario.env)

    cmd = command_for_scenario(executable, scenario)
    try:
        with stdout_path.open("w") as log:
            completed = subprocess.run(
                cmd,
                cwd=Path.cwd(),
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                timeout=timeout,
                check=False,
            )
        if completed.returncode != 0:
            return {
                "scenario": scenario.name,
                "score": 1e9,
                "failed": 1,
                "reason": f"returncode_{completed.returncode}",
                "csv": str(csv_path),
                "log": str(stdout_path),
            }
        metrics = score_scenario(read_csv(csv_path), scenario)
        metrics.update({"scenario": scenario.name, "csv": str(csv_path), "log": str(stdout_path)})
        return metrics
    except subprocess.TimeoutExpired:
        return {
            "scenario": scenario.name,
            "score": 1e9,
            "failed": 1,
            "reason": "timeout",
            "csv": str(csv_path),
            "log": str(stdout_path),
        }
    except Exception as exc:  # noqa: BLE001 - report optimizer failures in summaries
        return {
            "scenario": scenario.name,
            "score": 1e9,
            "failed": 1,
            "reason": f"exception_{type(exc).__name__}",
            "csv": str(csv_path),
            "log": str(stdout_path),
        }


def evaluate_candidate(executable, output_dir, params, candidate_id, iteration, scenarios, timeout):
    scenario_results = []
    total = 0.0
    failed = 0
    for scenario in scenarios:
        result = run_scenario(executable, output_dir, params, candidate_id, iteration, scenario, timeout)
        scenario_results.append(result)
        total += scenario.weight * result["score"]
        failed += int(result["failed"])

    return {
        "candidate_id": candidate_id,
        "iteration": iteration,
        "score": total / sum(s.weight for s in scenarios),
        "failed_scenarios": failed,
        "params": dict(params),
        "scenarios": scenario_results,
    }


def random_params(bounds, rng):
    params = dict(BASE_PARAMS)
    for key, (lo, hi) in bounds.items():
        params[key] = rng.uniform(lo, hi)
    return params


def candidate_signature(params, bounds):
    return tuple(round(params[k], 6) for k in sorted(bounds))


def shrink_bounds(bounds, top_results, shrink_factor, min_width_factor=0.08):
    new_bounds = {}
    for key, (lo, hi) in bounds.items():
        values = [r["params"][key] for r in top_results]
        center = sum(values) / len(values)
        spread = max(values) - min(values)
        old_width = hi - lo
        width = max(spread * 1.5, old_width * shrink_factor, old_width * min_width_factor)
        new_lo = clamp(center - width / 2.0, lo, hi)
        new_hi = clamp(center + width / 2.0, lo, hi)
        if new_hi - new_lo < old_width * min_width_factor:
            mid = (new_hi + new_lo) / 2.0
            half = old_width * min_width_factor / 2.0
            new_lo = clamp(mid - half, lo, hi)
            new_hi = clamp(mid + half, lo, hi)
        new_bounds[key] = (new_lo, new_hi)
    return new_bounds


def write_iteration_summary(output_dir, iteration, results):
    path = output_dir / f"iteration_{iteration:02d}_summary.csv"
    fieldnames = ["rank", "candidate_id", "score", "failed_scenarios"]
    param_keys = sorted(results[0]["params"]) if results else []
    scenario_keys = []
    for result in results[:1]:
        for scenario in result["scenarios"]:
            prefix = scenario["scenario"]
            scenario_keys.extend([
                f"{prefix}_score",
                f"{prefix}_failed",
                f"{prefix}_final_xy",
                f"{prefix}_settle",
                f"{prefix}_max_vxy",
                f"{prefix}_max_tilt_deg",
                f"{prefix}_final_yaw_deg",
            ])
    fieldnames.extend(param_keys)
    fieldnames.extend(scenario_keys)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for rank, result in enumerate(results, start=1):
            row = {
                "rank": rank,
                "candidate_id": result["candidate_id"],
                "score": result["score"],
                "failed_scenarios": result["failed_scenarios"],
            }
            row.update(result["params"])
            for scenario in result["scenarios"]:
                prefix = scenario["scenario"]
                row[f"{prefix}_score"] = scenario.get("score", "")
                row[f"{prefix}_failed"] = scenario.get("failed", "")
                row[f"{prefix}_final_xy"] = scenario.get("final_xy", "")
                row[f"{prefix}_settle"] = scenario.get("settle", "")
                row[f"{prefix}_max_vxy"] = scenario.get("max_vxy", "")
                row[f"{prefix}_max_tilt_deg"] = scenario.get("max_tilt_deg", "")
                row[f"{prefix}_final_yaw_deg"] = scenario.get("final_yaw_deg", "")
            writer.writerow(row)
    return path


def print_result(label, result, keys):
    params = " ".join(f"{k}={result['params'][k]:.4g}" for k in keys)
    print(
        f"{label} score={result['score']:.4f} failed={result['failed_scenarios']} "
        f"id={result['candidate_id']} {params}"
    )
    for scenario in result["scenarios"]:
        print(
            "  "
            f"{scenario['scenario']}: score={scenario['score']:.3f} "
            f"fail={scenario['failed']} reason={scenario['reason']} "
            f"xy={scenario.get('final_xy', 0):.3f} "
            f"settle={scenario.get('settle', 0):.2f}s "
            f"vxy={scenario.get('max_vxy', 0):.3f} "
            f"tilt={scenario.get('max_tilt_deg', 0):.2f}deg "
            f"yaw={scenario.get('final_yaw_deg', 0):.2f}deg"
        )


def load_seed_params(path):
    if not path:
        return None
    data = json.loads(Path(path).read_text())
    if "params" in data:
        data = data["params"]
    params = dict(BASE_PARAMS)
    params.update({k: float(v) for k, v in data.items() if k in params})
    return params


def main():
    parser = argparse.ArgumentParser(description="Closed-loop Teleh4z PID optimizer")
    parser.add_argument("--profile", choices=sorted(PARAM_SPACES), default="xy")
    parser.add_argument("--scenario-set", choices=sorted(SCENARIO_SETS), default=None)
    parser.add_argument("--scenario", action="append", default=None,
                        help="Run only matching scenario name; can be passed multiple times")
    parser.add_argument("--max-scenarios", type=int, default=None,
                        help="Limit scenarios after filtering, useful for smoke tests")
    parser.add_argument("--executable", default="build/Tests/Teleh4zGroundTest")
    parser.add_argument("--output-dir", default="/tmp/teleh4z_pid_opt")
    parser.add_argument("--iterations", type=int, default=4)
    parser.add_argument("--samples", type=int, default=18, help="Random candidates per iteration")
    parser.add_argument("--top-k", type=int, default=5)
    parser.add_argument("--elite-keep", type=int, default=3)
    parser.add_argument("--jobs", type=int, default=1, help="Parallel candidate evaluations")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--timeout", type=float, default=45.0)
    parser.add_argument("--shrink", type=float, default=0.55)
    parser.add_argument("--seed-params-json", default=None)
    parser.add_argument("--no-baseline", action="store_true")
    parser.add_argument("--clean", action="store_true")
    args = parser.parse_args()

    executable = Path(args.executable)
    if not executable.exists():
        print(f"Executable not found: {executable}", file=sys.stderr)
        return 2

    output_dir = Path(args.output_dir)
    if args.clean and output_dir.exists():
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    rng = random.Random(args.seed)
    base_bounds = PARAM_SPACES[args.profile]
    bounds = dict(base_bounds)
    scenarios = list(SCENARIO_SETS[args.scenario_set or args.profile])
    if args.scenario:
        wanted = set(args.scenario)
        scenarios = [scenario for scenario in scenarios if scenario.name in wanted]
        if not scenarios:
            known = sorted({scenario.name for values in SCENARIO_SETS.values() for scenario in values})
            print(f"No matching scenario. Requested={sorted(wanted)} known={known}", file=sys.stderr)
            return 2
    if args.max_scenarios is not None:
        scenarios = scenarios[: max(1, args.max_scenarios)]
    keys = sorted(bounds)
    seen = set()
    all_results = []
    elites = []

    seed_params = load_seed_params(args.seed_params_json)
    if seed_params:
        elites.append(seed_params)

    metadata = {
        "profile": args.profile,
        "scenario_set": args.scenario_set or args.profile,
        "iterations": args.iterations,
        "samples": args.samples,
        "top_k": args.top_k,
        "seed": args.seed,
        "base_bounds": base_bounds,
        "scenario_filter": args.scenario,
        "max_scenarios": args.max_scenarios,
        "scenarios": [scenario.__dict__ for scenario in scenarios],
    }
    (output_dir / "metadata.json").write_text(json.dumps(metadata, indent=2, sort_keys=True))

    next_candidate_id = 0
    for iteration in range(args.iterations):
        candidates = []

        if iteration == 0 and not args.no_baseline:
            candidates.append(dict(BASE_PARAMS))

        for elite in elites[: args.elite_keep]:
            candidates.append(dict(elite))

        while len(candidates) < args.samples:
            params = random_params(bounds, rng)
            sig = candidate_signature(params, base_bounds)
            if sig in seen:
                continue
            seen.add(sig)
            candidates.append(params)

        print(f"\nITERATION {iteration} bounds={bounds}")
        print(f"Evaluating {len(candidates)} candidates across {len(scenarios)} scenarios")

        iter_results = []
        if args.jobs <= 1:
            for params in candidates:
                result = evaluate_candidate(
                    executable, output_dir, params, next_candidate_id, iteration, scenarios, args.timeout
                )
                next_candidate_id += 1
                iter_results.append(result)
                print_result("DONE", result, keys)
        else:
            with ThreadPoolExecutor(max_workers=args.jobs) as executor:
                future_map = {}
                for params in candidates:
                    cid = next_candidate_id
                    next_candidate_id += 1
                    future = executor.submit(
                        evaluate_candidate, executable, output_dir, params, cid, iteration, scenarios, args.timeout
                    )
                    future_map[future] = cid
                for future in as_completed(future_map):
                    result = future.result()
                    iter_results.append(result)
                    print_result("DONE", result, keys)

        iter_results.sort(key=lambda r: r["score"])
        all_results.extend(iter_results)
        all_results.sort(key=lambda r: r["score"])

        summary_path = write_iteration_summary(output_dir, iteration, iter_results)
        best = iter_results[0]
        print(f"\nITERATION {iteration} BEST summary={summary_path}")
        print_result("BEST", best, keys)

        top = [r for r in iter_results if r["failed_scenarios"] == 0][: args.top_k]
        if not top:
            top = iter_results[: args.top_k]
        elites = [r["params"] for r in top[: args.elite_keep]]
        bounds = shrink_bounds(bounds, top, args.shrink)

        (output_dir / "best_so_far.json").write_text(json.dumps(all_results[0], indent=2, sort_keys=True))

    final_top = all_results[: max(args.top_k, 10)]
    (output_dir / "top_results.json").write_text(json.dumps(final_top, indent=2, sort_keys=True))
    write_iteration_summary(output_dir, 99, final_top)

    print("\nFINAL BEST")
    print_result("BEST", all_results[0], keys)
    print(f"\nWrote: {output_dir / 'best_so_far.json'}")
    print(f"Wrote: {output_dir / 'top_results.json'}")


if __name__ == "__main__":
    raise SystemExit(main())
