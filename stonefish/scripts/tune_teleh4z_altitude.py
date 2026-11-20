#!/usr/bin/env python3
"""Run staged headless Teleh4z flight-control tests and score responses."""

import argparse
import csv
import itertools
import math
import os
import subprocess
from pathlib import Path


MODE_NAMES = {
    "altitude": "ALT_ATTITUDE_XY_YAW",
    "attitude": "ALT_ATTITUDE",
    "yawrate": "ALT_ATTITUDE_YAWRATE",
    "xy_damping": "ALT_ATTITUDE_XY_DAMPING",
    "yaw_heading": "ALT_ATTITUDE_XY_YAW",
    "xy_position": "FULL_POSITION",
    "full": "FULL_POSITION",
    "sport": "FULL_POSITION",
}


BASE_PARAMS = {
    "alt_kp": 45.0,
    "alt_ki": 0.0,
    "alt_kd": 15.0,
    "hover": 9.0,
    "damping": 14.0,
    "damping_band": 0.30,
    "target_rate": 0.8,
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
    "des_attitude_filter": 0.0,
    "roll_d_limit": -1.0,
    "pitch_d_limit": -1.0,
    "attitude_d_source": "ERROR",
    "mix_roll_gain": 10.0,
    "mix_pitch_gain": 10.0,
    "mix_yaw_gain": 20.0,
    "max_yaw_rate": 0.35,
    "max_yaw_cmd": 0.03,
    "yaw_tilt_guard_start_deg": 0.0,
    "yaw_tilt_guard_end_deg": 0.0,
}


def read_series(path):
    with open(path, newline="") as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def rms(values):
    if not values:
        return 1e9
    return math.sqrt(sum(v * v for v in values) / len(values))


def settling_time(active, target_height, start_time, settle_band=0.03):
    fallback = active[-1]["time"] - start_time
    for row in active:
        tail = [r for r in active if r["time"] >= row["time"]]
        if tail and max(abs(r["height"] - target_height) for r in tail) <= settle_band:
            return row["time"] - start_time
    return fallback


def score_response(rows, target_height, stage, start_time=3.0):
    active = [r for r in rows if r["time"] >= start_time]
    if not active:
        return {"score": 1e9, "failed": 1.0}

    height_errors = [r["height"] - target_height for r in active]
    xy_errors = [math.hypot(r.get("target_x", 0.0) - r.get("x", 0.0),
                            r.get("target_y", 0.0) - r.get("y", 0.0)) for r in active]
    xy_speed = [math.hypot(r.get("vx", 0.0), r.get("vy", 0.0)) for r in active]
    roll_pitch = [math.hypot(r.get("roll", 0.0), r.get("pitch", 0.0)) for r in active]
    yaw_rate = [abs(r.get("wz", 0.0)) for r in active]
    saturation = sum(r.get("saturation", 0.0) for r in active) / len(active)
    killed = max(r.get("killed", 0.0) for r in active)
    tilt_max = max(r.get("tilt_angle", 0.0) for r in active)
    final_xy_error = xy_errors[-1]
    max_xy_speed = max(xy_speed)

    overshoot = max(0.0, max(r["height"] for r in active) - target_height)
    steady_window = active[-max(1, min(len(active), 200)):]
    steady_height = sum(abs(r["height"] - target_height) for r in steady_window) / len(steady_window)
    mean_abs_height = sum(abs(e) for e in height_errors) / len(height_errors)
    settle = settling_time(active, target_height, start_time)
    xy_drift = max(math.hypot(r.get("x", 0.0), r.get("y", 0.0)) for r in active)

    failed = (
        killed > 0.0
        or tilt_max > math.radians(30.0)
        or max(abs(e) for e in height_errors) > 1.0
        or xy_drift > 3.0
        or any(not math.isfinite(r["height"]) for r in active)
    )

    score = (
        6.0 * overshoot
        + 1.8 * settle
        + 8.0 * steady_height
        + 1.2 * mean_abs_height
        + 8.0 * rms(roll_pitch)
        + 2.0 * rms(yaw_rate)
        + 4.0 * saturation
    )

    if stage in ("xy_damping", "xy_position", "full"):
        score += 5.0 * rms(xy_speed) + 4.0 * rms(xy_errors)
    if stage == "sport":
        # Sport mode should still be stable and accurate, but should not be
        # optimized into a sluggish hover controller.
        desired_speed = 0.90
        speed_penalty = max(0.0, desired_speed - max_xy_speed)
        overspeed_penalty = max(0.0, max_xy_speed - 1.80)
        score += 8.0 * final_xy_error + 3.0 * rms(xy_errors)
        score += 3.0 * speed_penalty + 5.0 * overspeed_penalty
        score += 0.8 * math.degrees(tilt_max) / 10.0
    if stage in ("attitude", "yawrate"):
        score += 10.0 * rms(roll_pitch)
    if failed:
        score += 1e6

    return {
        "score": score,
        "failed": 1.0 if failed else 0.0,
        "overshoot": overshoot,
        "settling_time": settle,
        "steady_error": steady_height,
        "mean_abs_error": mean_abs_height,
        "roll_pitch_rms": rms(roll_pitch),
        "yaw_rate_rms": rms(yaw_rate),
        "xy_speed_rms": rms(xy_speed),
        "xy_speed_max": max_xy_speed,
        "xy_error_rms": rms(xy_errors),
        "xy_error_final": final_xy_error,
        "xy_drift": xy_drift,
        "saturation": saturation,
        "tilt_max_deg": math.degrees(tilt_max),
    }


def env_from_params(params):
    return {
        "SF_ALTITUDE_LOG": "1",
        "SF_ALT_KP": str(params["alt_kp"]),
        "SF_ALT_KI": str(params["alt_ki"]),
        "SF_ALT_KD": str(params["alt_kd"]),
        "SF_HOVER_SETPOINT": str(params["hover"]),
        "SF_VERTICAL_DAMPING": str(params["damping"]),
        "SF_VERTICAL_DAMPING_BAND": str(params["damping_band"]),
        "SF_ALTITUDE_TARGET_RATE": str(params["target_rate"]),
        "SF_ROLL_KP": str(params["roll_kp"]),
        "SF_ROLL_KI": str(params["roll_ki"]),
        "SF_ROLL_KD": str(params["roll_kd"]),
        "SF_PITCH_KP": str(params["pitch_kp"]),
        "SF_PITCH_KI": str(params["pitch_ki"]),
        "SF_PITCH_KD": str(params["pitch_kd"]),
        "SF_YAW_KP": str(params["yaw_kp"]),
        "SF_YAW_KI": str(params["yaw_ki"]),
        "SF_YAW_KD": str(params["yaw_kd"]),
        "SF_YAW_RATE_KP": str(params["yaw_rate_kp"]),
        "SF_YAW_RATE_KI": str(params["yaw_rate_ki"]),
        "SF_YAW_RATE_KD": str(params["yaw_rate_kd"]),
        "SF_POS_X_KP": str(params["pos_x_kp"]),
        "SF_POS_X_KI": str(params["pos_x_ki"]),
        "SF_POS_X_KD": str(params["pos_x_kd"]),
        "SF_POS_Y_KP": str(params["pos_y_kp"]),
        "SF_POS_Y_KI": str(params["pos_y_ki"]),
        "SF_POS_Y_KD": str(params["pos_y_kd"]),
        "SF_XY_VEL_DAMPING_X": str(params["xy_damping_x"]),
        "SF_XY_VEL_DAMPING_Y": str(params["xy_damping_y"]),
        "SF_XY_POS_ASSIST_X": str(params["xy_pos_assist_x"]),
        "SF_XY_POS_ASSIST_Y": str(params["xy_pos_assist_y"]),
        "SF_XY_TARGET_RATE": str(params["xy_target_rate"]),
        "SF_YAW_TARGET_RATE": str(params["yaw_target_rate"]),
        "SF_MAX_TILT_DEG": str(params["max_tilt_deg"]),
        "SF_MAX_ATTITUDE_CMD": str(params["max_attitude_cmd"]),
        "SF_ATTITUDE_DEADBAND_DEG": str(params["attitude_deadband_deg"]),
        "SF_ATTITUDE_OUTPUT_FILTER": str(params["attitude_output_filter"]),
        "SF_DES_ATTITUDE_FILTER": str(params["des_attitude_filter"]),
        "SF_ROLL_D_LIMIT": str(params["roll_d_limit"]),
        "SF_PITCH_D_LIMIT": str(params["pitch_d_limit"]),
        "SF_ATTITUDE_D_SOURCE": str(params["attitude_d_source"]),
        "SF_MIX_ROLL_GAIN": str(params["mix_roll_gain"]),
        "SF_MIX_PITCH_GAIN": str(params["mix_pitch_gain"]),
        "SF_MIX_YAW_GAIN": str(params["mix_yaw_gain"]),
        "SF_MAX_YAW_RATE": str(params["max_yaw_rate"]),
        "SF_MAX_YAW_CMD": str(params["max_yaw_cmd"]),
        "SF_YAW_TILT_GUARD_START_DEG": str(params["yaw_tilt_guard_start_deg"]),
        "SF_YAW_TILT_GUARD_END_DEG": str(params["yaw_tilt_guard_end_deg"]),
    }


def run_case(executable, output_dir, target_height, duration, stage, params, index):
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / f"case_{index:03d}.csv"

    env = os.environ.copy()
    env.update(env_from_params(params))
    env["SF_ALTITUDE_LOG_PATH"] = str(csv_path)

    if stage == "xy_position":
        env.update({"SF_TARGET_XY_STEP_TIME": "5.5", "SF_TARGET_STEP_X": "0.2", "SF_TARGET_STEP_Y": "0.0"})
    if stage == "full":
        env.update({"SF_TARGET_XY_STEP_TIME": "5.5", "SF_TARGET_STEP_X": "0.2", "SF_TARGET_STEP_Y": "0.0",
                    "SF_TARGET_YAW_STEP_TIME": "6.0", "SF_TARGET_STEP_YAW_DEG": "15.0"})
    if stage == "sport":
        env.update({"SF_TARGET_XY_STEP_TIME": "5.0", "SF_TARGET_STEP_X": "1.24", "SF_TARGET_STEP_Y": "-0.36",
                    "SF_TARGET_YAW_STEP_TIME": "6.0", "SF_TARGET_STEP_YAW_DEG": "90.0"})

    cmd = [
        str(executable),
        "--headless",
        "--duration",
        str(duration),
        "--target-height",
        str(target_height),
        "--control-mode",
        MODE_NAMES[stage],
    ]
    subprocess.run(cmd, cwd=Path.cwd(), env=env, check=True, stdout=subprocess.DEVNULL)
    metrics = score_response(read_series(csv_path), target_height, stage)
    return {**params, **metrics, "csv": str(csv_path), "stage": stage}


def print_result(result):
    print(
        "score={score:.4f} stage={stage} fail={failed:.0f} "
        "alt=({alt_kp:.2f},{alt_ki:.2f},{alt_kd:.2f}) "
        "rp=({roll_kp:.2f},{roll_kd:.2f}) pp=({pitch_kp:.2f},{pitch_kd:.2f}) "
        "yr=({yaw_rate_kp:.2f},{yaw_rate_kd:.2f}) xyD=({xy_damping_x:.2f},{xy_damping_y:.2f}) "
        "pos=({pos_x_kp:.2f},{pos_x_kd:.2f},{pos_y_kp:.2f},{pos_y_kd:.2f}) "
        "mix=({mix_roll_gain:.1f},{mix_pitch_gain:.1f},{mix_yaw_gain:.1f}) "
        "desF={des_attitude_filter:.2f} dLim=({roll_d_limit:.2f},{pitch_d_limit:.2f}) dSrc={attitude_d_source} "
        "overshoot={overshoot:.4f} settle={settling_time:.3f}s steady={steady_error:.4f} "
        "rp_rms={roll_pitch_rms:.4f} wz_rms={yaw_rate_rms:.4f} "
        "xy_v={xy_speed_rms:.4f}/{xy_speed_max:.4f} xy_e={xy_error_rms:.4f}/{xy_error_final:.4f} "
        "tilt={tilt_max_deg:.2f} sat={saturation:.3f} csv={csv}".format(**result)
    )


def grid_for_stage(stage):
    if stage == "altitude":
        return {
            "alt_kp": [35.0, 45.0, 55.0],
            "alt_kd": [12.0, 15.0, 18.0],
            "damping": [10.0, 14.0],
            "target_rate": [0.8, 1.2],
        }
    if stage == "attitude":
        return {
            "roll_kp": [6.0, 10.0, 14.0],
            "roll_kd": [3.0, 5.0, 7.0],
            "pitch_kp": [6.0, 10.0, 14.0],
            "pitch_kd": [3.0, 5.0, 7.0],
        }
    if stage == "yawrate":
        return {
            "yaw_rate_kp": [0.6, 1.0, 1.5],
            "yaw_rate_kd": [0.0, 0.1, 0.3],
            "max_yaw_cmd": [0.02, 0.03, 0.05],
        }
    if stage == "xy_damping":
        return {
            "xy_damping_x": [0.10, 0.18, 0.28],
            "xy_damping_y": [0.10, 0.18, 0.28],
            "xy_pos_assist_x": [0.02, 0.04, 0.06],
            "xy_pos_assist_y": [0.02, 0.04, 0.06],
            "max_tilt_deg": [8.0, 10.0],
        }
    if stage == "yaw_heading":
        return {
            "yaw_kp": [0.4, 0.55, 0.7],
            "yaw_rate_kp": [0.9, 1.1, 1.3],
            "yaw_rate_kd": [0.08, 0.12, 0.18],
            "yaw_target_rate": [0.25, 0.35, 0.45],
            "max_yaw_rate": [0.25, 0.35, 0.45],
            "max_yaw_cmd": [0.02, 0.03, 0.04],
        }
    if stage in ("xy_position", "full"):
        return {
            "pos_x_kp": [0.12, 0.16, 0.20],
            "pos_x_kd": [0.0],
            "pos_y_kp": [0.12, 0.16, 0.20],
            "pos_y_kd": [0.0],
            "xy_target_rate": [0.35, 0.50, 0.65],
            "max_tilt_deg": [6.0, 8.0, 10.0],
        }
    if stage == "sport":
        return {}
    return {}


def make_candidates(stage):
    if stage == "sport":
        profiles = [
            {
                "pos_x_kp": 0.24, "pos_y_kp": 0.24,
                "xy_damping_x": 0.22, "xy_damping_y": 0.22,
                "xy_target_rate": 1.00, "max_tilt_deg": 16.0,
                "max_attitude_cmd": 0.08,
                "yaw_kp": 0.70, "yaw_rate_kp": 1.30, "yaw_rate_kd": 0.14,
                "yaw_target_rate": 0.60, "max_yaw_rate": 0.60, "max_yaw_cmd": 0.05,
            },
            {
                "pos_x_kp": 0.30, "pos_y_kp": 0.30,
                "xy_damping_x": 0.22, "xy_damping_y": 0.22,
                "xy_target_rate": 1.20, "max_tilt_deg": 18.0,
                "max_attitude_cmd": 0.10,
                "yaw_kp": 0.75, "yaw_rate_kp": 1.45, "yaw_rate_kd": 0.14,
                "yaw_target_rate": 0.70, "max_yaw_rate": 0.70, "max_yaw_cmd": 0.055,
            },
            {
                "pos_x_kp": 0.30, "pos_y_kp": 0.30,
                "xy_damping_x": 0.22, "xy_damping_y": 0.22,
                "xy_target_rate": 1.40, "max_tilt_deg": 18.0,
                "max_attitude_cmd": 0.12,
                "yaw_kp": 0.75, "yaw_rate_kp": 1.45, "yaw_rate_kd": 0.14,
                "yaw_target_rate": 0.75, "max_yaw_rate": 0.75, "max_yaw_cmd": 0.06,
            },
            {
                "pos_x_kp": 0.30, "pos_y_kp": 0.30,
                "xy_damping_x": 0.26, "xy_damping_y": 0.26,
                "xy_target_rate": 1.40, "max_tilt_deg": 18.0,
                "max_attitude_cmd": 0.15,
                "yaw_kp": 0.75, "yaw_rate_kp": 1.45, "yaw_rate_kd": 0.14,
                "yaw_target_rate": 0.75, "max_yaw_rate": 0.75, "max_yaw_cmd": 0.06,
            },
            {
                "pos_x_kp": 0.36, "pos_y_kp": 0.36,
                "xy_damping_x": 0.26, "xy_damping_y": 0.26,
                "xy_target_rate": 1.60, "max_tilt_deg": 20.0,
                "max_attitude_cmd": 0.12,
                "yaw_kp": 0.80, "yaw_rate_kp": 1.55, "yaw_rate_kd": 0.16,
                "yaw_target_rate": 0.80, "max_yaw_rate": 0.80, "max_yaw_cmd": 0.065,
            },
            {
                "pos_x_kp": 0.36, "pos_y_kp": 0.36,
                "xy_damping_x": 0.30, "xy_damping_y": 0.30,
                "xy_target_rate": 1.40, "max_tilt_deg": 18.0,
                "max_attitude_cmd": 0.15,
                "yaw_kp": 0.80, "yaw_rate_kp": 1.55, "yaw_rate_kd": 0.16,
                "yaw_target_rate": 0.75, "max_yaw_rate": 0.75, "max_yaw_cmd": 0.06,
            },
            {
                "pos_x_kp": 0.40, "pos_y_kp": 0.40,
                "xy_damping_x": 0.34, "xy_damping_y": 0.34,
                "xy_target_rate": 1.60, "max_tilt_deg": 20.0,
                "max_attitude_cmd": 0.15,
                "yaw_kp": 0.85, "yaw_rate_kp": 1.60, "yaw_rate_kd": 0.18,
                "yaw_target_rate": 0.85, "max_yaw_rate": 0.85, "max_yaw_cmd": 0.07,
            },
            {
                "pos_x_kp": 0.24, "pos_y_kp": 0.24,
                "xy_damping_x": 0.30, "xy_damping_y": 0.30,
                "xy_target_rate": 1.20, "max_tilt_deg": 16.0,
                "max_attitude_cmd": 0.12,
                "mix_roll_gain": 6.0, "mix_pitch_gain": 6.0, "mix_yaw_gain": 14.0,
                "des_attitude_filter": 0.25,
                "attitude_d_source": "GYRO",
                "yaw_kp": 0.75, "yaw_rate_kp": 1.45, "yaw_rate_kd": 0.14,
                "yaw_target_rate": 0.75, "max_yaw_rate": 0.75, "max_yaw_cmd": 0.06,
            },
            {
                "pos_x_kp": 0.30, "pos_y_kp": 0.30,
                "xy_damping_x": 0.22, "xy_damping_y": 0.22,
                "xy_target_rate": 1.40, "max_tilt_deg": 18.0,
                "max_attitude_cmd": 0.14,
                "mix_roll_gain": 5.0, "mix_pitch_gain": 5.0, "mix_yaw_gain": 12.0,
                "des_attitude_filter": 0.25,
                "attitude_d_source": "GYRO",
                "yaw_kp": 0.75, "yaw_rate_kp": 1.45, "yaw_rate_kd": 0.14,
                "yaw_target_rate": 0.75, "max_yaw_rate": 0.75, "max_yaw_cmd": 0.06,
                "yaw_tilt_guard_start_deg": 8.0, "yaw_tilt_guard_end_deg": 18.0,
            },
            {
                "pos_x_kp": 0.30, "pos_y_kp": 0.30,
                "xy_damping_x": 0.26, "xy_damping_y": 0.26,
                "xy_target_rate": 1.40, "max_tilt_deg": 18.0,
                "max_attitude_cmd": 0.16,
                "mix_roll_gain": 4.0, "mix_pitch_gain": 4.0, "mix_yaw_gain": 10.0,
                "des_attitude_filter": 0.25,
                "attitude_d_source": "GYRO",
                "yaw_kp": 0.75, "yaw_rate_kp": 1.45, "yaw_rate_kd": 0.14,
                "yaw_target_rate": 0.75, "max_yaw_rate": 0.75, "max_yaw_cmd": 0.06,
                "yaw_tilt_guard_start_deg": 8.0, "yaw_tilt_guard_end_deg": 18.0,
            },
        ]
        candidates = []
        for profile in profiles:
            params = dict(BASE_PARAMS)
            params.update(profile)
            candidates.append(params)
        return candidates

    grid = grid_for_stage(stage)
    if not grid:
        return [dict(BASE_PARAMS)]
    keys = list(grid.keys())
    candidates = []
    for values in itertools.product(*(grid[k] for k in keys)):
        params = dict(BASE_PARAMS)
        params.update(dict(zip(keys, values)))
        candidates.append(params)
    return candidates


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--executable", default="build/Tests/Teleh4zGroundTest")
    parser.add_argument("--output-dir", default="/tmp/teleh4z_flight_tune")
    parser.add_argument("--target-height", type=float, default=0.5)
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--limit", type=int, default=0, help="maximum number of candidates to run; 0 means all")
    parser.add_argument(
        "--mode",
        choices=["baseline", "tune", "altitude", "attitude", "yawrate", "xy_damping", "yaw_heading", "xy_position", "full", "sport"],
        default="baseline",
    )
    args = parser.parse_args()

    executable = Path(args.executable)
    output_dir = Path(args.output_dir)

    stage = "altitude" if args.mode in ("baseline", "tune") else args.mode
    if args.mode == "baseline":
        result = run_case(executable, output_dir, args.target_height, args.duration, stage, dict(BASE_PARAMS), 0)
        print_result(result)
        return

    results = []
    candidates = make_candidates(stage)
    if args.limit > 0:
        candidates = candidates[:args.limit]

    for i, params in enumerate(candidates):
        result = run_case(executable, output_dir, args.target_height, args.duration, stage, params, i)
        results.append(result)
        print_result(result)

    results.sort(key=lambda r: r["score"])
    print("\nBEST")
    print_result(results[0])


if __name__ == "__main__":
    main()
