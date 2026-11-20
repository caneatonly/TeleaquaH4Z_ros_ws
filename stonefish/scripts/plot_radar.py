# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python plot_radar.py

import os, csv, math
from collections import defaultdict
from datetime import datetime

LOG_DIR1 = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/EXP_20260316_143011"
LOG_DIR2 = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS"
SUMMARY_CSV = os.path.join(LOG_DIR2, "radar_summary.csv")

# 与 batch 脚本一致
WAVES = ["0.0","0.2","0.4","0.6","0.8","1.0","1.2"]
DIRS  = [
  "1.0,0.0,0.0",
  "0.7071,0.7071,0.0",
  "0.0,1.0,0.0",
  "-0.7071,0.7071,0.0",
  "-1.0,0.0,0.0",
  "-0.7071,-0.7071,0.0",
  "0.0,-1.0,0.0",
  "0.7071,-0.7071,0.0",
]
ANGLES = [0, 45, 90, 135, 180, 225, 270, 315]

# 目标位姿（与 C++ 中一致）
TARGET_X = 0.0
TARGET_Y = 0.0
TARGET_ALT = -1.0  # z1
# 判定阈值
TOL_XY = 0.3
TOL_Z  = 0.15
TOL_ANGLE = 0.3  # rad

WINDOW_SEC = 1.0  # 末尾统计时间窗

def tag_of(wave, angle):
    return f"a{angle}_w{wave}"

def load_csv(path):
    rows = []
    with open(path, newline="") as f:
        r = csv.DictReader(f)
        for row in r:
            rows.append(row)
    return rows

def is_success(rows):
    if not rows:
        return False
    # t_max
    t_max = float(rows[-1]["t"])
    t_min = t_max - WINDOW_SEC
    tail = [r for r in rows if float(r["t"]) >= t_min]
    if not tail:
        tail = rows[-max(1, len(rows)//5):]

    def mean(key):
        return sum(float(r[key]) for r in tail) / len(tail)

    x = mean("pos_x")
    y = mean("pos_y")
    z = mean("pos_z")
    roll = mean("roll")
    pitch = mean("pitch")

    # ok = (
    #     abs(x - TARGET_X) <= TOL_XY and
    #     abs(y - TARGET_Y) <= TOL_XY and
    #     abs(z - TARGET_ALT) <= TOL_Z and
    #     abs(roll) <= TOL_ANGLE and
    #     abs(pitch) <= TOL_ANGLE
    # )
    ok = abs(z - TARGET_ALT) <= TOL_Z
    return ok

def append_summary_csv(best):
    # best: {angle: max_wave}
    header = [f"{a}" for a in ANGLES]
    row = [f"{best[a]:.3f}" if best[a] is not None else "0.0" for a in ANGLES]

    need_header = (not os.path.exists(SUMMARY_CSV)) or (os.path.getsize(SUMMARY_CSV) == 0)
    with open(SUMMARY_CSV, "a", newline="") as f:
        w = csv.writer(f)
        if need_header:
            w.writerow(header)
        w.writerow(row)
    print(f"[OK] appended: {SUMMARY_CSV}")

def main():
    # 方向 -> 最大成功浪高
    best = {a: None for a in ANGLES}

    for i, d in enumerate(DIRS):
        angle = ANGLES[i]
        max_wave = None
        for w in WAVES:
            tag = tag_of(w, angle)
            csv_path = os.path.join(LOG_DIR1, f"robust_{tag}.csv")
            if not os.path.exists(csv_path):
                continue
            rows = load_csv(csv_path)
            if is_success(rows):
                max_wave = float(w) if max_wave is None else max(max_wave, float(w))
        best[angle] = 0.0 if max_wave is None else max_wave

    append_summary_csv(best)
    
    '''
    # 绘图（0~360°）
    import matplotlib.pyplot as plt
    import numpy as np

    labels = [f"{a}°" for a in ANGLES]
    values = [best[a] for a in ANGLES]
    angles = np.deg2rad(ANGLES)

    # 闭合曲线：在末尾追加首点（+2π）
    values_c = values + [values[0]]
    angles_c = np.concatenate([angles, [angles[0] + 2 * np.pi]])

    fig = plt.figure(figsize=(6,6))
    ax = plt.subplot(111, polar=True)
    ax.plot(angles_c, values_c, linewidth=2)
    ax.fill(angles_c, values_c, alpha=0.25)

    ax.set_thetagrids(np.degrees(angles), labels)
    ax.set_thetamin(0)
    ax.set_thetamax(360)
    ax.set_theta_zero_location("E")
    ax.set_theta_direction(1)

    ax.set_title("Max Wave Height per Current (m)", pad=20)
    max_r = max(float(w) for w in WAVES)
    ax.set_rlim(0, max_r)
    ax.set_rticks([float(w) for w in WAVES])

    out_png = os.path.join(LOG_DIR1, "radar.png")
    plt.savefig(out_png, dpi=200, bbox_inches="tight")
    print(f"[OK] saved: {out_png}")
    '''

if __name__ == "__main__":
    main()