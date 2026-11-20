# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python exp_csv.py

import os
import csv
import glob
import math

BASE_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/baseline/fluid_only"
SUMMARY_DIR = os.path.join(BASE_DIR, "summary")

VELOCITIES = ["0.0", "1.0", "2.0", "3.0", "4.0", "5.0", "6.0", "7.0", "8.0", "9.0", "10.0", "11.0", "12.0"]
ANGLES = ["0", "45", "90", "135", "180", "225", "270", "315"]

TARGET_ALT = -1.0
TARGET_X = 0.0
TARGET_Y = 0.0
TARGET_ROLL = 0.0
TARGET_PITCH = 0.0
TARGET_YAW = 0.0
TOL_Z = 0.000001
TOL_XY = 0.000015
TOL_ATT = 0.000001
WINDOW_SEC = 0.05

def load_csv(path):
    rows = []
    with open(path, newline="") as f:
        r = csv.DictReader(f)
        for row in r:
            rows.append(row)
    return rows

def check_crossing_success(rows):
    if not rows:
        return 0
    
    # 过滤掉无法转换为浮点数的无效行（例如重复表头）
    valid_rows = []
    for r in rows:
        try:
            float(r["t"])
            valid_rows.append(r)
        except (ValueError, TypeError, KeyError):
            continue
            
    if not valid_rows:
        return 0

    # 统计结尾时间窗
    t_max = float(valid_rows[-1]["t"])
    t_min = t_max - WINDOW_SEC
    tail = [r for r in valid_rows if float(r["t"]) >= t_min]
    if not tail:
        tail = valid_rows[-max(1, len(valid_rows)//5):]

    # 计算末尾平均位置
    try:
        z_mean = sum(float(r["pos_z"]) for r in tail) / len(tail)
        x_mean = sum(float(r["pos_x"]) for r in tail) / len(tail)
        y_mean = sum(float(r["pos_y"]) for r in tail) / len(tail)
        roll_mean = sum(float(r["roll"]) for r in tail) / len(tail)
        pitch_mean = sum(float(r["pitch"]) for r in tail) / len(tail)
        yaw_mean = sum(float(r["yaw"]) for r in tail) / len(tail)
    except (ValueError, KeyError):
        return 0

    # 1. 计算各项误差
    z_error = abs(z_mean - TARGET_ALT)
    xy_error = math.hypot(x_mean - TARGET_X, y_mean - TARGET_Y)
    att_error = math.sqrt((roll_mean - TARGET_ROLL)**2 + 
                          (pitch_mean - TARGET_PITCH)**2 + 
                          (yaw_mean - TARGET_YAW)**2)

    # # 异常保护：检测物理发散（推力爆炸导致直接飞天或深潜）
    # if z_error > 20.0 or xy_error > 50.0:
    #     return 0.0

    # 2. 核心指标评价 (Z轴)
    # 假设 TARGET_ALT 为负数(天空)。如果 z_mean 偏离过大或者甚至大于 0 (代表未出水面)，极低分
    if (TARGET_ALT < 0 and z_mean > 0) or (TARGET_ALT > 0 and z_mean < 0):
        # 根本没有跨越水面，认定为失败，给极其微小的分数防止变异
        score_z = 0.000
    else:
        # 成功跨越水面，基于误差进行指数衰减，容差范围内几乎为 1.0
        # 当 z_error 为 0 时得分为 1.0，过大时衰减
        score_z = math.exp(- (z_error ** 2) / 2.0)

    # 3. 辅助指标评价 (XY位置与姿态)
    # 利用指数衰减函数，容差范围内平缓，超出容差后快速下降
    score_xy = math.exp(- (xy_error ** 2) / (2.0 * TOL_XY))
    score_att = math.exp(- (att_error ** 2) / (2.0 * TOL_ATT))  # 选取一个姿态容差做基准

    # 4. 权重得分合成
    # 如果高度严重不达标（如未能出水），则总分直接被 score_z 压垮为0
    # 若出水成功，基础分能拿到 0.6 以上，剩下的由 XY 和姿态“锦上添花”
    weight_z = 0.70
    weight_xy = 0.20
    weight_att = 0.10
    
    total_score = (score_z * weight_z) + (score_xy * weight_xy) + (score_att * weight_att)
    
    # 惩罚项：如果完全无法起飞(score_z极低)，直接归零，避免姿态误判为满分
    if score_z < 0.1:
        return 0.000

    # 限制在 [0.0, 1.0] 范围内并截取两位小数
    return round(max(0.0, min(1.0, total_score)), 3)

def process_exp_dir(exp_path):
    exp_name = os.path.basename(exp_path)
    out_csv = os.path.join(SUMMARY_DIR, f"{exp_name}_summary.csv")
    
    # 准备写入数据
    with open(out_csv, "w", newline="") as f:
        writer = csv.writer(f)
        
        # 写入表头 (首列为空白或者说明，后续是各角度)
        header = ["Velocity"] + ANGLES
        writer.writerow(header)
        
        # 遍历每一行(洋流速度)
        for v in VELOCITIES:
            row_data = [v]
            # 遍历每一列(角度)
            for a in ANGLES:
                csv_filename = f"robust_a{a}_v{v}.csv"
                csv_path = os.path.join(exp_path, csv_filename)
                
                if os.path.exists(csv_path):
                    rows = load_csv(csv_path)
                    success = check_crossing_success(rows)
                else:
                    success = 0
                
                row_data.append(str(success))
            
            writer.writerow(row_data)
            
    print(f"[OK] 生成汇总文件: {out_csv}")

def main():
    if not os.path.exists(SUMMARY_DIR):
        os.makedirs(SUMMARY_DIR)
        
    # 查找所有格式为 EXP_年月日_时分秒 的文件夹
    search_pattern = os.path.join(BASE_DIR, "EXP_*")
    exp_dirs = glob.glob(search_pattern)
    
    # 过滤确认是文件夹（排除可能为文件的误匹配）
    exp_dirs = [d for d in exp_dirs if os.path.isdir(d)]
    
    if not exp_dirs:
        print(f"未在 {BASE_DIR} 中找到任何 EXP_ 文件夹。")
        return
        
    for exp_dir in exp_dirs:
        process_exp_dir(exp_dir)

if __name__ == "__main__":
    main()