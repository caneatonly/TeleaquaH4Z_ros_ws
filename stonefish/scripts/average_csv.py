# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python average_csv.py

import os
import csv
import glob
from datetime import datetime

SUMMARY_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/baseline/fluid_only/summary"
OUT_CSV_FIXED = os.path.join(SUMMARY_DIR, "EXP_average.csv")
TIMESTAMP = datetime.now().strftime("%Y%m%d_%H%M%S")
OUT_CSV_TS = os.path.join(SUMMARY_DIR, f"EXP_{TIMESTAMP}.csv")

def main():
    # 查找所有独立的 summary csv 文件，排除已经生成的 average 或其它不相干文件
    search_pattern = os.path.join(SUMMARY_DIR, "summary_EXP_*.csv")
    csv_files = glob.glob(search_pattern)
    
    if not csv_files:
        print(f"在 {SUMMARY_DIR} 目录中未找到任何 summary_EXP_*.csv 文件。")
        return
        
    num_files = len(csv_files)
    print(f"共找到 {num_files} 个汇总文件进行平均计算...")

    # 二维数组结构用于累加
    sum_data = []
    header = []
    velocities = [] # 保存首列 Velocity 的字符串

    for file_idx, fpath in enumerate(csv_files):
        with open(fpath, "r", newline="") as f:
            reader = list(csv.reader(f))
            if not reader:
                continue
                
            # 第一次读取时，初始化表头和累加器
            if file_idx == 0:
                header = reader[0]
                for row in reader[1:]:
                    velocities.append(row[0])  # 首列为洋流速度（如 0.4）
                    sum_data.append([0.0] * (len(row) - 1))  # 根据列数创建初始化数组
            
            # 从第二行（排除表头）、第二列（排除 wave 列）开始累加
            for r_idx, row in enumerate(reader[1:]):
                for c_idx, val in enumerate(row[1:]):
                    try:
                        sum_data[r_idx][c_idx] += float(val)
                    except ValueError:
                        pass # 容错，忽略无法转换的字符

    # 计算平均数并写入新文件 (带有时间戳的版本和固定名称版本用于后续绘图)
    for out_path in [OUT_CSV_FIXED, OUT_CSV_TS]:
        with open(out_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(header)
            
            for r_idx, row in enumerate(sum_data):
                # 将累加值除以文件数量，保留 3 位小数。可根据需要修改
                avg_row = [velocities[r_idx]] + [f"{val / num_files:.3f}" for val in row]
                writer.writerow(avg_row)

    print(f"[OK] 成功生成平均值汇总文件: {OUT_CSV_FIXED} 与 {OUT_CSV_TS}")

if __name__ == "__main__":
    main()