# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python min_wave_z.py

import pandas as pd

# 读取 CSV 文件
df = pd.read_csv(r"/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS_EXP1/robust_a90_w1.2.csv")

# 计算 wave_z 的最小值
min_wave_z = df["wave_z"].min()

# 计算 pos_z 的最小值
min_pos_z = df["pos_z"].min()

print("wave_z 的最小值为:", min_wave_z)
print("pos_z 的最小值为:", min_pos_z)