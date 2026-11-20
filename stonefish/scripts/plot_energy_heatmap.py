import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import os
import glob
from scipy.integrate import trapezoid

# 1. 参数设置
LOG_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_smooth"
# 找到最新的实验目录（根据前缀EXP_）
exp_dirs = glob.glob(os.path.join(LOG_DIR, "EXP_*"))
LATEST_EXP_DIR = max(exp_dirs, key=os.path.getctime) if exp_dirs else None

print(f"Reading from: {LATEST_EXP_DIR}")

ANGLES = [0, 45, 90, 135, 180, 225, 270, 315]
WAVES = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2]

# 跨域的高度截取范围 (根据你的坐标系，设Z靠近0的区域为跨域区)
# 例如从完全在水中(0.5)到马上脱离水面(-0.5)
Z_UPPER_BOUND = 0.1  
Z_LOWER_BOUND = -0.1 

energy_matrix = np.zeros((len(WAVES), len(ANGLES)))

# 2. 数据读取与积分计算
for i, wave in enumerate(WAVES):
    for j, angle in enumerate(ANGLES):
        # 根据脚本你的日志命名规则可能带有 robust_ 前缀
        file_name = f"robust_a{angle}_w{wave}.csv" 
        file_path = os.path.join(LATEST_EXP_DIR, file_name)
        
        if not os.path.exists(file_path):
            energy_matrix[i, j] = np.nan
            continue
            
        df = pd.read_csv(file_path)
        
        # 假设你的CSV中有 't', 'pos_z', 'T1', 'T2', 'T3', 'T4' 列
        # 筛出跨域高度区间内的行
        cross_domain_df = df[(df['pos_z'] <= Z_UPPER_BOUND) & (df['pos_z'] >= Z_LOWER_BOUND)]
        
        if cross_domain_df.empty:
            energy_matrix[i, j] = np.nan
            continue
            
        time_arr = cross_domain_df['t'].values
        # 直接读取 T_sum 列
        T_sum = cross_domain_df['T_sum'].values
        
        # 使用梯形积分求解能耗
        energy = trapezoid(T_sum, time_arr)
        energy_matrix[i, j] = energy

# 3. 绘制极坐标热力图
# 将数组转换为网格，为了首尾相连，将角度0的数据复制到360度
angles_rad = np.deg2rad(ANGLES + [360])
energy_plot = np.hstack((energy_matrix, energy_matrix[:, 0:1]))

R, Theta = np.meshgrid(WAVES, angles_rad, indexing='ij')

fig, ax = plt.subplots(subplot_kw={'projection': 'polar'}, figsize=(8, 7))

# 绘制等高线热力图
c = ax.contourf(Theta, R, energy_plot, levels=30, cmap='inferno')

# 设置方位和刻度
ax.set_theta_zero_location('N') # 将0度放置在顶部
ax.set_theta_direction(-1)      # 顺时针递增(根据您的物理定义可调整)
ax.set_rlabel_position(0)
ax.set_yticks(WAVES[::2])
plt.colorbar(c, pad=0.1, label='Cross-domain Energy Cost $\int T_{sum}dt$ (N·s)')

plt.title("Cross-domain Energy Cost \n(Wave Height vs Current/Wave Angle)", va='bottom')
plt.show()