# Usage Example：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python plot_attitude_divergence.py

import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import os

# 1. Configure file paths (Ensure these three files are in the same directory as the script)
file_colinear = '/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/data/colinear_a0_w0.8.csv'
file_cross = '/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/data/cross_a0_w0.8.csv'
file_opposing = '/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/data/opposing_a0_w0.8.csv'

# 2. Read data
df_colinear = pd.read_csv(file_colinear)
df_cross = pd.read_csv(file_cross)
df_opposing = pd.read_csv(file_opposing)

# 过滤掉横坐标为 0 的数据
df_colinear = df_colinear[df_colinear['t'] > 0]
df_cross = df_cross[df_cross['t'] > 0]
df_opposing = df_opposing[df_opposing['t'] > 0]

# 3. Set plot style
plt.style.use('seaborn-v0_8-whitegrid')
plt.rcParams['font.sans-serif'] = ['DejaVu Sans', 'Arial']  # Use standard English fonts
plt.rcParams['axes.unicode_minus'] = False     # 正常显示负号

# 创建画布，采用 4x1 的子图布局
fig = plt.figure(figsize=(16, 18))  # 增加高度以适应纵向排列
gs = gridspec.GridSpec(4, 1, figure=fig)
fig.suptitle('Wind-Current Coupling Micro-Mechanism Comparison (Absolute Angle 0°, Wave H 0.8m)', fontsize=18, fontweight='bold', y=0.98)

# 颜色和线型定义
c_col = 'tab:red'       # 顺向 红色
c_cro = 'tab:orange'    # 侧向 橙色
c_opp = 'tab:green'     # 逆向 绿色

# ================= 子图 1: 俯仰角 (Pitch) 对比 =================
ax1 = fig.add_subplot(gs[0, 0])
ax1.plot(df_colinear['t'], df_colinear['pitch'], label='Colinear (Loss of Control)', color=c_col, linestyle='--', linewidth=1.5)
ax1.plot(df_cross['t'], df_cross['pitch'], label='Cross (Loss of Control)', color=c_cro, linestyle='-.', linewidth=1.5)
ax1.plot(df_opposing['t'], df_opposing['pitch'], label='Opposing (Success)', color=c_opp, linewidth=2.0)
ax1.set_title('Pitch Evolution', fontsize=14)
ax1.set_xlabel('Time (s)', fontsize=12)
ax1.set_ylabel('Angle (rad)', fontsize=12)
ax1.margins(x=0)  # 去除 X 轴两侧空余
ax1.legend(loc='best')

# ================= 子图 2: 横滚角 (Roll) 对比 =================
ax2 = fig.add_subplot(gs[1, 0])
ax2.plot(df_colinear['t'], df_colinear['roll'], color=c_col, linestyle='--', linewidth=1.5)
ax2.plot(df_cross['t'], df_cross['roll'], color=c_cro, linestyle='-.', linewidth=1.5)
ax2.plot(df_opposing['t'], df_opposing['roll'], color=c_opp, linewidth=2.0)
ax2.set_title('Roll Evolution (Divergence Analysis)', fontsize=14)
ax2.set_xlabel('Time (s)', fontsize=12)
ax2.set_ylabel('Angle (rad)', fontsize=12)
ax2.margins(x=0)  # 去除 X 轴两侧空余

# ================= 子图 3: 深度/高度 (Z轴位置) 对比 =================
ax3 = fig.add_subplot(gs[2, 0])
ax3.plot(df_colinear['t'], df_colinear['pos_z'], color=c_col, linestyle='--', linewidth=1.5)
ax3.plot(df_cross['t'], df_cross['pos_z'], color=c_cro, linestyle='-.', linewidth=1.5)
ax3.plot(df_opposing['t'], df_opposing['pos_z'], color=c_opp, linewidth=2.0)
# 添加波浪起伏作为环境参考背景（选一个即可，因为环境一致）
ax3.plot(df_opposing['t'], df_opposing['wave_z'], label='Wave Z (Surface Fluctuation)', color='gray', linewidth=1.5, alpha=0.4)
ax3.set_title('Vertical Position (Z Position) Trajectory', fontsize=14)
ax3.set_xlabel('Time (s)', fontsize=12)
ax3.set_ylabel('Position (m)', fontsize=12)
ax3.margins(x=0)  # 去除 X 轴两侧空余
ax3.legend(loc='best')

# 4. 调整布局并保存
plt.tight_layout()
plt.subplots_adjust(top=0.95, hspace=0.3) # 调整顶部空间和子图间距

# 确保输出目录存在
output_dir = '/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/pics'
os.makedirs(output_dir, exist_ok=True)
output_path = os.path.join(output_dir, 'Attitude_Divergence_Micro_Analysis.png')

plt.savefig(output_path, dpi=300)
print(f"Chart rendered and saved to {output_path}")