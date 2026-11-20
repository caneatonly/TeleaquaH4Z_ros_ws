import os
import csv
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from scipy.interpolate import CubicSpline
from datetime import datetime

# 请在此处替换为您实际需要绘制的 5 个 CSV 文件路径
CSV_FILES = [
    "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/baseline/fluid_only/summary/fluid_only.csv",
    "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/baseline/wind_only/summary/wind_only.csv",
    "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_rough/summary/Wind_Current_Opposing.csv",
    "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_side/summary/Wind_Current_Cross.csv",
    "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_smooth/summary/Wind_Current_Colinear.csv"
]
TITLES = ["Fluid Only", "Wind Only", "Opposing", "Cross", "Colinear"]

# 修改为指定的输出路径
BASE_DIR = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/pics"
os.makedirs(BASE_DIR, exist_ok=True)
TIMESTAMP = datetime.now().strftime("%Y%m%d_%H%M%S")
OUT_PNG = os.path.join(BASE_DIR, f"contour_combined5.png")

def main():
    # 创建1行5列的子图，因为有5张图并列，画布需要设置得比较宽
    fig, axes = plt.subplots(1, 5, subplot_kw={'projection': 'polar'}, figsize=(28, 6))
    
    cax_obj = None

    for i, (csv_file, ax, title) in enumerate(zip(CSV_FILES, axes, TITLES)):
        if not os.path.exists(csv_file):
            print(f"找不到文件: {csv_file}")
            ax.set_title(f"{title}\n(File Not Found)")
            continue

        angles = []
        velocities = []
        data = []

        # 读取 CSV 数据
        with open(csv_file, "r", newline="") as f:
            reader = csv.reader(f)
            header = next(reader)
            angles = [float(a) for a in header[1:]]
            
            for row in reader:
                velocities.append(float(row[0]))
                data.append([float(val) for val in row[1:]])

        angles = np.array(angles)
        velocities = np.array(velocities)
        data = np.array(data)

        vel_extended = velocities
        data_extended = data

        is_fluid_only = "fluid_only.csv" in csv_file

        # 外部填充：边缘部分默认 0.0
        max_vel = vel_extended.max()
        extend_vel = max_vel + 2.0 if is_fluid_only else 1.4
        vel_extended = np.append(vel_extended, extend_vel)
        outer_row = np.zeros((1, data_extended.shape[1]))
        data_extended = np.vstack((data_extended, outer_row))

        # 角度插值平滑
        dense_angles = np.linspace(0, 360, 360, endpoint=False)
        dense_data = []
        for row in data_extended:
            interp_func = CubicSpline(np.append(angles, 360), np.append(row, row[0]), bc_type='periodic')
            dense_data.append(interp_func(dense_angles))
            
        dense_data = np.array(dense_data)
        dense_data = np.clip(dense_data, 0, 1)

        angles_c = np.append(dense_angles, 360.0)
        data_c = np.column_stack((dense_data, dense_data[:, 0]))

        theta = np.deg2rad(angles_c)
        Theta, R = np.meshgrid(theta, vel_extended)

        contour_levels = np.linspace(0, 1, 100)
        cax = ax.contourf(Theta, R, data_c, levels=contour_levels, cmap='turbo', extend='neither')
        
        # 记录任意一个子图的 cax 用于之后生成统一的 colorbar
        if cax_obj is None:
            cax_obj = cax

        ax.set_theta_zero_location("E") 
        ax.set_theta_direction(1)       
        ax.set_thetagrids(angles, labels=[f"{int(a)}°" for a in angles])
        
        if is_fluid_only:
            r_max = max_vel + 2.0
            grid_vels = np.arange(0.0, r_max + 0.5, 2.0)
        else:
            r_max = 1.4
            grid_vels = np.arange(0.0, r_max + 0.1, 0.2)
            
        vel_labels = [f"{w:.1f}" for w in grid_vels]
        
        ax.set_rgrids(grid_vels, labels=vel_labels, angle=22.5)
        ax.set_rlim(0, r_max)
        
        ax.set_title(title, pad=15)

    # 在最右侧添加全局共享颜色条
    if cax_obj:
        # 调整各个子图在画布上的比例，给 colorbar 留出空间
        plt.subplots_adjust(wspace=0.3, right=0.92)
        # [left, bottom, width, height]
        cbar_ax = fig.add_axes([0.94, 0.17, 0.005, 0.7])
        cbar_ticks = np.linspace(0, 1, 11)
        cbar = fig.colorbar(cax_obj, cax=cbar_ax, ticks=cbar_ticks)
        cbar.set_label("Success Rate (1=Success, 0=Fail)", rotation=270, labelpad=15)

    # plt.suptitle("Multi-Condition Crossing Success Rate Contour Maps", y=1.05, fontsize=18)
    
    # 保存图像
    plt.savefig(OUT_PNG, dpi=300, bbox_inches="tight")
    print(f"[OK] 成功生成多云图: {OUT_PNG}")

if __name__ == "__main__":
    main()
