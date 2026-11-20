# 用法示例：
#   cd /home/clj/stonefish_base
#   source .venv/bin/activate
#   cd /home/clj/stonefish_base/scripts
#   python plot_contour.py

import os
import csv
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from scipy.interpolate import CubicSpline
from datetime import datetime

CSV_FILE = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/baseline/fluid_only/summary/EXP_average.csv"
TIMESTAMP = datetime.now().strftime("%Y%m%d_%H%M%S")
OUT_PNG = os.path.join(os.path.dirname(CSV_FILE), f"contour_{TIMESTAMP}.png")

def main():
    if not os.path.exists(CSV_FILE):
        print(f"找不到文件: {CSV_FILE}")
        return

    angles = []
    velocities = []
    data = []

    # 读取 CSV 数据
    with open(CSV_FILE, "r", newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        # 获取表头中的角度
        angles = [float(a) for a in header[1:]]
        
        for row in reader:
            velocities.append(float(row[0]))
            data.append([float(val) for val in row[1:]])

    angles = np.array(angles)
    velocities = np.array(velocities)
    data = np.array(data)

    # 1. 取消内部人为填充功能，直接使用原始数据作为起跳基准
    vel_extended = velocities
    data_extended = data

    # 2. 外部填充：边缘部分默认 0.0，防止直接切断形成直线
    max_vel = vel_extended.max()
    vel_extended = np.append(vel_extended, max_vel + 0.2)
    outer_row = np.zeros((1, data_extended.shape[1]))
    data_extended = np.vstack((data_extended, outer_row))

    # 3. 角度插值平滑：将8个角度扩充为360个，令等值线边缘呈现圆形而非多边形
    dense_angles = np.linspace(0, 360, 360, endpoint=False)
    dense_data = []
    
    for row in data_extended:
        # 使用三次样条插值，配合周期边界条件(periodic)实现完美的环形首尾衔接
        interp_func = CubicSpline(np.append(angles, 360), np.append(row, row[0]), bc_type='periodic')
        dense_data.append(interp_func(dense_angles))
        
    dense_data = np.array(dense_data)
    # 裁剪插值可能产生的轻微溢出
    dense_data = np.clip(dense_data, 0, 1)

    # 闭合圆形数据的首尾
    angles_c = np.append(dense_angles, 360.0)
    data_c = np.column_stack((dense_data, dense_data[:, 0]))

    # 将角度转换为弧度
    theta = np.deg2rad(angles_c)
    
    # 创建网格
    Theta, R = np.meshgrid(theta, vel_extended)

    # 绘制极坐标等高线填充图 (云图)
    fig, ax = plt.subplots(subplot_kw={'projection': 'polar'}, figsize=(8, 7))

    # ---------------- 自定义颜色渐变 ----------------
    # 在这里填入你想要的自定义颜色，第一个是对应 0.0 的颜色，第二个是对应 1.0 的颜色
    # 可以使用常见的颜色名称（如 'lightblue', 'darkred'）或十六进制色号（如 '#e0f3f8', '#d73027'）
    colors_list = [
        "#313695",  # 0.0: 深灰蓝色 (冷极)
        "#74add1",  # 0.25: 柔和的灰蓝色
        "#e0f3f8",  # 0.50: 极淡的冰蓝色 (替代突兀的纯白，作为完美的冷暖过渡缓冲)
        "#fdae61",  # 0.75: 低饱和度暖橘色
        "#d72770"   # 1.0: 沉稳的暗红色 (暖极)
    ]
    custom_cmap = LinearSegmentedColormap.from_list("custom_cmap", colors_list)
    # ------------------------------------------------

    # 彩虹渐变：'jet'，'turbo'
    contour_levels = np.linspace(0, 1, 1000)
    cax = ax.contourf(Theta, R, data_c, levels=contour_levels, cmap='turbo', extend='both')

    # 格式化极坐标轴
    ax.set_theta_zero_location("E")  # 0度位于右侧(东方)
    ax.set_theta_direction(1)        # 逆时针为正
    
    # 设置原始角度网格刻度标签，保留原始 8 个方向的观测线
    ax.set_thetagrids(angles, labels=[f"{int(a)}°" for a in angles])
    
    # --- 修改部分：按 0.1 步长生成平均分割的径向网格 ---
    # 生成从 0 到外边界（max_vel + 0.2）按 0.2 递增的刻度数组
    r_max = max_vel + 0.2
    grid_vels = np.arange(0.0, r_max + 0.05, 0.2)
    vel_labels = [f"{w:.1f}" for w in grid_vels]
    
    # 将洋流速度等级的径向标签角度设为 22.5°，避开 45° 等主刻度线的干涉
    ax.set_rgrids(grid_vels, labels=vel_labels, angle=22.5)
    ax.set_rlim(0, r_max)

    # 添加颜色条
    cbar = fig.colorbar(cax, pad=0.1, fraction=0.05)
    cbar.set_label("Success Rate (1=Success, 0=Fail)", rotation=270, labelpad=15)
    
    plt.title("Crossing Success Rate Contour Map", pad=20)
    
    # 保存图像
    plt.savefig(OUT_PNG, dpi=300, bbox_inches="tight")
    print(f"[OK] 成功生成云图: {OUT_PNG}")

if __name__ == "__main__":
    main()