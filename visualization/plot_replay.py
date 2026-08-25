# -*- coding: utf-8 -*-
import os
import sys
import argparse
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def main():
    parser = argparse.ArgumentParser(description="Multi-UAV Flight Trajectory Replay Script")
    parser.add_argument("csv_path", nargs="?", default="mock_flight_data.csv", 
                        help="Path to the flight data CSV file (default: mock_flight_data.csv)")
    args = parser.parse_args()

    csv_path = args.csv_path

    if not os.path.exists(csv_path):
        print(f"[Error] CSV file not found: {csv_path}")
        print("Usage: python plot_replay.py <path_to_csv_file>")
        sys.exit(1)

    # 1. 读取 CSV 文件
    df = pd.read_csv(csv_path)

    # 2. 创建 3D 轨迹画板
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')

    # 3. 按 UAV ID 分组绘制轨迹（适配展开后的坐标字段，若无则兼容旧字段）
    uav_ids = df['uav_id'].unique()
    colors = ['red', 'blue', 'green', 'orange']

    x_col = 'pos_east_m' if 'pos_east_m' in df.columns else 'pos_x'
    y_col = 'pos_north_m' if 'pos_north_m' in df.columns else 'pos_y'
    z_col = 'pos_up_m' if 'pos_up_m' in df.columns else 'pos_z'

    for i, uav_id in enumerate(uav_ids):
        uav_data = df[df['uav_id'] == uav_id]
        ax.plot(uav_data[x_col], uav_data[y_col], uav_data[z_col], 
                label=f'UAV-{uav_id}', color=colors[i % len(colors)], linewidth=2)
        # 标记起点与终点
        ax.scatter(uav_data[x_col].iloc[0], uav_data[y_col].iloc[0], uav_data[z_col].iloc[0], marker='o', s=50)
        ax.scatter(uav_data[x_col].iloc[-1], uav_data[y_col].iloc[-1], uav_data[z_col].iloc[-1], marker='^', s=50)

    ax.set_title("Multi-UAV Flight Trajectory Replay (Mock Data)")
    ax.set_xlabel("East / X (m)")
    ax.set_ylabel("North / Y (m)")
    ax.set_zlabel("Up / Z (m)")
    ax.legend()
    plt.grid(True)
    plt.show()

if __name__ == "__main__":
    main()