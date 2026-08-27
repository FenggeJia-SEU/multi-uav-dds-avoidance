# -*- coding: utf-8 -*-
import os
import sys
import argparse
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def main():
    parser = argparse.ArgumentParser(description="Multi-UAV Flight Trajectory Replay Script")
    parser.add_argument("csv_path", nargs="?", default="mock_uav_status.csv", 
                        help="Path to the flight data CSV file")
    args = parser.parse_args()

    csv_path = args.csv_path

    if not os.path.exists(csv_path):
        print(f"[Error] CSV file not found: {csv_path}")
        sys.exit(1)

    # 1. 容错读取 CSV
    try:
        df = pd.read_csv(csv_path)
    except Exception as e:
        print(f"[Error] Failed to parse CSV: {e}")
        sys.exit(1)

    if df.empty:
        print("[Warning] CSV file is empty!")
        sys.exit(0)

    # 2. 【核心增强】必要字段校验，防止 KeyError 与 Traceback 崩溃
    if 'uav_id' not in df.columns:
        print("[Error] Invalid CSV schema: Missing required field 'uav_id'.")
        sys.exit(1)

    # 自动推导 ENU 坐标或旧版 XYZ 坐标组合
    x_col = 'pos_east_m' if 'pos_east_m' in df.columns else ('pos_x' if 'pos_x' in df.columns else None)
    y_col = 'pos_north_m' if 'pos_north_m' in df.columns else ('pos_y' if 'pos_y' in df.columns else None)
    z_col = 'pos_up_m' if 'pos_up_m' in df.columns else ('pos_z' if 'pos_z' in df.columns else None)

    if not (x_col and y_col and z_col):
        print(f"[Error] Invalid CSV schema: Missing required position fields. "
              f"Expected ('pos_east_m', 'pos_north_m', 'pos_up_m') or ('pos_x', 'pos_y', 'pos_z').")
        sys.exit(1)

    # 3. 创建 3D 轨迹与状态面板
    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection='3d')

    uav_ids = df['uav_id'].unique()
    colors = ['blue', 'green', 'purple', 'orange', 'cyan']

    # 4. 按 UAV 绘制轨迹与起点/终点
    for i, uav_id in enumerate(uav_ids):
        uav_data = df[df['uav_id'] == uav_id]
        if uav_data.empty:
            continue
            
        ax.plot(uav_data[x_col], uav_data[y_col], uav_data[z_col], 
                label=f'UAV-{uav_id}', color=colors[i % len(colors)], linewidth=2)
        # 起点 (圆点) 与 终点 (三角)
        ax.scatter(uav_data[x_col].iloc[0], uav_data[y_col].iloc[0], uav_data[z_col].iloc[0], 
                   color=colors[i % len(colors)], marker='o', s=60, label=f'UAV-{uav_id} Start' if i==0 else "")
        ax.scatter(uav_data[x_col].iloc[-1], uav_data[y_col].iloc[-1], uav_data[z_col].iloc[-1], 
                   color=colors[i % len(colors)], marker='^', s=60)

    # 5. 冲突高亮渲染 (conflict != 0 标记为红色散点)
    if 'conflict' in df.columns:
        conflict_df = df[df['conflict'] != 0]
        if not conflict_df.empty:
            ax.scatter(conflict_df[x_col], conflict_df[y_col], conflict_df[z_col], 
                       color='red', marker='X', s=100, label='Conflict / Alert Point')

    ax.set_title("Multi-UAV 3D Flight Trajectory & Conflict Replay")
    ax.set_xlabel("East / X (m)")
    ax.set_ylabel("North / Y (m)")
    ax.set_zlabel("Up / Z (m)")
    ax.legend(loc='best')
    plt.grid(True)
    plt.show()

if __name__ == "__main__":
    main()