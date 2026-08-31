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

    # 2. 【队长要求的核心校验】必要字段校验，严格禁止 ENU / XYZ 坐标系混搭
    if 'uav_id' not in df.columns:
        print("[Error] Invalid CSV schema: Missing required field 'uav_id'.")
        sys.exit(1)

    # 完整定义两套坐标系组合
    enu_cols = ['pos_east_m', 'pos_north_m', 'pos_up_m']
    xyz_cols = ['pos_x', 'pos_y', 'pos_z']

    has_enu = all(col in df.columns for col in enu_cols)
    has_xyz = all(col in df.columns for col in xyz_cols)

    # 优先匹配标准 ENU 20 字段坐标系，其次匹配通用 XYZ 坐标系
    if has_enu:
        x_col, y_col, z_col = enu_cols
    elif has_xyz:
        x_col, y_col, z_col = xyz_cols
    else:
        # 两套都不完整或存在混搭时，统一输出 Error 并退出
        print("[Error] Invalid CSV schema")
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

    # 5. 冲突高亮渲染 (conflict != 0 且 != 255 标记为红色散点)
    if 'conflict' in df.columns:
        conflict_df = df[(df['conflict'] != 0) & (df['conflict'] != 255)]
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