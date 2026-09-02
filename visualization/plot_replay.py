# -*- coding: utf-8 -*-
import os
import sys
import argparse
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider, CheckButtons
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

    # 2. 必要字段校验
    if 'uav_id' not in df.columns:
        print("[Error] Invalid CSV schema: Missing required field 'uav_id'.")
        sys.exit(1)

    enu_cols = ['pos_east_m', 'pos_north_m', 'pos_up_m']
    xyz_cols = ['pos_x', 'pos_y', 'pos_z']

    has_enu = all(col in df.columns for col in enu_cols)
    has_xyz = all(col in df.columns for col in xyz_cols)

    if has_enu:
        x_col, y_col, z_col = enu_cols
    elif has_xyz:
        x_col, y_col, z_col = xyz_cols
    else:
        print("[Error] Invalid CSV schema")
        sys.exit(1)

    # 3. 创建 3D 轨迹与状态面板
    fig = plt.figure(figsize=(14, 9))
    ax = fig.add_subplot(111, projection='3d')
    plt.subplots_adjust(bottom=0.25, left=0.18)

    time_col = 'timestamp_ms' if 'timestamp_ms' in df.columns else df.columns[0]
    timestamps = np.sort(df[time_col].unique())
    uav_ids = df['uav_id'].unique()
    colors = ['blue', 'green', 'purple', 'orange', 'cyan']

    uav_visible = {uav_id: True for uav_id in uav_ids}
    state = {'is_playing': False, 'current_idx': 0, 'speed': 1.0}

    # 4. 回放交互 UI 控制部件
    ax_play = plt.axes([0.05, 0.05, 0.08, 0.04])
    btn_play = Button(ax_play, 'Play/Pause')

    ax_speed = plt.axes([0.15, 0.05, 0.08, 0.04])
    btn_speed = Button(ax_speed, 'Speed 2x')

    ax_slider = plt.axes([0.3, 0.05, 0.55, 0.03])
    slider_max = max(len(timestamps) - 1, 1)
    slider = Slider(ax_slider, 'Time', 0, slider_max, valinit=0, valfmt='%d')
    if len(timestamps) == 1:
        slider.set_active(False)

    ax_check = plt.axes([0.02, 0.4, 0.12, 0.25])
    labels = [f'UAV-{uid}' for uid in uav_ids]
    check_box = CheckButtons(ax_check, labels, [True] * len(uav_ids))

    def update_plot(idx):
        ax.clear()
        current_time = timestamps[idx]
        current_df = df[df[time_col] <= current_time]
        info_lines = []

        for i, uav_id in enumerate(uav_ids):
            if not uav_visible[uav_id]:
                continue

            uav_data = current_df[current_df['uav_id'] == uav_id]
            if uav_data.empty:
                continue

            color = colors[i % len(colors)]

            # 轨迹绘制
            ax.plot(uav_data[x_col], uav_data[y_col], uav_data[z_col],
                    label=f'UAV-{uav_id}', color=color, linewidth=2)

            # 起点与当前位置
            ax.scatter(uav_data[x_col].iloc[0], uav_data[y_col].iloc[0], uav_data[z_col].iloc[0],
                       color=color, marker='o', s=60, label=f'UAV-{uav_id} Start' if i==0 else "")

            curr_row = uav_data.iloc[-1]
            ax.scatter(curr_row[x_col], curr_row[y_col], curr_row[z_col],
                       color=color, marker='^', s=80)

            # 收集状态指标
            tcpa = curr_row.get('tcpa_s', -1.0)
            dcpa = curr_row.get('dcpa_m', -1.0)
            planner = curr_row.get('planner', 'UNKNOWN')
            mode = curr_row.get('mode', 255)
            info_lines.append(f"UAV-{uav_id} | Plan: {planner} | Mode: {mode} | TCPA: {tcpa:.1f}s | DCPA: {dcpa:.1f}m")

        # 5. 冲突高亮渲染 (核心修复：严格匹配已定义的告警等级 1: WARNING, 2: CRITICAL，防止 255 UNKNOWN 误判)
        if 'conflict' in df.columns:
            visible_ids = [uid for uid in uav_ids if uav_visible[uid]]
            conflict_df = current_df[
                current_df['uav_id'].isin(visible_ids) &
                current_df['conflict'].isin([1, 2])
            ]
            if not conflict_df.empty:
                ax.scatter(conflict_df[x_col], conflict_df[y_col], conflict_df[z_col],
                           color='red', marker='X', s=100, label='Conflict / Alert Point')

        ax.set_title(f"Multi-UAV 3D Flight Trajectory & Conflict Replay (Time: {current_time} ms)")
        ax.set_xlabel("East / X (m)")
        ax.set_ylabel("North / Y (m)")
        ax.set_zlabel("Up / Z (m)")
        ax.legend(loc='upper right')
        plt.grid(True)

        fig.suptitle("\n".join(info_lines), fontsize=9, x=0.5, y=0.96)

        fig.canvas.draw_idle()

    def toggle_play(event):
        state['is_playing'] = not state['is_playing']
        if state['is_playing']:
            play_loop()

    def change_speed(event):
        if state['speed'] == 1.0:
            state['speed'] = 2.0
            btn_speed.label.set_text('Speed 4x')
        elif state['speed'] == 2.0:
            state['speed'] = 4.0
            btn_speed.label.set_text('Speed 1x')
        else:
            state['speed'] = 1.0
            btn_speed.label.set_text('Speed 2x')

    def on_slider_change(val):
        state['current_idx'] = min(int(val), len(timestamps) - 1)
        update_plot(state['current_idx'])

    def on_checkbox_click(label):
        uav_id = int(label.split('-')[1])
        uav_visible[uav_id] = not uav_visible[uav_id]
        update_plot(state['current_idx'])

    def play_loop():
        while state['is_playing'] and state['current_idx'] < len(timestamps) - 1:
            state['current_idx'] += 1
            slider.set_val(state['current_idx'])
            plt.pause(0.05 / state['speed'])

    btn_play.on_clicked(toggle_play)
    btn_speed.on_clicked(change_speed)
    slider.on_changed(on_slider_change)
    check_box.on_clicked(on_checkbox_click)

    update_plot(0)
    plt.show()

if __name__ == "__main__":
    main()
