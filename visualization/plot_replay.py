import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# 1. 读取刚才生成的 CSV 文件
csv_path = "../out/build/x64-Debug/mock_flight_data.csv"
try:
    df = pd.read_csv(csv_path)
except FileNotFoundError:
    df = pd.read_csv("mock_flight_data.csv")

# 2. 创建 3D 轨迹画板
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection='3d')

# 3. 按 UAV ID 分组绘制轨迹
uav_ids = df['uav_id'].unique()
colors = ['red', 'blue', 'green', 'orange']

for i, uav_id in enumerate(uav_ids):
    uav_data = df[df['uav_id'] == uav_id]
    ax.plot(uav_data['pos_x'], uav_data['pos_y'], uav_data['pos_z'], 
            label=f'UAV-{uav_id}', color=colors[i % len(colors)], linewidth=2)
    # 标记起点与终点
    ax.scatter(uav_data['pos_x'].iloc[0], uav_data['pos_y'].iloc[0], uav_data['pos_z'].iloc[0], marker='o', s=50)
    ax.scatter(uav_data['pos_x'].iloc[-1], uav_data['pos_y'].iloc[-1], uav_data['pos_z'].iloc[-1], marker='^', s=50)

ax.set_title("Multi-UAV Flight Trajectory Replay (Mock Data)")
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")
ax.legend()
plt.grid(True)
plt.show()