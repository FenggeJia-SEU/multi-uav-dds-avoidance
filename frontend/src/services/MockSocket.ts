// 模拟 4 架无人机的交错飞行轨迹，提供高频动态避障与告警推演
import { DashboardViewModel, UAVState } from '../models/DashboardVM';

export class MockSocketService {
  private timer: number | null = null;
  private angle: number = 0;

  public start(onData: (vm: DashboardViewModel) => void) {
    this.timer = window.setInterval(() => {
      this.angle += 0.03;

      // 1. 构造 4 架无人机的动态轨迹 (在原点附近高频交叉飞行)
      // UAV_01: 沿 X 轴方向往复圆周飞行
      const uav1Pos = {
        x: Math.sin(this.angle) * 15,
        y: Math.cos(this.angle) * 5,
        z: 6.0,
      };

      // UAV_02: 沿 Y 轴方向交错飞行 (与 UAV_01 频繁在中心交叉)
      const uav2Pos = {
        x: Math.cos(this.angle * 1.1) * 6,
        y: Math.sin(this.angle * 1.1) * 15,
        z: 6.2,
      };

      // UAV_03: 对角线轨迹飞行
      const uav3Pos = {
        x: Math.cos(this.angle * 0.8) * 12,
        y: Math.cos(this.angle * 0.8) * 12,
        z: 8.0,
      };

      // UAV_04: 中心围栏巡航
      const uav4Pos = {
        x: Math.sin(this.angle * 1.5) * 8 + 4,
        y: Math.cos(this.angle * 1.5) * 8 - 4,
        z: 7.5,
      };

      const rawUavs = [
        { id: 'UAV_01', pos: uav1Pos, planner: 'ORCA' },
        { id: 'UAV_02', pos: uav2Pos, planner: 'APF' },
        { id: 'UAV_03', pos: uav3Pos, planner: 'MPC' },
        { id: 'UAV_04', pos: uav4Pos, planner: 'RRT*' },
      ];

      // 2. 距离矩阵计算：检测任意两架无人机之间的间距
      const minWarningDist = 7.0; // 7 米以内触发危险警报
      const activeRiskUavs = new Set<string>();
      const generatedAlerts: Array<{ severity: string; timestamp: number; message: string }> = [];

      for (let i = 0; i < rawUavs.length; i++) {
        for (let j = i + 1; j < rawUavs.length; j++) {
          const u1 = rawUavs[i];
          const u2 = rawUavs[j];

          const dist = Math.sqrt(
            Math.pow(u1.pos.x - u2.pos.x, 2) +
            Math.pow(u1.pos.y - u2.pos.y, 2) +
            Math.pow(u1.pos.z - u2.pos.z, 2)
          );

          if (dist < minWarningDist) {
            activeRiskUavs.add(u1.id);
            activeRiskUavs.add(u2.id);

            generatedAlerts.push({
              severity: 'WARNING',
              timestamp: Date.now(),
              message: `${u1.id} 与 ${u2.id} 间距 ${dist.toFixed(1)}m (小于 ${minWarningDist}m 警戒线)`,
            });
          }
        }
      }

      // 3. 构建 ViewModel 数据结构
      const uavsMap = new Map<string, UAVState>();

      rawUavs.forEach((u) => {
        const isRisk = activeRiskUavs.has(u.id);
        uavsMap.set(u.id, {
          id: u.id,
          position: u.pos,
          planner: u.planner,
          missionMode: 'NAVIGATING',
          tcpaDisplay: isRisk ? '2.4s' : 'N/A',
          dcpaDisplay: isRisk ? '3.1m' : 'N/A',
          communicationHealth: 'HEALTHY',
          isAvoidanceActive: isRisk,
          isStale: false,
        });
      });

      // 4. 打包并回调 ViewModel
      const vm: DashboardViewModel = {
        dataMode: 'DEMO',
        isGatewayOnline: true,
        schemaVersion: 'v1.2.0',
        timestampMs: Date.now(),
        uavs: uavsMap,
        safetyEnvelope: {
          minHorizontalRadius: 2.0,
          warningHorizontalRadius: 5.0,
        },
        alerts: generatedAlerts,
      };

      onData(vm);
    }, 200);
  }

  public stop() {
    if (this.timer !== null) {
      clearInterval(this.timer);
      this.timer = null;
    }
  }
}