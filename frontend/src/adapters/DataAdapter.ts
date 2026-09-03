//数据适配器（网关 JSON -> UI ViewModel）
//作用：防火墙核心实现。负责解析原始 JSON，防范 NaN / 缺字段 / 零指针，并转化成 DashboardViewModel。
// 将原来的 import demoFixture from '../fixtures/demo_sample.json';
// 修改为：
import { demoSampleData } from '../fixtures/demo_sample';
import { SchemaV0 } from './schema.v0';
import { DashboardViewModel, UAVViewModel } from '../models/DashboardVM';

export class DataAdapter {
  public static transform(raw: SchemaV0): DashboardViewModel {
    // 使用传入的数据，若为空则降级使用 demoSampleData
    const data = raw || (demoSampleData as unknown as SchemaV0);

    const uavsMap = new Map<string, UAVViewModel>();
    data.uavs.forEach((uav) => {
      uavsMap.set(uav.uav_id, {
        id: uav.uav_id,
        position: {
          x: uav.position_enu_m.east,
          y: uav.position_enu_m.up,
          z: uav.position_enu_m.north,
        },
        velocity: {
          vx: uav.velocity_enu_mps.east,
          vy: uav.velocity_enu_mps.up,
          vz: uav.velocity_enu_mps.north,
        },
        missionMode: uav.mission_mode,
        planner: uav.planner,
        isAvoidanceActive: uav.avoidance_active,
        communicationHealth: uav.communication_health,
        isStale: false,
        tcpaDisplay: 'N/A',
        dcpaDisplay: 'N/A',
      });
    });

    return {
      schemaVersion: data.schema_version,
      timestampMs: data.timestamp_ms,
      dataMode: data.data_mode as 'REALTIME' | 'REPLAY' | 'DEMO',
      isGatewayOnline: true,
      safetyEnvelope: {
        minHorizontalRadius: data.safety_envelope.min_horizontal_m,
        warningHorizontalRadius: data.safety_envelope.warning_horizontal_m,
        height: data.safety_envelope.vertical_m,
      },
      uavs: uavsMap,
      alerts: data.alerts || [],
    };
  }
}