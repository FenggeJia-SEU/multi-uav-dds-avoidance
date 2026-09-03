// PR1 契约冻结前临时版本 (V0.1)
//作用：定义 PR1 冻结前临时使用的原始 JSON 契约结构。
//临时 V0.1 JSON 数据契约接口定义
export interface PositionENU {
  east: number;
  north: number;
  up: number;
}

export interface VelocityENU {
  east: number;
  north: number;
  up: number;
}

export interface RawUAVData {
  uav_id: string;
  position_enu_m: PositionENU;
  velocity_enu_mps: VelocityENU;
  target_enu_m?: PositionENU;
  mission_mode?: string;
  planner?: string;
  avoidance_active?: boolean;
  tcpa_s?: number;
  dcpa_m?: number;
  minimum_separation_m?: number;
  state_age_ms?: number;
  communication_health?: string;
}

export interface RawAlert {
  alert_id: string;
  uav1_id: string;
  uav2_id: string;
  severity: 'WARNING' | 'CRITICAL' | 'NONE';
  tcpa_s?: number;
  dcpa_m?: number;
}

export interface RawSafetyEnvelope {
  min_horizontal_m: number;
  warning_horizontal_m: number;
  vertical_m: number;
}

export interface GatewayPacketV0 {
  schema_version: string;
  timestamp_ms: number;
  data_mode: 'REALTIME' | 'REPLAY' | 'DEMO';
  uavs: RawUAVData[];
  alerts?: RawAlert[];
  system_status?: Record<string, any>;
  safety_envelope?: RawSafetyEnvelope;
}