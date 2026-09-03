//前端 UI 内部强类型 ViewModel
//作用：前端 UI / Three.js 渲染唯一允许消费的 ViewModel。完全隔离外部原始 JSON。
export interface Vector3D {
  x: number; // East
  y: number; // Up
  z: number; // North (Three.js 惯用 Z 轴朝向 North)
}

export interface UAVViewModel {
  id: string;
  position: Vector3D;
  velocity: Vector3D;
  target?: Vector3D;
  missionMode: string;
  planner: string;
  isAvoidanceActive: boolean;
  tcpaDisplay: string;  // 已格式化为 UI 显示文本，如 "2.5s" 或 "--"
  dcpaDisplay: string;  // 如 "0.8m" 或 "--"
  communicationHealth: 'HEALTHY' | 'DEGRADED' | 'FAILED' | 'UNKNOWN';
  isStale: boolean;     // 数据超时/过期标记
}

export interface AlertViewModel {
  id: string;
  uav1Id: string;
  uav2Id: string;
  severity: 'WARNING' | 'CRITICAL';
}

export interface SafetyEnvelopeVM {
  minHorizontalRadius: number;
  warningHorizontalRadius: number;
  height: number;
}

export interface DashboardViewModel {
  schemaVersion: string;
  timestampMs: number;
  dataMode: 'REALTIME' | 'REPLAY' | 'DEMO';
  uavs: Map<string, UAVViewModel>;
  alerts: AlertViewModel[];
  safetyEnvelope: SafetyEnvelopeVM;
  isGatewayOnline: boolean;
}