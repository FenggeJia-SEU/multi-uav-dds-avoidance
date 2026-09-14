import type { SimulationMetadata } from "./data/algorithmSimulation";
import type { DdsDiagnostics } from "./data/ddsDiagnostics";

export type DataMode = "LIVE" | "REPLAY" | "DEMO";
export type SourceSelection = "SIMULATION" | "REAL" | "REPLAY";
export type SourceKind = SourceSelection | "DEMO" | "UNSPECIFIED";
export interface SourceMetadata {
  kind: SourceKind;
  session_id: string;
  generation?: number;
  state: "STARTING" | "HEALTHY" | "STALE" | "FAILED" | "STOPPED";
  last_update_age_ms: number | null;
  stale_after_ms: number;
}
export type RiskLevel = "NONE" | "WARNING" | "CRITICAL" | "UNKNOWN";
export type UavStatus = "ONLINE" | "STALE";

export interface EnuVector {
  east: number;
  north: number;
  up: number;
}

export interface AvoidanceCommandSnapshot {
  timestamp_ms: number;
  active: boolean;
  desired_velocity_enu_mps: EnuVector;
}

export interface MonitoringSnapshot {
  planner: string;
  mode: number;
  risk_level: RiskLevel;
  tcpa_s: number | null;
  dcpa_m: number | null;
  min_separation_m: number | null;
  drop_count: number | null;
  compute_time_ms: number | null;
}

export interface UavSnapshot {
  uav_id: number;
  state_timestamp_ms: number;
  state_age_ms: number;
  status: UavStatus;
  position_enu_m: EnuVector;
  velocity_enu_mps: EnuVector;
  target_position_enu_m?: EnuVector | null;
  latest_command: AvoidanceCommandSnapshot | null;
  monitoring?: MonitoringSnapshot;
}

export interface AlertSnapshot {
  self_id: number;
  peer_id: number;
  sequence_number: number;
  alert_timestamp_ms: number;
  active: boolean;
  risk_level: Exclude<RiskLevel, "UNKNOWN">;
  tcpa_s: number | null;
  dcpa_3d_m: number | null;
  horizontal_separation_m: number | null;
  vertical_separation_m: number | null;
}

export interface SystemStatusSnapshot {
  reporter_id: number;
  sequence_number: number;
  timestamp_ms: number;
  health_level: "HEALTHY" | "DEGRADED" | "CRITICAL" | "UNKNOWN";
  experiment_running: boolean;
  communication_healthy: boolean;
  active_uav_count: number;
  stale_uav_count: number;
  dropped_state_count: number;
  max_state_age_ms: number;
  max_compute_time_ms: number | null;
}

export interface SafetyEnvelopeSnapshot {
  configured: boolean;
  horizontal_m: number | null;
  vertical_m: number | null;
  source: string;
}

export type EnvironmentFeatureType = "ROAD_SEGMENT" | "OBSTACLE" | "INSPECTION_REGION";

export interface EnvironmentMapFeatureSnapshot {
  feature_id: number;
  type: EnvironmentFeatureType;
  center_enu_m: EnuVector;
  heading_rad: number;
  length_m: number;
  width_m: number;
  height_m: number;
}

export interface EnvironmentMapSnapshot {
  source_id: number;
  map_id: number;
  revision: number;
  timestamp_ms: number;
  feature_count: number;
  received_feature_count: number;
  complete: boolean;
  features: EnvironmentMapFeatureSnapshot[];
}

export interface PerceptionObstacleSnapshot {
  source_id: number;
  detection_index: number;
  frame_id: number;
  capture_timestamp_ms: number;
  valid_until_ms: number;
  class_id: number;
  confidence: number;
  center_enu_m: EnuVector;
  radius_m: number;
}

export interface TrajectoryWorldModelPointSnapshot {
  offset_ms: number;
  position_enu_m: EnuVector;
}

export interface TrajectoryWorldModelTrackSnapshot {
  uav_id: number;
  source_timestamp_ms: number;
  history_sample_count: number;
  history_span_ms: number;
  estimated_velocity_enu_mps: EnuVector;
  estimated_acceleration_enu_mps2: EnuVector;
  fit_rmse_m: number;
  points: TrajectoryWorldModelPointSnapshot[];
}

export interface TrajectoryWorldModelSnapshot {
  version: 1;
  model: "RECENT_MOTION_TREND_CA_V1";
  generated_at_ms: number;
  history_window_ms: number;
  horizon_ms: number;
  step_ms: number;
  tracks: TrajectoryWorldModelTrackSnapshot[];
}

export interface VisualizationSnapshot {
  schema_version: "1.0";
  timestamp_ms: number;
  data_mode: DataMode;
  uavs: UavSnapshot[];
  alerts: AlertSnapshot[];
  system_status: SystemStatusSnapshot[];
  safety_envelope: SafetyEnvelopeSnapshot;
  environment_maps?: EnvironmentMapSnapshot[];
  perception_obstacles?: PerceptionObstacleSnapshot[];
  trajectory_world_model?: TrajectoryWorldModelSnapshot;
  source?: SourceMetadata;
  dds?: DdsDiagnostics;
  simulation?: SimulationMetadata;
}

export type StreamState = "CONNECTING" | "WAITING" | "CONNECTED"
  | "DISCONNECTED" | "STALLED" | "SOURCE_MISMATCH" | "SOURCE_FAILED" | "REPLAY_ENDED" | "SIMULATION_ENDED" | "FILE_REPLAY";
