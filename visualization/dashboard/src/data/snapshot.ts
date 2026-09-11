import { isSimulationMetadata } from "./algorithmSimulation";
import { isDdsDiagnostics } from "./ddsDiagnostics";
import type {
  AlertSnapshot,
  EnuVector,
  RiskLevel,
  TrajectoryWorldModelSnapshot,
  UavSnapshot,
  VisualizationSnapshot,
} from "../types";

export { makeDemoSnapshot } from "./demoScenario";

export const MAX_HISTORY_FRAMES = 180;

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null;
}

function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

function isEnuVector(value: unknown): value is EnuVector {
  return (
    isRecord(value) &&
    isFiniteNumber(value.east) &&
    isFiniteNumber(value.north) &&
    isFiniteNumber(value.up)
  );
}

function isNullableFinite(value: unknown): value is number | null {
  return value === null || isFiniteNumber(value);
}

function isRiskLevel(value: unknown): value is RiskLevel {
  return ["NONE", "WARNING", "CRITICAL", "UNKNOWN"].includes(String(value));
}

function isUav(value: unknown): value is UavSnapshot {
  if (
    !isRecord(value) ||
    !isFiniteNumber(value.uav_id) ||
    !isFiniteNumber(value.state_timestamp_ms) ||
    !isFiniteNumber(value.state_age_ms) ||
    !["ONLINE", "STALE"].includes(String(value.status)) ||
    !isEnuVector(value.position_enu_m) ||
    !isEnuVector(value.velocity_enu_mps)
  ) {
    return false;
  }

  if (
    value.target_position_enu_m !== undefined &&
    value.target_position_enu_m !== null &&
    !isEnuVector(value.target_position_enu_m)
  ) {
    return false;
  }

  if (value.latest_command !== null) {
    if (
      !isRecord(value.latest_command) ||
      !isFiniteNumber(value.latest_command.timestamp_ms) ||
      typeof value.latest_command.active !== "boolean" ||
      !isEnuVector(value.latest_command.desired_velocity_enu_mps)
    ) {
      return false;
    }
  }

  if (value.monitoring !== undefined) {
    const monitoring = value.monitoring;
    if (
      !isRecord(monitoring) ||
      typeof monitoring.planner !== "string" ||
      !isFiniteNumber(monitoring.mode) ||
      !isRiskLevel(monitoring.risk_level) ||
      !isNullableFinite(monitoring.tcpa_s) ||
      !isNullableFinite(monitoring.dcpa_m) ||
      !isNullableFinite(monitoring.min_separation_m) ||
      !isNullableFinite(monitoring.drop_count) ||
      !isNullableFinite(monitoring.compute_time_ms)
    ) {
      return false;
    }
  }

  return true;
}

function isAlert(value: unknown): boolean {
  return (
    isRecord(value) &&
    isFiniteNumber(value.self_id) &&
    isFiniteNumber(value.peer_id) &&
    isFiniteNumber(value.sequence_number) &&
    isFiniteNumber(value.alert_timestamp_ms) &&
    typeof value.active === "boolean" &&
    ["NONE", "WARNING", "CRITICAL"].includes(String(value.risk_level)) &&
    isNullableFinite(value.tcpa_s) &&
    isNullableFinite(value.dcpa_3d_m) &&
    isNullableFinite(value.horizontal_separation_m) &&
    isNullableFinite(value.vertical_separation_m)
  );
}

function isSystemStatus(value: unknown): boolean {
  return (
    isRecord(value) &&
    isFiniteNumber(value.reporter_id) &&
    isFiniteNumber(value.sequence_number) &&
    isFiniteNumber(value.timestamp_ms) &&
    ["HEALTHY", "DEGRADED", "CRITICAL", "UNKNOWN"].includes(
      String(value.health_level),
    ) &&
    typeof value.experiment_running === "boolean" &&
    typeof value.communication_healthy === "boolean" &&
    isFiniteNumber(value.active_uav_count) &&
    isFiniteNumber(value.stale_uav_count) &&
    isFiniteNumber(value.dropped_state_count) &&
    isFiniteNumber(value.max_state_age_ms) &&
    isNullableFinite(value.max_compute_time_ms)
  );
}

function isSafetyEnvelope(value: unknown): boolean {
  if (
    !isRecord(value) ||
    typeof value.configured !== "boolean" ||
    typeof value.source !== "string"
  ) {
    return false;
  }
  if (!value.configured) {
    return value.horizontal_m === null && value.vertical_m === null;
  }
  return (
    isFiniteNumber(value.horizontal_m) &&
    value.horizontal_m > 0 &&
    isFiniteNumber(value.vertical_m) &&
    value.vertical_m > 0
  );
}

function isEnvironmentMapFeature(value: unknown): boolean {
  return isRecord(value) && isFiniteNumber(value.feature_id) &&
    Number.isInteger(value.feature_id) && value.feature_id > 0 &&
    ["ROAD_SEGMENT", "OBSTACLE", "INSPECTION_REGION"].includes(String(value.type)) &&
    isEnuVector(value.center_enu_m) && isFiniteNumber(value.heading_rad) &&
    Math.abs(value.heading_rad) <= Math.PI * 2 &&
    isFiniteNumber(value.length_m) && value.length_m > 0 &&
    isFiniteNumber(value.width_m) && value.width_m > 0 &&
    isFiniteNumber(value.height_m) && value.height_m >= 0 &&
    (value.type !== "OBSTACLE" || value.height_m > 0);
}

function isEnvironmentMap(value: unknown): boolean {
  if (!isRecord(value) || !Array.isArray(value.features) ||
    !isFiniteNumber(value.source_id) || !Number.isInteger(value.source_id) || value.source_id <= 0 ||
    !isFiniteNumber(value.map_id) || !Number.isInteger(value.map_id) || value.map_id <= 0 ||
    !isFiniteNumber(value.revision) || !Number.isInteger(value.revision) || value.revision <= 0 ||
    !isFiniteNumber(value.timestamp_ms) || value.timestamp_ms <= 0 ||
    !isFiniteNumber(value.feature_count) || !Number.isInteger(value.feature_count) ||
    value.feature_count <= 0 || value.feature_count > 256 ||
    !isFiniteNumber(value.received_feature_count) || !Number.isInteger(value.received_feature_count) ||
    value.received_feature_count < 0 || value.received_feature_count > value.feature_count ||
    typeof value.complete !== "boolean" ||
    value.complete !== (value.received_feature_count === value.feature_count) ||
    value.features.length > value.received_feature_count ||
    !value.features.every(isEnvironmentMapFeature)) return false;
  const ids = value.features.map(feature => (feature as Record<string, unknown>).feature_id);
  return new Set(ids).size === ids.length;
}

function isPerceptionObstacle(value: unknown): boolean {
  return isRecord(value) && isFiniteNumber(value.source_id) &&
    Number.isInteger(value.source_id) && value.source_id > 0 &&
    isFiniteNumber(value.detection_index) && Number.isInteger(value.detection_index) &&
    value.detection_index >= 0 && isFiniteNumber(value.frame_id) &&
    Number.isInteger(value.frame_id) && value.frame_id > 0 &&
    isFiniteNumber(value.capture_timestamp_ms) && value.capture_timestamp_ms > 0 &&
    isFiniteNumber(value.valid_until_ms) &&
    value.valid_until_ms > value.capture_timestamp_ms &&
    isFiniteNumber(value.class_id) && Number.isInteger(value.class_id) &&
    value.class_id >= 0 && isFiniteNumber(value.confidence) &&
    value.confidence >= 0 && value.confidence <= 1 &&
    isEnuVector(value.center_enu_m) && isFiniteNumber(value.radius_m) &&
    value.radius_m > 0;
}

function isTrajectoryWorldModel(value: unknown): value is TrajectoryWorldModelSnapshot {
  if (!isRecord(value) || value.version !== 1 ||
    value.model !== "RECENT_MOTION_TREND_CA_V1" ||
    !isFiniteNumber(value.generated_at_ms) || value.generated_at_ms <= 0 ||
    !isFiniteNumber(value.history_window_ms) || value.history_window_ms <= 0 ||
    !isFiniteNumber(value.horizon_ms) || value.horizon_ms < 2000 || value.horizon_ms > 10000 ||
    !isFiniteNumber(value.step_ms) || value.step_ms < 20 || value.step_ms > value.horizon_ms ||
    value.horizon_ms % value.step_ms !== 0 || !Array.isArray(value.tracks) ||
    value.tracks.length > 16) return false;
  const horizon = value.horizon_ms, step = value.step_ms, historyWindow = value.history_window_ms;
  const ids = new Set<number>();
  for (const track of value.tracks) {
    if (!isRecord(track) || !isFiniteNumber(track.uav_id) ||
      !Number.isInteger(track.uav_id) || track.uav_id <= 0 || ids.has(track.uav_id) ||
      !isFiniteNumber(track.source_timestamp_ms) || track.source_timestamp_ms <= 0 ||
      !isFiniteNumber(track.history_sample_count) || !Number.isInteger(track.history_sample_count) ||
      track.history_sample_count < 1 || track.history_sample_count > 1024 ||
      !isFiniteNumber(track.history_span_ms) || track.history_span_ms < 0 || track.history_span_ms > historyWindow ||
      !isEnuVector(track.estimated_velocity_enu_mps) ||
      !isEnuVector(track.estimated_acceleration_enu_mps2) ||
      !isFiniteNumber(track.fit_rmse_m) || track.fit_rmse_m < 0 ||
      !Array.isArray(track.points) || track.points.length < 2 || track.points.length > 512) return false;
    ids.add(track.uav_id);
    let previous = -1;
    if (track.points.length !== horizon / step + 1 || track.source_timestamp_ms > value.generated_at_ms) return false;
    for (let index = 0; index < track.points.length; ++index) {
      const point = track.points[index];
      if (!isRecord(point) || !isFiniteNumber(point.offset_ms) ||
        !Number.isInteger(point.offset_ms) || point.offset_ms !== index * step ||
        point.offset_ms > horizon || point.offset_ms <= previous ||
        !isEnuVector(point.position_enu_m)) return false;
      previous = point.offset_ms;
    }
    if ((track.points[0] as Record<string, unknown>).offset_ms !== 0 ||
      previous !== value.horizon_ms) return false;
  }
  return true;
}

export function isVisualizationSnapshot(
  value: unknown,
): value is VisualizationSnapshot {
  if (!isRecord(value)) return false;
  if (value.schema_version !== "1.0") return false;
  if (value.dds !== undefined && !isDdsDiagnostics(value.dds)) return false;
  if (value.simulation !== undefined && (!isSimulationMetadata(value.simulation)
    || value.data_mode !== "LIVE" || !isRecord(value.source) || value.source.kind !== "SIMULATION")) return false;
  if (!isFiniteNumber(value.timestamp_ms)) return false;
  if (value.environment_maps !== undefined &&
    (!Array.isArray(value.environment_maps) || !value.environment_maps.every(isEnvironmentMap))) return false;
  if (value.perception_obstacles !== undefined &&
    (!Array.isArray(value.perception_obstacles) ||
      !value.perception_obstacles.every(isPerceptionObstacle))) return false;
  if (value.trajectory_world_model !== undefined &&
    (!isTrajectoryWorldModel(value.trajectory_world_model) ||
      value.trajectory_world_model.generated_at_ms > value.timestamp_ms)) return false;
  if (value.source !== undefined) {
    const source = value.source;
    if (!isRecord(source)
      || !["DEMO", "SIMULATION", "REAL", "REPLAY", "UNSPECIFIED"].includes(String(source.kind))
      || typeof source.session_id !== "string" || !source.session_id
      || (source.generation !== undefined && (!isFiniteNumber(source.generation) || !Number.isInteger(source.generation) || source.generation < 0))
      || !["STARTING", "HEALTHY", "STALE", "FAILED", "STOPPED"].includes(String(source.state))
      || !(source.last_update_age_ms === null || (isFiniteNumber(source.last_update_age_ms) && source.last_update_age_ms >= 0))
      || !isFiniteNumber(source.stale_after_ms) || source.stale_after_ms <= 0) return false;
  }
  if (!["LIVE", "REPLAY", "DEMO"].includes(String(value.data_mode))) {
    return false;
  }
  if (
    !Array.isArray(value.uavs) ||
    !Array.isArray(value.alerts) ||
    !Array.isArray(value.system_status) ||
    !isSafetyEnvelope(value.safety_envelope)
  ) {
    return false;
  }

  return (
    value.uavs.every(isUav) &&
    value.alerts.every(isAlert) &&
    value.system_status.every(isSystemStatus)
  );
}

export function parseSnapshot(payload: string): VisualizationSnapshot | null {
  try {
    const candidate: unknown = JSON.parse(payload);
    return isVisualizationSnapshot(candidate) ? candidate : null;
  } catch {
    return null;
  }
}

export function appendSnapshot(
  frames: VisualizationSnapshot[],
  snapshot: VisualizationSnapshot,
  limit = MAX_HISTORY_FRAMES,
): VisualizationSnapshot[] {
  const next = [...frames, snapshot];
  return next.length > limit ? next.slice(next.length - limit) : next;
}

export function speedMagnitude(vector: EnuVector): number {
  return Math.sqrt(
    vector.east * vector.east +
      vector.north * vector.north +
      vector.up * vector.up,
  );
}

export function riskForUav(
  uav: UavSnapshot,
  alerts: AlertSnapshot[],
): RiskLevel {
  let level: RiskLevel = uav.monitoring?.risk_level ?? "UNKNOWN";
  for (const alert of alerts) {
    if (alert.self_id !== uav.uav_id && alert.peer_id !== uav.uav_id) continue;
    if (alert.risk_level === "CRITICAL") return "CRITICAL";
    if (alert.risk_level === "WARNING") level = "WARNING";
  }
  return level;
}

export function formatMetric(value: number | null | undefined, digits = 1): string {
  return value == null || !Number.isFinite(value) ? "--" : value.toFixed(digits);
}

export function formatClock(timestampMs: number): string {
  const date = new Date(timestampMs);
  if (Number.isNaN(date.getTime())) return "--:--:--";
  return new Intl.DateTimeFormat("zh-CN", {
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
    hour12: false,
  }).format(date);
}
