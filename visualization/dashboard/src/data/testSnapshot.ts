import type { VisualizationSnapshot } from "../types";

// Shared protocol fixture for Vitest only. Production modules do not import it.
export function makeTestSnapshot(
  sequence: number,
  timestampMs: number,
): VisualizationSnapshot {
  const uavs = [1, 2, 3].map((uavId, index) => ({
    uav_id: uavId,
    state_timestamp_ms: timestampMs,
    state_age_ms: 0,
    status: "ONLINE" as const,
    position_enu_m: { east: index - 1, north: index * 0.5, up: 1 },
    velocity_enu_mps: { east: 0.1, north: 0, up: 0 },
    target_position_enu_m: { east: index, north: index * 0.5, up: 1 },
    latest_command: {
      timestamp_ms: timestampMs,
      active: true,
      desired_velocity_enu_mps: { east: 0.1, north: 0, up: 0 },
    },
    monitoring: {
      planner: "TEST_FIXTURE",
      mode: 0,
      risk_level: "NONE" as const,
      tcpa_s: null,
      dcpa_m: null,
      min_separation_m: 1.0,
      drop_count: 0,
      compute_time_ms: 0.1,
    },
  }));
  return {
    schema_version: "1.0",
    timestamp_ms: timestampMs,
    data_mode: "DEMO",
    uavs,
    alerts: [],
    system_status: [{
      reporter_id: 9000,
      sequence_number: sequence + 1,
      timestamp_ms: timestampMs,
      health_level: "HEALTHY",
      experiment_running: true,
      communication_healthy: true,
      active_uav_count: uavs.length,
      stale_uav_count: 0,
      dropped_state_count: 0,
      max_state_age_ms: 0,
      max_compute_time_ms: 0.1,
    }],
    safety_envelope: {
      configured: false,
      horizontal_m: null,
      vertical_m: null,
      source: "NOT_CONFIGURED",
    },
  };
}
