import type { VisualizationSnapshot } from "../types";

export function predictionFrame(time = 10000, separation = 12): VisualizationSnapshot {
  return { schema_version: "1.0", timestamp_ms: time, data_mode: "LIVE",
    source: { kind: "SIMULATION", session_id: "run-a", state: "HEALTHY", last_update_age_ms: 0, stale_after_ms: 300 },
    uavs: [1, 2].map((id, i) => ({ uav_id: id, state_timestamp_ms: time, state_age_ms: 0, status: "ONLINE",
      position_enu_m: { east: (i ? 1 : -1) * separation / 2, north: 0, up: 5 },
      velocity_enu_mps: { east: i ? -2 : 2, north: 0, up: 0 }, latest_command: null })),
    alerts: [], system_status: [], safety_envelope: { configured: true, horizontal_m: 3, vertical_m: 1, source: "test" } };
}
