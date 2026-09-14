import { describe, expect, it } from "vitest";
import {
  appendSnapshot,
  formatMetric,
  isVisualizationSnapshot,
  parseSnapshot,
  riskForUav,
  speedMagnitude,
} from "./snapshot";
import { makeTestSnapshot } from "./testSnapshot";
import { defaultEnvironmentMaps } from "./environmentMap";

describe("visualization snapshot contract", () => {
  it("accepts a complete schema 1.0 protocol fixture", () => {
    const snapshot = makeTestSnapshot(3, 1700000000000);
    expect(isVisualizationSnapshot(snapshot)).toBe(true);
    expect(parseSnapshot(JSON.stringify(snapshot))).toEqual(snapshot);
  });

  it("rejects unsupported, malformed and non-finite frames", () => {
    const unsupported = { ...makeTestSnapshot(0, 1), schema_version: "2.0" };
    const malformed = makeTestSnapshot(0, 1) as unknown as {
      uavs: Array<{ position_enu_m: { east: number } }>;
    };
    malformed.uavs[0].position_enu_m.east = Number.NaN;

    expect(isVisualizationSnapshot(unsupported)).toBe(false);
    expect(isVisualizationSnapshot(malformed)).toBe(false);
    expect(parseSnapshot("not json")).toBeNull();
  });

  it("rejects malformed nested alert and system status fields", () => {
    const alert = makeTestSnapshot(90, 1);
    alert.alerts.push({ self_id: 1, peer_id: 2, sequence_number: 1,
      alert_timestamp_ms: 1, active: true, risk_level: "WARNING", tcpa_s: 1,
      dcpa_3d_m: 1, horizontal_separation_m: 1, vertical_separation_m: 0 });
    alert.alerts[0].tcpa_s = Number.POSITIVE_INFINITY;
    const status = makeTestSnapshot(0, 1);
    status.system_status[0].communication_healthy = "yes" as unknown as boolean;

    expect(isVisualizationSnapshot(alert)).toBe(false);
    expect(isVisualizationSnapshot(status)).toBe(false);
  });

  it("requires both positive values for a configured safety envelope", () => {
    const snapshot = makeTestSnapshot(0, 1);
    snapshot.safety_envelope = {
      configured: true,
      horizontal_m: 5,
      vertical_m: null,
      source: "RUNTIME_CONFIG",
    };
    expect(isVisualizationSnapshot(snapshot)).toBe(false);
  });

  it("keeps old snapshots compatible and rejects inconsistent map revisions", () => {
    const legacy = makeTestSnapshot(0, 1);
    delete legacy.environment_maps;
    expect(isVisualizationSnapshot(legacy)).toBe(true);

    const incomplete = makeTestSnapshot(0, 1);
    incomplete.environment_maps = defaultEnvironmentMaps(1);
    incomplete.environment_maps![0].complete = false;
    expect(isVisualizationSnapshot(incomplete)).toBe(false);

    const duplicate = makeTestSnapshot(0, 1);
    duplicate.environment_maps = defaultEnvironmentMaps(1);
    duplicate.environment_maps![0].features[1].feature_id = 1;
    expect(isVisualizationSnapshot(duplicate)).toBe(false);
  });

  it("accepts fresh projected detections and rejects malformed obstacle geometry", () => {
    const snapshot = makeTestSnapshot(0, 1000);
    snapshot.perception_obstacles = [{ source_id: 1, detection_index: 0,
      frame_id: 4, capture_timestamp_ms: 1000, valid_until_ms: 1600,
      class_id: 1, confidence: 0.9,
      center_enu_m: { east: 1, north: 2, up: 0 }, radius_m: 0.06 }];
    expect(isVisualizationSnapshot(snapshot)).toBe(true);
    snapshot.perception_obstacles[0].radius_m = 0;
    expect(isVisualizationSnapshot(snapshot)).toBe(false);
  });

  it("accepts a bounded C++ trajectory model and rejects an incomplete grid", () => {
    const snapshot = makeTestSnapshot(0, 1000);
    snapshot.trajectory_world_model = { version: 1, model: "RECENT_MOTION_TREND_CA_V1",
      generated_at_ms: 1000, history_window_ms: 3000, horizon_ms: 2000, step_ms: 1000,
      tracks: [{ uav_id: 1, source_timestamp_ms: 1000, history_sample_count: 3,
        history_span_ms: 200, estimated_velocity_enu_mps: { east: 1, north: 0, up: 0 },
        estimated_acceleration_enu_mps2: { east: 0, north: 0, up: 0 }, fit_rmse_m: 0.02,
        points: [0, 1000, 2000].map(offset_ms => ({ offset_ms,
          position_enu_m: { east: offset_ms / 1000, north: 0, up: 5 } })) }] };
    expect(isVisualizationSnapshot(snapshot)).toBe(true);
    snapshot.trajectory_world_model.tracks[0].points.pop();
    expect(isVisualizationSnapshot(snapshot)).toBe(false);
  });
});

describe("dashboard data helpers", () => {
  it("bounds local history to the requested frame limit", () => {
    const frames = [0, 1, 2].map((tick) => makeTestSnapshot(tick, tick));
    const result = appendSnapshot(frames, makeTestSnapshot(3, 3), 3);
    expect(result.map((frame) => frame.timestamp_ms)).toEqual([1, 2, 3]);
  });

  it("promotes pair alerts over per-UAV monitoring risk", () => {
    const snapshot = makeTestSnapshot(0, 1);
    snapshot.alerts.push({
      self_id: 1,
      peer_id: 2,
      sequence_number: 1,
      alert_timestamp_ms: 1,
      active: true,
      risk_level: "CRITICAL",
      tcpa_s: 1,
      dcpa_3d_m: 1,
      horizontal_separation_m: 1,
      vertical_separation_m: 0,
    });
    expect(riskForUav(snapshot.uavs[0], snapshot.alerts)).toBe("CRITICAL");
    expect(riskForUav(snapshot.uavs[2], snapshot.alerts)).toBe("NONE");
  });

  it("does not invent a safety envelope in a protocol fixture", () => {
    const snapshot = makeTestSnapshot(0, 1);
    expect(snapshot.safety_envelope).toEqual({
      configured: false,
      horizontal_m: null,
      vertical_m: null,
      source: "NOT_CONFIGURED",
    });
  });

  it("formats missing metrics and computes 3D speed", () => {
    expect(formatMetric(null)).toBe("--");
    expect(speedMagnitude({ east: 3, north: 4, up: 12 })).toBe(13);
  });
});
