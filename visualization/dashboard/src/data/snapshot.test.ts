import { describe, expect, it } from "vitest";
import {
  appendSnapshot,
  formatMetric,
  isVisualizationSnapshot,
  makeDemoSnapshot,
  parseSnapshot,
  riskForUav,
  speedMagnitude,
} from "./snapshot";
import {
  DEMO_CYCLE_TICKS,
  DEMO_PLANNERS,
  DEMO_SCENARIOS,
} from "./demoScenario";

describe("visualization snapshot contract", () => {
  it("accepts a complete schema 1.0 demo snapshot", () => {
    const snapshot = makeDemoSnapshot(3, 1700000000000);
    expect(isVisualizationSnapshot(snapshot)).toBe(true);
    expect(parseSnapshot(JSON.stringify(snapshot))).toEqual(snapshot);
  });

  it("rejects unsupported, malformed and non-finite frames", () => {
    const unsupported = { ...makeDemoSnapshot(0, 1), schema_version: "2.0" };
    const malformed = makeDemoSnapshot(0, 1) as unknown as {
      uavs: Array<{ position_enu_m: { east: number } }>;
    };
    malformed.uavs[0].position_enu_m.east = Number.NaN;

    expect(isVisualizationSnapshot(unsupported)).toBe(false);
    expect(isVisualizationSnapshot(malformed)).toBe(false);
    expect(parseSnapshot("not json")).toBeNull();
  });

  it("rejects malformed nested alert and system status fields", () => {
    const alert = makeDemoSnapshot(90, 1);
    expect(alert.alerts.length).toBeGreaterThan(0);
    alert.alerts[0].tcpa_s = Number.POSITIVE_INFINITY;
    const status = makeDemoSnapshot(0, 1);
    status.system_status[0].communication_healthy = "yes" as unknown as boolean;

    expect(isVisualizationSnapshot(alert)).toBe(false);
    expect(isVisualizationSnapshot(status)).toBe(false);
  });

  it("requires both positive values for a configured safety envelope", () => {
    const snapshot = makeDemoSnapshot(0, 1);
    snapshot.safety_envelope = {
      configured: true,
      horizontal_m: 5,
      vertical_m: null,
      source: "RUNTIME_CONFIG",
    };
    expect(isVisualizationSnapshot(snapshot)).toBe(false);
  });

  it("keeps old snapshots compatible and rejects inconsistent map revisions", () => {
    const legacy = makeDemoSnapshot(0, 1);
    delete legacy.environment_maps;
    expect(isVisualizationSnapshot(legacy)).toBe(true);

    const incomplete = makeDemoSnapshot(0, 1);
    incomplete.environment_maps![0].complete = false;
    expect(isVisualizationSnapshot(incomplete)).toBe(false);

    const duplicate = makeDemoSnapshot(0, 1);
    duplicate.environment_maps![0].features[1].feature_id = 1;
    expect(isVisualizationSnapshot(duplicate)).toBe(false);
  });
});

describe("dashboard data helpers", () => {
  it("bounds local history to the requested frame limit", () => {
    const frames = [0, 1, 2].map((tick) => makeDemoSnapshot(tick, tick));
    const result = appendSnapshot(frames, makeDemoSnapshot(3, 3), 3);
    expect(result.map((frame) => frame.timestamp_ms)).toEqual([1, 2, 3]);
  });

  it("promotes pair alerts over per-UAV monitoring risk", () => {
    const snapshot = makeDemoSnapshot(0, 1, "THREE_UAV", "ORCA");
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

  it("does not invent a safety envelope in fallback demo data", () => {
    const snapshot = makeDemoSnapshot(0, 1);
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

describe("bounded scenario laboratory", () => {
  it("covers every agreed standard scenario with the required fleet size", () => {
    for (const scenario of DEMO_SCENARIOS) {
      const snapshot = makeDemoSnapshot(0, 1, scenario.id, "ORCA");
      expect(isVisualizationSnapshot(snapshot)).toBe(true);
      expect(snapshot.uavs).toHaveLength(scenario.id === "THREE_UAV" ? 3 : 2);
      expect(snapshot.uavs.every((uav) => uav.target_position_enu_m)).toBe(true);
    }
  });

  it("switches across all implemented planner labels", () => {
    for (const planner of DEMO_PLANNERS) {
      const snapshot = makeDemoSnapshot(45, 1, "HEAD_ON", planner.id);
      expect(snapshot.uavs[0].monitoring?.planner).toBe(planner.id);
      expect(isVisualizationSnapshot(snapshot)).toBe(true);
    }
  });

  it("holds at the goal and restarts without unbounded position growth", () => {
    const start = makeDemoSnapshot(0, 1, "RECOVERY", "DELAY_AWARE_ORCA");
    const hold = makeDemoSnapshot(200, 2, "RECOVERY", "DELAY_AWARE_ORCA");
    const repeated = makeDemoSnapshot(
      DEMO_CYCLE_TICKS,
      3,
      "RECOVERY",
      "DELAY_AWARE_ORCA",
    );

    expect(hold.uavs.every((uav) => speedMagnitude(uav.velocity_enu_mps) === 0)).toBe(true);
    expect(repeated.uavs.map((uav) => uav.position_enu_m)).toEqual(
      start.uavs.map((uav) => uav.position_enu_m),
    );
    for (const snapshot of [start, hold, repeated]) {
      expect(snapshot.uavs.every(
        (uav) => Math.abs(uav.position_enu_m.east) <= 26,
      )).toBe(true);
    }
  });
});
