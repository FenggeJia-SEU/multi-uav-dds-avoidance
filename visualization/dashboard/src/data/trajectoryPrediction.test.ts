import { describe, expect, it } from "vitest";
import type { VisualizationSnapshot } from "../types";
import { cylinderEntry, DEFAULT_PREDICTION, insideEnvelope, predictTrajectory, uncertaintyRadius } from "./trajectoryPrediction";

import { predictionFrame } from "./predictionTestFixtures";

describe("constant-velocity trajectory and cylindrical warning", () => {
  it("finds a head-on CPA and an earlier safety-envelope entry", () => {
    const p = predictTrajectory(predictionFrame());
    expect(p.status).toBe("READY"); expect(p.pairs[0].tcpaS).toBe(3);
    expect(p.pairs[0].dcpaM).toBe(0); expect(p.pairs[0].entryS).toBe(2.25);
    expect(p.pairs[0].selfCpa).toEqual({ east: 0, north: 0, up: 5 });
    expect(p.pairs[0].risk).toBe("WARNING");
  });
  it("handles a crossing encounter and three independent pairs", () => {
    const frame = predictionFrame();
    frame.uavs[1].position_enu_m = { east: 0, north: -6, up: 5 };
    frame.uavs[1].velocity_enu_mps = { east: 0, north: 2, up: 0 };
    const p = predictTrajectory(frame).pairs[0];
    expect(p.tcpaS).toBe(3); expect(p.dcpaM).toBeCloseTo(0);
    frame.uavs.push({ ...frame.uavs[1], uav_id: 3 });
    expect(predictTrajectory(frame).pairs).toHaveLength(3);
  });
  it("clamps CPA to now for diverging and parallel pairs", () => {
    const frame = predictionFrame(); frame.uavs.forEach(u => { u.velocity_enu_mps.east *= -1; });
    expect(predictTrajectory(frame).pairs[0]).toMatchObject({ tcpaS: 0, entryS: null, risk: "CLEAR" });
    frame.uavs[1].velocity_enu_mps.east = frame.uavs[0].velocity_enu_mps.east;
    expect(predictTrajectory(frame).pairs[0]).toMatchObject({ tcpaS: 0, dcpaM: 12, entryS: null });
  });
  it("clamps distant CPA to the selected lookahead and detects current overlap", () => {
    expect(predictTrajectory(predictionFrame(10000, 40)).pairs[0]).toMatchObject({ tcpaS: 4, dcpaM: 24, entryS: null });
    expect(predictTrajectory(predictionFrame(10000, 2)).pairs[0]).toMatchObject({ tcpaS: 0.5, entryS: 0, risk: "INTRUSION" });
  });
  it("finds cylindrical overlap away from the 3D minimum", () => {
    const r = { east: 0, north: 0, up: 10 }, v = { east: 1, north: 0, up: -2 };
    expect(cylinderEntry(r, v, 5, 1, 0, 6)).toBe(4.5);
    // 3D CPA occurs at 4s with |vertical|=2m: testing only CPA would miss entry.
    expect(insideEnvelope({ east: 4, north: 0, up: 2 }, { east: 0, north: 0, up: 0 }, 5, 1)).toBe(false);
  });
  it("requires simultaneous horizontal and vertical overlap, including tangency", () => {
    expect(cylinderEntry({ east: -6, north: 0, up: 10 }, { east: 2, north: 0, up: -1 }, 1, 1, 0, 12)).toBeNull();
    expect(cylinderEntry({ east: -2, north: 3, up: 0 }, { east: 1, north: 0, up: 0 }, 3, 1, 0, 4)).toBe(2);
    const frame = predictionFrame(); frame.uavs[1].position_enu_m.up = 100;
    expect(predictTrajectory(frame).pairs[0].entryS).toBeNull();
  });
  it("preserves measured inputs and produces separate time-indexed forecasts", () => {
    const frame = predictionFrame(), before = JSON.stringify(frame);
    const p = predictTrajectory(frame);
    expect(p.vehicles[0].points).toHaveLength(17);
    expect(p.vehicles[0].points[16].position.east).toBe(2);
    expect(JSON.stringify(frame)).toBe(before);
  });
});

describe("DDS age, provenance and uncertainty", () => {
  it("uses the C++ history model instead of recomputing a constant-velocity mean in the browser", () => {
    const frame = predictionFrame();
    frame.trajectory_world_model = { version: 1, model: "RECENT_MOTION_TREND_CA_V1",
      generated_at_ms: frame.timestamp_ms, history_window_ms: 3000, horizon_ms: 7000, step_ms: 250,
      tracks: frame.uavs.map((uav, vehicleIndex) => ({ uav_id: uav.uav_id,
        source_timestamp_ms: uav.state_timestamp_ms, history_sample_count: 8, history_span_ms: 700,
        estimated_velocity_enu_mps: { ...uav.velocity_enu_mps },
        estimated_acceleration_enu_mps2: { east: vehicleIndex ? -0.5 : 0.5, north: 0, up: 0 },
        fit_rmse_m: 0.03,
        points: Array.from({ length: 29 }, (_, pointIndex) => {
          const seconds = pointIndex / 4, acceleration = vehicleIndex ? -0.5 : 0.5;
          return { offset_ms: pointIndex * 250, position_enu_m: {
            east: uav.position_enu_m.east + uav.velocity_enu_mps.east * seconds + 0.5 * acceleration * seconds * seconds,
            north: uav.position_enu_m.north, up: uav.position_enu_m.up } };
        }) })) };
    const prediction = predictTrajectory(frame);
    expect(prediction.source).toBe("CPP_WORLD_MODEL");
    expect(prediction.reason).toContain("C++ 历史轨迹世界模型");
    expect(prediction.vehicles[0]).toMatchObject({ historySamples: 8, historySpanMs: 700, fitRmseM: 0.03 });
    expect(prediction.vehicles[0].points[8].position.east).toBe(-1);
    expect(prediction.vehicles[0].points[8].radiusM).toBeCloseTo(
      uncertaintyRadius(0, 2, DEFAULT_PREDICTION) + 0.03);
    expect(prediction.pairs[0].tcpaS).toBeLessThan(3);
  });
  it("aligns asynchronous states to one frame time without adding reported age twice", () => {
    const frame = predictionFrame(); frame.uavs[0].state_timestamp_ms -= 200; frame.uavs[0].state_age_ms = 200;
    const p = predictTrajectory(frame, DEFAULT_PREDICTION, { elapsedMs: 50, streamState: "CONNECTED" });
    expect(p.vehicles[0].ageMs).toBe(250); expect(p.vehicles[0].position.east).toBe(-5.5);
    expect(p.vehicles[1].position.east).toBe(5.9); expect(p.pairs[0].tcpaS).toBeCloseTo(2.85);
    expect(frame.uavs[0].state_age_ms).toBe(200);
  });
  it("admits exactly 300ms and withdraws older states, including no-frame residence time", () => {
    const frame = predictionFrame();
    expect(predictTrajectory(frame, DEFAULT_PREDICTION, { elapsedMs: 300 }).status).toBe("READY");
    expect(predictTrajectory(frame, DEFAULT_PREDICTION, { elapsedMs: 301 }).status).toBe("UNAVAILABLE");
    frame.uavs[0].state_timestamp_ms -= 301;
    const p = predictTrajectory(frame); expect(p.status).toBe("PARTIAL"); expect(p.pairs).toHaveLength(0);
    expect(p.excluded[0].uavId).toBe(1);
  });
  it("withdraws live forecasts on disconnect but preserves healthy historical-frame analysis", () => {
    const frame = predictionFrame();
    expect(predictTrajectory(frame, DEFAULT_PREDICTION, { streamState: "DISCONNECTED" }).vehicles).toHaveLength(0);
    expect(predictTrajectory(frame, DEFAULT_PREDICTION, { historical: true, streamState: "DISCONNECTED", elapsedMs: 99999 }).vehicles).toHaveLength(2);
    frame.source!.state = "FAILED";
    expect(predictTrajectory(frame, DEFAULT_PREDICTION, { historical: true }).vehicles).toHaveLength(0);
  });
  it("handles missing provenance, future/invalid ages, duplicate IDs and invalid kinematics", () => {
    const missing = predictionFrame(); delete missing.source;
    expect(predictTrajectory(missing).status).toBe("UNAVAILABLE");
    for (const mutate of [
      (f: VisualizationSnapshot) => { f.uavs[0].state_timestamp_ms += 1; },
      (f: VisualizationSnapshot) => { f.uavs[0].state_age_ms = -1; },
      (f: VisualizationSnapshot) => { f.uavs[0].velocity_enu_mps.up = Infinity; },
      (f: VisualizationSnapshot) => { f.uavs[0].position_enu_m.east = 1e300; },
    ]) { const frame = predictionFrame(); mutate(frame); expect(predictTrajectory(frame).status).toBe("PARTIAL"); }
    const duplicate = predictionFrame(); duplicate.uavs[1].uav_id = 1;
    expect(predictTrajectory(duplicate).vehicles).toHaveLength(0);
  });
  it("uses shorter configured deadlines but never uses Topic counters as per-UAV loss", () => {
    const frame = predictionFrame();
    frame.dds = { available: true, domain_id: 84, observer_id: 64010, observed_at_ms: frame.timestamp_ms,
      observer_uptime_ms: 1000, events: [], topics: [{ name: "UAV_STATE", samples_total: 100,
        last_received_ms: frame.timestamp_ms, last_source_timestamp_ms: frame.timestamp_ms, last_receive_age_ms: 0,
        reader_qos: { reliability: "BEST_EFFORT", durability: "VOLATILE", history: "KEEP_LAST", history_depth: 1,
          deadline_ms: 100, liveliness: "AUTOMATIC", lease_ms: 1000 }, writer_qos: null,
        qos_events_supported: true, deadline_missed_total: 7, liveliness_changes_total: 2, liveliness_alive: false,
        alive_writers: 1, not_alive_writers: 1 }] };
    expect(predictTrajectory(frame).status).toBe("READY");
    frame.uavs[0].state_age_ms = 101;
    expect(predictTrajectory(frame)).toMatchObject({ status: "PARTIAL", freshnessMs: 100, deadlineMs: 100 });
  });
  it("grows bounds with age, lookahead and maneuver assumption without claiming probability", () => {
    const a = uncertaintyRadius(0, 2, DEFAULT_PREDICTION);
    expect(uncertaintyRadius(200, 2, DEFAULT_PREDICTION)).toBeGreaterThan(a);
    expect(uncertaintyRadius(0, 4, DEFAULT_PREDICTION)).toBeGreaterThan(a);
    expect(uncertaintyRadius(0, 2, { horizonS: 4, model: "maneuver" })).toBeGreaterThan(a);
    const frame = predictionFrame(10000, 12); frame.uavs[1].position_enu_m.north = 4;
    expect(predictTrajectory(frame).pairs[0]).toMatchObject({ entryS: null, risk: "POSSIBLE" });
  });
  it("does not invent safety thresholds for DEMO/CSV or interpret them as live DDS", () => {
    const frame = predictionFrame(); frame.data_mode = "DEMO"; delete frame.source;
    frame.safety_envelope = { configured: false, horizontal_m: null, vertical_m: null, source: "NOT_CONFIGURED" };
    expect(predictTrajectory(frame).pairs[0]).toMatchObject({ tcpaS: 3, risk: "UNKNOWN", entryS: null });
    frame.data_mode = "REPLAY";
    expect(predictTrajectory(frame, DEFAULT_PREDICTION, { elapsedMs: 999999 }).vehicles).toHaveLength(2);
  });
  it("bounds the user settings and treats an empty fleet as unavailable", () => {
    expect(() => predictTrajectory(predictionFrame(), { horizonS: 100, model: "smooth" })).toThrow();
    const frame = predictionFrame(); frame.uavs = [];
    expect(predictTrajectory(frame).status).toBe("UNAVAILABLE");
  });
});
