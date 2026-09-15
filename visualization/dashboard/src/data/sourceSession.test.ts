import { describe, expect, it } from "vitest";
import { parseSnapshot } from "./snapshot";
import { makeTestSnapshot } from "./testSnapshot";
import { ageLiveSnapshot, emptySnapshot, historyReducer, initialHistory, matchesSource,
  observedHealth, SOURCE_LABELS, sourceStreamState, trajectorySegments } from "./sourceSession";
import { defaultEnvironmentMaps } from "./environmentMap";
import type { VisualizationSnapshot } from "../types";

export function realFrame(timestamp = 1000, session = "test-session"): VisualizationSnapshot {
  return { ...makeTestSnapshot(0, timestamp), data_mode: "LIVE",
    source: { kind: "REAL", session_id: session, state: "HEALTHY", last_update_age_ms: 0, stale_after_ms: 300 } };
}

describe("source identity and truthful status", () => {
  it("offers only live DDS sources in the source switch", () => {
    expect(Object.keys(SOURCE_LABELS)).toEqual(["SIMULATION", "REAL"]);
  });
  it("requires explicitly declared real or simulated origin", () => {
    expect(matchesSource(realFrame(), "REAL")).toBe(true);
    expect(matchesSource(realFrame(), "SIMULATION")).toBe(false);
    expect(matchesSource(makeTestSnapshot(0, 1), "REAL")).toBe(false);
    const legacy = realFrame(); delete legacy.source;
    expect(matchesSource(legacy, "REAL")).toBe(false);
    const mislabeled = realFrame(); mislabeled.data_mode = "DEMO";
    expect(matchesSource(mislabeled, "REAL")).toBe(false);
  });
  it("validates optional source metadata without breaking schema 1.0", () => {
    expect(parseSnapshot(JSON.stringify(realFrame()))).not.toBeNull();
    const invalid = realFrame(); invalid.source!.stale_after_ms = -1;
    expect(parseSnapshot(JSON.stringify(invalid))).toBeNull();
    expect(parseSnapshot(JSON.stringify({ ...realFrame(), source: { kind: "REAL" } }))).toBeNull();
  });
  it("starts remote views empty and never invents vehicles", () => {
    expect(emptySnapshot("REAL").uavs).toEqual([]);
    expect(emptySnapshot("SIMULATION").data_mode).toBe("LIVE");
  });
  it("distinguishes a failed feed and stale source heartbeats", () => {
    const snapshot = realFrame(); snapshot.source!.state = "STOPPED";
    expect(sourceStreamState(snapshot)).toBe("SOURCE_FAILED");
    snapshot.source!.state = "STALE";
    expect(sourceStreamState(snapshot)).toBe("STALLED");
  });
  it("ages a live vehicle using elapsed time without moving it or altering the recorded frame", () => {
    const snapshot = realFrame();
    const aged = ageLiveSnapshot(snapshot, 301);
    expect(aged.uavs[0].status).toBe("STALE");
    expect(aged.uavs[0].position_enu_m).toEqual(snapshot.uavs[0].position_enu_m);
    expect(snapshot.uavs[0].status).toBe("ONLINE");
    expect(ageLiveSnapshot(snapshot, 1, true).uavs[0].status).toBe("STALE");
  });
  it("does not treat a socket connection or an expired/future report as healthy DDS", () => {
    const snapshot = realFrame(); snapshot.system_status = [];
    expect(observedHealth(snapshot, "CONNECTED")).toBe("未知");
    snapshot.system_status = makeTestSnapshot(0, 1000).system_status;
    expect(observedHealth(snapshot, "CONNECTED")).toBe("正常");
    expect(observedHealth(snapshot, "DISCONNECTED")).toBe("未知");
    expect(observedHealth(snapshot, "CONNECTED", 5001)).toBe("未知");
    snapshot.system_status[0].timestamp_ms = 1001;
    expect(observedHealth(snapshot, "CONNECTED")).toBe("未知");
    expect(observedHealth(makeTestSnapshot(0, 1), "CONNECTED")).toBe("演示值");
  });
});

describe("bounded history and measured trajectories", () => {
  it("refreshes cached-frame freshness without filling history with gateway heartbeats", () => {
    const first = realFrame(1000); first.source!.generation = 1;
    let state = historyReducer(initialHistory, { type: "receive", snapshot: first });
    const heartbeat = realFrame(5000); heartbeat.source!.generation = 1;
    heartbeat.source!.state = "STALE";
    state = historyReducer(state, { type: "receive", snapshot: heartbeat });
    expect(state.live).toHaveLength(1);
    expect(state.live[0].source!.state).toBe("STALE");
    const next = realFrame(5100); next.source!.generation = 2;
    state = historyReducer(state, { type: "receive", snapshot: next });
    expect(state.live).toHaveLength(2);
  });
  it("keeps the selected paused snapshot fixed while more than a full buffer arrives", () => {
    let state = historyReducer(initialHistory, { type: "receive", snapshot: realFrame(1000) });
    state = historyReducer(state, { type: "pause" });
    const frozen = state.frozen;
    for (let i = 1; i <= 250; i++) state = historyReducer(state, { type: "receive", snapshot: realFrame(1000 + i) });
    expect(state.live).toHaveLength(180);
    expect(state.frozen).toBe(frozen);
    expect(state.frozen![state.cursor].timestamp_ms).toBe(1000);
    state = historyReducer(state, { type: "resume" });
    expect(state.frozen).toBeNull();
    expect(state.live[state.cursor].timestamp_ms).toBe(1250);
  });
  it("retains up to 900 frames for a surveyed sand-table patrol replay", () => {
    let state = initialHistory;
    for (let i = 0; i < 950; i++) {
      const snapshot = realFrame(1000 + i);
      snapshot.source!.kind = "SIMULATION";
      snapshot.environment_maps = defaultEnvironmentMaps(snapshot.timestamp_ms);
      state = historyReducer(state, { type: "receive", snapshot });
    }
    expect(state.live).toHaveLength(900);
    expect(state.live[0].timestamp_ms).toBe(1050);
  });
  it("clears trajectories after restart, reconnect, backwards replay time or a selection reset", () => {
    let state = historyReducer(initialHistory, { type: "receive", snapshot: realFrame(1000) });
    state = historyReducer(state, { type: "receive", snapshot: realFrame(1100) });
    expect(state.live).toHaveLength(2);
    state = historyReducer(state, { type: "receive", snapshot: realFrame(1200, "new-session") });
    expect(state.live).toHaveLength(1);
    state = historyReducer(state, { type: "receive", snapshot: realFrame(1300, "new-session"), reset: true });
    expect(state.live).toHaveLength(1);
    state = historyReducer(state, { type: "receive", snapshot: realFrame(1100, "new-session") });
    expect(state.live).toHaveLength(1);
    expect(historyReducer(state, { type: "reset" })).toEqual(initialHistory);
  });
  it("does not draw lines across stale samples, missing vehicles, timestamp rollback or long gaps", () => {
    const frames = [realFrame(1000), realFrame(1100), realFrame(1200), realFrame(1300), realFrame(1400)];
    frames[2].uavs[0].status = "STALE";
    expect(trajectorySegments(frames, 1).map((s) => s.length)).toEqual([2, 2]);
    frames[2].uavs = [];
    expect(trajectorySegments(frames, 1).map((s) => s.length)).toEqual([2, 2]);
    expect(trajectorySegments([realFrame(1000), realFrame(1100), realFrame(2000), realFrame(2100)], 1).map((s) => s.length)).toEqual([2, 2]);
    expect(trajectorySegments([realFrame(1000), realFrame(1100), realFrame(900), realFrame(1000)], 1).map((s) => s.length)).toEqual([2, 2]);
  });
});
