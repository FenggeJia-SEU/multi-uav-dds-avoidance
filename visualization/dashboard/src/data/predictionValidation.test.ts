import { describe, expect, it } from "vitest";
import type { VisualizationSnapshot } from "../types";
import { predictionFrame } from "./predictionTestFixtures";
import { DEFAULT_PREDICTION, plus } from "./trajectoryPrediction";
import { validatePredictionHistory } from "./predictionValidation";

function flight(durationMs: number, change?: (frame: VisualizationSnapshot, elapsed: number) => void) {
  const frames: VisualizationSnapshot[] = [];
  for (let elapsed = 0; elapsed <= durationMs; elapsed += 100) {
    const frame = predictionFrame(10000 + elapsed);
    frame.uavs.forEach(u => { u.position_enu_m = plus(u.position_enu_m, u.velocity_enu_mps, elapsed / 1000); });
    change?.(frame, elapsed); frames.push(frame);
  }
  return frames;
}
const validate = (frames: VisualizationSnapshot[]) => validatePredictionHistory(frames, DEFAULT_PREDICTION);

describe("prediction validation uses subsequent observations only", () => {
  it("leaves forecasts pending until their target time and scores constant motion exactly", () => {
    const frames = flight(3000);
    expect(validate([])).toMatchObject({ matched: 0, pending: 0, rmseM: null, coverage: null });
    expect(validate(frames.slice(0, 20))).toMatchObject({ matched: 0, pending: 4, rmseM: null });
    expect(validate(frames.slice(0, 21))).toMatchObject({ matched: 2, pending: 4, rmseM: 0, coverage: 1 });
    expect(validate(frames)).toMatchObject({ matched: 4, maximumErrorM: 0, rmseM: 0, coverage: 1 });
  });
  it("measures a later deviation without rewriting the original forecast", () => {
    const frames = flight(2000, (f, t) => { if (t === 2000) f.uavs[0].position_enu_m.north += 3; });
    expect(validate(frames.slice(0, -1)).matched).toBe(0);
    const e = validate(frames);
    expect(e.rmseM).toBeCloseTo(Math.sqrt(4.5));
    expect(e.maximumErrorM).toBe(3); expect(e.coverage).toBe(0.5);
  });
  it("matches real sample time, including state age, instead of treating extrapolation as truth", () => {
    const frames = flight(2200, (f, t) => {
      if (t < 2000) return;
      f.uavs.forEach(u => { u.state_timestamp_ms -= 100; u.state_age_ms = 100;
        u.position_enu_m = plus(u.position_enu_m, u.velocity_enu_mps, -0.1); });
    });
    expect(validate(frames.slice(0, 21)).matched).toBe(0);
    expect(validate(frames).matched).toBe(2);
    expect(validate(frames).rmseM).toBeCloseTo(0, 10);
  });
  it("scores a delayed target sample at its actual timestamp within the 200ms window", () => {
    const frames = flight(2100).filter(f => f.timestamp_ms !== 12000);
    expect(validate(frames).rmseM).toBe(0);
    expect(validate(frames).matched).toBe(2);
    const late = flight(2400).filter(f => f.timestamp_ms < 12000 || f.timestamp_ms >= 12300);
    expect(validate(late)).toMatchObject({ matched: 0, unmatched: 2 });
  });
  it("does not score stale, missing, regressing or disconnected vehicle observations", () => {
    for (const change of [
      (f: VisualizationSnapshot) => { f.uavs[0].status = "STALE"; },
      (f: VisualizationSnapshot) => { f.uavs.shift(); },
      (f: VisualizationSnapshot) => { f.uavs[0].state_timestamp_ms -= 200; f.uavs[0].state_age_ms = 200; },
    ]) {
      const frames = flight(2000, (f, t) => { if (t === 2000) change(f); });
      expect(validate(frames)).toMatchObject({ matched: 1, unmatched: 2 });
    }
    const stopped = flight(2000, (f, t) => { if (t === 2000) f.source!.state = "STOPPED"; });
    expect(validate(stopped)).toMatchObject({ matched: 0, pending: 0, unmatched: 4 });
  });
  it("resets statistics across source sessions, safety profiles and frame clock regressions", () => {
    const old = flight(3000);
    for (const change of [
      (f: VisualizationSnapshot) => { f.source!.session_id = "run-b"; },
      (f: VisualizationSnapshot) => { f.safety_envelope.horizontal_m = 4; },
      (f: VisualizationSnapshot) => { f.data_mode = "DEMO"; },
    ]) {
      const next = predictionFrame(13100); change(next);
      expect(validate([...old, next])).toMatchObject({ matched: 0, startMs: 13100, entries: [] });
    }
    expect(validate([...old, predictionFrame(10000)])).toMatchObject({ matched: 0, startMs: 10000 });
  });
  it("ignores duplicate frame timestamps and does not mutate history", () => {
    const frames = flight(3000), before = JSON.stringify(frames);
    const duplicate = frames.flatMap(f => [f, f]);
    expect(validate(duplicate)).toEqual(validate(frames));
    expect(JSON.stringify(frames)).toBe(before);
  });
});

describe("sampled intrusion and warning lead-time evidence", () => {
  it("records a single head-on entry with advance warning using the visible prefix", () => {
    const frames = flight(5000);
    expect(validate(frames.slice(0, 23)).entries).toHaveLength(0);
    expect(validate(frames).entries).toEqual([{ pair: "1:2", atMs: 12300, leadS: 2.3, outcome: "ADVANCE" }]);
  });
  it("distinguishes an already-overlapping first frame from a missed early warning", () => {
    expect(validate([predictionFrame(10000, 2)]).entries[0]).toMatchObject({ leadS: null, outcome: "INITIAL" });
    const frames = flight(1500, (f, t) => {
      f.uavs.forEach((u, i) => { u.velocity_enu_mps.east = 0; u.position_enu_m.east = (i ? 1 : -1) * (t >= 1000 ? 1 : 6); });
    });
    expect(validate(frames).entries).toEqual([{ pair: "1:2", atMs: 11000, leadS: 0, outcome: "NO_ADVANCE" }]);
  });
  it("labels warnings without a later intrusion as unconfirmed, not automatically false positives", () => {
    const frames = flight(6000, (f, t) => {
      if (!t) return;
      f.uavs.forEach((u, i) => { u.velocity_enu_mps.east = 0; u.position_enu_m.east = i ? 6 : -6; });
    });
    expect(validate(frames)).toMatchObject({ unconfirmedWarnings: 1, entries: [], pendingWarnings: 0 });
  });
  it("cancels evidence on a gap and does not credit warnings across the missing history", () => {
    const frames = flight(2500).filter(f => f.timestamp_ms === 10000 || f.timestamp_ms >= 12400);
    const e = validate(frames);
    expect(e.interruptedWarnings).toBe(1); expect(e.unmatched).toBe(2);
    expect(e.entries[0]).toMatchObject({ leadS: null, outcome: "INITIAL" });
  });
  it("does not verify intrusion with asynchronous or extrapolated ground-truth positions", () => {
    const frames = flight(3500, (f, t) => {
      if (!t) return;
      f.uavs[0].state_timestamp_ms -= 200; f.uavs[0].state_age_ms = 200;
      f.uavs[0].position_enu_m = plus(f.uavs[0].position_enu_m, f.uavs[0].velocity_enu_mps, -0.2);
    });
    const e = validate(frames);
    expect(e.entries).toHaveLength(0);
    expect(e.interruptedWarnings).toBe(1); expect(e.pendingWarnings).toBe(0);
  });
  it("does not infer intrusion thresholds for an unconfigured CSV input", () => {
    const frames = flight(4000, f => { f.data_mode = "REPLAY";
      f.safety_envelope = { configured: false, horizontal_m: null, vertical_m: null, source: "NOT_CONFIGURED" }; });
    expect(validate(frames)).toMatchObject({ entries: [], pendingWarnings: 0, matched: 6, rmseM: 0 });
  });
});
