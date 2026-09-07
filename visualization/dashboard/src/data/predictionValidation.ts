import type { VisualizationSnapshot } from "../types";
import { distance, insideEnvelope, plus, predictTrajectory, uncertaintyRadius,
  type PredictionSettings, type VehiclePrediction } from "./trajectoryPrediction";

export interface EntryEvidence {
  pair: string; atMs: number; leadS: number | null; outcome: "ADVANCE" | "NO_ADVANCE" | "INITIAL";
}
export interface PredictionEvidence {
  matched: number; pending: number; unmatched: number; rmseM: number | null; maximumErrorM: number | null;
  coverage: number | null; entries: EntryEvidence[]; unconfirmedWarnings: number; pendingWarnings: number;
  interruptedWarnings: number; startMs: number | null; endMs: number | null;
}
interface Forecast { atMs: number; targetMs: number; vehicle: VehiclePrediction }
interface PairHistory { inside: boolean | null; observedMs: number; signature: string;
  firstWarningMs: number | null; lastWarningMs: number }

// Recompute on the visible prefix only. No future frame is available at issue time.
// Results are a retrospective observer experiment under the currently selected
// settings, not records of commands sent to a UAV or an unbounded flight log.
export function validatePredictionHistory(input: VisualizationSnapshot[], settings: PredictionSettings): PredictionEvidence {
  const session = (f: VisualizationSnapshot) => JSON.stringify([f.data_mode, f.source?.kind, f.source?.session_id,
    f.simulation?.run_id, f.safety_envelope]);
  let first = 0;
  for (let i = 1; i < input.length; ++i) {
    if (session(input[i]) !== session(input[i - 1]) || input[i].timestamp_ms < input[i - 1].timestamp_ms) first = i;
  }
  const frames = input.slice(first);
  const result: PredictionEvidence = { matched: 0, pending: 0, unmatched: 0, rmseM: null, maximumErrorM: null,
    coverage: null, entries: [], unconfirmedWarnings: 0, pendingWarnings: 0, interruptedWarnings: 0,
    startMs: frames[0]?.timestamp_ms ?? null, endMs: frames[frames.length - 1]?.timestamp_ms ?? null };
  let forecasts: Forecast[] = [], squaredError = 0, covered = 0, previousMs: number | null = null;
  const lastIssue = new Map<number, number>(), lastSample = new Map<number, number>();
  const pairs = new Map<string, PairHistory>();
  const cancelWarning = (state: PairHistory) => {
    if (state.firstWarningMs !== null) result.interruptedWarnings++;
    state.firstWarningMs = null; state.inside = null;
  };
  for (const frame of frames) {
    const now = frame.timestamp_ms;
    if (now === previousMs) continue;
    if (previousMs !== null && now - previousMs > 1000) {
      result.unmatched += forecasts.length; forecasts = [];
      pairs.forEach(cancelWarning);
    }
    previousMs = now;
    const prediction = predictTrajectory(frame, settings, { historical: true });
    const valid = new Map(prediction.vehicles.filter(v => v.sampleTimeMs >= (lastSample.get(v.uavId) ?? 0)).map(v => [v.uavId, v]));
    const remaining: Forecast[] = [];
    for (const issued of forecasts) {
      const observed = valid.get(issued.vehicle.uavId);
      if (!observed || now > issued.targetMs + 500) { result.unmatched++; continue; }
      if (observed.sampleTimeMs < issued.targetMs) { remaining.push(issued); continue; }
      if (observed.sampleTimeMs > issued.targetMs + 200) { result.unmatched++; continue; }
      const seconds = (observed.sampleTimeMs - issued.atMs) / 1000;
      const expected = plus(issued.vehicle.position, issued.vehicle.velocity, seconds);
      const error = distance(expected, observed.sourcePosition);
      squaredError += error * error; result.matched++;
      result.maximumErrorM = Math.max(result.maximumErrorM ?? 0, error);
      if (error <= uncertaintyRadius(issued.vehicle.ageMs, seconds, settings)) covered++;
    }
    forecasts = remaining;
    for (const vehicle of valid.values()) {
      if (vehicle.sampleTimeMs > (lastSample.get(vehicle.uavId) ?? 0)
        && now - (lastIssue.get(vehicle.uavId) ?? -Infinity) >= 1000) {
        forecasts.push({ atMs: now, targetMs: now + 2000, vehicle }); lastIssue.set(vehicle.uavId, now);
      }
      lastSample.set(vehicle.uavId, vehicle.sampleTimeMs);
    }
    const seenPairs = new Set<string>();
    if (prediction.horizontalM !== null && prediction.verticalM !== null) for (const pair of prediction.pairs) {
      const a = valid.get(pair.selfId), b = valid.get(pair.peerId);
      if (!a || !b) continue;
      seenPairs.add(pair.key);
      const state = pairs.get(pair.key) ?? { inside: null, observedMs: now, signature: "", firstWarningMs: null, lastWarningMs: now };
      pairs.set(pair.key, state);
      if (now - state.observedMs > 1000) cancelWarning(state);
      if (state.firstWarningMs !== null && now > state.lastWarningMs + settings.horizonS * 1000) {
        result.unconfirmedWarnings++; state.firstWarningMs = null;
      }
      // Intrusion verification uses actual received positions, not extrapolated
      // positions as ground truth. Only near-synchronous (<=100 ms) pairs qualify.
      const signature = `${a.sampleTimeMs}:${b.sampleTimeMs}`;
      if (Math.abs(a.sampleTimeMs - b.sampleTimeMs) <= 100 && signature !== state.signature) {
        const inside = insideEnvelope(a.sourcePosition, b.sourcePosition, prediction.horizontalM, prediction.verticalM);
        if (inside && state.inside !== true) {
          const lead = state.inside === null ? null : Math.max(0, (now - (state.firstWarningMs ?? now)) / 1000);
          result.entries.push({ pair: pair.key, atMs: now, leadS: lead,
            outcome: lead === null ? "INITIAL" : lead > 0 ? "ADVANCE" : "NO_ADVANCE" });
          state.firstWarningMs = null;
        }
        state.inside = inside; state.observedMs = now; state.signature = signature;
      }
      // A lead-time episode needs an observed outside state. After a gap or
      // unsynchronised input, wait for a usable pair before starting another.
      if (state.inside === false && pair.entryS !== null) {
        state.firstWarningMs ??= now; state.lastWarningMs = now;
      }
    }
    for (const [key, state] of pairs) if (!seenPairs.has(key)) { cancelWarning(state); pairs.delete(key); }
  }
  result.pending = forecasts.length;
  result.pendingWarnings = [...pairs.values()].filter(p => p.firstWarningMs !== null).length;
  if (result.matched) { result.rmseM = Math.sqrt(squaredError / result.matched); result.coverage = covered / result.matched; }
  return result;
}
