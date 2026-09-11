import type { EnuVector, StreamState, TrajectoryWorldModelTrackSnapshot, UavSnapshot, VisualizationSnapshot } from "../types";

export const UNCERTAINTY_MODELS = {
  smooth: { label: "较小机动假设", positionM: 0.1, velocityMps: 0.1, accelerationMps2: 0.1 },
  maneuver: { label: "较大机动假设", positionM: 0.2, velocityMps: 0.2, accelerationMps2: 0.4 },
} as const;
export interface PredictionSettings { horizonS: number; model: keyof typeof UNCERTAINTY_MODELS }
export const DEFAULT_PREDICTION: PredictionSettings = { horizonS: 4, model: "smooth" };
export interface ForecastPoint { seconds: number; position: EnuVector; radiusM: number }
export interface VehiclePrediction {
  uavId: number; ageMs: number; sampleTimeMs: number; sourcePosition: EnuVector;
  position: EnuVector; velocity: EnuVector; points: ForecastPoint[];
  acceleration?: EnuVector; historySamples?: number; historySpanMs?: number; fitRmseM?: number;
}
export type PairPredictionRisk = "INTRUSION" | "WARNING" | "POSSIBLE" | "CLEAR" | "UNKNOWN";
export interface PairPrediction {
  key: string; selfId: number; peerId: number; tcpaS: number; dcpaM: number;
  selfCpa: EnuVector; peerCpa: EnuVector; entryS: number | null;
  possibleEntryS: number | null; risk: PairPredictionRisk;
}
export interface PredictionResult {
  atMs: number; status: "READY" | "PARTIAL" | "UNAVAILABLE"; reason: string;
  source: "CPP_WORLD_MODEL" | "BROWSER_FALLBACK";
  vehicles: VehiclePrediction[]; excluded: { uavId: number; reason: string }[];
  pairs: PairPrediction[]; freshnessMs: number; deadlineMs: number | null;
  horizontalM: number | null; verticalM: number | null;
}
export interface PredictionContext { elapsedMs?: number; streamState?: StreamState; historical?: boolean }
export const plus = (p: EnuVector, v: EnuVector, seconds: number): EnuVector => ({
  east: p.east + v.east * seconds, north: p.north + v.north * seconds, up: p.up + v.up * seconds,
});
export const difference = (a: EnuVector, b: EnuVector): EnuVector => ({ east: a.east - b.east, north: a.north - b.north, up: a.up - b.up });
export const distance = (a: EnuVector, b: EnuVector) => Math.hypot(a.east - b.east, a.north - b.north, a.up - b.up);
const dot = (a: EnuVector, b: EnuVector) => a.east * b.east + a.north * b.north + a.up * b.up;
const positive = (n: unknown): n is number => typeof n === "number" && Number.isFinite(n) && n > 0;
const finiteVector = (v: EnuVector, bound: number) => [v.east, v.north, v.up].every(n => Number.isFinite(n) && Math.abs(n) <= bound);

export function uncertaintyRadius(ageMs: number, seconds: number, settings: PredictionSettings): number {
  const model = UNCERTAINTY_MODELS[settings.model];
  const t = ageMs / 1000 + seconds;
  return model.positionM + model.velocityMps * t + 0.5 * model.accelerationMps2 * t * t;
}

// Exact overlap of horizontal disc and vertical slab intervals for constant velocity.
// Unlike checking the 3D CPA alone, this also finds cylindrical conflicts away from CPA.
export function cylinderEntry(r: EnuVector, v: EnuVector, horizontal: number, vertical: number,
  start: number, end: number): number | null {
  let lo = start, hi = end;
  const a = v.east * v.east + v.north * v.north;
  const b = 2 * (r.east * v.east + r.north * v.north);
  const c = r.east * r.east + r.north * r.north - horizontal * horizontal;
  if (a < 1e-12) { if (c > 0) return null; }
  else {
    const disc = b * b - 4 * a * c;
    if (disc < 0) return null;
    const root = Math.sqrt(disc);
    lo = Math.max(lo, (-b - root) / (2 * a)); hi = Math.min(hi, (-b + root) / (2 * a));
  }
  if (Math.abs(v.up) < 1e-9) { if (Math.abs(r.up) > vertical) return null; }
  else {
    const t1 = (-vertical - r.up) / v.up, t2 = (vertical - r.up) / v.up;
    lo = Math.max(lo, Math.min(t1, t2)); hi = Math.min(hi, Math.max(t1, t2));
  }
  return lo <= hi ? lo : null;
}

export function insideEnvelope(a: EnuVector, b: EnuVector, horizontal: number, vertical: number): boolean {
  return Math.hypot(a.east - b.east, a.north - b.north) <= horizontal && Math.abs(a.up - b.up) <= vertical;
}

function interpolateWorldModelPoint(track: TrajectoryWorldModelTrackSnapshot, offsetMs: number): EnuVector | null {
  if (offsetMs < 0 || offsetMs > track.points[track.points.length - 1].offset_ms) return null;
  for (let index = 1; index < track.points.length; ++index) {
    const before = track.points[index - 1], after = track.points[index];
    if (offsetMs > after.offset_ms) continue;
    const span = after.offset_ms - before.offset_ms;
    const ratio = span > 0 ? (offsetMs - before.offset_ms) / span : 0;
    return {
      east: before.position_enu_m.east + (after.position_enu_m.east - before.position_enu_m.east) * ratio,
      north: before.position_enu_m.north + (after.position_enu_m.north - before.position_enu_m.north) * ratio,
      up: before.position_enu_m.up + (after.position_enu_m.up - before.position_enu_m.up) * ratio,
    };
  }
  return track.points[0]?.position_enu_m ?? null;
}

function forecastPair(a: VehiclePrediction, b: VehiclePrediction, horizonS: number,
  horizontalM: number | null, verticalM: number | null): PairPrediction {
  let tcpaS = 0, dcpaM = distance(a.points[0].position, b.points[0].position);
  let selfCpa = a.points[0].position, peerCpa = b.points[0].position;
  let entryS: number | null = null, possibleEntryS: number | null = null;
  const configured = horizontalM !== null && verticalM !== null;
  const count = Math.min(a.points.length, b.points.length);
  for (let index = 1; index < count; ++index) {
    const a0 = a.points[index - 1], a1 = a.points[index];
    const b0 = b.points[index - 1], b1 = b.points[index];
    const start = a0.seconds, duration = a1.seconds - start;
    if (duration <= 0 || start >= horizonS) continue;
    const r = difference(b0.position, a0.position);
    const va = difference(a1.position, a0.position);
    const vb = difference(b1.position, b0.position);
    const relativeVelocity = {
      east: (vb.east - va.east) / duration,
      north: (vb.north - va.north) / duration,
      up: (vb.up - va.up) / duration,
    };
    const speed2 = dot(relativeVelocity, relativeVelocity);
    const local = speed2 < 1e-12 ? 0 : Math.max(0, Math.min(duration, -dot(r, relativeVelocity) / speed2));
    const self = plus(a0.position, { east: va.east / duration, north: va.north / duration, up: va.up / duration }, local);
    const peer = plus(b0.position, { east: vb.east / duration, north: vb.north / duration, up: vb.up / duration }, local);
    const separation = distance(self, peer);
    if (separation < dcpaM) { dcpaM = separation; tcpaS = start + local; selfCpa = self; peerCpa = peer; }
    if (configured && entryS === null) {
      const entered = cylinderEntry(r, relativeVelocity, horizontalM, verticalM, 0, duration);
      if (entered !== null) entryS = start + entered;
    }
    if (configured && possibleEntryS === null) {
      const radius = a1.radiusM + b1.radiusM;
      const possible = cylinderEntry(r, relativeVelocity, horizontalM + radius, verticalM + radius, 0, duration);
      if (possible !== null) possibleEntryS = start + possible;
    }
  }
  return { key: [a.uavId, b.uavId].sort((x, y) => x - y).join(":"), selfId: a.uavId, peerId: b.uavId,
    tcpaS, dcpaM, selfCpa, peerCpa, entryS, possibleEntryS,
    risk: !configured ? "UNKNOWN" : entryS === 0 ? "INTRUSION" : entryS !== null ? "WARNING" : possibleEntryS !== null ? "POSSIBLE" : "CLEAR" };
}

function invalidState(uav: UavSnapshot, snapshot: VisualizationSnapshot, age: number, limit: number): string | null {
  if (!Number.isSafeInteger(uav.uav_id) || uav.uav_id <= 0) return "编号无效";
  if (!Number.isFinite(uav.state_timestamp_ms) || uav.state_timestamp_ms <= 0
    || uav.state_timestamp_ms > snapshot.timestamp_ms) return "状态时间无效或超前";
  if (!Number.isFinite(uav.state_age_ms) || uav.state_age_ms < 0) return "状态年龄无效";
  if (uav.status !== "ONLINE" || age > limit) return "状态过期，停止外推";
  // Explicit numerical limits for a local ENU observer, not a flight safety profile.
  if (!finiteVector(uav.position_enu_m, 1e6) || !finiteVector(uav.velocity_enu_mps, 1e3)) return "运动状态超出分析范围";
  return null;
}

export function predictTrajectory(snapshot: VisualizationSnapshot, settings: PredictionSettings = DEFAULT_PREDICTION,
  context: PredictionContext = {}): PredictionResult {
  if (![2, 4, 6].includes(settings.horizonS) || !Object.prototype.hasOwnProperty.call(UNCERTAINTY_MODELS, settings.model)) {
    throw new Error("Unsupported trajectory prediction settings");
  }
  const elapsed = context.historical || snapshot.data_mode !== "LIVE" ? 0 : Math.max(0, context.elapsedMs ?? 0);
  const deadline = snapshot.dds?.available ? snapshot.dds.topics.find(t => t.name === "UAV_STATE")?.reader_qos?.deadline_ms : null;
  const freshnessMs = Math.min(300, positive(deadline) ? deadline : 300,
    positive(snapshot.source?.stale_after_ms) ? snapshot.source.stale_after_ms : 300);
  const envelope = snapshot.safety_envelope;
  const configured = envelope.configured && positive(envelope.horizontal_m) && positive(envelope.vertical_m);
  const worldModel = snapshot.trajectory_world_model;
  const result: PredictionResult = { atMs: snapshot.timestamp_ms + elapsed, status: "UNAVAILABLE", reason: "等待遥测状态",
    source: worldModel ? "CPP_WORLD_MODEL" : "BROWSER_FALLBACK",
    vehicles: [], excluded: [], pairs: [], freshnessMs, deadlineMs: positive(deadline) ? deadline : null,
    horizontalM: configured ? envelope.horizontal_m : null, verticalM: configured ? envelope.vertical_m : null };
  if (!Number.isFinite(result.atMs) || result.atMs <= 0) return result;
  if (snapshot.data_mode === "LIVE" && ((!context.historical && context.streamState !== undefined && context.streamState !== "CONNECTED")
    || !snapshot.source || snapshot.source.state !== "HEALTHY"
    || snapshot.source.last_update_age_ms === null
    || snapshot.source.last_update_age_ms + elapsed > snapshot.source.stale_after_ms)) {
    result.reason = "来源未就绪或已中断，停止实时外推"; return result;
  }
  if (snapshot.uavs.length > 16) { result.reason = "本面板最多分析 16 架无人机"; return result; }
  const ids = new Set<number>();
  for (const uav of snapshot.uavs) {
    if (ids.has(uav.uav_id)) { result.reason = "重复无人机编号，停止本帧分析"; return result; }
    ids.add(uav.uav_id);
  }
  for (const uav of snapshot.uavs) {
    // Never use the browser wall clock. Align each state once to the frame clock,
    // then add only the monotonic residence time supplied by the stream hook.
    const ageMs = Math.max(snapshot.timestamp_ms - uav.state_timestamp_ms, uav.state_age_ms) + elapsed;
    const invalid = invalidState(uav, snapshot, ageMs, freshnessMs);
    if (invalid) { result.excluded.push({ uavId: uav.uav_id, reason: invalid }); continue; }
    let vehicle: VehiclePrediction;
    if (worldModel) {
      const track = worldModel.tracks.find(item => item.uav_id === uav.uav_id && item.source_timestamp_ms === uav.state_timestamp_ms);
      const modelOffsetMs = result.atMs - uav.state_timestamp_ms;
      const position = track ? interpolateWorldModelPoint(track, modelOffsetMs) : null;
      if (!track || !position || modelOffsetMs + settings.horizonS * 1000 > worldModel.horizon_ms) {
        result.excluded.push({ uavId: uav.uav_id, reason: "C++ 世界模型轨迹尚未覆盖当前预测窗口" });
        continue;
      }
      const offsetSeconds = modelOffsetMs / 1000;
      const velocity = plus(track.estimated_velocity_enu_mps, track.estimated_acceleration_enu_mps2, offsetSeconds);
      vehicle = { uavId: uav.uav_id, ageMs, sampleTimeMs: uav.state_timestamp_ms,
        sourcePosition: { ...uav.position_enu_m }, position, velocity,
        acceleration: { ...track.estimated_acceleration_enu_mps2 }, historySamples: track.history_sample_count,
        historySpanMs: track.history_span_ms, fitRmseM: track.fit_rmse_m, points: [] };
      for (let i = 0; i <= settings.horizonS * 4; ++i) {
        const seconds = i / 4;
        const forecast = interpolateWorldModelPoint(track, modelOffsetMs + seconds * 1000);
        if (!forecast) break;
        vehicle.points.push({ seconds, position: forecast,
          radiusM: track.fit_rmse_m + uncertaintyRadius(ageMs, seconds, settings) });
      }
    } else {
      const position = plus(uav.position_enu_m, uav.velocity_enu_mps, ageMs / 1000);
      vehicle = { uavId: uav.uav_id, ageMs, sampleTimeMs: result.atMs - ageMs,
        sourcePosition: { ...uav.position_enu_m }, position, velocity: { ...uav.velocity_enu_mps }, points: [] };
      for (let i = 0; i <= settings.horizonS * 4; ++i) {
        const seconds = i / 4;
        vehicle.points.push({ seconds, position: plus(position, vehicle.velocity, seconds), radiusM: uncertaintyRadius(ageMs, seconds, settings) });
      }
    }
    result.vehicles.push(vehicle);
  }
  if (!result.vehicles.length) { result.reason = snapshot.uavs.length ? "没有满足新鲜度要求的状态" : result.reason; return result; }
  result.status = result.excluded.length ? "PARTIAL" : "READY";
  result.reason = result.excluded.length ? "部分状态无效，未覆盖全部机对" : worldModel
    ? "C++ 历史轨迹世界模型（近期运动趋势与匀加速度）" : "兼容模式：浏览器按当前速度短时外推";
  for (let i = 0; i < result.vehicles.length; ++i) for (let j = i + 1; j < result.vehicles.length; ++j) {
    const a = result.vehicles[i], b = result.vehicles[j];
    if (worldModel) { result.pairs.push(forecastPair(a, b, settings.horizonS, result.horizontalM, result.verticalM)); continue; }
    const r = difference(b.position, a.position), v = difference(b.velocity, a.velocity);
    const speed2 = dot(v, v);
    const tcpaS = speed2 < 1e-12 ? 0 : Math.max(0, Math.min(settings.horizonS, -dot(r, v) / speed2));
    const selfCpa = plus(a.position, a.velocity, tcpaS), peerCpa = plus(b.position, b.velocity, tcpaS);
    const entryS = configured ? cylinderEntry(r, v, result.horizontalM!, result.verticalM!, 0, settings.horizonS) : null;
    let possibleEntryS: number | null = null;
    if (configured) for (let step = 1; step <= settings.horizonS * 4; ++step) {
      const end = step / 4;
      const radius = uncertaintyRadius(a.ageMs, end, settings) + uncertaintyRadius(b.ageMs, end, settings);
      // End-of-interval radii overapproximate the growing bounds over each 250 ms
      // interval. This is a conservative possible-overlap estimate, not probability.
      possibleEntryS = cylinderEntry(r, v, result.horizontalM! + radius, result.verticalM! + radius, end - 0.25, end);
      if (possibleEntryS !== null) break;
    }
    result.pairs.push({ key: [a.uavId, b.uavId].sort((x, y) => x - y).join(":"), selfId: a.uavId, peerId: b.uavId,
      tcpaS, dcpaM: distance(selfCpa, peerCpa), selfCpa, peerCpa, entryS, possibleEntryS,
      risk: !configured ? "UNKNOWN" : entryS === 0 ? "INTRUSION" : entryS !== null ? "WARNING" : possibleEntryS !== null ? "POSSIBLE" : "CLEAR" });
  }
  const priority: Record<PairPredictionRisk, number> = { INTRUSION: 0, WARNING: 1, POSSIBLE: 2, UNKNOWN: 3, CLEAR: 4 };
  result.pairs.sort((a, b) => priority[a.risk] - priority[b.risk] || (a.entryS ?? Infinity) - (b.entryS ?? Infinity) || a.dcpaM - b.dcpaM || a.key.localeCompare(b.key));
  return result;
}
