import type { EnuVector, StreamState, VisualizationSnapshot } from "../types";

export const FORMATION_SHAPES = { TRIANGLE: "三角形", LINE: "横队", COLUMN: "纵队" };
export const FORMATION_STATES = { WAITING: "等待成员", HOLDING: "缺帧等待", TRACKING: "跟踪队位", STABLE: "队形稳定", SWITCHING: "平滑切换", AVOIDING: "避障干预", RECOVERING: "恢复编队" };
export const FORMATION_ROLES = { LEADER: "领机", FOLLOWER: "跟随机" };
export interface FormationMetadata {
  version: 2; control_source: "MEASURED_LEADER"; leader_uav_id: 64001;
  script_time_ms: number; shape: keyof typeof FORMATION_SHAPES;
  transitioning: boolean; tracking_state: keyof typeof FORMATION_STATES; available: boolean;
  avoidance_intervention: boolean; reference_enu_m: EnuVector;
  slots: { uav_id: number; role: keyof typeof FORMATION_ROLES;
    fusion_state: Exclude<keyof typeof FORMATION_STATES, "WAITING" | "SWITCHING">;
    command_available: boolean; avoidance_intervention: boolean;
    target_enu_m: EnuVector; error_m: number | null }[];
  rms_error_m: number | null; max_error_m: number | null; sample_count: number;
  overall_rms_m: number | null; peak_error_m: number | null;
  recovery_count: number; last_recovery_ms: number | null; recovery_pending: boolean;
}
const record = (v: unknown): v is Record<string, unknown> => !!v && typeof v === "object" && !Array.isArray(v);
const number = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v >= 0;
const vector = (v: unknown) => record(v) && [v.east, v.north, v.up].every(x => typeof x === "number" && Number.isFinite(x));
const member = (v: unknown, values: object) => typeof v === "string" && Object.prototype.hasOwnProperty.call(values, v);
export const isFormationScenario = (scenario: string) => scenario === "formation-switch" || scenario === "formation-recovery";
export function isFormationMetadata(v: unknown): v is FormationMetadata {
  if (!record(v) || v.version !== 2 || v.control_source !== "MEASURED_LEADER" || v.leader_uav_id !== 64001
    || !member(v.shape, FORMATION_SHAPES) || !member(v.tracking_state, FORMATION_STATES)
    || !vector(v.reference_enu_m)) return false;
  for (const key of ["available", "transitioning", "avoidance_intervention", "recovery_pending"]) if (typeof v[key] !== "boolean") return false;
  for (const key of ["script_time_ms", "sample_count", "recovery_count"]) if (!number(v[key]) || !Number.isSafeInteger(v[key])) return false;
  if (Number(v.script_time_ms) > 35000 || Number(v.sample_count) % 3 !== 0) return false;
  for (const key of ["rms_error_m", "max_error_m"]) if (v.available ? !number(v[key]) : v[key] !== null) return false;
  for (const key of ["overall_rms_m", "peak_error_m"]) if (v.sample_count ? !number(v[key]) : v[key] !== null) return false;
  if (v.recovery_count ? !number(v.last_recovery_ms) : v.last_recovery_ms !== null) return false;
  return Array.isArray(v.slots) && v.slots.length === 3 && v.slots.every((slot, i) => record(slot)
    && slot.uav_id === 64001+i && slot.role === (i === 0 ? "LEADER" : "FOLLOWER")
    && ["HOLDING", "TRACKING", "AVOIDING", "RECOVERING", "STABLE"].includes(String(slot.fusion_state))
    && typeof slot.command_available === "boolean" && typeof slot.avoidance_intervention === "boolean"
    && vector(slot.target_enu_m) && (v.available ? number(slot.error_m) : slot.error_m === null));
}

export interface FormationView { metadata: FormationMetadata; usable: boolean; historical: boolean; reason: string }
export function formationView(snapshot: VisualizationSnapshot, stream: StreamState, paused: boolean, elapsedMs: number): FormationView | null {
  const simulation = snapshot.simulation, f = simulation?.formation;
  if (!simulation || !isFormationScenario(simulation.scenario) || !f || snapshot.data_mode !== "LIVE" || snapshot.source?.kind !== "SIMULATION") return null;
  const ended = ["COMPLETED", "TIMED_OUT", "STOPPED"].includes(simulation.phase) && snapshot.source.state === "STOPPED";
  const historical = paused || ended;
  const residence = historical ? 0 : Math.max(0, elapsedMs);
  let reason = ended ? "实验已结束 · 保留最后统计" : paused ? "历史帧 · 不代表当前实机状态" : "DDS 编队遥测";
  let usable = f.available;
  if (!historical && (stream !== "CONNECTED" || snapshot.source.state !== "HEALTHY")) { usable = false; reason = "来源未就绪 · 停止实时编队分析"; }
  const deadline = snapshot.dds?.available ? snapshot.dds.topics.find(t => t.name === "UAV_STATE")?.reader_qos?.deadline_ms : null;
  const limit = Math.min(300, deadline && deadline > 0 ? deadline : 300, snapshot.source.stale_after_ms);
  if (!ended && (Math.abs(snapshot.timestamp_ms-simulation.timestamp_ms)+residence > 500
    || snapshot.source.state !== "HEALTHY" || snapshot.source.last_update_age_ms === null
    || snapshot.source.last_update_age_ms+residence > snapshot.source.stale_after_ms
    || simulation.vehicles.some(v => {
      const u = snapshot.uavs.find(u => u.uav_id === v.uav_id);
      return !u || u.status !== "ONLINE" || u.state_timestamp_ms > snapshot.timestamp_ms
        || Math.max(u.state_age_ms, snapshot.timestamp_ms-u.state_timestamp_ms)+residence > limit;
    }))) { usable = false; reason = "状态或控制器指标过期 / 成员不齐 · 本帧误差不可用"; }
  if (!f.available) { usable = false; reason = "控制器等待全体新鲜状态 · 编队脚本暂停"; }
  return { metadata: f, usable, historical, reason };
}

// Inputs are already the visible timeline prefix. Keep run/session boundaries,
// discard repeated sideband samples and preserve holes instead of joining them.
export function formationHistory(frames: VisualizationSnapshot[]) {
  const last = frames[frames.length-1];
  if (!last?.simulation?.formation) return [];
  let first = frames.length-1;
  while (first > 0 && frames[first-1].simulation?.run_id === last.simulation.run_id
    && frames[first-1].source?.session_id === last.source?.session_id
    && frames[first-1].timestamp_ms <= frames[first].timestamp_ms) first--;
  const result: { seconds: number; rms: number | null; maximum: number | null }[] = [];
  let signature = "";
  for (const frame of frames.slice(first)) {
    const f = frame.simulation?.formation;
    if (!f) continue;
    const view = formationView(frame, "CONNECTED", true, 0);
    const valid = view?.usable === true;
    const next = `${f.sample_count}:${valid}`;
    if (next === signature) continue;
    signature = next;
    result.push({ seconds: frame.simulation!.metrics.elapsed_ms/1000, rms: valid ? f.rms_error_m : null, maximum: valid ? f.max_error_m : null });
  }
  return result;
}
