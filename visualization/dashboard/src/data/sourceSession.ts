import type { EnuVector, SourceKind, SourceSelection, StreamState, VisualizationSnapshot } from "../types";
import { appendSnapshot } from "./snapshot";

export const SOURCE_LABELS: Record<SourceSelection, string> = {
  SIMULATION: "DDS 仿真", REAL: "实机遥测", REPLAY: "回放",
};
export const STREAM_LABELS: Record<StreamState, string> = {
  FILE_REPLAY: "离线文件回放",
  CONNECTING: "正在连接网关",
  WAITING: "网关已连接 · 等待数据", CONNECTED: "正在接收数据",
  DISCONNECTED: "网关断开 · 自动重连", STALLED: "数据更新超时",
  SOURCE_MISMATCH: "数据源不匹配", SOURCE_FAILED: "上游数据源已停止",
  REPLAY_ENDED: "CSV 回放已结束", SIMULATION_ENDED: "仿真已结束 · 保留本轮轨迹",
};

export function emptySnapshot(selection: SourceSelection): VisualizationSnapshot {
  return {
    schema_version: "1.0", timestamp_ms: 0,
    data_mode: selection === "REPLAY" ? "REPLAY" : "LIVE",
    uavs: [], alerts: [], system_status: [],
    safety_envelope: { configured: false, horizontal_m: null, vertical_m: null, source: "NOT_CONFIGURED" },
  };
}

export function matchesSource(snapshot: VisualizationSnapshot, selection: SourceKind): boolean {
  if (selection === "DEMO") {
    return snapshot.data_mode === "DEMO" && (!snapshot.source || snapshot.source.kind === "DEMO");
  }
  if (selection === "UNSPECIFIED") return false;
  if (selection === "REPLAY") {
    return snapshot.data_mode === selection && (!snapshot.source || snapshot.source.kind === selection);
  }
  return snapshot.data_mode === "LIVE" && snapshot.source?.kind === selection;
}

export function sourceStreamState(snapshot: VisualizationSnapshot): StreamState {
  switch (snapshot.source?.state) {
    case "FAILED": return "SOURCE_FAILED";
    case "STOPPED": if (snapshot.source.kind === "SIMULATION" && snapshot.simulation
      && ["COMPLETED", "TIMED_OUT", "STOPPED"].includes(snapshot.simulation.phase)) return "SIMULATION_ENDED";
      return snapshot.data_mode === "REPLAY" ? "REPLAY_ENDED" : "SOURCE_FAILED";
    case "STALE": return "STALLED";
    case "STARTING": return "WAITING";
    default: return "CONNECTED";
  }
}

export interface HistoryState {
  live: VisualizationSnapshot[];
  frozen: VisualizationSnapshot[] | null;
  cursor: number;
}
export type HistoryAction =
  | { type: "receive"; snapshot: VisualizationSnapshot; reset?: boolean }
  | { type: "reset" }
  | { type: "seek"; cursor: number }
  | { type: "pause" }
  | { type: "resume" };
export const initialHistory: HistoryState = { live: [], frozen: null, cursor: 0 };

export function historyReducer(state: HistoryState, action: HistoryAction): HistoryState {
  if (action.type === "reset") return initialHistory;
  if (action.type === "resume") return { ...state, frozen: null, cursor: state.live.length - 1 };
  if (action.type === "pause" || action.type === "seek") {
    const frozen = state.frozen ?? state.live;
    return { ...state, frozen, cursor: action.type === "pause" ? Math.max(0, frozen.length - 1)
      : Math.max(0, Math.min(action.cursor, frozen.length - 1)) };
  }
  const previous = state.live[state.live.length - 1];
  const snapshot = action.snapshot;
  const reset = action.reset || !previous || previous.data_mode !== snapshot.data_mode
    || previous.source?.session_id !== snapshot.source?.session_id
    || previous.source?.kind !== snapshot.source?.kind
    || snapshot.timestamp_ms < previous.timestamp_ms;
  const repeated = previous && (snapshot.source?.generation !== undefined
    ? snapshot.source.generation === previous.source?.generation
    : snapshot.timestamp_ms === previous.timestamp_ms);
  const live = reset ? [snapshot] : repeated ? [...state.live.slice(0, -1), snapshot]
    : appendSnapshot(state.live, snapshot, snapshot.simulation ? 900 : undefined);
  // A paused view owns an immutable bounded copy; eviction cannot advance it.
  return { live, frozen: state.frozen, cursor: state.frozen ? state.cursor : live.length - 1 };
}

export function ageLiveSnapshot(snapshot: VisualizationSnapshot, elapsedMs: number, forceStale = false): VisualizationSnapshot {
  if (snapshot.data_mode !== "LIVE") return snapshot;
  const elapsed = Math.max(0, elapsedMs);
  const threshold = snapshot.source?.stale_after_ms ?? 1000;
  return { ...snapshot, uavs: snapshot.uavs.map((uav) => {
    const age = uav.state_age_ms + elapsed;
    return { ...uav, state_age_ms: age,
      status: forceStale || uav.status === "STALE" || age > threshold ? "STALE" : "ONLINE" };
  }) };
}

// Never equate a browser WebSocket with DDS health or choose an arbitrary reporter.
export function observedHealth(snapshot: VisualizationSnapshot, state: StreamState, elapsedMs = 0) {
  if (snapshot.data_mode === "DEMO") return "演示值";
  if (snapshot.data_mode === "REPLAY") return "历史记录";
  if (state !== "CONNECTED") return "未知";
  const statuses = snapshot.system_status;
  if (!statuses.length || statuses.some((status) => status.timestamp_ms > snapshot.timestamp_ms
    || snapshot.timestamp_ms + elapsedMs - status.timestamp_ms > 5000
    || status.health_level === "UNKNOWN")) return "未知";
  if (statuses.some((status) => !status.communication_healthy || status.health_level === "CRITICAL")) return "异常";
  if (statuses.some((status) => status.health_level === "DEGRADED")) return "降级";
  return "正常";
}

export function trajectorySegments(frames: VisualizationSnapshot[], uavId: number): EnuVector[][] {
  const segments: EnuVector[][] = [];
  let segment: EnuVector[] = [];
  let previousTimestamp: number | null = null;
  for (const frame of frames) {
    const uav = frame.uavs.find((item) => item.uav_id === uavId);
    if (!uav || uav.status === "STALE") {
      segment = []; previousTimestamp = null; continue;
    }
    const timestamp = uav.state_timestamp_ms;
    if (previousTimestamp !== null && (timestamp < previousTimestamp
      || timestamp - previousTimestamp > (frame.source?.stale_after_ms ?? 1000))) segment = [];
    if (previousTimestamp !== timestamp) {
      if (!segment.length) segments.push(segment);
      segment.push(uav.position_enu_m);
    }
    previousTimestamp = timestamp;
  }
  return segments.filter((points) => points.length > 1);
}
