import type { SourceSelection, VisualizationSnapshot } from "../types";
import { isVisualizationSnapshot } from "./snapshot";
import { DEFAULT_PREDICTION, type PredictionSettings } from "./trajectoryPrediction";
import { matchesSource } from "./sourceSession";

export const MAX_RECORDING_BYTES = 32 * 1024 * 1024;
export const MAX_RECORDING_FRAMES = 900;
export interface Recording {
  format: "dds-dashboard-recording/1";
  created_at_ms: number;
  source: SourceSelection;
  scope: "VISIBLE_BUFFER";
  prediction: PredictionSettings;
  frames: VisualizationSnapshot[];
}
const object = (v: unknown): v is Record<string, unknown> => !!v && typeof v === "object" && !Array.isArray(v);
export function validateRecording(value: unknown): Recording {
  if (!object(value) || value.format !== "dds-dashboard-recording/1" || value.scope !== "VISIBLE_BUFFER"
    || typeof value.created_at_ms !== "number" || !Number.isSafeInteger(value.created_at_ms) || value.created_at_ms <= 0
    || !["DEMO", "SIMULATION", "REAL", "REPLAY"].includes(String(value.source))
    || !Array.isArray(value.frames) || value.frames.length === 0 || value.frames.length > MAX_RECORDING_FRAMES)
    throw new Error("不是受支持的记录文件，或帧数超过 900");
  if (!object(value.prediction) || ![2,4,6].includes(Number(value.prediction.horizonS))
    || typeof value.prediction.horizonS !== "number" || !["smooth","maneuver"].includes(String(value.prediction.model)))
    throw new Error("记录的预测参数无效");
  let previous: VisualizationSnapshot | undefined;
  const frames: VisualizationSnapshot[] = [];
  let run: string | undefined;
  let domain: number | undefined;
  for (const frame of value.frames) {
    if (!object(frame) || !Array.isArray(frame.uavs) || frame.uavs.length > 64
      || !Array.isArray(frame.alerts) || frame.alerts.length > 4096
      || !Array.isArray(frame.system_status) || frame.system_status.length > 64
      || !isVisualizationSnapshot(frame) || !matchesSource(frame, value.source as SourceSelection)
      || !Number.isSafeInteger(frame.timestamp_ms) || frame.timestamp_ms <= 0)
      throw new Error("记录包含无效帧或不一致的数据来源");
    if (previous && (frame.timestamp_ms < previous.timestamp_ms
      || frame.source?.session_id !== previous.source?.session_id
))
      throw new Error("记录时间倒退或混入了其他会话 / 实验");
    // Session warm-up frames can precede the first controller/feed metadata.
    // Once identities are present, subsequent records must retain them.
    const identity = frame.simulation ? JSON.stringify([frame.simulation.run_id,frame.simulation.config_id,frame.simulation.planner]) : undefined;
    if (identity !== undefined) {
      if (run !== undefined && identity !== run) throw new Error("记录混入了其他实验");
      run = identity;
    }
    if (frame.dds?.domain_id !== undefined) {
      if (domain !== undefined && domain !== frame.dds.domain_id) throw new Error("记录混入了其他 DDS Domain");
      domain = frame.dds.domain_id;
    }
    frames.push(frame); previous = frame;
  }
  if (frames[frames.length-1].timestamp_ms-frames[0].timestamp_ms > 30*60*1000)
    throw new Error("单份记录跨度不能超过 30 分钟");
  return { format: value.format, created_at_ms: value.created_at_ms, scope: value.scope,
    source: value.source as SourceSelection, frames, prediction: { horizonS: value.prediction.horizonS, model: value.prediction.model as PredictionSettings["model"] } };
}
export function parseRecording(text: string): Recording {
  if (new Blob([text]).size > MAX_RECORDING_BYTES) throw new Error("记录文件超过 32 MiB");
  return validateRecording(JSON.parse(text) as unknown);
}
export function createRecording(frames: VisualizationSnapshot[], createdAt = Date.now(), prediction = DEFAULT_PREDICTION): string {
  const first = frames[0];
  const source = first?.data_mode === "LIVE" ? first.source?.kind : first?.data_mode;
  const record = validateRecording({ format: "dds-dashboard-recording/1", created_at_ms: createdAt,
    source, scope: "VISIBLE_BUFFER", frames, prediction });
  const text = JSON.stringify(record);
  if (new Blob([text]).size > MAX_RECORDING_BYTES) throw new Error("当前记录超过 32 MiB，请减少导出帧数");
  return text;
}
export function downloadText(name: string, text: string, type = "application/json") {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const anchor = document.createElement("a"); anchor.href = url; anchor.download = name;
  document.body.appendChild(anchor); anchor.click(); anchor.remove();
  window.setTimeout(() => URL.revokeObjectURL(url), 1000);
}
export interface Playback { recording: Recording | null; cursor: number; positionMs: number; playing: boolean; speed: number }
export const initialPlayback: Playback = { recording: null, cursor: 0, positionMs: 0, playing: false, speed: 1 };
export type PlaybackAction = { type: "load"; recording: Recording } | { type: "close" } | { type: "toggle" }
  | { type: "seek"; cursor: number } | { type: "tick"; elapsedMs: number } | { type: "speed"; speed: number };
export function playbackReducer(state: Playback, action: PlaybackAction): Playback {
  if (action.type === "load") return { ...initialPlayback, recording: action.recording };
  if (action.type === "close") return initialPlayback;
  if (action.type === "speed") return [0.5,1,2].includes(action.speed) ? { ...state, speed: action.speed } : state;
  const frames = state.recording?.frames;
  if (!frames?.length) return state;
  const duration = frames[frames.length-1].timestamp_ms-frames[0].timestamp_ms;
  if (action.type === "seek") {
    if (!Number.isFinite(action.cursor)) return state;
    const cursor = Math.max(0, Math.min(frames.length-1, Math.floor(action.cursor)));
    return { ...state, cursor, positionMs: frames[cursor].timestamp_ms-frames[0].timestamp_ms, playing: false };
  }
  if (action.type === "toggle") return state.playing ? { ...state, playing: false }
    : { ...state, playing: duration > 0, ...(state.positionMs >= duration ? { cursor: 0, positionMs: 0 } : {}) };
  if (!state.playing || action.type !== "tick" || !Number.isFinite(action.elapsedMs) || action.elapsedMs <= 0) return state;
  const positionMs = Math.min(duration, state.positionMs + action.elapsedMs*state.speed);
  let cursor = state.cursor;
  while (cursor+1 < frames.length && frames[cursor+1].timestamp_ms-frames[0].timestamp_ms <= positionMs) ++cursor;
  return { ...state, positionMs, cursor, playing: positionMs < duration };
}
