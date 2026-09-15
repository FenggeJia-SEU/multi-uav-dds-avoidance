import type { SourceKind, VisualizationSnapshot } from "../types";
import { isSurveyedSandTableMap } from "./environmentMap";
import { isVisualizationSnapshot } from "./snapshot";
import { DEFAULT_PREDICTION, type PredictionSettings } from "./trajectoryPrediction";
import { matchesSource } from "./sourceSession";

export const MAX_RECORDING_BYTES = 32 * 1024 * 1024;
export const MAX_RECORDING_FRAMES = 900;

export type RecordingProvenance = "DDS_PATROL_SIMULATION" | "DDS_ALGORITHM_SIMULATION"
  | "DDS_SIMULATION" | "REAL_TELEMETRY";

export const RECORDING_PROVENANCE_LABELS: Record<RecordingProvenance, string> = {
  DDS_PATROL_SIMULATION: "DDS 三机巡检仿真记录",
  DDS_ALGORITHM_SIMULATION: "DDS 算法 / 编队仿真记录",
  DDS_SIMULATION: "DDS 通信仿真记录",
  REAL_TELEMETRY: "真实实机遥测记录",
};

const RECORDING_FILE_PREFIX: Record<RecordingProvenance, string> = {
  DDS_PATROL_SIMULATION: "dds-patrol-simulation-recording",
  DDS_ALGORITHM_SIMULATION: "dds-algorithm-simulation-recording",
  DDS_SIMULATION: "dds-simulation-recording",
  REAL_TELEMETRY: "dds-real-telemetry-recording",
};

export interface Recording {
  format: "dds-dashboard-recording/1";
  created_at_ms: number;
  source: SourceKind;
  provenance: RecordingProvenance;
  scope: "VISIBLE_BUFFER";
  prediction: PredictionSettings;
  frames: VisualizationSnapshot[];
}
const object = (v: unknown): v is Record<string, unknown> => !!v && typeof v === "object" && !Array.isArray(v);

function sourceFromFrames(frames: VisualizationSnapshot[]): SourceKind | undefined {
  const first = frames[0];
  return first?.data_mode === "LIVE" ? first.source?.kind : first?.data_mode;
}

function isDdsPatrolRecording(frames: VisualizationSnapshot[]): boolean {
  const uavIds = new Set(frames.flatMap(frame => frame.uavs.map(uav => uav.uav_id)));
  const surveyedMap = frames.some(frame =>
    (frame.environment_maps ?? []).some(isSurveyedSandTableMap));
  const patrolDomain = frames.some(frame => frame.dds?.available && frame.dds.domain_id === 93);
  return surveyedMap && patrolDomain && [7201, 7202, 7203].every(id => uavIds.has(id));
}

export function classifyRecordingProvenance(
  frames: VisualizationSnapshot[],
  declaredSource: SourceKind | undefined = sourceFromFrames(frames),
): RecordingProvenance | undefined {
  if (declaredSource === "REAL") return "REAL_TELEMETRY";
  if (declaredSource !== "SIMULATION") return undefined;
  if (isDdsPatrolRecording(frames)) return "DDS_PATROL_SIMULATION";
  if (frames.some(frame => frame.simulation?.transport === "ZRDDS"))
    return "DDS_ALGORITHM_SIMULATION";
  return "DDS_SIMULATION";
}

export function recordingFilename(provenance: RecordingProvenance, createdAt = Date.now()): string {
  return `${RECORDING_FILE_PREFIX[provenance]}-${createdAt}.json`;
}

export function recordingProvenanceChain(provenance: RecordingProvenance | undefined): string {
  switch (provenance) {
    case "DDS_PATROL_SIMULATION": return "Domain 93 三机巡检 → ZRDDS 观测 → 离线文件 → 历史回放";
    case "DDS_ALGORITHM_SIMULATION": return "DDS 算法 / 编队仿真 → ZRDDS 观测 → 离线文件 → 历史回放";
    case "DDS_SIMULATION": return "DDS 通信仿真 → ZRDDS 观测 → 离线文件 → 历史回放";
    case "REAL_TELEMETRY": return "实机 ROS2 位姿 → UDP 状态桥 → ZRDDS → 离线遥测回放";
    default: return "记录文件 → 本机历史分析";
  }
}

export function recordingProvenanceNote(provenance: RecordingProvenance | undefined): string {
  if (provenance === "DDS_PATROL_SIMULATION")
    return "来自 Domain 93 的三机沙盘 DDS 软件巡检；它是仿真记录，不是实飞。";
  if (provenance === "DDS_ALGORITHM_SIMULATION")
    return "来自 ZRDDS 算法 / 编队仿真；用于算法复现，不是沙盘巡检或实飞。";
  if (provenance === "DDS_SIMULATION")
    return "来自 ZRDDS 通信仿真；未满足三机沙盘巡检记录的地图、机号与 Domain 93 特征。";
  if (provenance === "REAL_TELEMETRY")
    return "来自 REAL 数据源的历史遥测；来源标记本身不替代现场日志，也不单独证明完成实飞。";
  return "记录来源尚未识别，不能作为巡检或实飞证据。";
}

export function validateRecording(value: unknown): Recording {
  if (!object(value) || value.format !== "dds-dashboard-recording/1" || value.scope !== "VISIBLE_BUFFER"
    || typeof value.created_at_ms !== "number" || !Number.isSafeInteger(value.created_at_ms) || value.created_at_ms <= 0
    || !["SIMULATION", "REAL"].includes(String(value.source))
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
      || !isVisualizationSnapshot(frame) || !matchesSource(frame, value.source as SourceKind)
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
  const provenance = classifyRecordingProvenance(frames, value.source as SourceKind);
  if (!provenance || (value.provenance !== undefined && value.provenance !== provenance))
    throw new Error("记录的来源类型与帧内容不一致");
  return { format: value.format, created_at_ms: value.created_at_ms, scope: value.scope,
    source: value.source as SourceKind, provenance, frames,
    prediction: { horizonS: value.prediction.horizonS, model: value.prediction.model as PredictionSettings["model"] } };
}
export function parseRecording(text: string): Recording {
  if (new Blob([text]).size > MAX_RECORDING_BYTES) throw new Error("记录文件超过 32 MiB");
  return validateRecording(JSON.parse(text) as unknown);
}
export function createRecording(frames: VisualizationSnapshot[], createdAt = Date.now(), prediction = DEFAULT_PREDICTION): string {
  const source = sourceFromFrames(frames);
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
export type PlaybackAction = { type: "load"; recording: Recording; autoplay?: boolean } | { type: "close" } | { type: "toggle" }
  | { type: "seek"; cursor: number } | { type: "tick"; elapsedMs: number } | { type: "speed"; speed: number };
export function playbackReducer(state: Playback, action: PlaybackAction): Playback {
  if (action.type === "load") {
    const frames = action.recording.frames;
    const duration = frames[frames.length-1].timestamp_ms-frames[0].timestamp_ms;
    return { ...initialPlayback, recording: action.recording,
      playing: action.autoplay === true && duration > 0 };
  }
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
