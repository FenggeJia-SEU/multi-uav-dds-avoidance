import type { StreamState, VisualizationSnapshot } from "../types";

export const DDS_TOPICS = ["UAV_STATE", "COLLISION_ALERT", "AVOIDANCE_COMMAND", "MISSION_COMMAND", "SYSTEM_STATUS", "FORMATION_COMMAND", "ENVIRONMENT_MAP", "OBJECT_DETECTION"] as const;
export type DdsTopicName = typeof DDS_TOPICS[number];
export const TOPIC_GUIDE: Record<DdsTopicName, { label: string; purpose: string; key: string }> = {
  UAV_STATE: { label: "飞行状态", purpose: "位置与速度，供邻机感知和冲突预测使用。", key: "uav_id" },
  COLLISION_ALERT: { label: "碰撞告警", purpose: "发布冲突对象、风险和最近接近信息。", key: "self_id + peer_id" },
  AVOIDANCE_COMMAND: { label: "避障指令", purpose: "面向指定无人机的期望速度与避障状态。", key: "uav_id" },
  MISSION_COMMAND: { label: "任务指令", purpose: "任务启动、暂停、恢复等生命周期控制。", key: "target_uav_id" },
  FORMATION_COMMAND: { label: "编队指令", purpose: "领机向指定跟随机发布队形偏移与有效期。", key: "target_uav_id" },
  ENVIRONMENT_MAP: { label: "环境地图", purpose: "地图节点广播道路、障碍物和巡检区域的版本化数字模型。", key: "source_id + map_id + feature_id" },
  OBJECT_DETECTION: { label: "目标识别", purpose: "视觉节点发布一帧内归一化目标框、类别、置信度和可选测距。", key: "source_id + detection_index" },
  SYSTEM_STATUS: { label: "系统状态", purpose: "监控节点发布的健康与运行状态汇总。", key: "reporter_id" },
};
export interface EndpointQos {
  reliability: "RELIABLE" | "BEST_EFFORT" | "UNKNOWN";
  durability: "VOLATILE" | "NON_VOLATILE" | "UNKNOWN";
  history: "KEEP_LAST" | "KEEP_ALL" | "UNKNOWN";
  history_depth: number;
  deadline_ms: number | null;
  lifespan_ms?: number | null;
  liveliness: "AUTOMATIC" | "MANUAL" | "UNKNOWN";
  lease_ms: number | null;
}
export interface DdsTopic {
  name: DdsTopicName;
  samples_total: number;
  last_received_ms: number | null;
  last_source_timestamp_ms: number | null;
  last_receive_age_ms: number | null;
  reader_qos: EndpointQos | null;
  writer_qos: EndpointQos | null;
  qos_events_supported: boolean;
  deadline_missed_total: number | null;
  liveliness_changes_total: number | null;
  liveliness_alive: boolean | null;
  alive_writers: number | null;
  not_alive_writers: number | null;
}
export interface DdsEvent {
  id: number;
  topic: DdsTopicName;
  kind: "DEADLINE_MISSED" | "LIVELINESS_CHANGED";
  observed_at_ms: number;
  count: number;
  alive: boolean | null;
}
export interface DdsDiagnostics {
  available: boolean;
  domain_id: number;
  observer_id: number;
  observed_at_ms: number;
  observer_uptime_ms: number;
  topics: DdsTopic[];
  events: DdsEvent[];
}

const record = (value: unknown): value is Record<string, unknown> => typeof value === "object" && value !== null;
const count = (value: unknown): value is number => typeof value === "number" && Number.isInteger(value) && value >= 0;
const nullableCount = (value: unknown) => value === null || count(value);
const topicName = (value: unknown): value is DdsTopicName => DDS_TOPICS.includes(value as DdsTopicName);
function qos(value: unknown, writer: boolean): boolean {
  if (value === null) return true;
  return record(value) && ["RELIABLE", "BEST_EFFORT", "UNKNOWN"].includes(String(value.reliability))
    && ["VOLATILE", "NON_VOLATILE", "UNKNOWN"].includes(String(value.durability))
    && ["KEEP_LAST", "KEEP_ALL", "UNKNOWN"].includes(String(value.history))
    && count(value.history_depth) && nullableCount(value.deadline_ms)
    && ["AUTOMATIC", "MANUAL", "UNKNOWN"].includes(String(value.liveliness))
    && nullableCount(value.lease_ms) && (!writer || nullableCount(value.lifespan_ms));
}
function topic(value: unknown): boolean {
  if (!record(value) || !topicName(value.name) || !count(value.samples_total)
    || !nullableCount(value.last_received_ms) || !nullableCount(value.last_source_timestamp_ms)
    || !nullableCount(value.last_receive_age_ms) || !qos(value.reader_qos, false) || !qos(value.writer_qos, true)
    || typeof value.qos_events_supported !== "boolean") return false;
  if (value.samples_total === 0 && [value.last_received_ms, value.last_source_timestamp_ms, value.last_receive_age_ms].some(v => v !== null)) return false;
  if (value.samples_total > 0 && [value.last_received_ms, value.last_source_timestamp_ms, value.last_receive_age_ms].some(v => v === null)) return false;
  if (!value.qos_events_supported) return [value.deadline_missed_total, value.liveliness_changes_total,
    value.liveliness_alive, value.alive_writers, value.not_alive_writers].every(v => v === null);
  return ["UAV_STATE", "SYSTEM_STATUS"].includes(value.name)
    && count(value.deadline_missed_total) && count(value.liveliness_changes_total)
    && (value.liveliness_alive === null
      ? value.alive_writers === null && value.not_alive_writers === null
      : typeof value.liveliness_alive === "boolean" && count(value.alive_writers) && count(value.not_alive_writers));
}
function event(value: unknown): boolean {
  return record(value) && count(value.id) && value.id > 0 && topicName(value.topic)
    && ["UAV_STATE", "SYSTEM_STATUS"].includes(value.topic)
    && count(value.observed_at_ms) && count(value.count) && value.count > 0
    && (value.kind === "DEADLINE_MISSED" ? value.alive === null
      : value.kind === "LIVELINESS_CHANGED" && typeof value.alive === "boolean");
}
export function isDdsDiagnostics(value: unknown): value is DdsDiagnostics {
  if (!record(value) || typeof value.available !== "boolean" || !count(value.domain_id) || value.domain_id > 230
    || !count(value.observer_id) || (value.available && value.observer_id === 0)
    || !count(value.observed_at_ms) || !count(value.observer_uptime_ms)
    || !Array.isArray(value.topics) || !Array.isArray(value.events)) return false;
  const topics = value.topics;
  // Keep old five/six/seven-topic recordings readable while accepting the
  // current eight-topic live feed with OBJECT_DETECTION.
  if ((value.available ? ![5, 6, 7, 8].includes(value.topics.length) : value.topics.length !== 0)
    || value.events.length > 64) return false;
  if (value.available && !DDS_TOPICS.slice(0, 5).every(name => topics.some(t => record(t) && t.name === name))) return false;
  if (!value.topics.every(topic) || new Set(value.topics.map(t => t.name)).size !== value.topics.length
    || !value.events.every(event)) return false;
  return value.events.every((e, i, events) => i === 0 || e.id > events[i - 1].id);
}

// Differences in reader sample counters over observer monotonic uptime. This is
// local receive rate, never WebSocket frame rate or a network loss/latency metric.
export function topicSampleRate(snapshot: VisualizationSnapshot, frames: VisualizationSnapshot[], name: DdsTopicName): number | null {
  const current = snapshot.dds;
  const currentCount = current?.topics.find(t => t.name === name)?.samples_total;
  if (!current?.available || currentCount === undefined || !Number.isSafeInteger(currentCount)) return null;
  let candidate: { count: number; elapsed: number } | null = null;
  let previousTime = current.observer_uptime_ms;
  let previousCount = currentCount;
  for (let i = frames.length - 1; i >= 0; --i) {
    const frame = frames[i];
    const old = frame.dds;
    const oldCount = old?.topics.find(t => t.name === name)?.samples_total;
    if (!old?.available || old.domain_id !== current.domain_id || old.observer_id !== current.observer_id
      || frame.source?.session_id !== snapshot.source?.session_id || oldCount === undefined
      || !Number.isSafeInteger(oldCount) || old.observer_uptime_ms > previousTime || oldCount > previousCount) break;
    const elapsed = current.observer_uptime_ms - old.observer_uptime_ms;
    if (previousTime - old.observer_uptime_ms > 2500 || elapsed > 4000) break;
    previousTime = old.observer_uptime_ms;
    previousCount = oldCount;
    if (elapsed >= 500) candidate = { count: oldCount, elapsed };
    if (elapsed >= 2000) break;
  }
  return candidate ? (currentCount - candidate.count) * 1000 / candidate.elapsed : null;
}
export function observationState(snapshot: VisualizationSnapshot, stream: StreamState, paused: boolean, elapsedMs: number) {
  if (snapshot.data_mode !== "LIVE" || !snapshot.dds?.available) return "UNAVAILABLE";
  // A historical frame has its own source health; today's socket cannot change it.
  if (snapshot.source && (snapshot.source.state !== "HEALTHY"
    || (snapshot.source.last_update_age_ms ?? Infinity) + (paused ? 0 : Math.max(0, elapsedMs)) > snapshot.source.stale_after_ms)) return "STALE";
  if (paused) return "HISTORY";
  return stream === "CONNECTED" && elapsedMs < 3000 ? "LIVE" : "STALE";
}
export function sampleFreshness(topic: DdsTopic | undefined, extraAgeMs: number): "UNSEEN" | "RECENT" | "LATE" | "EVENT" {
  if (!topic || topic.last_receive_age_ms === null) return "UNSEEN";
  const deadline = topic.reader_qos?.deadline_ms;
  if (deadline === null || deadline === undefined) return "EVENT";
  return topic.last_receive_age_ms + Math.max(0, extraAgeMs) > deadline ? "LATE" : "RECENT";
}
