export type PatrolPhase = "IDLE" | "STARTING" | "RUNNING" | "STOPPING" | "FAILED";

export interface PatrolStatus {
  protocol: "sand-table-patrol/1";
  transport: "ZRDDS";
  domain_id: number;
  phase: PatrolPhase;
  run_id: string | null;
  started_at_ms: number | null;
  motion_start_at_ms: number | null;
  fleet_size: 3;
  map_ready: boolean;
  online_uav_ids: number[];
  incident_seed?: number | null;
  error: string | null;
}

function isOptionalTime(value: unknown): value is number | null {
  return value === null || (typeof value === "number" && Number.isSafeInteger(value) && value > 0);
}

export function isPatrolStatus(value: unknown): value is PatrolStatus {
  if (!value || typeof value !== "object" || Array.isArray(value)) return false;
  const item = value as Record<string, unknown>;
  return item.protocol === "sand-table-patrol/1" && item.transport === "ZRDDS"
    && typeof item.domain_id === "number" && Number.isInteger(item.domain_id)
    && item.domain_id >= 0 && item.domain_id <= 230
    && ["IDLE", "STARTING", "RUNNING", "STOPPING", "FAILED"].includes(String(item.phase))
    && (item.run_id === null || (typeof item.run_id === "string" && item.run_id.length > 0))
    && isOptionalTime(item.started_at_ms) && isOptionalTime(item.motion_start_at_ms)
    && item.fleet_size === 3 && typeof item.map_ready === "boolean"
    && Array.isArray(item.online_uav_ids)
    && item.online_uav_ids.every((id) => [7201, 7202, 7203].includes(Number(id)))
    && new Set(item.online_uav_ids).size === item.online_uav_ids.length
    && (item.incident_seed === undefined || item.incident_seed === null ||
      (typeof item.incident_seed === "number" && Number.isSafeInteger(item.incident_seed)
        && item.incident_seed > 0))
    && (item.error === null || typeof item.error === "string");
}

export function patrolApiUrl(gatewayUrl: string): string {
  const url = new URL(gatewayUrl);
  if (!["ws:", "wss:"].includes(url.protocol) || !["localhost", "127.0.0.1"].includes(url.hostname)
    || url.username || url.password) throw new Error("巡检控制仅支持本机网关");
  url.protocol = url.protocol === "wss:" ? "https:" : "http:";
  url.pathname = "/api/v1/patrol";
  url.search = "";
  url.hash = "";
  return url.toString();
}

export async function requestPatrol(url: string, signal: AbortSignal,
  action?: "start" | "stop"): Promise<PatrolStatus> {
  const response = await fetch(url, {
    signal,
    cache: "no-store",
    ...(action ? { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action }) } : {}),
  });
  if (response.status === 404 || response.status === 405)
    throw new Error("当前是只读网关；请用 gateway.py patrol 启动可控巡检网关");
  if (!response.ok) throw new Error(`巡检网关请求失败（HTTP ${response.status}）`);
  const value: unknown = await response.json();
  if (!isPatrolStatus(value)) throw new Error("巡检网关返回了无效状态");
  return value;
}
