import { useEffect, useRef, useState } from "react";
import { Play, RefreshCw, Waypoints } from "lucide-react";
import type { PerceptionObstacleSnapshot, UavSnapshot } from "../types";
import { patrolApiUrl, requestPatrol, type PatrolStatus } from "../data/patrolControl";
import { fireDetection, inspectionClasses, INSPECTION_CLASS_LABELS } from "../data/inspectionDetection";

export function PatrolControlPanel({ gatewayUrl, uavs, movingCount, reachedCount,
  perceptionObstacles, onRestart }: { gatewayUrl: string; uavs: UavSnapshot[]; movingCount: number;
  perceptionObstacles: PerceptionObstacleSnapshot[];
  reachedCount: number; onRestart: () => void }) {
  const [status, setStatus] = useState<PatrolStatus | null>(null);
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [recognized, setRecognized] = useState<Set<number>>(new Set());
  const [fireSourceId, setFireSourceId] = useState<number | null>(null);
  const inFlight = useRef(false);
  useEffect(() => {
    let active = true;
    let controller: AbortController | null = null;
    const poll = async () => {
      if (inFlight.current) return;
      inFlight.current = true;
      controller = new AbortController();
      const timer = window.setTimeout(() => controller?.abort(), 5000);
      try {
        const next = await requestPatrol(patrolApiUrl(gatewayUrl), controller.signal);
        if (active) { setStatus(next); setError(""); }
      } catch (reason) {
        if (active) setError(reason instanceof Error && reason.name !== "AbortError"
          ? reason.message : "巡检网关响应超时");
      } finally {
        window.clearTimeout(timer);
        inFlight.current = false;
      }
    };
    void poll();
    const timer = window.setInterval(() => void poll(), 1200);
    return () => { active = false; controller?.abort(); window.clearInterval(timer); };
  }, [gatewayUrl]);
  useEffect(() => {
    setRecognized(new Set());
    setFireSourceId(null);
  }, [status?.run_id]);
  useEffect(() => {
    const classes = inspectionClasses(perceptionObstacles);
    if (classes.size) setRecognized(previous => new Set([...previous, ...classes]));
    const fire = fireDetection(perceptionObstacles);
    if (fire) setFireSourceId(fire.source_id);
  }, [perceptionObstacles]);

  const restart = async () => {
    if (inFlight.current) return;
    inFlight.current = true;
    setBusy(true);
    const controller = new AbortController();
    const timer = window.setTimeout(() => controller.abort(), 30000);
    try {
      const next = await requestPatrol(patrolApiUrl(gatewayUrl), controller.signal, "start");
      setStatus(next); setError(""); onRestart();
    } catch (reason) {
      setError(reason instanceof Error && reason.name !== "AbortError"
        ? reason.message : "重启巡检超时，请等待状态刷新");
    } finally {
      window.clearTimeout(timer); inFlight.current = false; setBusy(false);
    }
  };

  const starting = status?.phase === "STARTING" || status?.phase === "STOPPING";
  const yieldingCount = Math.max(0, uavs.filter(uav => uav.status === "ONLINE").length
    - movingCount - reachedCount);
  const fleetStatus = fireSourceId !== null ? "火情告警 · 三机已停止"
    : status?.phase === "STOPPING" ? "正在停止上一轮巡检"
    : status?.phase === "STARTING"
      ? `正在建立新一轮 · 地图${status.map_ready ? "就绪" : "等待"} · 节点 ${status.online_uav_ids.length}/3`
      : reachedCount === 3 ? "3/3 已到达终点" : yieldingCount > 0 && movingCount > 0
        ? `三机协同巡检 · ${yieldingCount} 架路口让行` : movingCount
          ? `${movingCount}/3 协同巡检` : uavs.some(uav => uav.status === "STALE")
            ? "巡检遥测已过期" : uavs.length === 3 ? "3/3 在线 · 等待起飞" : `等待节点 ${uavs.length}/3`;
  const hasRun = !!status?.run_id || reachedCount === 3;
  return <section className="algorithm-lab external-patrol" aria-label="沙盘三机全域巡检控制">
    <div className="algorithm-heading"><div><p className="eyebrow">SAND TABLE PATROL</p>
      <h2><Waypoints size={19} /> 三机全域巡检</h2></div>
      <div className="patrol-actions">
        <span className={`experiment-phase ${movingCount ? "phase-running" : ""}`}>{fleetStatus}</span>
        <button className="run-algorithm" type="button" disabled={!status || busy || starting}
          onClick={() => void restart()}>{busy || starting ? <RefreshCw className="spin" size={14} />
            : hasRun ? <RefreshCw size={14} /> : <Play size={14} />}
          {busy || starting ? "正在重启" : hasRun ? "重新开始" : "开始巡检"}</button>
      </div>
    </div>
    {error && <p className="algorithm-error" role="alert">{error}</p>}
    {status?.error && <p className="algorithm-error" role="alert">{status.error}</p>}
    {fireSourceId !== null && <p className="algorithm-error" role="alert">
      火情告警 · UAV-{fireSourceId} 识别到火灾 · MISSION_COMMAND/ABORT 已广播 · 三机巡检停止
    </p>}
    <div className="patrol-perception-status" role="status">
      <b>沙盘目标识别 · OBJECT_DETECTION</b>
      <span>{[2, 3, 4].map(classId =>
        `${INSPECTION_CLASS_LABELS[classId]}：${recognized.has(classId) ? "已识别" : "扫描中"}`).join(" · ")}</span>
      <span>地物位于飞行高度下方，仅参与巡检识别；避障只针对无人机。</span>
    </div>
  </section>;
}
