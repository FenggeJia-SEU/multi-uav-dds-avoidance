import { useEffect, useMemo, useState } from "react";
import {
  Activity,
  AlertTriangle,
  CirclePause,
  Clock3,
  Crosshair,
  Gauge,
  LocateFixed,
  Play,
  Radio,
  RefreshCw,
  RotateCcw,
  ShieldCheck,
  Waypoints,
  Wifi,
  WifiOff,
} from "lucide-react";
import { AirspaceScene } from "./components/AirspaceScene";
import { MetricChart } from "./components/MetricChart";
import { useVisualizationStream } from "./data/useVisualizationStream";
import {
  formatClock,
  formatMetric,
  riskForUav,
  speedMagnitude,
} from "./data/snapshot";
import {
  DEMO_PLANNERS,
  DEMO_SCENARIOS,
  type DemoPlannerId,
  type DemoScenarioId,
} from "./data/demoScenario";
import type { RiskLevel } from "./types";

const MODE_LABEL = {
  LIVE: "实时 DDS",
  REPLAY: "CSV 回放",
  DEMO: "本地场景演示",
} as const;

const RISK_LABEL: Record<RiskLevel, string> = {
  NONE: "正常",
  WARNING: "预警",
  CRITICAL: "严重",
  UNKNOWN: "未知",
};

function riskClass(risk: RiskLevel) {
  return `risk-${risk.toLowerCase()}`;
}

export default function App() {
  const stream = useVisualizationStream();
  const { snapshot } = stream;
  const [selectedUavId, setSelectedUavId] = useState<number | null>(null);
  const [resetToken, setResetToken] = useState(0);

  useEffect(() => {
    if (
      snapshot.uavs.length > 0 &&
      !snapshot.uavs.some((uav) => uav.uav_id === selectedUavId)
    ) {
      setSelectedUavId(snapshot.uavs[0].uav_id);
    }
  }, [selectedUavId, snapshot.uavs]);

  const displayedFrames = useMemo(
    () => stream.frames.slice(0, stream.cursor + 1).slice(-120),
    [stream.cursor, stream.frames],
  );
  const systemStatus = snapshot.system_status[0];
  const staleCount = snapshot.uavs.filter((uav) => uav.status === "STALE").length;
  const criticalCount = snapshot.alerts.filter(
    (alert) => alert.risk_level === "CRITICAL",
  ).length;
  const warningCount = snapshot.alerts.filter(
    (alert) => alert.risk_level === "WARNING",
  ).length;
  const alertRisk: RiskLevel = criticalCount
    ? "CRITICAL"
    : warningCount
      ? "WARNING"
      : "NONE";
  const overallRisk: RiskLevel = systemStatus?.health_level === "CRITICAL"
    ? "CRITICAL"
    : systemStatus?.health_level === "DEGRADED" && alertRisk === "NONE"
      ? "WARNING"
      : alertRisk;
  const communicationHealthy =
    stream.streamState === "CONNECTED" &&
    (systemStatus?.communication_healthy ?? true);
  const isDemo = snapshot.data_mode === "DEMO";
  const scenario = DEMO_SCENARIOS.find(
    (option) => option.id === stream.demoScenario,
  ) ?? DEMO_SCENARIOS[0];
  const demoPlanner = DEMO_PLANNERS.find(
    (option) => option.id === stream.demoPlanner,
  ) ?? DEMO_PLANNERS[0];
  const rawPlanner = snapshot.uavs.find((uav) => uav.monitoring)?.monitoring
    ?.planner ?? "--";
  const planner = isDemo ? demoPlanner.label : rawPlanner;
  const minimumSeparation = snapshot.uavs.find(
    (uav) => uav.monitoring?.min_separation_m != null,
  )?.monitoring?.min_separation_m;

  return (
    <main className="dashboard-shell">
      <div className="ambient-grid" aria-hidden="true" />

      <header className="topbar">
        <div className="brand-lockup">
          <div className="brand-mark"><Crosshair size={22} /></div>
          <div>
            <p className="eyebrow">DDS AIRSPACE / ENU</p>
            <h1>多无人机协同避障态势</h1>
          </div>
        </div>

        <div className="top-stats">
          <div className="top-stat">
            <span>系统</span>
            <strong className={riskClass(overallRisk)}>{RISK_LABEL[overallRisk]}</strong>
          </div>
          <div className="top-stat">
            <span>数据源</span>
            <strong>{MODE_LABEL[snapshot.data_mode]}</strong>
          </div>
          <div className="top-stat planner-stat">
            <span>当前算法</span>
            <strong>{planner}</strong>
          </div>
          <div className="top-stat">
            <span>在线</span>
            <strong>{snapshot.uavs.length - staleCount}/{snapshot.uavs.length}</strong>
          </div>
          <div className="top-stat time-stat">
            <span>系统时刻</span>
            <strong>{formatClock(snapshot.timestamp_ms)}</strong>
          </div>
        </div>

        <div className={`connection-chip state-${stream.streamState.toLowerCase()}`}>
          {stream.streamState === "CONNECTED" ? <Wifi size={16} /> : <WifiOff size={16} />}
          <span>
            {stream.streamState === "CONNECTED"
              ? isDemo
                ? "演示网关已连接"
                : "网关已连接"
              : stream.streamState === "CONNECTING"
                ? "正在连接网关"
                : "网关未连接 · 演示模式"}
          </span>
        </div>
      </header>

      <section className="workspace">
        <aside className="panel fleet-panel">
          <div className="panel-heading">
            <div>
              <p className="eyebrow">FLEET STATUS</p>
              <h2>无人机编队</h2>
            </div>
            <span className="panel-count">{snapshot.uavs.length.toString().padStart(2, "0")}</span>
          </div>

          <div className="fleet-list">
            {snapshot.uavs.map((uav, index) => {
              const risk = riskForUav(uav, snapshot.alerts);
              const selected = uav.uav_id === selectedUavId;
              return (
                <button
                  className={`uav-card ${selected ? "selected" : ""}`}
                  key={uav.uav_id}
                  onClick={() => setSelectedUavId(uav.uav_id)}
                  type="button"
                  aria-pressed={selected}
                >
                  <div className="uav-card-top">
                    <div className="uav-identity">
                      <span className={`uav-color color-${index % 5}`} />
                      <strong>UAV-{uav.uav_id.toString().padStart(2, "0")}</strong>
                    </div>
                    <span className={`status-pill ${uav.status.toLowerCase()}`}>
                      {uav.status === "ONLINE" ? "在线" : "过期"}
                    </span>
                  </div>
                  <div className="uav-position">
                    <span>E {formatMetric(uav.position_enu_m.east)} m</span>
                    <span>N {formatMetric(uav.position_enu_m.north)} m</span>
                    <span>U {formatMetric(uav.position_enu_m.up)} m</span>
                  </div>
                  <div className="uav-card-bottom">
                    <span><Gauge size={14} /> {formatMetric(speedMagnitude(uav.velocity_enu_mps), 2)} m/s</span>
                    <span className={riskClass(risk)}>{RISK_LABEL[risk]}</span>
                  </div>
                  <div className="age-track" aria-label={`状态时延 ${uav.state_age_ms} 毫秒`}>
                    <span style={{ width: `${Math.min(100, uav.state_age_ms / 10)}%` }} />
                  </div>
                </button>
              );
            })}
          </div>

          <div className="fleet-summary">
            <div><span>过期节点</span><strong>{staleCount}</strong></div>
            <div><span>无效帧</span><strong>{stream.invalidFrameCount}</strong></div>
            <div><span>坐标系</span><strong>ENU</strong></div>
          </div>
        </aside>

        <section className="scene-panel" aria-label="空域三维态势">
          <div className="scene-heading">
            <div>
              <p className="eyebrow">3D AIRSPACE SITUATION</p>
              <h2>{isDemo ? `${scenario.label} · ${planner}` : "局部空域态势"}</h2>
            </div>
            <div className="scene-tools">
              <span><LocateFixed size={14} /> E 东 / N 北 / U 上</span>
              <button type="button" onClick={() => setResetToken((token) => token + 1)}>
                <RotateCcw size={15} /> 重置视角
              </button>
            </div>
          </div>

          {isDemo && (
            <section className="demo-lab" aria-label="场景与算法演示选择">
              <div className="demo-lab-heading">
                <span><Waypoints size={15} /> 标准场景</span>
                <small>{scenario.description}</small>
              </div>
              <label className="scenario-select">
                <span>场景</span>
                <select
                  value={stream.demoScenario}
                  onChange={(event) => stream.setDemoScenario(
                    event.target.value as DemoScenarioId,
                  )}
                >
                  {DEMO_SCENARIOS.map((option) => (
                    <option key={option.id} value={option.id}>
                      {option.label}
                    </option>
                  ))}
                </select>
              </label>
              <div className="planner-switch" role="group" aria-label="演示算法">
                {DEMO_PLANNERS.map((option) => (
                  <button
                    className={stream.demoPlanner === option.id ? "active" : ""}
                    key={option.id}
                    onClick={() => stream.setDemoPlanner(option.id as DemoPlannerId)}
                    title={option.description}
                    type="button"
                  >
                    {option.label}
                  </button>
                ))}
              </div>
              <button
                className="demo-restart"
                onClick={stream.restartDemo}
                type="button"
              >
                <RefreshCw size={14} /> 重新开始
              </button>
              <p className="demo-disclaimer" title={demoPlanner.description}>
                {demoPlanner.description} · 确定性可视化演示，非算法评测结果
              </p>
              <div className="demo-progress" aria-label={`场景进度 ${Math.round(stream.demoProgress * 100)}%`}>
                <span style={{ width: `${stream.demoProgress * 100}%` }} />
              </div>
            </section>
          )}

          <AirspaceScene
            snapshot={snapshot}
            frames={displayedFrames}
            selectedUavId={selectedUavId}
            resetToken={resetToken}
            viewKey={isDemo ? stream.demoScenario : snapshot.data_mode}
          />

          <div className="axis-key" aria-label="ENU 坐标轴映射">
            <span className="axis-east">E 东</span>
            <span className="axis-north">N 北</span>
            <span className="axis-up">U 上</span>
            <small>场景映射：X=E · −Z=N · Y=U</small>
          </div>

          <div className="scene-legend">
            <span><i className="legend-line trajectory" />历史轨迹</span>
            <span><i className="legend-line velocity" />速度方向</span>
            <span><i className="legend-line conflict" />冲突关系</span>
          </div>
          <div className="scene-corners" aria-hidden="true"><i /><i /><i /><i /></div>
        </section>

        <aside className="right-rail">
          <section className="panel alerts-panel">
            <div className="panel-heading compact">
              <div>
                <p className="eyebrow">COLLISION ALERT</p>
                <h2>冲突告警</h2>
              </div>
              <span className={`alert-total ${riskClass(overallRisk)}`}>
                {snapshot.alerts.length}
              </span>
            </div>

            <div className="alert-list">
              {snapshot.alerts.length === 0 ? (
                <div className="empty-state">
                  <ShieldCheck size={24} />
                  <span>当前无活动冲突</span>
                </div>
              ) : (
                snapshot.alerts.map((alert) => (
                  <article
                    className={`alert-card ${riskClass(alert.risk_level)}`}
                    key={`${alert.self_id}-${alert.peer_id}`}
                  >
                    <AlertTriangle size={18} />
                    <div className="alert-main">
                      <strong>UAV-{alert.self_id} ↔ UAV-{alert.peer_id}</strong>
                      <span>{alert.risk_level === "CRITICAL" ? "严重冲突" : "提前预警"}</span>
                    </div>
                    <div className="alert-metrics">
                      <span>TCPA <b>{formatMetric(alert.tcpa_s)} s</b></span>
                      <span>DCPA <b>{formatMetric(alert.dcpa_3d_m)} m</b></span>
                    </div>
                  </article>
                ))
              )}
            </div>
          </section>

          <section className="panel health-panel">
            <div className="panel-heading compact">
              <div>
                <p className="eyebrow">SYSTEM HEALTH</p>
                <h2>通信与算法</h2>
              </div>
              {communicationHealthy ? <Radio className="healthy-icon" size={19} /> : <WifiOff className="critical-icon" size={19} />}
            </div>
            <div className="health-grid">
              <div><span>当前算法</span><strong>{planner}</strong></div>
              <div><span>当前最小间距</span><strong>{formatMetric(minimumSeparation)} m</strong></div>
              <div><span>最大时延</span><strong>{formatMetric(systemStatus?.max_state_age_ms, 0)} ms</strong></div>
              <div><span>累计丢帧</span><strong>{systemStatus?.dropped_state_count ?? "--"}</strong></div>
            </div>
            <div className="chart-heading">
              <span><Activity size={14} /> 最近 60 帧</span>
              <span>时延 / 耗时</span>
            </div>
            <MetricChart frames={displayedFrames} />
          </section>

          <section className="panel envelope-panel">
            <div className="envelope-icon"><ShieldCheck size={19} /></div>
            <div>
              <span>安全包络</span>
              <strong>
                {snapshot.safety_envelope.configured
                  ? `H ${formatMetric(snapshot.safety_envelope.horizontal_m)} m · V ${formatMetric(snapshot.safety_envelope.vertical_m)} m`
                  : "等待实机参数"}
              </strong>
            </div>
          </section>
        </aside>
      </section>

      <footer className="timeline-panel">
        <div className="timeline-state">
          <Clock3 size={17} />
          <div>
            <span>{stream.paused ? "本地回看" : "最新帧"}</span>
            <strong>{formatClock(snapshot.timestamp_ms)}</strong>
          </div>
        </div>

        <button className="timeline-button" type="button" onClick={stream.togglePaused}>
          {stream.paused ? <Play size={17} /> : <CirclePause size={17} />}
          {stream.paused ? "继续" : "暂停"}
        </button>

        <input
          className="timeline-range"
          type="range"
          min={0}
          max={Math.max(0, stream.frames.length - 1)}
          value={stream.cursor}
          onChange={(event) => stream.seek(Number(event.target.value))}
          aria-label="本地历史帧时间轴"
        />

        <div className="timeline-count">
          <span>FRAME</span>
          <strong>{String(stream.cursor + 1).padStart(3, "0")} / {String(stream.frames.length).padStart(3, "0")}</strong>
        </div>

        <button className="latest-button" type="button" onClick={stream.jumpToLatest} disabled={!stream.paused}>
          <Radio size={16} /> 回到最新
        </button>
      </footer>
    </main>
  );
}
