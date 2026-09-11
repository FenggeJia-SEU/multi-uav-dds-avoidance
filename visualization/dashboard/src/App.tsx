import { SceneLayerControls } from "./components/SceneLayerControls";
import { DEFAULT_SCENE_LAYERS } from "./data/sceneDisplay";
import { RecordingPanel } from "./components/RecordingPanel";
import { DefenseGuide } from "./components/DefenseGuide";
import { PredictionPanel } from "./components/PredictionPanel";
import { FormationPanel } from "./components/FormationPanel";
import { formationView } from "./data/formation";
import { DEFAULT_PREDICTION, predictTrajectory } from "./data/trajectoryPrediction";
import { validatePredictionHistory } from "./data/predictionValidation";
import { AlgorithmSimulationPanel } from "./components/AlgorithmSimulationPanel";
import { PatrolControlPanel } from "./components/PatrolControlPanel";
import { SIM_PLANNERS, SIM_SCENARIOS } from "./data/algorithmSimulation";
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
import { AirspaceLegend, AirspaceScene, cpaColor, uavColor } from "./components/AirspaceScene";
import { DdsPanel } from "./components/DdsPanel";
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
import type { RiskLevel, SourceSelection } from "./types";
import { SOURCE_LABELS, STREAM_LABELS, observedHealth } from "./data/sourceSession";
import { displayedEnvironmentMap, isSurveyedSandTableMap,
  surveyedSandTableCooperativeGoal } from "./data/environmentMap";
import { INSPECTION_CLASS_LABELS,
  inspectionClassesForSource } from "./data/inspectionDetection";

const RISK_LABEL: Record<RiskLevel, string> = {
  NONE: "正常",
  WARNING: "预警",
  CRITICAL: "严重",
  UNKNOWN: "未知",
};

function riskClass(risk: RiskLevel) {
  return `risk-${risk.toLowerCase()}`;
}

function loopbackGatewayAt(current: string, port: number) {
  try {
    const parsed = new URL(current);
    parsed.protocol = parsed.protocol === "wss:" ? "wss:" : "ws:";
    parsed.hostname = "127.0.0.1";
    parsed.port = String(port);
    parsed.pathname = "/ws";
    parsed.search = "";
    parsed.hash = "";
    return parsed.toString();
  } catch {
    return `ws://127.0.0.1:${port}/ws`;
  }
}

export default function App() {
  const stream = useVisualizationStream();
  const { snapshot } = stream;
  const historical = stream.fileReplay || stream.paused;
  const [selectedUavId, setSelectedUavId] = useState<number | null>(null);
  const [view, setView] = useState<"AIRSPACE" | "DDS" | "PREDICTION" | "FORMATION">("PREDICTION");
  const [showcaseMode, setShowcaseMode] = useState<"AVOIDANCE" | "FORMATION" | "PATROL">("AVOIDANCE");
  const [sceneLayers, setSceneLayers] = useState(DEFAULT_SCENE_LAYERS);
  const [showSlots, setShowSlots] = useState(true);
  const [predictionSettings, setPredictionSettings] = useState(DEFAULT_PREDICTION);
  const [showForecast, setShowForecast] = useState(true);
  const [showUncertainty, setShowUncertainty] = useState(true);
  const [selectedPairKey, setSelectedPairKey] = useState<string | null>(null);
  const [resetToken, setResetToken] = useState(0);
  const [gatewayDraft, setGatewayDraft] = useState(stream.gatewayUrl);

  useEffect(() => {
    if (
      snapshot.uavs.length > 0 &&
      !snapshot.uavs.some((uav) => uav.uav_id === selectedUavId)
    ) {
      setSelectedUavId(snapshot.uavs[0].uav_id);
    }
  }, [selectedUavId, snapshot.uavs]);

  const displayedFrames = useMemo(
    () => stream.frames.slice(0, stream.cursor + 1).slice(snapshot.simulation ? -900 : -120),
    [stream.cursor, stream.frames, snapshot.simulation],
  );
  const analysisFrames = useMemo(() => stream.frames.slice(0, stream.cursor + 1), [stream.frames, stream.cursor]);
  const rawSnapshot = analysisFrames[analysisFrames.length - 1] ?? snapshot;
  const formation = formationView(rawSnapshot, stream.streamState, historical, stream.receivedAgeMs);
  const sceneFormation = view === "FORMATION" && showSlots && formation?.usable ? formation.metadata : undefined;
  const predictionElapsed = historical || rawSnapshot.data_mode !== "LIVE" ? 0 : stream.receivedAgeMs;
  const prediction = useMemo(() => predictTrajectory(rawSnapshot, predictionSettings, {
    elapsedMs: predictionElapsed, historical, streamState: stream.streamState,
  }), [rawSnapshot, predictionSettings, predictionElapsed, historical, stream.streamState]);
  const evidence = useMemo(() => validatePredictionHistory(analysisFrames, predictionSettings), [analysisFrames, predictionSettings]);
  const selectedPair = prediction.pairs.find(pair => pair.key === selectedPairKey) ?? prediction.pairs[0] ?? null;
  const communicationHealth = stream.fileReplay ? "历史记录" : observedHealth(snapshot, stream.streamState, stream.paused ? 0 : stream.receivedAgeMs);
  const hasData = stream.frames.length > 0;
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
  const overallRisk: RiskLevel = !snapshot.uavs.length || staleCount > 0
    ? "UNKNOWN" : communicationHealth === "异常" ? "CRITICAL"
      : alertRisk !== "NONE" ? alertRisk
        : communicationHealth === "未知" ? "UNKNOWN"
          : communicationHealth === "降级" ? "WARNING" : "NONE";
  const communicationHealthy = communicationHealth === "正常";
  const isDemo = stream.sourceSelection === "DEMO";
  const scenario = DEMO_SCENARIOS.find(
    (option) => option.id === stream.demoScenario,
  ) ?? DEMO_SCENARIOS[0];
  const demoPlanner = DEMO_PLANNERS.find(
    (option) => option.id === stream.demoPlanner,
  ) ?? DEMO_PLANNERS[0];
  const rawPlanner = snapshot.uavs.find((uav) => uav.monitoring)?.monitoring
    ?.planner ?? "--";
  const planner = isDemo ? demoPlanner.label : snapshot.simulation ? SIM_PLANNERS[snapshot.simulation.planner] : rawPlanner;
  const minimumSeparation = snapshot.uavs.find(
    (uav) => uav.monitoring?.min_separation_m != null,
  )?.monitoring?.min_separation_m;
  const environmentMap = displayedEnvironmentMap(snapshot);
  const surveyedSandTable = isSurveyedSandTableMap(environmentMap);
  const patrolUavs = surveyedSandTable
    ? snapshot.uavs.filter((uav) => uav.uav_id >= 7201 && uav.uav_id <= 7203)
        .sort((lhs, rhs) => lhs.uav_id - rhs.uav_id) : [];
  const patrolMovingCount = patrolUavs.filter((uav) => uav.status === "ONLINE" &&
    speedMagnitude(uav.velocity_enu_mps) >= 0.05).length;
  const patrolReachedCount = patrolUavs.filter((uav) => {
    const goal = surveyedSandTableCooperativeGoal(uav.uav_id - 7201, uav.position_enu_m.up);
    return uav.status === "ONLINE" && speedMagnitude(uav.velocity_enu_mps) < 0.05 &&
      Math.hypot(uav.position_enu_m.east - goal.east,
        uav.position_enu_m.north - goal.north) <= 0.08;
  }).length;
  const missionView = showcaseMode === "FORMATION" ? "FORMATION"
    : showcaseMode === "AVOIDANCE" ? "PREDICTION" : "AIRSPACE";
  const openShowcase = (mode: "AVOIDANCE" | "FORMATION" | "PATROL") => {
    setShowcaseMode(mode);
    const address = loopbackGatewayAt(stream.gatewayUrl, mode === "PATROL" ? 8766 : 8765);
    setGatewayDraft(address);
    stream.connectToGateway(address);
    stream.setSourceSelection("SIMULATION");
    setView(mode === "FORMATION" ? "FORMATION" : mode === "AVOIDANCE" ? "PREDICTION" : "AIRSPACE");
  };

  return (
    <main className={`dashboard-shell${stream.sourceSelection === "SIMULATION" ? " has-algorithm-lab" : ""}`}>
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
            <strong>{stream.fileReplay ? "离线记录" : SOURCE_LABELS[stream.sourceSelection]}</strong>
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
            <span>{stream.fileReplay ? "记录时刻" : "系统时刻"}</span>
            <strong>{snapshot.timestamp_ms ? formatClock(snapshot.timestamp_ms) : "--:--:--"}</strong>
          </div>
        </div>

        <div className={`connection-chip state-${stream.streamState.toLowerCase()}`}>
          {stream.streamState === "CONNECTED" ? <Wifi size={16} /> : <WifiOff size={16} />}
          <span>
            {STREAM_LABELS[stream.streamState]}
          </span>
        </div>
      </header>

      <section className="source-panel" aria-label="数据源设置">
        <div className="source-switch" role="group" aria-label="选择数据源">
          {(Object.keys(SOURCE_LABELS) as SourceSelection[]).map((source) => (
            <button key={source} type="button" aria-pressed={stream.sourceSelection === source}
              className={stream.sourceSelection === source ? "active" : ""}
              onClick={() => stream.setSourceSelection(source)}>{SOURCE_LABELS[source]}</button>
          ))}
        </div>
        {!isDemo && !stream.fileReplay && <form className="gateway-form" onSubmit={(event) => {
          event.preventDefault(); stream.connectToGateway(gatewayDraft);
        }}>
          <label htmlFor="gateway-url">网关地址</label>
          <input id="gateway-url" value={gatewayDraft} spellCheck={false}
            onChange={(event) => setGatewayDraft(event.target.value)} />
          <button type="submit">连接 / 重连</button>
        </form>}
        <div className="view-switch" role="group" aria-label="观测视图">
          <button type="button" aria-pressed={view !== "DDS"} onClick={() => setView(missionView)}><Activity size={15} /> 任务态势</button>
          <button type="button" aria-pressed={view === "DDS"} onClick={() => setView("DDS")}><Radio size={15} /> DDS 观测</button>
        </div>
        <p className="source-detail" role="status">{stream.connectionDetail}</p>
        <div className="source-provenance">
          {stream.fileReplay ? "记录文件 → 本机历史分析" : stream.sourceSelection === "REAL" ? "实机 ROS2 位姿 → UDP 状态桥 → ZRDDS → 实测轨迹"
            : stream.sourceSelection === "SIMULATION" ? "C++ 仿真节点 / 通信样例 → ZRDDS Reader → 网关 → 接收轨迹"
              : stream.sourceSelection === "REPLAY" ? "监控 CSV → 网关 → 历史轨迹" : "本地场景演示 · 无需网关"}
        </div>
      </section>

      <DefenseGuide onView={setView} />

      {(stream.sourceSelection === "DEMO" || stream.sourceSelection === "SIMULATION") &&
        <section className="showcase-modes" aria-label="三大演示场景">
          <div className="showcase-heading"><div><p className="eyebrow">MISSION SCENARIOS</p>
            <h2>三大场景</h2></div></div>
          <div className="showcase-grid">
            <button type="button" className={showcaseMode === "AVOIDANCE" ? "active" : ""}
              onClick={() => openShowcase("AVOIDANCE")}>
              <strong>01 · 自由空域多机避障</strong><span>对头、交叉、追越、三机汇聚（同高度水平避让）</span>
            </button>
            <button type="button" className={showcaseMode === "FORMATION" ? "active" : ""}
              onClick={() => openShowcase("FORMATION")}>
              <strong>02 · DDS 编队避障</strong><span>三角/横队/纵队切换、穿越避让、自动归队</span>
            </button>
            <button type="button" className={showcaseMode === "PATROL" ? "active" : ""}
              onClick={() => openShowcase("PATROL")}>
              <strong>03 · 沙盘全域巡检</strong><span>三机分区面覆盖、地物识别、随机火情告警、协同停航</span>
            </button>
          </div>
        </section>}

      {stream.sourceSelection === "SIMULATION" && (showcaseMode === "PATROL"
        ? <PatrolControlPanel gatewayUrl={stream.gatewayUrl} uavs={patrolUavs}
          movingCount={patrolMovingCount} reachedCount={patrolReachedCount}
          perceptionObstacles={snapshot.perception_obstacles ?? []}
          onRestart={() => stream.jumpToLatest()} />
        : <AlgorithmSimulationPanel key={`${stream.gatewayUrl}:${showcaseMode}`}
          family={showcaseMode === "FORMATION" ? "FORMATION" : "AVOIDANCE"}
          gatewayUrl={stream.gatewayUrl} displayed={snapshot.simulation} paused={stream.paused} onRun={() => {
            stream.jumpToLatest(); setView(missionView);
          }} />)}

      {view === "DDS" ? <DdsPanel snapshot={snapshot} frames={displayedFrames}
        streamState={stream.streamState} paused={historical} receivedAgeMs={stream.receivedAgeMs} /> :
      <section className={`workspace${view === "PREDICTION" || view === "FORMATION" ? " prediction-workspace" : ""}`}>
        <aside className="panel fleet-panel">
          <div className="panel-heading">
            <div>
              <p className="eyebrow">FLEET STATUS</p>
              <h2>无人机状态</h2>
            </div>
            <span className="panel-count">{snapshot.uavs.length.toString().padStart(2, "0")}</span>
          </div>

          <div className="fleet-list">
            {snapshot.uavs.length === 0 && <p className="empty-fleet">等待 {SOURCE_LABELS[stream.sourceSelection]} 数据</p>}
            {snapshot.uavs.map((uav, index) => {
              const risk = uav.status === "STALE" ? "UNKNOWN" : riskForUav(uav, snapshot.alerts);
              const selected = uav.uav_id === selectedUavId;
              const recognizedLabels = [...inspectionClassesForSource(
                snapshot.perception_obstacles ?? [], uav.uav_id)]
                .map(classId => INSPECTION_CLASS_LABELS[classId])
                .filter((label): label is string => !!label);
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
                      <span className="uav-color" style={{ color: uavColor(index), backgroundColor: uavColor(index) }} />
                      <strong>UAV-{uav.uav_id.toString().padStart(2, "0")}</strong>
                    </div>
                    <span className={`status-pill ${uav.status.toLowerCase()}`}>
                      {stream.fileReplay ? (uav.status === "ONLINE" ? "记录时在线" : "记录时过期") : (uav.status === "ONLINE" ? "在线" : "过期")}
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
                  {showcaseMode === "PATROL" && surveyedSandTable &&
                    <div className={`uav-recognition${recognizedLabels.includes("火情") ? " fire" : ""}`}>
                      <span>视觉识别</span>
                      <strong>{recognizedLabels.length
                        ? `识别到：${recognizedLabels.join("、")}` : "扫描中"}</strong>
                    </div>}
                  <div className="uav-age">状态年龄 {Math.round(uav.state_age_ms)} ms</div>
                  <div className="age-track" aria-label={`状态年龄 ${Math.round(uav.state_age_ms)} 毫秒`}>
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
          <div className="scene-viewport">
          <div className="scene-heading">
            <div>
              <p className="eyebrow">3D AIRSPACE SITUATION</p>
              <h2>{surveyedSandTable ? "实测沙盘 · 三机全域巡检" : isDemo ? `${scenario.label} · ${planner}` : stream.sourceSelection === "REAL" ? "实机轨迹 · ENU" : snapshot.simulation ? `${SIM_SCENARIOS[snapshot.simulation.scenario]} · ${planner}` : "局部空域态势"}</h2>
            </div>
            <div className="scene-tools">
              {environmentMap && <span title={`地图来源 ${environmentMap.source_id}`}>
                {surveyedSandTable ? "实测沙盘" : "数字地图"} {environmentMap.map_id} · R{environmentMap.revision} · {environmentMap.received_feature_count}/{environmentMap.feature_count}{environmentMap.complete ? " 完整" : " 接收中"}
              </span>}
              <span><LocateFixed size={14} /> {surveyedSandTable ? "沙盘 x 北 / y 东 / U 上" : "E 东 / N 北 / U 上"}</span>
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
            layers={sceneLayers}
            snapshot={snapshot}
            frames={displayedFrames}
            selectedUavId={selectedUavId}
            prediction={view === "PREDICTION" && showForecast ? prediction : undefined}
            selectedPair={selectedPair}
            showUncertainty={showUncertainty}
            formation={sceneFormation}
            resetToken={resetToken}
            viewKey={`${stream.sourceSelection}:${isDemo ? stream.demoScenario : snapshot.source?.session_id ?? "waiting"}:${snapshot.simulation?.run_id ?? ""}:${environmentMap?.map_id ?? "no-map"}:${environmentMap?.revision ?? 0}`}
          />

          {!snapshot.uavs.length && <div className="scene-empty">
            <Radio size={28} />
            <strong>等待{SOURCE_LABELS[stream.sourceSelection]}状态</strong>
            <span>{stream.streamState === "SOURCE_MISMATCH" ? "请核对所选来源与网关配置" : "收到 UAV_STATE 后显示位置与轨迹"}</span>
          </div>}
          {!isDemo && stream.streamState !== "CONNECTED" && snapshot.uavs.length > 0 &&
            <div className="scene-status" role="status">{STREAM_LABELS[stream.streamState]} · {stream.paused ? "正在回看历史帧" : "最后记录"}</div>}

          <div className="scene-annotations">
          <div className="axis-key" aria-label={surveyedSandTable ? "沙盘物理坐标与 ENU 映射" : "ENU 坐标轴映射"}>
            <span className={surveyedSandTable ? "axis-north" : "axis-east"}>{surveyedSandTable ? "x / N 北" : "E 东"}</span>
            <span className={surveyedSandTable ? "axis-east" : "axis-north"}>{surveyedSandTable ? "y / E 东" : "N 北"}</span>
            <span className="axis-up">U 上</span>
            <small>{surveyedSandTable ? "物理映射：north=x · east=y；渲染 X=E · −Z=N · Y=U" : "场景映射：X=E · −Z=N · Y=U"}</small>
          </div>

          {view === "PREDICTION" && showForecast && selectedPair && <div className="prediction-overlay"
            style={{ color: cpaColor(selectedPair.risk), borderColor: cpaColor(selectedPair.risk) }}>
            <Crosshair size={15} /> CPA · {selectedPair.selfId} ↔ {selectedPair.peerId}
            <strong>{formatMetric(selectedPair.tcpaS, 2)} s / {formatMetric(selectedPair.dcpaM, 2)} m</strong>
          </div>}

          </div>
          <div className="scene-corners" aria-hidden="true"><i /><i /><i /><i /></div>
          </div>
          <SceneLayerControls layers={sceneLayers} onChange={setSceneLayers}
            selected={snapshot.uavs.find(u => u.uav_id === selectedUavId)} />
          <AirspaceLegend layers={sceneLayers} snapshot={snapshot} selectedUavId={selectedUavId} selectedPair={selectedPair}
            formation={sceneFormation}
            prediction={view === "PREDICTION" && showForecast ? prediction : undefined} showUncertainty={showUncertainty} />
        </section>

        <aside className={`right-rail${view === "PREDICTION" || view === "FORMATION" ? " prediction-rail" : ""}`}>
          {view === "FORMATION" ? <FormationPanel view={formation} snapshot={snapshot} frames={analysisFrames}
            showSlots={showSlots} onShowSlots={setShowSlots} /> : view === "PREDICTION" ? <PredictionPanel prediction={prediction} evidence={evidence}
            settings={predictionSettings} snapshot={rawSnapshot} historical={historical || rawSnapshot.data_mode === "REPLAY"}
            selectedPair={selectedPair?.key ?? null} selectedUavId={selectedUavId}
            showForecast={showForecast} showUncertainty={showUncertainty}
            onSettings={setPredictionSettings} onSelectPair={setSelectedPairKey}
            onShowForecast={setShowForecast} onShowUncertainty={setShowUncertainty} /> : <>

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
                  <span>{!hasData || overallRisk === "UNKNOWN" ? "数据不足，冲突状态未知" : "当前无活动冲突记录"}</span>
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
                <h2>DDS 监控与算法</h2>
              </div>
              {communicationHealthy ? <Radio className="healthy-icon" size={19} /> : <WifiOff className="critical-icon" size={19} />}
            </div>
            <button type="button" className="dds-open" onClick={() => setView("DDS")}>查看八类 Topic 与 QoS →</button>
            <p className="dds-health-note">监控汇总：{communicationHealth}{stream.paused ? " · 历史帧" : ""}</p>
            <div className="health-grid">
              <div><span>当前算法</span><strong>{planner}</strong></div>
              <div><span>当前最小间距</span><strong>{formatMetric(minimumSeparation)} m</strong></div>
              <div><span>最大状态年龄</span><strong>{snapshot.uavs.length ? formatMetric(Math.max(...snapshot.uavs.map((uav) => uav.state_age_ms)), 0) : "--"} ms</strong></div>
              <div><span>监控报告数</span><strong>{snapshot.system_status.length}</strong></div>
            </div>
            <div className="chart-heading">
              <span><Activity size={14} /> 最近 60 帧</span>
              <span>状态年龄 / 耗时</span>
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
                  : "未配置"}
              </strong>
            </div>
          </section>
          </>}
        </aside>
      </section>}

      <section className="secondary-tools" aria-label="实验记录">
        <RecordingPanel frames={analysisFrames} fileReplay={stream.fileReplay} source={stream.recordingSource}
          speed={stream.replaySpeed} prediction={predictionSettings} onSpeed={stream.setReplaySpeed} onLoad={recording => {
            setPredictionSettings(recording.prediction); stream.loadRecording(recording);
          }} />
      </section>

      <footer className="timeline-panel">
        <div className="timeline-state">
          <Clock3 size={17} />
          <div>
            <span>{stream.fileReplay ? "离线文件时间轴" : stream.paused ? "本地回看" : "最新帧"}</span>
            <strong>{snapshot.timestamp_ms ? formatClock(snapshot.timestamp_ms) : "--:--:--"}</strong>
          </div>
        </div>

        <button className="timeline-button" type="button" onClick={stream.togglePaused} disabled={!hasData}>
          {stream.paused ? <Play size={17} /> : <CirclePause size={17} />}
          {stream.paused ? "继续" : "暂停"}
        </button>

        <input
          disabled={!hasData}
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
          <strong>{String(hasData ? stream.cursor + 1 : 0).padStart(3, "0")} / {String(stream.frames.length).padStart(3, "0")}</strong>
        </div>

        <button className="latest-button" type="button" onClick={stream.jumpToLatest} disabled={stream.fileReplay ? stream.cursor === stream.frames.length-1 : !stream.paused}>
          <Radio size={16} /> {stream.fileReplay ? "文件末帧" : "回到最新"}
        </button>
      </footer>
    </main>
  );
}
