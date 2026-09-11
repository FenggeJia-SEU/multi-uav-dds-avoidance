import { useEffect, useRef, useState } from "react";
import { Radio, Play, Square } from "lucide-react";
import { comparableResults, requestSimulation, simulationApiUrl, SIM_FAULTS, SIM_PHASES, SIM_PLANNERS, SIM_SCENARIOS,
  simulationScenariosFor, type SimFault, type SimPlanner, type SimScenario, type SimulationFamily,
  type SimulationMetadata, type SimulationStatus } from "../data/algorithmSimulation";
import { formatMetric } from "../data/snapshot";
import { faultComparison, faultStage, experimentCsv } from "../data/experimentEvidence";
import { downloadText } from "../data/recording";
import { isFormationScenario } from "../data/formation";

export function AlgorithmSimulationPanel({ gatewayUrl, displayed, paused, onRun, family }: {
  gatewayUrl: string; displayed?: SimulationMetadata; paused: boolean; onRun: (scenario: SimScenario) => void;
  family: SimulationFamily;
}) {
  const scenarioOptions = simulationScenariosFor(family);
  const [scenario, setScenario] = useState<SimScenario>(scenarioOptions[0]);
  const [fault, setFault] = useState<SimFault>("none");
  const [planner, setPlanner] = useState<Exclude<SimPlanner, "none">>("orca");
  const [status, setStatus] = useState<SimulationStatus | null>(null);
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const inFlight = useRef(false);
  const context = useRef({ active: false, controller: null as AbortController | null });
  useEffect(() => {
    const current = { active: true, controller: null as AbortController | null };
    context.current = current; inFlight.current = false; setStatus(null); setError(""); setBusy(false);
    const poll = async () => {
      if (inFlight.current) return;
      inFlight.current = true;
      const controller = new AbortController(); current.controller = controller;
      const timer = window.setTimeout(() => controller.abort(), 5000);
      try {
        const next = await requestSimulation(simulationApiUrl(gatewayUrl), controller.signal);
        if (current.active) { setStatus(next); setError(""); }
      } catch (e) { if (current.active) setError(e instanceof Error && e.name !== "AbortError" ? e.message : "仿真网关响应超时"); }
      finally { window.clearTimeout(timer); if (current.active) inFlight.current = false; }
    };
    void poll(); const timer = window.setInterval(() => void poll(), 1200);
    return () => { current.active = false; current.controller?.abort(); window.clearInterval(timer); };
  }, [gatewayUrl]);
  async function command(selected?: SimPlanner) {
    if (inFlight.current) return;
    const current = context.current;
    const controller = new AbortController(); current.controller = controller;
    // Starting a run can include teardown of the previous DDS processes.
    const timer = window.setTimeout(() => controller.abort(), 15000);
    inFlight.current = true; setBusy(true);
    try {
      const next = await requestSimulation(simulationApiUrl(gatewayUrl), controller.signal,
        selected ? { action: "start", scenario, planner: selected, ...(fault === "none" ? {} : { fault }) } : { action: "stop" });
      if (current.active) { setStatus(next); setError(""); if (selected) onRun(scenario); }
    } catch (e) { if (current.active) setError(e instanceof Error && e.name !== "AbortError" ? e.message : "操作响应超时，请等待状态刷新确认结果"); }
    finally { window.clearTimeout(timer); if (current.active) { inFlight.current = false; setBusy(false); } }
  }
  const active = status?.phase === "RUNNING" || status?.phase === "WAITING";
  const receivedFrame = paused ? displayed : status?.current;
  const frame = receivedFrame && scenarioOptions.includes(receivedFrame.scenario)
    ? receivedFrame : undefined;
  const m = frame?.metrics;
  const results = comparableResults(status?.results ?? [], scenario, fault);
  const comparisons = faultComparison(status?.results ?? [], scenario, planner);
  const unsupportedFault = fault !== "none" && status?.fault_version !== 1;
  const formation = isFormationScenario(scenario);
  const unsupportedFormation = formation && status?.formation_version !== 2;
  const predictionSupported = status?.prediction_assistance_version === 1;
  const plannerOptions = Object.entries(SIM_PLANNERS).filter(([id]) =>
    id !== "none" && (id !== "prediction-assisted-orca" ||
      (family === "AVOIDANCE" && predictionSupported)));
  return <><section className="algorithm-lab algorithm-command-card" aria-label={family === "FORMATION" ? "DDS 编队避障实验控制" : "自由空域多机避障实验控制"}>
    <div className="algorithm-heading"><div><p className="eyebrow">C++ ALGORITHM / NATIVE DDS</p><h2><Radio size={19} /> {family === "FORMATION" ? "DDS 编队避障实验" : "自由空域多机避障实验"}</h2></div>
      <span className={`experiment-phase phase-${status?.phase.toLowerCase() ?? "idle"}`}>{busy ? "正在执行…" : status ? SIM_PHASES[status.phase] : "连接实验服务…"}</span></div>
    <div className="algorithm-controls">
      <label>场景<select value={scenario} disabled={busy || active} onChange={e => setScenario(e.target.value as SimScenario)}>{scenarioOptions.map(id => <option key={id} value={id}>{SIM_SCENARIOS[id]}</option>)}</select></label>
      <label>算法<select value={planner} disabled={busy || active} onChange={e => setPlanner(e.target.value as Exclude<SimPlanner, "none">)}>{plannerOptions.map(([id, label]) => <option key={id} value={id}>{label}</option>)}</select></label>
      <label>状态发布<select value={fault} disabled={busy || active} onChange={e => setFault(e.target.value as SimFault)}>{Object.entries(SIM_FAULTS).map(([id,label]) => <option key={id} value={id}>{label}</option>)}</select></label>
      <button type="button" disabled={!status || !!error || busy || active || unsupportedFormation || unsupportedFault} onClick={() => void command("none")}><Play size={14} /> 运行无避障</button>
      <button className="run-algorithm" type="button" disabled={!status || !!error || busy || active || unsupportedFormation || unsupportedFault} onClick={() => void command(planner)}><Play size={14} /> 运行 {SIM_PLANNERS[planner]}</button>
      <button type="button" disabled={!status || busy || !active} onClick={() => void command()}><Square size={14} /> 停止仿真</button>
    </div>
    {(error || status?.error) && <p className="algorithm-error" role="alert">{error || status?.error}</p>}
    {unsupportedFormation && status && <p className="algorithm-error">当前仿真节点不支持编队避障融合，请重新构建节点并重启算法网关。</p>}
    {unsupportedFault && <p className="algorithm-error" role="alert">当前仿真节点不支持故障注入，请重新构建节点并重启算法网关。</p>}
    {planner === "prediction-assisted-orca" && <p className="prediction-assistance-caption">C++ 历史轨迹世界模型预测未来接近趋势，提前选择横向偏置；最终速度仍由同一 ORCA 约束求解。可先运行 ORCA，再运行预测辅助 ORCA 对照。</p>}
    {(fault !== "none" || frame?.fault) && <div className="fault-explanation"><strong>UAV-64002 · {frame?.fault ? SIM_FAULTS[frame.fault.profile] : SIM_FAULTS[fault]} · {faultStage(frame ?? undefined)}</strong>
      <p>任务开始后第 4–7 秒在 UAV_STATE 发布前注入；实际效果以状态年龄、状态不齐周期和 DDS Reader 观测为准。</p></div>}
    {formation && <p className="algorithm-caption">{scenario === "formation-switch" ? "64001 领机沿航线飞行，64002/64003 根据领机实测状态切换三角形 → 横队 → 纵队。" : "一领两从编队 + 第四架穿越机；先运行无避障观察碰撞，再运行 ORCA 对比避让与归队。"} UAV_STATE → FormationController → 避障优先融合 → AVOIDANCE_COMMAND。</p>}
    <p className="algorithm-caption">相同初始条件下先运行无避障，再运行所选算法。{paused ? "当前查看历史帧。" : frame ? `本轮：${SIM_SCENARIOS[frame.scenario]} / ${SIM_PLANNERS[frame.planner]}` : "等待开始实验。"}</p>
  </section>
  <section className="algorithm-lab algorithm-results-card" aria-label="本轮数据与算法对照结果">
    <div className="algorithm-results-heading"><div><p className="eyebrow">RUN EVIDENCE</p><h2>本轮数据与对照结果</h2></div>
      <span>{frame ? `${SIM_SCENARIOS[frame.scenario]} · ${SIM_PLANNERS[frame.planner]}` : "等待实验数据"}</span></div>
    <div className="experiment-metrics">
      <div><span>累计最小采样间距</span><strong>{formatMetric(m?.minimum_separation_m, 2)} <small>m</small></strong></div>
      <div><span>碰撞机对 / 侵入安全距离机对</span><strong>{m?.collision_pairs ?? "--"} <small>/ {m?.safety_violation_pairs ?? "--"}</small></strong></div>
      <div><span>{frame?.formation ? "到达当前队位 / 终点的节点" : "到达目标"}</span><strong>{m?.reached_uavs ?? "--"} <small>/ {frame?.vehicles.length ?? "--"}</small></strong></div>
      <div><span>运行时间 / 接收轨迹长度</span><strong>{formatMetric(m ? m.elapsed_ms / 1000 : null)} <small>s / {formatMetric(m?.path_length_m)} m</small></strong></div>
      <div><span>状态不齐周期 / 最大控制耗时</span><strong>{m?.incomplete_state_ticks ?? "--"} <small>/ {formatMetric(m?.max_compute_time_ms, 2)} ms</small></strong></div>
      <div><span>指令发布成功 / DDS 告警接收</span><strong>{m?.commands_published ?? "--"} <small>/ {m?.alerts_observed ?? "--"}</small></strong></div>
    </div>
    {frame?.prediction_assistance && <div className="prediction-assistance-evidence" aria-label="预测辅助决策证据">
      <div><span>世界模型就绪规划</span><strong>{frame.prediction_assistance.model_ready_plans}</strong></div>
      <div><span>预测冲突 / 提前干预</span><strong>{frame.prediction_assistance.predicted_conflict_plans} / {frame.prediction_assistance.interventions}</strong></div>
      <div><span>首次干预 / 最大提前量</span><strong>{formatMetric(frame.prediction_assistance.first_intervention_ms == null ? null : frame.prediction_assistance.first_intervention_ms / 1000, 2)} s / {formatMetric(frame.prediction_assistance.maximum_lead_time_ms / 1000, 2)} s</strong></div>
    </div>}
    <details className="experiment-results"><summary>算法对照结果 · {SIM_SCENARIOS[scenario]} / {SIM_FAULTS[fault]}</summary>
      {results.length ? <div className="experiment-table-scroll"><table><thead><tr><th>算法 / 轮次</th><th>结果</th><th>最小间距 m</th><th>碰撞 / 侵入</th><th>到达</th><th>耗时 s</th><th>接收轨迹 m</th><th>状态不齐周期</th>{results.some(r => r.prediction_assistance) && <th>预测干预 / 最大提前 s</th>}{formation && <><th>编队 RMS m</th><th>恢复次数 / 最近 s</th></>}</tr></thead>
        <tbody>{results.map(r => <tr key={r.run_id} className={r.planner === "none" ? "baseline-result" : ""}><td>{SIM_PLANNERS[r.planner]} <small>{r.run_id.slice(0, 6)}</small></td><td>{SIM_PHASES[r.phase]}</td><td>{formatMetric(r.metrics.minimum_separation_m, 2)}</td><td>{r.metrics.collision_pairs} / {r.metrics.safety_violation_pairs}</td><td>{r.metrics.reached_uavs}/{r.vehicles.length}</td><td>{formatMetric(r.metrics.elapsed_ms / 1000)}</td><td>{formatMetric(r.metrics.path_length_m)}</td><td>{r.metrics.incomplete_state_ticks}</td>{results.some(item => item.prediction_assistance) && <td>{r.prediction_assistance ? `${r.prediction_assistance.interventions} / ${formatMetric(r.prediction_assistance.maximum_lead_time_ms/1000,2)}` : "--"}</td>}{formation && <><td>{formatMetric(r.formation?.overall_rms_m, 2)}</td><td>{r.formation?.recovery_count ?? "--"} / {formatMetric(r.formation?.last_recovery_ms == null ? null : r.formation.last_recovery_ms/1000, 2)}</td></>}</tr>)}</tbody></table></div>
      : <p className="algorithm-caption">完成或停止一轮后显示结果。切换场景会筛选对应配置。</p>}</details>
    <details className="experiment-results"><summary>故障对照结果 · {SIM_SCENARIOS[scenario]} / {SIM_PLANNERS[planner]}</summary>
      <p className="algorithm-caption">保持场景与算法一致，分别运行正常发布和故障轮次。</p>
      {comparisons.length > 0 ? <div className="experiment-table-scroll"><table><thead><tr><th>发布条件 / 轮次</th><th>结果</th><th>状态不齐周期</th><th>最小间距 m</th><th>碰撞 / 到达</th><th>运行 s</th></tr></thead><tbody>{comparisons.map(r => <tr key={r.run_id}><td>{SIM_FAULTS[r.fault?.profile ?? "none"]} <small>{r.run_id.slice(0,6)}</small></td><td>{SIM_PHASES[r.phase]}</td><td>{r.metrics.incomplete_state_ticks}</td><td>{formatMetric(r.metrics.minimum_separation_m,2)}</td><td>{r.metrics.collision_pairs} / {r.metrics.reached_uavs}</td><td>{formatMetric(r.metrics.elapsed_ms/1000)}</td></tr>)}</tbody></table></div> : <p className="algorithm-caption">先运行一轮所选算法，完成后记录出现在这里。</p>}
      <button type="button" disabled={!status?.results.some(r => r.scenario === scenario)} onClick={() => {
        try { downloadText(`dds-experiments-${scenario}-${Date.now()}.csv`, experimentCsv((status?.results ?? []).filter(r => r.scenario === scenario)), "text/csv;charset=utf-8"); }
        catch (e) { setError(e instanceof Error ? e.message : "结果导出失败"); }
      }}>导出同场景结果 CSV</button>
    </details>
    <p className="algorithm-footnote">判据：机心采样距离 &lt; 1 m 为碰撞，安全距离为 3 m；指标来自 C++ 控制器，DDS 观测页显示 Reader 实际数据。</p>
  </section></>;
}
