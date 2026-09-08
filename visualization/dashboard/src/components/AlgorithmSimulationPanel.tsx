import { useEffect, useRef, useState } from "react";
import { Radio, Play, Square } from "lucide-react";
import { comparableResults, requestSimulation, simulationApiUrl, SIM_FAULTS, SIM_PHASES, SIM_PLANNERS, SIM_SCENARIOS,
  type SimFault, type SimPlanner, type SimScenario, type SimulationMetadata, type SimulationStatus } from "../data/algorithmSimulation";
import { formatMetric } from "../data/snapshot";
import { faultComparison, faultStage, experimentCsv } from "../data/experimentEvidence";
import { downloadText } from "../data/recording";
import { isFormationScenario } from "../data/formation";

export function AlgorithmSimulationPanel({ gatewayUrl, displayed, paused, onRun }: {
  gatewayUrl: string; displayed?: SimulationMetadata; paused: boolean; onRun: (scenario: SimScenario) => void;
}) {
  const [scenario, setScenario] = useState<SimScenario>("head-on");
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
  const frame = paused ? displayed : status?.current;
  const m = frame?.metrics;
  const results = comparableResults(status?.results ?? [], scenario, fault);
  const comparisons = faultComparison(status?.results ?? [], scenario, planner);
  const unsupportedFault = fault !== "none" && status?.fault_version !== 1;
  const formation = isFormationScenario(scenario);
  const unsupportedFormation = formation && status?.formation_version !== 2;
  return <section className="algorithm-lab" aria-label="C++ DDS 算法实验台">
    <div className="algorithm-heading"><div><p className="eyebrow">C++ ALGORITHM / NATIVE DDS</p><h2><Radio size={19} /> 算法对照实验台</h2></div>
      <span className={`experiment-phase phase-${status?.phase.toLowerCase() ?? "idle"}`}>{busy ? "正在执行…" : status ? SIM_PHASES[status.phase] : "连接实验服务…"}</span></div>
    <p className="algorithm-path">独立 UAV 节点 → UAV_STATE → C++ 算法 → AVOIDANCE_COMMAND → 运动学节点；前端轨迹来自 DDS Reader。Domain 84</p>
    <div className="algorithm-controls">
      <label>场景<select value={scenario} disabled={busy || active} onChange={e => setScenario(e.target.value as SimScenario)}>{Object.entries(SIM_SCENARIOS).map(([id, label]) => <option key={id} value={id}>{label}</option>)}</select></label>
      <label>算法<select value={planner} disabled={busy || active} onChange={e => setPlanner(e.target.value as Exclude<SimPlanner, "none">)}>{Object.entries(SIM_PLANNERS).filter(([id]) => id !== "none").map(([id, label]) => <option key={id} value={id}>{label}</option>)}</select></label>
      <label>状态发布<select value={fault} disabled={busy || active} onChange={e => setFault(e.target.value as SimFault)}>{Object.entries(SIM_FAULTS).map(([id,label]) => <option key={id} value={id}>{label}</option>)}</select></label>
      <button type="button" disabled={!status || !!error || busy || active || unsupportedFormation || unsupportedFault} onClick={() => void command("none")}><Play size={14} /> 运行无避障</button>
      <button className="run-algorithm" type="button" disabled={!status || !!error || busy || active || unsupportedFormation || unsupportedFault} onClick={() => void command(planner)}><Play size={14} /> 运行 {SIM_PLANNERS[planner]}</button>
      <button type="button" disabled={!status || busy || !active} onClick={() => void command()}><Square size={14} /> 停止仿真</button>
    </div>
    {(error || status?.error) && <p className="algorithm-error" role="alert">{error || status?.error}</p>}
    {unsupportedFormation && status && <p className="algorithm-error">当前原生节点或网关没有编队避障融合 v2 能力。请构建新的 algorithm_simulation_node，并重启 algorithm 网关。</p>}
    {unsupportedFault && <p className="algorithm-error" role="alert">当前节点或网关没有 PR6 故障能力，请构建新节点并重启网关。</p>}
    {(fault !== "none" || frame?.fault) && <div className="fault-explanation"><strong>UAV-64002 · {frame?.fault ? SIM_FAULTS[frame.fault.profile] : SIM_FAULTS[fault]} · {faultStage(frame ?? undefined)}</strong>
      <p>任务开始后的 [4, 7) 秒，在 UAV_STATE 写入 DDS 之前注入；其他无人机和 Topic 保持发布。延迟保留原始时间戳；恢复时丢弃延迟队列。</p>
      <p>窗口状态来自控制器计划；实际效果看状态年龄、状态不齐周期和 DDS Reader 观测。进程仍存活，不要求出现 Liveliness 丢失，也不把配置比例称为实测网络丢包率。</p></div>}
    {formation && <p className="algorithm-caption">{scenario === "formation-switch" ? "64001 领机沿航线飞行，64002/64003 根据领机实测状态切换三角形 → 横队 → 纵队。" : "一领两从编队 + 第四架穿越机；先运行无避障观察碰撞，再运行 ORCA 对比避让与归队。"} UAV_STATE → FormationController → 避障优先融合 → AVOIDANCE_COMMAND。</p>}
    <p className="algorithm-caption">先运行无避障，再运行算法。相同初始位置、目标与速度，最长 60 秒。{paused ? "指标正在回看历史帧；上方运行状态与下方结果表为当前实验服务状态。" : frame ? `本轮：${SIM_SCENARIOS[frame.scenario]} / ${SIM_PLANNERS[frame.planner]}` : "等待开始首轮实验。"}</p>
    <div className="experiment-metrics">
      <div><span>累计最小采样间距</span><strong>{formatMetric(m?.minimum_separation_m, 2)} <small>m</small></strong></div>
      <div><span>碰撞机对 / 侵入安全距离机对</span><strong>{m?.collision_pairs ?? "--"} <small>/ {m?.safety_violation_pairs ?? "--"}</small></strong></div>
      <div><span>{frame?.formation ? "到达当前队位 / 终点的节点" : "到达目标"}</span><strong>{m?.reached_uavs ?? "--"} <small>/ {frame?.vehicles.length ?? "--"}</small></strong></div>
      <div><span>运行时间 / 接收轨迹长度</span><strong>{formatMetric(m ? m.elapsed_ms / 1000 : null)} <small>s / {formatMetric(m?.path_length_m)} m</small></strong></div>
      <div><span>状态不齐周期 / 最大控制耗时</span><strong>{m?.incomplete_state_ticks ?? "--"} <small>/ {formatMetric(m?.max_compute_time_ms, 2)} ms</small></strong></div>
      <div><span>指令发布成功 / DDS 告警接收</span><strong>{m?.commands_published ?? "--"} <small>/ {m?.alerts_observed ?? "--"}</small></strong></div>
    </div>
    <details className="experiment-results" open><summary>同发布条件的算法对照 · {SIM_SCENARIOS[scenario]} / {SIM_FAULTS[fault]}（网关保留最近 20 轮）</summary>
      {results.length ? <div className="experiment-table-scroll"><table><thead><tr><th>算法 / 轮次</th><th>结果</th><th>最小间距 m</th><th>碰撞 / 侵入</th><th>到达</th><th>耗时 s</th><th>接收轨迹 m</th><th>状态不齐周期</th>{formation && <><th>编队 RMS m</th><th>恢复次数 / 最近 s</th></>}</tr></thead>
        <tbody>{results.map(r => <tr key={r.run_id} className={r.planner === "none" ? "baseline-result" : ""}><td>{SIM_PLANNERS[r.planner]} <small>{r.run_id.slice(0, 6)}</small></td><td>{SIM_PHASES[r.phase]}</td><td>{formatMetric(r.metrics.minimum_separation_m, 2)}</td><td>{r.metrics.collision_pairs} / {r.metrics.safety_violation_pairs}</td><td>{r.metrics.reached_uavs}/{r.vehicles.length}</td><td>{formatMetric(r.metrics.elapsed_ms / 1000)}</td><td>{formatMetric(r.metrics.path_length_m)}</td><td>{r.metrics.incomplete_state_ticks}</td>{formation && <><td>{formatMetric(r.formation?.overall_rms_m, 2)}</td><td>{r.formation?.recovery_count ?? "--"} / {formatMetric(r.formation?.last_recovery_ms == null ? null : r.formation.last_recovery_ms/1000, 2)}</td></>}</tr>)}</tbody></table></div>
      : <p className="algorithm-caption">完成或停止一轮后显示结果。切换场景会筛选对应配置。</p>}</details>
    <details className="experiment-results" open><summary>同算法的故障对照 · {SIM_SCENARIOS[scenario]} / {SIM_PLANNERS[planner]}</summary>
      <p className="algorithm-caption">保持场景与算法一致，分别运行正常发布和故障轮次。原始行全部保留，不自动挑选最佳结果；中断期间缺失的轨迹不能当作已验证安全。</p>
      {comparisons.length > 0 ? <div className="experiment-table-scroll"><table><thead><tr><th>发布条件 / 轮次</th><th>结果</th><th>状态不齐周期</th><th>最小间距 m</th><th>碰撞 / 到达</th><th>运行 s</th></tr></thead><tbody>{comparisons.map(r => <tr key={r.run_id}><td>{SIM_FAULTS[r.fault?.profile ?? "none"]} <small>{r.run_id.slice(0,6)}</small></td><td>{SIM_PHASES[r.phase]}</td><td>{r.metrics.incomplete_state_ticks}</td><td>{formatMetric(r.metrics.minimum_separation_m,2)}</td><td>{r.metrics.collision_pairs} / {r.metrics.reached_uavs}</td><td>{formatMetric(r.metrics.elapsed_ms/1000)}</td></tr>)}</tbody></table></div> : <p className="algorithm-caption">先运行一轮所选算法，完成后记录出现在这里。</p>}
      <button type="button" disabled={!status?.results.some(r => r.scenario === scenario)} onClick={() => {
        try { downloadText(`dds-experiments-${scenario}-${Date.now()}.csv`, experimentCsv((status?.results ?? []).filter(r => r.scenario === scenario)), "text/csv;charset=utf-8"); }
        catch (e) { setError(e instanceof Error ? e.message : "结果导出失败"); }
      }}>导出同场景结果 CSV</button>
    </details>
    <p className="algorithm-footnote">碰撞判据：机心采样距离 &lt; 1 m；安全距离：3 m。未模拟碰撞动力学，采样最小值不代表连续时间安全保证。指标来自 C++ 控制器；DDS 通信页展示 Reader 实际观测。时间轴暂停仅暂停显示。</p>
  </section>;
}
