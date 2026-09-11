import { isSimulationMetadata, SIM_FAULTS, SIM_PLANNERS, SIM_SCENARIOS, type SimulationMetadata, type SimPlanner, type SimScenario } from "./algorithmSimulation";
// Compare communication conditions only at fixed geometry AND planner. Existing
// algorithm comparison remains separately filtered to a single fault profile.
export function faultComparison(results: SimulationMetadata[], scenario: SimScenario, planner: SimPlanner) {
  return results.filter(r => isSimulationMetadata(r) && r.scenario === scenario && r.planner === planner).slice().reverse();
}
export function faultStage(frame?: SimulationMetadata) {
  if (!frame?.fault) return "正常发布";
  if (frame.phase === "WAITING") return "等待任务开始";
  const elapsed = frame.metrics.elapsed_ms;
  const stage = elapsed < 4000 ? "尚未到注入窗口" : elapsed < 7000 ? "处于注入窗口" : "已离开注入窗口";
  return ["COMPLETED","TIMED_OUT","STOPPED","FAILED"].includes(frame.phase) ? `已结束 · ${stage}` : stage;
}
function cell(value: unknown) {
  const text = String(value ?? "");
  return `"${(/^[=+\-@\t\r\n]/.test(text) ? "'" : "") + text.replace(/"/g, '""')}"`;
}
export function experimentCsv(results: SimulationMetadata[]) {
  const rows: unknown[][] = [["场景","算法","发布条件","轮次","配置","结果","最小采样间距_m","碰撞机对","侵入机对","到达","运行_ms","接收轨迹长度_m","状态不齐周期","指令发布成功","预测模型就绪规划","预测冲突规划","预测干预","最大预测提前量_ms","编队累计_RMS_m"]];
  for (const r of results) {
    if (!isSimulationMetadata(r)) throw new Error("无效实验结果");
    rows.push([SIM_SCENARIOS[r.scenario],SIM_PLANNERS[r.planner],SIM_FAULTS[r.fault?.profile ?? "none"],r.run_id,r.config_id,r.phase,
      r.metrics.minimum_separation_m,r.metrics.collision_pairs,r.metrics.safety_violation_pairs,r.metrics.reached_uavs,
      r.metrics.elapsed_ms,r.metrics.path_length_m,r.metrics.incomplete_state_ticks,r.metrics.commands_published,
      r.prediction_assistance?.model_ready_plans,r.prediction_assistance?.predicted_conflict_plans,
      r.prediction_assistance?.interventions,r.prediction_assistance?.maximum_lead_time_ms,r.formation?.overall_rms_m]);
  }
  return "\uFEFF" + rows.map(row => row.map(cell).join(",")).join("\r\n") + "\r\n";
}
