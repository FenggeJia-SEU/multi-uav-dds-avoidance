import type { EnuVector } from "../types";
import { isFormationMetadata, isFormationScenario, type FormationMetadata } from "./formation";

export const SIM_SCENARIOS = { "head-on": "迎面对遇", crossing: "交叉冲突", overtaking: "同向追赶", convergence: "三机汇聚", "formation-switch": "编队 · 三角 / 横队 / 纵队", "formation-recovery": "编队 · 穿越避障与恢复" };
export const AVOIDANCE_SIM_SCENARIOS = [
  "head-on", "crossing", "overtaking", "convergence",
] as const;
export const FORMATION_SIM_SCENARIOS = [
  "formation-switch", "formation-recovery",
] as const;
export type SimulationFamily = "AVOIDANCE" | "FORMATION";
export const SIM_PLANNERS = { none: "无避障", apf: "APF", vo: "VO", rvo: "RVO", orca: "ORCA", "delay-aware-orca": "Delay-aware ORCA", "prediction-assisted-orca": "预测辅助 ORCA" };
export const SIM_FAULTS = { none: "正常发布", "state-loss": "隔次丢弃状态", "state-delay": "状态延迟 500 ms", "state-outage": "状态中断 3 s" };
export type SimFault = keyof typeof SIM_FAULTS;
export interface FaultMetadata { version: 1; profile: Exclude<SimFault, "none">; target_uav_id: 64002; start_ms: 4000; end_ms: 7000; scope: "PRE_DDS_STATE_WRITER" }
export const SIM_PHASES = { IDLE: "等待开始", WAITING: "等待 DDS 节点发现", RUNNING: "运行中", COMPLETED: "全部到达", TIMED_OUT: "达到时限 · 未全部到达", STOPPED: "手动停止", FAILED: "运行失败" };
export type SimScenario = keyof typeof SIM_SCENARIOS;
export type SimPlanner = keyof typeof SIM_PLANNERS;
export type SimPhase = keyof typeof SIM_PHASES;
export interface PredictionAssistanceMetadata {
  version: 1; source: "CPP_TRAJECTORY_WORLD_MODEL"; baseline_planner: "ORCA";
  model_ready_plans: number; evaluated_peer_tracks: number; predicted_conflict_plans: number;
  interventions: number; first_intervention_ms: number | null; maximum_lead_time_ms: number;
}
export interface SimulationMetadata {
  formation?: FormationMetadata;
  fault?: FaultMetadata;
  prediction_assistance?: PredictionAssistanceMetadata;
  protocol: "algorithm-simulation/1"; transport: "ZRDDS"; domain_id: 84;
  run_id: string; config_id: string; scenario: SimScenario; planner: SimPlanner;
  phase: Exclude<SimPhase, "IDLE">; timestamp_ms: number; duration_ms: 60000; step_ms: 100;
  safety_distance_m: 3; collision_distance_m: 1; goal_tolerance_m: 0.25;
  vehicles: { uav_id: number; start_enu_m: EnuVector; goal_enu_m: EnuVector; cruise_speed_mps: number }[];
  metrics: { elapsed_ms: number; state_samples: number; complete_state_ticks: number; incomplete_state_ticks: number;
    commands_published: number; alerts_observed: number; reached_uavs: number; collision_pairs: number;
    safety_violation_pairs: number; minimum_separation_m: number | null; path_length_m: number; max_compute_time_ms: number };
}
export interface SimulationStatus {
  formation_version?: number;
  fault_version?: number;
  prediction_assistance_version?: number;
  protocol: "algorithm-simulation/1"; transport: "ZRDDS"; domain_id: 84; phase: SimPhase;
  current: SimulationMetadata | null; results: SimulationMetadata[]; error: string | null;
}
export function simulationScenariosFor(family: SimulationFamily): SimScenario[] {
  return [...(family === "FORMATION" ? FORMATION_SIM_SCENARIOS : AVOIDANCE_SIM_SCENARIOS)];
}
function record(v: unknown): v is Record<string, unknown> { return !!v && typeof v === "object" && !Array.isArray(v); }
function nonnegative(v: unknown): v is number { return typeof v === "number" && Number.isFinite(v) && v >= 0; }
function vector(v: unknown): boolean { return record(v) && [v.east, v.north, v.up].every(n => typeof n === "number" && Number.isFinite(n)); }
function member(v: unknown, options: object): boolean { return typeof v === "string" && Object.prototype.hasOwnProperty.call(options, v); }
export function isSimulationMetadata(v: unknown): v is SimulationMetadata {
  if (!record(v)) return false;
  if (v.fault !== undefined && (!record(v.fault) || v.fault.version !== 1 || !member(v.fault.profile, SIM_FAULTS)
    || v.fault.profile === "none" || v.fault.target_uav_id !== 64002 || v.fault.start_ms !== 4000
    || v.fault.end_ms !== 7000 || v.fault.scope !== "PRE_DDS_STATE_WRITER")) return false;

  if (!record(v) || v.protocol !== "algorithm-simulation/1" || v.transport !== "ZRDDS" || v.domain_id !== 84
    || typeof v.run_id !== "string" || !v.run_id || !member(v.scenario, SIM_SCENARIOS) || !member(v.planner, SIM_PLANNERS)
    || !member(v.phase, SIM_PHASES) || v.phase === "IDLE" || !nonnegative(v.timestamp_ms) || v.timestamp_ms === 0
    || v.config_id !== simulationConfigId(v.scenario as SimScenario, record(v.fault) ? v.fault.profile as SimFault : "none") || v.duration_ms !== 60000 || v.step_ms !== 100
    || v.safety_distance_m !== 3 || v.collision_distance_m !== 1 || v.goal_tolerance_m !== 0.25 || !record(v.metrics)) return false;
  const m = v.metrics;
  for (const key of ["elapsed_ms", "state_samples", "complete_state_ticks", "incomplete_state_ticks", "commands_published", "alerts_observed", "reached_uavs", "collision_pairs", "safety_violation_pairs"]) {
    if (!nonnegative(m[key]) || !Number.isInteger(m[key])) return false;
  }
  if (!nonnegative(m.path_length_m) || !nonnegative(m.max_compute_time_ms)
    || !(m.minimum_separation_m === null || nonnegative(m.minimum_separation_m))) return false;
  if (isFormationScenario(v.scenario as string) ? !isFormationMetadata(v.formation) : v.formation !== undefined) return false;
  const prediction = v.prediction_assistance;
  if (v.planner === "prediction-assisted-orca") {
    if (!record(prediction) || prediction.version !== 1 || prediction.source !== "CPP_TRAJECTORY_WORLD_MODEL"
      || prediction.baseline_planner !== "ORCA") return false;
    for (const key of ["model_ready_plans", "evaluated_peer_tracks", "predicted_conflict_plans", "interventions", "maximum_lead_time_ms"])
      if (!nonnegative(prediction[key]) || !Number.isInteger(prediction[key])) return false;
    if (!(prediction.first_intervention_ms === null || (nonnegative(prediction.first_intervention_ms) && Number.isInteger(prediction.first_intervention_ms)))) return false;
    if ((prediction.interventions === 0) !== (prediction.first_intervention_ms === null)) return false;
  } else if (prediction !== undefined) return false;
  const count = v.scenario === "formation-recovery" ? 4 : v.scenario === "convergence" || v.scenario === "formation-switch" ? 3 : 2;
  return Number(m.reached_uavs) <= count && Number(m.collision_pairs) <= count*(count-1)/2
    && Number(m.safety_violation_pairs) <= count*(count-1)/2 && Array.isArray(v.vehicles) && v.vehicles.length === count
    && v.vehicles.every((vehicle, i) => record(vehicle) && vehicle.uav_id === 64001+i && vector(vehicle.start_enu_m)
      && vector(vehicle.goal_enu_m) && nonnegative(vehicle.cruise_speed_mps) && vehicle.cruise_speed_mps > 0);
}
export function isSimulationStatus(v: unknown): v is SimulationStatus {
  return record(v) && v.protocol === "algorithm-simulation/1" && v.transport === "ZRDDS" && v.domain_id === 84
    && member(v.phase, SIM_PHASES) && (v.current === null || isSimulationMetadata(v.current))
    && Array.isArray(v.results) && v.results.length <= 20 && v.results.every(isSimulationMetadata)
    && (v.error === null || typeof v.error === "string")
    && (v.prediction_assistance_version === undefined || v.prediction_assistance_version === 0 || v.prediction_assistance_version === 1);
}
export function simulationApiUrl(gatewayUrl: string): string {
  const url = new URL(gatewayUrl);
  if (!["ws:", "wss:"].includes(url.protocol) || !["localhost", "127.0.0.1"].includes(url.hostname)
    || url.username || url.password) throw new Error("仿真控制仅支持本机 localhost / 127.0.0.1 网关");
  url.protocol = url.protocol === "wss:" ? "https:" : "http:";
  url.pathname = "/api/v1/simulation"; url.search = ""; url.hash = "";
  return url.toString();
}
export function comparableResults(results: SimulationMetadata[], scenario: SimScenario, fault: SimFault = "none"): SimulationMetadata[] {
  return results.filter(r => r.config_id === simulationConfigId(scenario, fault)).slice().reverse();
}
export function simulationConfigId(scenario: SimScenario, fault: SimFault = "none"): string { return `${isFormationScenario(scenario) ? "formation-fusion-v2" : "pr3-v1"}:${scenario}:60000${fault === "none" ? "" : `:pr6-v1:${fault}`}`; }
export async function requestSimulation(url: string, signal: AbortSignal, command?: { action: "start"; scenario: SimScenario; planner: SimPlanner; fault?: SimFault } | { action: "stop" }): Promise<SimulationStatus> {
  const response = await fetch(url, { signal, cache: "no-store", ...(command ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(command) } : {}) });
  if (response.status === 404 || response.status === 405) throw new Error("当前网关不提供算法控制；请用 gateway.py algorithm 启动算法网关。");
  if (!response.ok) throw new Error(`仿真网关请求失败（HTTP ${response.status}），请查看网关日志`);
  const value: unknown = await response.json();
  if (!isSimulationStatus(value)) throw new Error("网关未返回有效的原生 ZRDDS 仿真状态");
  return value;
}
