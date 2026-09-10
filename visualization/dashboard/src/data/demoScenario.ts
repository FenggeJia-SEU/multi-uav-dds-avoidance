import type {
  AlertSnapshot,
  EnuVector,
  RiskLevel,
  UavSnapshot,
  VisualizationSnapshot,
} from "../types";

export type DemoScenarioId =
  | "HEAD_ON"
  | "CROSSING"
  | "OVERTAKING"
  | "THREE_UAV"
  | "COMPLEX_MULTI";

export type DemoPlannerId =
  | "APF"
  | "VO"
  | "RVO"
  | "ORCA"
  | "DELAY_AWARE_ORCA";

export interface DemoOption<T extends string> {
  id: T;
  label: string;
  description: string;
}

export const DEMO_SCENARIOS: DemoOption<DemoScenarioId>[] = [
  { id: "HEAD_ON", label: "双机对头", description: "两机沿东西轴相向飞行" },
  { id: "CROSSING", label: "双机交叉", description: "西向东与南向北航迹交叉" },
  { id: "OVERTAKING", label: "同向追越", description: "后机绕行较慢前机" },
  { id: "THREE_UAV", label: "三机汇聚", description: "等边三角形顶点向中心汇聚" },
  { id: "COMPLEX_MULTI", label: "复杂多机冲突", description: "五机多方位向中心交叉会聚" },
];

export const DEMO_PLANNERS: DemoOption<DemoPlannerId>[] = [
  { id: "APF", label: "APF", description: "势场式宽幅绕行演示" },
  { id: "VO", label: "VO", description: "单侧速度障碍绕行演示" },
  { id: "RVO", label: "RVO", description: "双方分担的互惠绕行演示" },
  { id: "ORCA", label: "ORCA", description: "平滑互惠速度修正演示" },
  {
    id: "DELAY_AWARE_ORCA",
    label: "Delay-aware ORCA",
    description: "通信时延感知的提前修正演示",
  },
];

export const DEMO_MOTION_TICKS = 180;
export const DEMO_CYCLE_TICKS = 210;

const DEMO_DT_S = 0.1;

interface DemoPath {
  id: number;
  start: EnuVector;
  goal: EnuVector;
  lateralWeight?: number;
}

interface PlannerProfile {
  amplitudeM: number;
  responseBias: number;
  computeTimeMs: number;
  mode: number;
}

interface DemoKinematic {
  path: DemoPath;
  position: EnuVector;
  velocity: EnuVector;
}

const PLANNER_PROFILES: Record<DemoPlannerId, PlannerProfile> = {
  APF: { amplitudeM: 5.2, responseBias: 1.22, computeTimeMs: 0.42, mode: 1 },
  VO: { amplitudeM: 4.4, responseBias: 1.08, computeTimeMs: 0.51, mode: 2 },
  RVO: { amplitudeM: 3.8, responseBias: 1.0, computeTimeMs: 0.61, mode: 3 },
  ORCA: { amplitudeM: 3.4, responseBias: 0.9, computeTimeMs: 0.76, mode: 4 },
  DELAY_AWARE_ORCA: {
    amplitudeM: 4.0,
    responseBias: 0.72,
    computeTimeMs: 0.94,
    mode: 5,
  },
};

function vector(east: number, north: number, up = 5): EnuVector {
  return { east, north, up };
}

function scenarioPaths(scenario: DemoScenarioId): DemoPath[] {
  switch (scenario) {
    case "HEAD_ON":
      return [
        { id: 1, start: vector(-18, 0), goal: vector(18, 0) },
        { id: 2, start: vector(18, 0), goal: vector(-18, 0) },
      ];
    case "CROSSING":
      return [
        { id: 1, start: vector(-18, 0), goal: vector(18, 0) },
        { id: 2, start: vector(0, -18), goal: vector(0, 18) },
      ];
    case "OVERTAKING":
      return [
        { id: 1, start: vector(-18, 0), goal: vector(24, 0) },
        {
          id: 2,
          start: vector(0, 0),
          goal: vector(18, 0),
          lateralWeight: -0.35,
        },
      ];
    case "THREE_UAV": {
      const triangleNorth = (18 * Math.sqrt(3)) / 2;
      return [
        { id: 1, start: vector(-18, 0), goal: vector(18, 0) },
        {
          id: 2,
          start: vector(9, -triangleNorth),
          goal: vector(-9, triangleNorth),
        },
        {
          id: 3,
          start: vector(9, triangleNorth),
          goal: vector(-9, -triangleNorth),
        },
      ];
    }
    case "COMPLEX_MULTI":
      return [
        { id: 1, start: vector(-20, 0), goal: vector(20, 0) },
        { id: 2, start: vector(20, 0), goal: vector(-20, 0) },
        { id: 3, start: vector(0, -20), goal: vector(0, 20) },
        { id: 4, start: vector(-14, -14), goal: vector(14, 14) },
        { id: 5, start: vector(14, -14), goal: vector(-14, 14) },
      ];
  }
}

function clamp01(value: number): number {
  return Math.max(0, Math.min(1, value));
}

function plannerWeight(
  planner: DemoPlannerId,
  path: DemoPath,
  index: number,
): number {
  if (path.lateralWeight !== undefined) return path.lateralWeight;
  if (planner === "VO") return index % 2 === 0 ? 1 : 0.18;
  if (planner === "RVO") return 0.78;
  return 1;
}

function positionAt(
  path: DemoPath,
  progress: number,
  planner: DemoPlannerId,
  index: number,
): EnuVector {
  const bounded = clamp01(progress);
  const profile = PLANNER_PROFILES[planner];
  const eastDelta = path.goal.east - path.start.east;
  const northDelta = path.goal.north - path.start.north;
  const length = Math.hypot(eastDelta, northDelta) || 1;
  const normalEast = -northDelta / length;
  const normalNorth = eastDelta / length;
  const shapedProgress = Math.pow(bounded, profile.responseBias);
  const lateral =
    profile.amplitudeM *
    Math.sin(Math.PI * shapedProgress) *
    plannerWeight(planner, path, index);

  return {
    east: path.start.east + eastDelta * bounded + normalEast * lateral,
    north: path.start.north + northDelta * bounded + normalNorth * lateral,
    up: path.start.up + (path.goal.up - path.start.up) * bounded,
  };
}

function subtractAndScale(
  next: EnuVector,
  current: EnuVector,
  seconds: number,
): EnuVector {
  return {
    east: (next.east - current.east) / seconds,
    north: (next.north - current.north) / seconds,
    up: (next.up - current.up) / seconds,
  };
}

function makeKinematics(
  scenario: DemoScenarioId,
  planner: DemoPlannerId,
  progress: number,
): DemoKinematic[] {
  const nextProgress = Math.min(1, progress + 1 / DEMO_MOTION_TICKS);
  return scenarioPaths(scenario).map((path, index) => {
    const position = positionAt(path, progress, planner, index);
    const nextPosition = positionAt(path, nextProgress, planner, index);
    return {
      path,
      position,
      velocity: subtractAndScale(nextPosition, position, DEMO_DT_S),
    };
  });
}

function distance(first: EnuVector, second: EnuVector): number {
  return Math.hypot(
    first.east - second.east,
    first.north - second.north,
    first.up - second.up,
  );
}

function pairPrediction(
  self: DemoKinematic,
  peer: DemoKinematic,
): { tcpaS: number | null; dcpaM: number } {
  const relativePosition = {
    east: peer.position.east - self.position.east,
    north: peer.position.north - self.position.north,
    up: peer.position.up - self.position.up,
  };
  const relativeVelocity = {
    east: peer.velocity.east - self.velocity.east,
    north: peer.velocity.north - self.velocity.north,
    up: peer.velocity.up - self.velocity.up,
  };
  const velocitySquared =
    relativeVelocity.east ** 2 +
    relativeVelocity.north ** 2 +
    relativeVelocity.up ** 2;
  if (velocitySquared < 1e-8) {
    return { tcpaS: null, dcpaM: distance(self.position, peer.position) };
  }
  const dot =
    relativePosition.east * relativeVelocity.east +
    relativePosition.north * relativeVelocity.north +
    relativePosition.up * relativeVelocity.up;
  const tcpaS = -dot / velocitySquared;
  const closest = {
    east: relativePosition.east + relativeVelocity.east * Math.max(0, tcpaS),
    north: relativePosition.north + relativeVelocity.north * Math.max(0, tcpaS),
    up: relativePosition.up + relativeVelocity.up * Math.max(0, tcpaS),
  };
  return {
    tcpaS,
    dcpaM: Math.hypot(closest.east, closest.north, closest.up),
  };
}

function makeAlerts(
  kinematics: DemoKinematic[],
  tick: number,
  timestampMs: number,
): AlertSnapshot[] {
  const alerts: AlertSnapshot[] = [];
  for (let first = 0; first < kinematics.length; first += 1) {
    for (let second = first + 1; second < kinematics.length; second += 1) {
      const self = kinematics[first];
      const peer = kinematics[second];
      const separation = distance(self.position, peer.position);
      const prediction = pairPrediction(self, peer);
      const predictedConflict =
        prediction.tcpaS !== null &&
        prediction.tcpaS >= 0 &&
        prediction.tcpaS <= 7 &&
        prediction.dcpaM < 8;
      const risk: RiskLevel = separation < 3.5
        ? "CRITICAL"
        : predictedConflict || separation < 8
          ? "WARNING"
          : "NONE";
      if (risk === "NONE") continue;
      alerts.push({
        self_id: self.path.id,
        peer_id: peer.path.id,
        sequence_number: tick + 1,
        alert_timestamp_ms: timestampMs,
        active: true,
        risk_level: risk,
        tcpa_s: prediction.tcpaS === null ? null : Math.max(0, prediction.tcpaS),
        dcpa_3d_m: prediction.dcpaM,
        horizontal_separation_m: Math.hypot(
          self.position.east - peer.position.east,
          self.position.north - peer.position.north,
        ),
        vertical_separation_m: Math.abs(self.position.up - peer.position.up),
      });
    }
  }
  return alerts;
}

function riskForId(uavId: number, alerts: AlertSnapshot[]): RiskLevel {
  let risk: RiskLevel = "NONE";
  for (const alert of alerts) {
    if (alert.self_id !== uavId && alert.peer_id !== uavId) continue;
    if (alert.risk_level === "CRITICAL") return "CRITICAL";
    risk = "WARNING";
  }
  return risk;
}

export function demoCycleProgress(tick: number): number {
  return Math.min(1, (tick % DEMO_CYCLE_TICKS) / DEMO_MOTION_TICKS);
}

export function makeDemoSnapshot(
  tick: number,
  timestampMs: number,
  scenario: DemoScenarioId = "HEAD_ON",
  planner: DemoPlannerId = "ORCA",
): VisualizationSnapshot {
  const cycleTick = tick % DEMO_CYCLE_TICKS;
  const progress = Math.min(1, cycleTick / DEMO_MOTION_TICKS);
  const kinematics = makeKinematics(scenario, planner, progress);
  const alerts = makeAlerts(kinematics, tick, timestampMs);
  const minimumSeparation = kinematics.reduce((minimum, self, selfIndex) => {
    for (let peerIndex = selfIndex + 1; peerIndex < kinematics.length; peerIndex += 1) {
      minimum = Math.min(
        minimum,
        distance(self.position, kinematics[peerIndex].position),
      );
    }
    return minimum;
  }, Number.POSITIVE_INFINITY);
  const profile = PLANNER_PROFILES[planner];

  const uavs: UavSnapshot[] = kinematics.map((item, index) => ({
    uav_id: item.path.id,
    state_timestamp_ms: timestampMs,
    state_age_ms: 0,
    status: "ONLINE",
    position_enu_m: item.position,
    velocity_enu_mps: item.velocity,
    target_position_enu_m: item.path.goal,
    latest_command: {
      timestamp_ms: timestampMs,
      active: progress > 0 && progress < 1,
      desired_velocity_enu_mps: item.velocity,
    },
    monitoring: {
      planner,
      mode: profile.mode,
      risk_level: riskForId(item.path.id, alerts),
      tcpa_s: alerts.find(
        (alert) => alert.self_id === item.path.id || alert.peer_id === item.path.id,
      )?.tcpa_s ?? null,
      dcpa_m: alerts.find(
        (alert) => alert.self_id === item.path.id || alert.peer_id === item.path.id,
      )?.dcpa_3d_m ?? null,
      min_separation_m: Number.isFinite(minimumSeparation)
        ? minimumSeparation
        : null,
      drop_count: 0,
      compute_time_ms: profile.computeTimeMs + index * 0.05,
    },
  }));

  return {
    schema_version: "1.0",
    timestamp_ms: timestampMs,
    data_mode: "DEMO",
    uavs,
    alerts,
    system_status: [
      {
        reporter_id: 9000,
        sequence_number: tick + 1,
        timestamp_ms: timestampMs,
        health_level: "HEALTHY",
        experiment_running: progress < 1,
        communication_healthy: true,
        active_uav_count: uavs.length,
        stale_uav_count: 0,
        dropped_state_count: 0,
        max_state_age_ms: 0,
        max_compute_time_ms: profile.computeTimeMs + (uavs.length - 1) * 0.05,
      },
    ],
    safety_envelope: {
      configured: true,
      horizontal_m: 2.5,
      vertical_m: 3.0,
      source: "DEMO_DEFAULT",
    },
  };
}