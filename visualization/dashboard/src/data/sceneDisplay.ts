import type { UavSnapshot } from "../types";

export interface SceneLayers {
  environment: boolean;
  perception: boolean;
  trails: boolean;
  safety: boolean;
  velocity: boolean;
  projection: boolean;
}

export const DEFAULT_SCENE_LAYERS: SceneLayers = {
  environment: true, perception: true, trails: true, safety: true, velocity: true, projection: true,
};

export const SCENE_LAYER_OPTIONS: { key: keyof SceneLayers; label: string }[] = [
  { key: "environment", label: "沙盘数字地图" },
  { key: "perception", label: "视觉识别目标" },
  { key: "trails", label: "历史轨迹" },
  { key: "safety", label: "安全圆柱" },
  { key: "velocity", label: "速度与运动方向" },
  { key: "projection", label: "参考平面投影" },
];

// Direction uses only this displayed sample. No heading is carried across
// replay seeks, missing samples, or source/session changes.
export function hasDisplayVelocity(uav: UavSnapshot): boolean {
  const v = uav.velocity_enu_mps;
  return uav.status === "ONLINE" && [v.east, v.north, v.up].every(Number.isFinite)
    && Math.hypot(v.east, v.north, v.up) >= 0.1;
}

export function horizontalHeading(uav: UavSnapshot): number | null {
  const v = uav.velocity_enu_mps;
  if (!hasDisplayVelocity(uav) || Math.hypot(v.east, v.north) < 0.1) return null;
  // Model forward is local -Z; ENU North maps to world -Z.
  return Math.atan2(-v.east, v.north);
}
