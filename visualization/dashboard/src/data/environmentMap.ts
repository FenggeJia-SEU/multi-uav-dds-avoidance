import type { EnvironmentMapSnapshot, VisualizationSnapshot } from "../types";

const feature = (feature_id: number, type: EnvironmentMapSnapshot["features"][number]["type"],
  east: number, north: number, heading_rad: number, length_m: number,
  width_m: number, height_m: number) => ({
    feature_id, type, center_enu_m: { east, north, up: 0 }, heading_rad,
    length_m, width_m, height_m,
  });

export function defaultEnvironmentMaps(timestamp_ms: number): EnvironmentMapSnapshot[] {
  const halfPi = Math.PI / 2;
  const features: EnvironmentMapSnapshot["features"] = [
    feature(1, "ROAD_SEGMENT", 0, 0, 0, 24, 3, 0.02),
    feature(2, "ROAD_SEGMENT", -7, 0, halfPi, 14, 2.6, 0.02),
    feature(3, "ROAD_SEGMENT", 7, 0, halfPi, 14, 2.6, 0.02),
    feature(4, "ROAD_SEGMENT", 0, 5, 0, 16.5, 2.4, 0.02),
    feature(5, "ROAD_SEGMENT", 0, -5, 0, 16.5, 2.4, 0.02),
    feature(6, "OBSTACLE", -3.6, 2.6, 0.18, 2.8, 2, 1.4),
    feature(7, "OBSTACLE", 3.4, 2.7, -0.12, 2.4, 2.2, 1.8),
    feature(8, "OBSTACLE", -3.2, -2.7, -0.22, 2.2, 1.7, 1.2),
    feature(9, "OBSTACLE", 3.8, -2.6, 0.26, 2.8, 1.8, 1.6),
    feature(10, "INSPECTION_REGION", -7, 5, 0, 4.4, 2, 0.03),
    feature(11, "INSPECTION_REGION", 7, -5, 0, 4.4, 2, 0.03),
    feature(12, "INSPECTION_REGION", 7, 5, 0, 3.8, 1.8, 0.03),
  ];
  return [{ source_id: 7001, map_id: 1, revision: 1, timestamp_ms,
    feature_count: features.length, received_feature_count: features.length,
    complete: true, features }];
}

export function displayedEnvironmentMap(snapshot: VisualizationSnapshot): EnvironmentMapSnapshot | null {
  const maps = snapshot.environment_maps ?? [];
  return maps.reduce<EnvironmentMapSnapshot | null>((latest, candidate) => {
    if (!latest || candidate.revision > latest.revision ||
      (candidate.revision === latest.revision && candidate.timestamp_ms > latest.timestamp_ms)) return candidate;
    return latest;
  }, null);
}
