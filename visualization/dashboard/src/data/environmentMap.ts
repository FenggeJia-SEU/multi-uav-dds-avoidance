import type { EnvironmentMapSnapshot, EnuVector, VisualizationSnapshot } from "../types";

export const SURVEYED_SAND_TABLE_UAV_FOOTPRINT_M = 0.18;
export const SURVEYED_SAND_TABLE_COOPERATIVE_SEPARATION_M = 0.25;
export const SURVEYED_SAND_TABLE_LANE_OFFSET_M = 0.13;
export const SURVEYED_SAND_TABLE_COVERAGE_HALF_EAST_M = 2.42;
export const SURVEYED_SAND_TABLE_COVERAGE_HALF_NORTH_M = 1.92;
export const SURVEYED_SAND_TABLE_FIRE_FEATURE_ID = 17;
export const SURVEYED_SAND_TABLE_DIMENSIONS = {
  eastWestSpanM: 3.65,
  northSouthSpanM: 3.14,
  eastWestRoadWidthM: 0.505,
  northSouthRoadWidthM: 0.555,
  internalRoadWidthM: 0.26,
  tankCompoundEastWestM: 1.11,
  tankCompoundNorthSouthM: 0.97,
} as const;

export function isSurveyedSandTableMap(map: EnvironmentMapSnapshot | null | undefined): boolean {
  return map?.map_id === 1 && (map?.revision ?? 0) >= 2;
}

export function surveyedSandTableFireIncident(
  map: EnvironmentMapSnapshot | null | undefined,
) {
  if (!isSurveyedSandTableMap(map)) return undefined;
  return map?.features.find(feature =>
    feature.feature_id === SURVEYED_SAND_TABLE_FIRE_FEATURE_ID &&
    feature.type === "INSPECTION_REGION");
}

export function surveyedSandTableCooperativePatrolRoutes(up = 0.05): EnuVector[][] {
  const halfEast = SURVEYED_SAND_TABLE_COVERAGE_HALF_EAST_M;
  const halfNorth = SURVEYED_SAND_TABLE_COVERAGE_HALF_NORTH_M;
  const rows = (northValues: number[], westToEast: boolean) => {
    const result: EnuVector[] = [];
    northValues.forEach((north) => {
      result.push({ east: westToEast ? -halfEast : halfEast, north, up });
      result.push({ east: westToEast ? halfEast : -halfEast, north, up });
      westToEast = !westToEast;
    });
    return result;
  };
  const columns = (eastValues: number[], southToNorth: boolean) => {
    const result: EnuVector[] = [];
    eastValues.forEach((east) => {
      result.push({ east, north: southToNorth ? -2.05 : 2.05, up });
      result.push({ east, north: southToNorth ? 2.05 : -2.05, up });
      southToNorth = !southToNorth;
    });
    return result;
  };
  return [
    [{ east: -halfEast, north: 0, up }, { east: halfEast, north: 0, up },
      ...rows([-0.54, -1.08, -1.62, -1.92, 0.54, 1.08, 1.62, 1.92], false)],
    [{ east: 0, north: -2.05, up }, { east: 0, north: 2.05, up },
      ...columns([0.54, 1.08, 1.62, 2.42, -0.54, -1.08, -1.62, -2.42], false)],
    [
      { east: halfEast, north: halfNorth, up },
      { east: -halfEast, north: -halfNorth, up },
      { east: -1.51, north: -1.92, up }, { east: 2.42, north: 1.20, up },
      { east: 2.42, north: 0.48, up }, { east: -0.61, north: -1.92, up },
      { east: 0.30, north: -1.92, up }, { east: 2.42, north: -0.24, up },
      { east: 2.42, north: -0.96, up }, { east: 1.21, north: -1.92, up },
      { east: 2.42, north: -1.92, up }, { east: 2.42, north: 1.92, up },
      { east: 1.51, north: 1.92, up }, { east: -2.42, north: -1.20, up },
      { east: -2.42, north: -0.48, up }, { east: 0.61, north: 1.92, up },
      { east: -0.30, north: 1.92, up }, { east: -2.42, north: 0.24, up },
      { east: -2.42, north: 0.96, up }, { east: -1.21, north: 1.92, up },
      { east: 0, north: 2.20, up },
    ],
  ];
}

export function surveyedSandTableCooperativeGoal(slotIndex: number, up = 0.8): EnuVector {
  const routes = surveyedSandTableCooperativePatrolRoutes(up);
  const route = routes[Math.max(0, Math.min(2, slotIndex))];
  return route[route.length - 1];
}

const feature = (feature_id: number, type: EnvironmentMapSnapshot["features"][number]["type"],
  east: number, north: number, heading_rad: number, length_m: number,
  width_m: number, height_m: number) => ({
    feature_id, type, center_enu_m: { east, north, up: 0 }, heading_rad,
    length_m, width_m, height_m,
  });

/** Mirrors the photographed R2 map published by makeSurveyedSandTableMap. */
export function defaultEnvironmentMaps(timestamp_ms: number): EnvironmentMapSnapshot[] {
  const halfPi = Math.PI / 2;
  const halfEast = 3.65 / 2;
  const halfNorth = 3.14 / 2;
  const tankCentres = [
    [-0.685, 0.615], [0.685, 0.615], [-0.685, -0.615], [0.685, -0.615],
  ];
  const features: EnvironmentMapSnapshot["features"] = [
    feature(1, "ROAD_SEGMENT", 0, -halfNorth, 0, 3.65, 0.505, 0.02),
    feature(2, "ROAD_SEGMENT", halfEast, 0, halfPi, 3.14, 0.555, 0.02),
    feature(3, "ROAD_SEGMENT", 0, halfNorth, 0, 3.65, 0.505, 0.02),
    feature(4, "ROAD_SEGMENT", -halfEast, 0, halfPi, 3.14, 0.555, 0.02),
    feature(5, "ROAD_SEGMENT", 0, 0, 0, 3.65, 0.26, 0.02),
    feature(6, "ROAD_SEGMENT", 0, 0, halfPi, 2.20, 0.26, 0.02),
    // The N-S road remains usable inside the tank area, but the tree rows at
    // both endpoints prevent it from connecting to the outer N/S roads.
    feature(7, "OBSTACLE", 0, 1.10, 0, 0.34, 0.08, 0.08),
    feature(8, "OBSTACLE", 0, -1.10, 0, 0.34, 0.08, 0.08),
    ...tankCentres.map(([east, north], index) =>
      feature(9 + index, "OBSTACLE", east, north, 0, 1.11, 0.97, 0.18)),
    ...tankCentres.map(([east, north], index) =>
      feature(13 + index, "INSPECTION_REGION", east, north, 0, 1.19, 1.05, 0.03)),
  ];
  return [{ source_id: 7001, map_id: 1, revision: 2, timestamp_ms,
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
