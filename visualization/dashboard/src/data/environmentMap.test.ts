import { describe, expect, it } from "vitest";
import { defaultEnvironmentMaps, displayedEnvironmentMap, isSurveyedSandTableMap,
  surveyedSandTableCooperativePatrolRoutes,
  surveyedSandTableFireIncident } from "./environmentMap";
import { makeTestSnapshot } from "./testSnapshot";

describe("surveyed sand-table map", () => {
  it("keeps compound dimensions, a through E-W road and two N-S endpoint closures", () => {
    const map = defaultEnvironmentMaps(123)[0];
    expect(map.revision).toBe(2);
    expect(map.feature_count).toBe(16);
    expect(map.features.find((feature) => feature.feature_id === 1)).toMatchObject({
      type: "ROAD_SEGMENT", length_m: 3.65, width_m: 0.505,
    });
    expect(map.features.find((feature) => feature.feature_id === 2)).toMatchObject({
      type: "ROAD_SEGMENT", length_m: 3.14, width_m: 0.555,
    });
    expect(map.features.find((feature) => feature.feature_id === 5)).toMatchObject({
      type: "ROAD_SEGMENT", length_m: 3.65, width_m: 0.26,
    });
    expect(map.features.find((feature) => feature.feature_id === 6)).toMatchObject({
      type: "ROAD_SEGMENT", length_m: 2.20, width_m: 0.26,
    });
    expect(map.features.find((feature) => feature.feature_id === 9)).toMatchObject({
      type: "OBSTACLE", length_m: 1.11, width_m: 0.97,
    });
    expect([7, 8].map(id => map.features.find(feature => feature.feature_id === id)
      ?.center_enu_m.north).sort()).toEqual([-1.10, 1.10]);
    expect(isSurveyedSandTableMap(map)).toBe(true);
    const routes = surveyedSandTableCooperativePatrolRoutes();
    expect(routes.map(route => route.length)).toEqual([18, 18, 21]);
    expect(routes[0][0]).toEqual({ east: -2.42, north: 0, up: 0.05 });
    expect(routes[1][0]).toEqual({ east: 0, north: -2.05, up: 0.05 });
    expect(routes[2][0]).toEqual({ east: 2.42, north: 1.92, up: 0.05 });
    expect(routes.map(route => route[1])).toEqual([
      { east: 2.42, north: 0, up: 0.05 },
      { east: 0, north: 2.05, up: 0.05 },
      { east: -2.42, north: -1.92, up: 0.05 },
    ]);
    expect(routes.map(route => route[route.length - 1])).toEqual([
      { east: 2.42, north: 1.92, up: 0.05 },
      { east: -2.42, north: 2.05, up: 0.05 },
      { east: 0, north: 2.20, up: 0.05 },
    ]);
  });

  it("selects the newest complete map revision", () => {
    const snapshot = makeTestSnapshot(0, 123);
    const revision3 = { ...defaultEnvironmentMaps(124)[0], revision: 3 };
    snapshot.environment_maps = [defaultEnvironmentMaps(123)[0], revision3];
    expect(displayedEnvironmentMap(snapshot)?.revision).toBe(3);
  });

  it("finds only the reserved observer fire feature", () => {
    const map = defaultEnvironmentMaps(123)[0];
    expect(surveyedSandTableFireIncident(map)).toBeUndefined();
    map.features.push({ feature_id: 17, type: "INSPECTION_REGION",
      center_enu_m: { east: 0, north: 1.82, up: 0 }, heading_rad: 0,
      length_m: 0.14, width_m: 0.14, height_m: 0.02 });
    expect(surveyedSandTableFireIncident(map)?.center_enu_m.north).toBe(1.82);
  });
});
