import { describe, expect, it } from "vitest";
import { defaultEnvironmentMaps, displayedEnvironmentMap, isSurveyedSandTableMap,
  surveyedSandTableCooperativePatrolRoutes } from "./environmentMap";
import { makeDemoSnapshot } from "./snapshot";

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
    expect(routes.map(route => route.length)).toEqual([5, 7, 5]);
    expect(routes[0][0].east).toBeCloseTo(-0.98);
    expect(routes[0][0].north).toBe(0);
    expect(routes[1][0].east).toBe(0);
    expect(routes[1][0].north).toBeCloseTo(-0.98);
    expect(routes[2][0].east).toBeCloseTo(0.98);
    expect(routes[2][0].north).toBe(0);
    expect(routes.every(route => route[1].east === 0 && route[1].north === 0)).toBe(true);
  });

  it("selects the newest complete map revision", () => {
    const snapshot = makeDemoSnapshot(0, 123);
    const revision3 = { ...defaultEnvironmentMaps(124)[0], revision: 3 };
    snapshot.environment_maps = [defaultEnvironmentMaps(123)[0], revision3];
    expect(displayedEnvironmentMap(snapshot)?.revision).toBe(3);
  });
});
