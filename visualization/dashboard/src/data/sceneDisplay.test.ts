import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import * as THREE from "three";
import { describe, expect, it } from "vitest";
import { addEnvironmentMap, addPerceptionObstacles, AirspaceLegend } from "../components/AirspaceScene";
import { animateSurveyedSandTableIncident } from "../components/surveyedSandTableScene";
import { SceneLayerControls } from "../components/SceneLayerControls";
import { addUavMarker, toThree } from "../components/scenePrimitives";
import { DEFAULT_SCENE_LAYERS, horizontalHeading, type SceneLayers } from "./sceneDisplay";
import { predictionFrame } from "./predictionTestFixtures";
import { DEFAULT_PREDICTION, predictTrajectory } from "./trajectoryPrediction";
import { defaultEnvironmentMaps } from "./environmentMap";

function draw(frame = predictionFrame(), layers = DEFAULT_SCENE_LAYERS) {
  const group = new THREE.Group();
  addUavMarker(group, frame, 0, 1, [], layers);
  return group;
}
const hidden: SceneLayers = { environment: false, perception: false, trails: false, safety: false, velocity: false, projection: false };

it("keeps ENU right handed and maps height to Three Y", () => {
  const east = toThree({ east: 1, north: 0, up: 0 });
  const north = toThree({ east: 0, north: 1, up: 0 });
  const up = toThree({ east: 0, north: 0, up: 1 });
  expect(east.clone().cross(north).equals(up)).toBe(true);
  expect(toThree({ east: 2, north: 3, up: 4 }).toArray()).toEqual([2, 4, -3]);
});

describe("movement direction from received velocity", () => {
  it.each([[1, 0], [0, 1], [-1, 0], [0, -1]])("points along E=%s N=%s without faking pitch", (east, north) => {
    const frame = predictionFrame();
    frame.uavs[0].velocity_enu_mps = { east, north, up: 2 };
    const body = draw(frame).getObjectByName("airframe")!;
    const forward = new THREE.Vector3(0, 0, -1).applyEuler(body.rotation);
    expect(forward.x).toBeCloseTo(east); expect(forward.z).toBeCloseTo(-north);
    expect(forward.y).toBeCloseTo(0);
  });
  it("uses telemetry instead of a command, and does not retain direction after a seek", () => {
    const frame = predictionFrame();
    frame.uavs[0].latest_command = { timestamp_ms: frame.timestamp_ms, active: true,
      desired_velocity_enu_mps: { east: 0, north: 2, up: 0 } };
    expect(horizontalHeading(frame.uavs[0])).toBeCloseTo(-Math.PI / 2);
    const previousFrame = predictionFrame(1000);
    previousFrame.uavs[0].velocity_enu_mps = { east: 0, north: 0, up: 0 };
    expect(draw(previousFrame).getObjectByName("movement-direction")).toBeUndefined();
  });
  it("hides direction for near-zero horizontal velocity and stale or invalid samples", () => {
    const frame = predictionFrame(); const uav = frame.uavs[0];
    uav.velocity_enu_mps = { east: 0.01, north: 0, up: 1 };
    expect(draw(frame).getObjectByName("movement-direction")).toBeUndefined();
    expect(draw(frame).getObjectByName("velocity")).toBeDefined(); // vertical arrow is still valid
    uav.status = "STALE";
    expect(draw(frame).getObjectByName("velocity")).toBeUndefined();
    uav.status = "ONLINE"; uav.velocity_enu_mps.east = NaN;
    expect(draw(frame).getObjectByName("movement-direction")).toBeUndefined();
  });
});

it.each([5, 0, -2])("projects U=%s to the reference plane without changing the recorded position", up => {
  const frame = predictionFrame();
  frame.uavs[0].position_enu_m = { east: 2, north: 3, up };
  const before = JSON.stringify(frame);
  const group = draw(frame);
  const line = group.getObjectByName("reference-projection") as THREE.Line;
  expect(Array.from(line.geometry.getAttribute("position").array)).toEqual([2, up, -3, 2, 0, -3]);
  expect(group.getObjectByName("uav-1")!.position.toArray()).toEqual([2, up, -3]);
  expect(JSON.stringify(frame)).toBe(before);
});

it("obeys layer visibility and never substitutes a safety sphere or invents an envelope", () => {
  const frame = predictionFrame();
  const cylinder = draw(frame).getObjectByName("safety-cylinder") as THREE.Mesh;
  expect(cylinder.geometry).toBeInstanceOf(THREE.CylinderGeometry);
  expect((cylinder.geometry as THREE.CylinderGeometry).parameters.height).toBe(2);
  const off = draw(frame, hidden);
  for (const name of ["safety-cylinder", "velocity", "movement-direction", "reference-projection", "reference-footprint"])
    expect(off.getObjectByName(name)).toBeUndefined();
  expect(off.getObjectByName("airframe")).toBeDefined();
  frame.safety_envelope = { configured: false, horizontal_m: null, vertical_m: null, source: "NOT_CONFIGURED" };
  expect(draw(frame).getObjectByName("safety-cylinder")).toBeUndefined();
});

it("draws roads, solid obstacles and inspection overlays from the versioned map", () => {
  const frame = predictionFrame();
  frame.environment_maps = [{ source_id: 7001, map_id: 99, revision: 1,
    timestamp_ms: frame.timestamp_ms, feature_count: 3, received_feature_count: 3,
    complete: true, features: [
      { feature_id: 1, type: "ROAD_SEGMENT", center_enu_m: { east: 1, north: 2, up: 0 }, heading_rad: 0, length_m: 8, width_m: 2, height_m: 0.02 },
      { feature_id: 2, type: "OBSTACLE", center_enu_m: { east: -2, north: 1, up: 0 }, heading_rad: 0.2, length_m: 2, width_m: 1, height_m: 1.5 },
      { feature_id: 3, type: "INSPECTION_REGION", center_enu_m: { east: 0, north: -2, up: 0 }, heading_rad: 0, length_m: 3, width_m: 2, height_m: 0.03 },
    ] }];
  const group = new THREE.Group(); addEnvironmentMap(group, frame);
  expect(group.getObjectByName("environment-road_segment-1")).toBeDefined();
  expect(group.getObjectByName("environment-obstacle-2")!.position.y).toBeCloseTo(0.75);
  expect(group.getObjectByName("environment-inspection-outline-3")).toBeDefined();
});

it("draws projected OBJECT_DETECTION results as semantic bounding boxes", () => {
  const frame = predictionFrame();
  frame.perception_obstacles = [{ source_id: 1, detection_index: 0, frame_id: 7,
    capture_timestamp_ms: frame.timestamp_ms, valid_until_ms: frame.timestamp_ms + 500,
    class_id: 1, confidence: 0.96, center_enu_m: { east: 2, north: 3, up: 0 },
    radius_m: 0.06 }];
  const group = new THREE.Group(); addPerceptionObstacles(group, frame);
  const box = group.getObjectByName("perception-obstacle-1-0") as THREE.LineSegments;
  expect(box).toBeInstanceOf(THREE.LineSegments);
  expect(box.geometry).toBeInstanceOf(THREE.EdgesGeometry);
  expect(box.userData.semanticClassId).toBe(1);
  expect(group.getObjectByName("perception-footprint-1-0")).toBeUndefined();
  expect(group.getObjectByName("perception-sightline-1-0")).toBeUndefined();
  const html = renderToStaticMarkup(createElement(AirspaceLegend, {
    snapshot: frame, selectedUavId: 1, selectedPair: null, showUncertainty: false,
  }));
  expect(html).toContain("视觉识别目标（当前 1 个）");
});

it("keeps planned coverage routes off the presentation map", () => {
  const frame = predictionFrame();
  const roads = [
    [1, 0, -1.57, 0, 3.65, 0.505], [2, 1.825, 0, Math.PI / 2, 3.14, 0.555],
    [3, 0, 1.57, 0, 3.65, 0.505], [4, -1.825, 0, Math.PI / 2, 3.14, 0.555],
    [5, 0, 0, 0, 3.65, 0.26], [6, 0, 0, Math.PI / 2, 2.20, 0.26],
  ].map(([feature_id, east, north, heading_rad, length_m, width_m]) => ({
    feature_id, type: "ROAD_SEGMENT" as const,
    center_enu_m: { east, north, up: 0 }, heading_rad, length_m, width_m, height_m: 0.02,
  }));
  frame.environment_maps = [{ source_id: 7001, map_id: 1, revision: 2,
    timestamp_ms: frame.timestamp_ms, feature_count: roads.length,
    received_feature_count: roads.length, complete: true, features: roads }];
  const group = new THREE.Group(); addEnvironmentMap(group, frame);
  for (const slot of [0, 1, 2])
    expect(group.getObjectByName(`surveyed-road-patrol-route-${slot}`)).toBeUndefined();
});

it("uses distinct inspection colours and a red fire alarm marker", () => {
  const frame = predictionFrame();
  frame.perception_obstacles = [2, 3, 4, 5].map((class_id, index) => ({
    source_id: 7201, detection_index: index, frame_id: 7,
    capture_timestamp_ms: frame.timestamp_ms,
    valid_until_ms: frame.timestamp_ms + 500, class_id, confidence: 0.96,
    center_enu_m: { east: index, north: 0, up: 0 }, radius_m: 0.06,
  }));
  const group = new THREE.Group(); addPerceptionObstacles(group, frame);
  const materials = frame.perception_obstacles.map(item =>
    (group.getObjectByName(`perception-obstacle-7201-${item.detection_index}`) as THREE.LineSegments)
      .material as THREE.LineBasicMaterial);
  expect(materials.map(material => material.color.getHex())).toEqual([
    0xf3b85c, 0x58e7a0, 0x48c8ef, 0xff3b30,
  ]);
});

it("renders the photographed sand table as industrial scenery instead of four boxes", () => {
  const frame = predictionFrame();
  frame.environment_maps = defaultEnvironmentMaps(frame.timestamp_ms);
  const group = new THREE.Group(); addEnvironmentMap(group, frame);
  const twin = group.getObjectByName("surveyed-sand-table-digital-twin")!;
  expect(twin).toBeDefined();
  expect(twin.getObjectByName("surveyed-tank-compound-1")).toBeDefined();
  expect(twin.getObjectByName("oil-tank-a")).toBeDefined();
  expect(twin.getObjectByName("service-building")).toBeDefined();
  expect(twin.getObjectByName("west-building-0")).toBeDefined();
  expect(twin.getObjectByName("surveyed-hazard-border-n-0")).toBeDefined();
  expect(twin.getObjectByName("internal-road-closure-1.1-0")).toBeDefined();
  expect(twin.getObjectByName("environment-obstacle-9")).toBeUndefined();
});

it("shows the seeded fire ground truth before an aircraft detects it", () => {
  const frame = predictionFrame();
  const map = defaultEnvironmentMaps(frame.timestamp_ms)[0];
  map.features.push({ feature_id: 17, type: "INSPECTION_REGION",
    center_enu_m: { east: -0.85, north: -1.95, up: 0 }, heading_rad: 0,
    length_m: 0.28, width_m: 0.28, height_m: 0.02 });
  map.feature_count = map.features.length;
  map.received_feature_count = map.features.length;
  frame.environment_maps = [map];
  frame.perception_obstacles = [];
  const group = new THREE.Group(); addEnvironmentMap(group, frame);
  const marker = group.getObjectByName("surveyed-fire-incident")!;
  expect(marker).toBeDefined();
  expect(marker.getObjectByName("surveyed-fire-ground-truth-box")).toBeDefined();
  expect(marker.getObjectByName("surveyed-fire-flame")).toBeDefined();
  expect(marker.getObjectByName("surveyed-fire-glow")).toBeDefined();
  const smoke = marker.getObjectByName("surveyed-fire-smoke-0")!;
  animateSurveyedSandTableIncident(group, 0);
  const initialSmokeHeight = smoke.position.y;
  animateSurveyedSandTableIncident(group, 900);
  expect(smoke.position.y).not.toBe(initialSmokeHeight);
  expect(marker.getObjectByName("surveyed-fire-light")).toBeDefined();
});

it("uses the measured 18 cm airframe footprint only in surveyed-map mode", () => {
  const frame = predictionFrame();
  const group = new THREE.Group();
  addUavMarker(group, frame, 0, null, [], DEFAULT_SCENE_LAYERS, 0.18);
  const airframe = group.getObjectByName("airframe")!;
  expect(airframe.scale.x).toBeCloseTo(0.18 / 0.98);
  expect(airframe.userData.physicalFootprintM).toBe(0.18);
  expect(draw(frame).getObjectByName("airframe")!.scale.x).toBe(1.15);
});

it("keeps forecast/CPA legend separate when ordinary layers are hidden", () => {
  const frame = predictionFrame();
  const prediction = predictTrajectory(frame, DEFAULT_PREDICTION, { historical: true, streamState: "CONNECTED" });
  const props = { snapshot: frame, prediction, selectedUavId: 1, selectedPair: prediction.pairs[0], showUncertainty: true };
  const off = renderToStaticMarkup(createElement(AirspaceLegend, { ...props, layers: hidden }));
  for (const text of ["历史轨迹", "速度箭头", "当前安全圆柱", "参考平面投影"]) expect(off).not.toContain(text);
  for (const text of ["机体", "预测虚线", "预测误差球", "CPA 点与连线"]) expect(off).toContain(text);
  const on = renderToStaticMarkup(createElement(AirspaceLegend, { ...props, layers: DEFAULT_SCENE_LAYERS }));
  expect(on).toContain("参考平面投影"); expect(on).toContain("当前安全圆柱");
});

it("labels projection and inferred direction honestly, including negative relative height", () => {
  const frame = predictionFrame(); frame.uavs[0].position_enu_m.up = -2;
  const html = renderToStaticMarkup(createElement(SceneLayerControls, {
    layers: DEFAULT_SCENE_LAYERS, selected: frame.uavs[0], onChange() {},
  }));
  expect(html).toContain("U=-2.00 m"); expect(html).toContain("非地形或离地高度");
  expect(html).toContain("非实机姿态"); expect(html).toContain("恢复默认图层");
  expect((html.match(/type="checkbox"/g) ?? []).length).toBe(6);
});

it("does not label another aircraft's velocity arrow with the stale selection's colour", () => {
  const frame = predictionFrame(); frame.uavs[0].status = "STALE";
  const html = renderToStaticMarkup(createElement(AirspaceLegend, {
    snapshot: frame, selectedUavId: 1, selectedPair: null, showUncertainty: false,
  }));
  expect(html).toContain("速度箭头（UAV-2）");
  frame.uavs[1].status = "STALE";
  expect(renderToStaticMarkup(createElement(AirspaceLegend, {
    snapshot: frame, selectedUavId: 1, selectedPair: null, showUncertainty: false,
  }))).not.toContain("速度箭头");
});
