import { useEffect, useRef, type ReactNode } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import type { RiskLevel, VisualizationSnapshot } from "../types";
import { trajectorySegments } from "../data/sourceSession";
import type { PairPrediction, PredictionResult, VehiclePrediction } from "../data/trajectoryPrediction";
import type { FormationMetadata } from "../data/formation";
import { displayedEnvironmentMap, isSurveyedSandTableMap,
  surveyedSandTableFireIncident, SURVEYED_SAND_TABLE_UAV_FOOTPRINT_M } from "../data/environmentMap";
import { addSurveyedSandTableDigitalTwin,
  animateSurveyedSandTableIncident } from "./surveyedSandTableScene";

import { addUavMarker, toThree, UAV_COLORS } from "./scenePrimitives";
import { DEFAULT_SCENE_LAYERS, hasDisplayVelocity, type SceneLayers } from "../data/sceneDisplay";

export const uavColor = (index: number) => `#${UAV_COLORS[Math.max(0, index) % UAV_COLORS.length].toString(16).padStart(6, "0")}`;
export const cpaColor = (risk: PairPrediction["risk"]) => risk === "INTRUSION" ? "#ff5676" : risk === "WARNING" ? "#f3b85c" : "#d8baff";
const alertColor = (risk: RiskLevel) => risk === "CRITICAL" ? "#ff4168" : "#ffb54a";

function uncertaintyPoints(vehicle: VehiclePrediction) {
  const indices = new Set([4, Math.floor((vehicle.points.length - 1) / 2), vehicle.points.length - 1]);
  return [...indices].map(index => vehicle.points[index]);
}

type LegendSymbol = "uav" | "trail" | "velocity" | "target" | "cylinder" | "forecast" | "sphere" | "cpa" | "alert" | "reference" | "slot" | "offset" | "projection" | "road" | "obstacle" | "region" | "detection";

function LegendItem({ symbol, color, children }: { symbol: LegendSymbol; color: string; children: ReactNode }) {
  return <span className="legend-item"><svg data-symbol={symbol} width="30" height="22" viewBox="0 0 30 22"
    aria-hidden="true" focusable="false" fill="none" stroke={color} strokeWidth="1.4">
    {symbol === "uav" && <><path d="M8 5 L22 17 M22 5 L8 17" /><rect x="12" y="8" width="6" height="6" fill={color} />{[[7,5],[23,5],[7,17],[23,17]].map(([cx,cy]) => <circle key={`${cx}-${cy}`} cx={cx} cy={cy} r="3" />)}</>}
    {symbol === "projection" && <><path d="M15 2 V16" strokeDasharray="2 2" /><ellipse cx="15" cy="18" rx="7" ry="2" /></>}
    {symbol === "road" && <path d="M2 7 H28 V15 H2 Z" fill={color} fillOpacity="0.3" />}
    {symbol === "obstacle" && <><path d="M6 7 L15 2 L24 7 L15 12 Z" /><path d="M6 7 V16 L15 21 L24 16 V7 M15 12 V21" /></>}
    {symbol === "region" && <path d="M3 5 H27 V17 H3 Z" strokeDasharray="4 2" />}
    {symbol === "detection" && <><circle cx="15" cy="11" r="5" fill={color} fillOpacity="0.3" /><circle cx="15" cy="11" r="9" strokeDasharray="2 2" /><path d="M15 0 V4 M15 18 V22 M4 11 H0 M26 11 H30" /></>}
    {symbol === "trail" && <path d="M2 11 H28" />}
    {symbol === "velocity" && <path d="M2 11 H27 M21 6 L27 11 L21 16" />}
    {symbol === "target" && <ellipse cx="15" cy="11" rx="8" ry="4" strokeWidth="2" />}
    {symbol === "cylinder" && <><ellipse cx="15" cy="5" rx="9" ry="3" /><path d="M6 5 V17 M24 5 V17 M11 8 V20 M19 8 V20" /><ellipse cx="15" cy="17" rx="9" ry="3" /></>}
    {symbol === "sphere" && <><circle cx="15" cy="11" r="9" /><ellipse cx="15" cy="11" rx="4" ry="9" /><ellipse cx="15" cy="11" rx="9" ry="4" /></>}
    {symbol === "cpa" && <><path d="M6 11 H24" /><circle cx="6" cy="11" r="3" fill={color} /><circle cx="24" cy="11" r="3" fill={color} /></>}
    {symbol === "reference" && <path d="M15 2 V20 M5 11 H25" />}
    {symbol === "slot" && <path d="M6 5 H24 V17 H6 Z" />}
    {symbol === "offset" && <path d="M2 11 H28" strokeDasharray="1 3" />}
    {(symbol === "forecast" || symbol === "alert") && <path d="M2 11 H28" strokeDasharray={symbol === "forecast" ? "5 3" : "3 2"} />}
  </svg>{children}</span>;
}

export function AirspaceLegend({ snapshot, prediction, selectedUavId, selectedPair, showUncertainty, formation, layers = DEFAULT_SCENE_LAYERS }:
  Pick<AirspaceSceneProps, "snapshot" | "prediction" | "selectedUavId" | "selectedPair" | "showUncertainty" | "formation" | "layers">) {
  const selected = snapshot.uavs.find(u => u.uav_id === selectedUavId);
  const example = selected ?? snapshot.uavs[0];
  const color = example ? uavColor(snapshot.uavs.indexOf(example)) : "#aac7d8";
  const vehicle = prediction?.vehicles.find(v => v.uavId === selectedUavId);
  const forecastExample = vehicle ?? prediction?.vehicles[0];
  const forecastColor = forecastExample ? uavColor(snapshot.uavs.findIndex(u => u.uav_id === forecastExample.uavId)) : color;
  const velocityExample = example && hasDisplayVelocity(example) ? example : snapshot.uavs.find(hasDisplayVelocity);
  const velocityColor = velocityExample ? uavColor(snapshot.uavs.indexOf(velocityExample)) : color;
  const spheres = showUncertainty && vehicle ? uncertaintyPoints(vehicle) : [];
  const formationExample = formation?.slots.find(s => s.uav_id === selectedUavId) ?? formation?.slots[0];
  const formationColor = formationExample ? uavColor(snapshot.uavs.findIndex(u => u.uav_id === formationExample.uav_id)) : color;
  const cpa = selectedPair && prediction?.pairs.some(p => p.key === selectedPair.key) ? selectedPair : null;
  const source = snapshot.data_mode === "LIVE" ? "DDS" : snapshot.data_mode === "DEMO" ? "合成" : "记录";
  const drawableAlerts = snapshot.alerts.filter(a => snapshot.uavs.some(u => u.uav_id === a.self_id)
    && snapshot.uavs.some(u => u.uav_id === a.peer_id));
  const environmentMap = displayedEnvironmentMap(snapshot);
  const surveyedPatrol = isSurveyedSandTableMap(environmentMap);
  const fireIncident = surveyedSandTableFireIncident(environmentMap);
  return <div className="scene-legend" aria-label="三维场景图例">
    <p className="legend-caption">颜色对应左侧机号{example && <>，机号图形以 <b style={{ color }}>UAV-{example.uav_id}</b> 为例</>}。CPA 红 / 橙分别表示已侵入 / 预计侵入，其余状态用紫色。</p>
    <div className="legend-items">
      <LegendItem symbol="uav" color={color}>机体</LegendItem>
      {layers.environment && environmentMap && <><LegendItem symbol="road" color="#55747f">道路</LegendItem><LegendItem symbol="obstacle" color="#d7a455">沙盘地物</LegendItem><LegendItem symbol="region" color="#58e7a0">巡检区域</LegendItem>{fireIncident && <LegendItem symbol="alert" color="#ff3b30">火情位置（待识别）</LegendItem>}</>}
      {layers.perception && (surveyedPatrol || (snapshot.perception_obstacles?.length ?? 0) > 0) && <LegendItem symbol="detection" color="#ff5fd2">
        视觉识别目标{(snapshot.perception_obstacles?.length ?? 0) > 0
          ? `（当前 ${snapshot.perception_obstacles!.length} 个）` : "（扫描中）"}
      </LegendItem>}
      {layers.trails && <LegendItem symbol="trail" color={color}>{surveyedPatrol ? "实际巡检轨迹" : "历史轨迹"}</LegendItem>}
      {layers.velocity && velocityExample && <LegendItem symbol="velocity" color={velocityColor}>速度箭头{velocityExample.uav_id !== example?.uav_id && `（UAV-${velocityExample.uav_id}）`}</LegendItem>}
      {layers.projection && snapshot.uavs.length > 0 && <LegendItem symbol="projection" color={color}>参考平面投影</LegendItem>}
      {snapshot.uavs.some(u => u.target_position_enu_m && !snapshot.simulation?.formation?.slots.some(s => s.uav_id === u.uav_id)) && <LegendItem symbol="target" color={color}>目标圆环</LegendItem>}
      {layers.safety && snapshot.uavs.length > 0 && snapshot.safety_envelope.configured && <LegendItem symbol="cylinder" color={color}>当前安全圆柱</LegendItem>}
      {drawableAlerts.some(a => a.risk_level === "CRITICAL") && <LegendItem symbol="alert" color={alertColor("CRITICAL")}>{source} 严重冲突</LegendItem>}
      {drawableAlerts.some(a => a.risk_level !== "CRITICAL") && <LegendItem symbol="alert" color={alertColor("WARNING")}>{source} 冲突预警</LegendItem>}
      {forecastExample && <LegendItem symbol="forecast" color={forecastColor}>预测虚线{forecastExample.uavId !== example?.uav_id && `（UAV-${forecastExample.uavId}）`}</LegendItem>}
      {cpa && <LegendItem symbol="cpa" color={cpaColor(cpa.risk)}>CPA 点与连线</LegendItem>}
      {spheres.length > 0 && <LegendItem symbol="sphere" color={color}>预测误差球</LegendItem>}
      {formation && <><LegendItem symbol="reference" color="#f0f6ff">领机实测参考</LegendItem><LegendItem symbol="slot" color="#f0f6ff">期望队位方框</LegendItem><LegendItem symbol="trail" color="#f0f6ff">期望队形</LegendItem><LegendItem symbol="offset" color={formationColor}>队位误差连线{formationExample?.uav_id !== example?.uav_id && `（UAV-${formationExample?.uav_id}）`}</LegendItem></>}
    </div>
    {spheres.length > 0 && <p className="legend-explanation">UAV-{vehicle!.uavId} 的线框球对应 {spheres.map(p => `+${p.seconds} s`).join(" / ")}；球心为预测位置，半径为该时刻的误差假设。</p>}
  </div>;
}

interface AirspaceSceneProps {
  layers?: SceneLayers;
  snapshot: VisualizationSnapshot;
  frames: VisualizationSnapshot[];
  selectedUavId: number | null;
  resetToken: number;
  viewKey: string;
  prediction?: PredictionResult;
  formation?: FormationMetadata;
  selectedPair: PairPrediction | null;
  showUncertainty: boolean;
}

interface SceneState {
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  renderer: THREE.WebGLRenderer;
  controls: OrbitControls;
  dataGroup: THREE.Group;
  pulseMaterials: THREE.MeshBasicMaterial[];
  frameId: number;
}

function addEnuAxes(scene: THREE.Scene) {
  const origin = new THREE.Vector3(0, 0.04, 0);
  scene.add(new THREE.ArrowHelper(
    new THREE.Vector3(1, 0, 0), origin, 4.5, 0x47ddff, 0.45, 0.2,
  ));
  scene.add(new THREE.ArrowHelper(
    new THREE.Vector3(0, 0, -1), origin, 4.5, 0xf3b85c, 0.45, 0.2,
  ));
  scene.add(new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0), origin, 4.5, 0x58e7a0, 0.45, 0.2,
  ));
}

function disposeObject(object: THREE.Object3D) {
  object.traverse((child) => {
    if (child instanceof THREE.Mesh || child instanceof THREE.Line) {
      child.geometry.dispose();
      const materials = Array.isArray(child.material)
        ? child.material
        : [child.material];
      materials.forEach((material) => material.dispose());
    }
  });
}

function addTrajectory(
  group: THREE.Group,
  frames: VisualizationSnapshot[],
  uavId: number,
  color: number,
) {
  trajectorySegments(frames, uavId).forEach((segment) => {
  const points = segment.map(toThree);
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const material = new THREE.LineBasicMaterial({
    color,
    transparent: true,
    opacity: 0.62,
  });
  group.add(new THREE.Line(geometry, material));
  });
}


function addPredictions(group: THREE.Group, prediction: PredictionResult, selectedUavId: number | null,
  selectedPair: PairPrediction | null, showUncertainty: boolean, snapshot: VisualizationSnapshot) {
  for (const vehicle of prediction.vehicles) {
    const index = snapshot.uavs.findIndex(u => u.uav_id === vehicle.uavId);
    const color = UAV_COLORS[Math.max(0, index) % UAV_COLORS.length];
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(vehicle.points.map(p => toThree(p.position))),
      new THREE.LineDashedMaterial({ color, dashSize: 0.38, gapSize: 0.22, transparent: true, opacity: 0.9 }));
    line.computeLineDistances(); group.add(line);
    if (showUncertainty && vehicle.uavId === selectedUavId) {
      for (const point of uncertaintyPoints(vehicle)) {
        const sphere = new THREE.Mesh(new THREE.SphereGeometry(point.radiusM, 20, 10),
          new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.17, wireframe: true, depthWrite: false }));
        sphere.position.copy(toThree(point.position)); group.add(sphere);
      }
    }
  }
  if (selectedPair && prediction.pairs.some(pair => pair.key === selectedPair.key)) {
    const color = cpaColor(selectedPair.risk);
    const points = [toThree(selectedPair.selfCpa), toThree(selectedPair.peerCpa)];
    for (const point of points) {
      const sphere = new THREE.Mesh(new THREE.SphereGeometry(0.25, 16, 8), new THREE.MeshBasicMaterial({ color }));
      sphere.position.copy(point); group.add(sphere);
    }
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),
      new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.95 }));
    group.add(line);
  }
}

function addFormation(group: THREE.Group, formation: FormationMetadata, snapshot: VisualizationSnapshot) {
  const anchor = toThree(formation.reference_enu_m);
  const cross: THREE.Vector3[] = [];
  for (const direction of [new THREE.Vector3(0.6,0,0), new THREE.Vector3(0,0.6,0), new THREE.Vector3(0,0,0.6)]) {
    cross.push(anchor.clone().sub(direction), anchor.clone().add(direction));
  }
  group.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(cross), new THREE.LineBasicMaterial({ color: 0xf0f6ff })));
  const shape = formation.slots.map(s => toThree(s.target_enu_m));
  if (formation.shape === "TRIANGLE") shape.push(shape[0]);
  group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(shape), new THREE.LineBasicMaterial({ color: 0xf0f6ff, transparent: true, opacity: 0.3 })));
  for (const slot of formation.slots) {
    const point = toThree(slot.target_enu_m);
    const square = [new THREE.Vector3(-0.4,0,-0.4),new THREE.Vector3(0.4,0,-0.4),new THREE.Vector3(0.4,0,0.4),new THREE.Vector3(-0.4,0,0.4),new THREE.Vector3(-0.4,0,-0.4)].map(v => v.add(point));
    group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(square), new THREE.LineBasicMaterial({ color: 0xf0f6ff })));
    const index = snapshot.uavs.findIndex(u => u.uav_id === slot.uav_id);
    if (index < 0) continue;
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([toThree(snapshot.uavs[index].position_enu_m),point]),
      new THREE.LineDashedMaterial({ color: UAV_COLORS[index % UAV_COLORS.length], dashSize: 0.08, gapSize: 0.12 }));
    line.computeLineDistances(); group.add(line);
  }
}

export function addEnvironmentMap(group: THREE.Group, snapshot: VisualizationSnapshot) {
  const map = displayedEnvironmentMap(snapshot);
  if (!map) return;
  if (isSurveyedSandTableMap(map)) {
    addSurveyedSandTableDigitalTwin(group, map);
    return;
  }
  for (const feature of map.features) {
    const height = feature.type === "OBSTACLE" ? feature.height_m : Math.max(0.02, feature.height_m);
    const geometry = new THREE.BoxGeometry(feature.length_m, height, feature.width_m);
    const roadClosure = isSurveyedSandTableMap(map) &&
      (feature.feature_id === 7 || feature.feature_id === 8) && feature.type === "OBSTACLE";
    const color = feature.type === "ROAD_SEGMENT" ? 0x55747f
      : roadClosure ? 0xff3b30 : feature.type === "OBSTACLE" ? 0xd7a455 : 0x58e7a0;
    const material = new THREE.MeshStandardMaterial({
      color, transparent: true,
      opacity: feature.type === "ROAD_SEGMENT" ? 0.52 : feature.type === "OBSTACLE" ? 0.84 : 0.13,
      roughness: 0.82, metalness: 0.05, depthWrite: feature.type === "OBSTACLE",
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.name = `environment-${feature.type.toLowerCase()}-${feature.feature_id}`;
    mesh.position.copy(toThree({ ...feature.center_enu_m,
      up: feature.center_enu_m.up + height / 2 }));
    mesh.rotation.y = feature.heading_rad;
    group.add(mesh);
    if (feature.type === "INSPECTION_REGION") {
      const outline = new THREE.LineSegments(new THREE.EdgesGeometry(geometry),
        new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.92 }));
      outline.name = `environment-inspection-outline-${feature.feature_id}`;
      outline.position.copy(mesh.position); outline.rotation.copy(mesh.rotation); group.add(outline);
    }
  }
}

export function addPerceptionObstacles(group: THREE.Group, snapshot: VisualizationSnapshot) {
  for (const obstacle of snapshot.perception_obstacles ?? []) {
    const color = obstacle.class_id === 2 ? 0xf3b85c
      : obstacle.class_id === 3 ? 0x58e7a0
        : obstacle.class_id === 4 ? 0x48c8ef
          : obstacle.class_id === 5 ? 0xff3b30 : 0xff5fd2;
    const height = Math.max(0.12, obstacle.radius_m * 2.0);
    const width = Math.max(0.14, obstacle.radius_m * 2.4);
    const marker = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.BoxGeometry(width, height, width)),
      new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.98 }),
    );
    marker.name = `perception-obstacle-${obstacle.source_id}-${obstacle.detection_index}`;
    marker.userData.semanticClassId = obstacle.class_id;
    marker.userData.confidence = obstacle.confidence;
    marker.position.copy(toThree({ ...obstacle.center_enu_m,
      up: obstacle.center_enu_m.up + height / 2 }));
    group.add(marker);
  }
}

function fitSnapshot(
  state: SceneState,
  snapshot: VisualizationSnapshot,
  prediction?: PredictionResult,
  projection = false,
) {
  const points = snapshot.uavs.flatMap((uav) => {
    const result = [toThree(uav.position_enu_m)];
    if (projection) result.push(toThree({ ...uav.position_enu_m, up: 0 }));
    if (uav.target_position_enu_m) {
      result.push(toThree(uav.target_position_enu_m));
    }
    return result;
  });
  prediction?.vehicles.forEach(v => v.points.forEach(point => points.push(toThree(point.position))));
  if (snapshot.simulation?.formation) {
    points.push(new THREE.Vector3(-27,5,-21),new THREE.Vector3(16,5,21));
  }
  const environmentMap = displayedEnvironmentMap(snapshot);
  environmentMap?.features.forEach(feature => {
    const radius = Math.hypot(feature.length_m, feature.width_m) / 2;
    points.push(toThree({ ...feature.center_enu_m, east: feature.center_enu_m.east - radius }));
    points.push(toThree({ ...feature.center_enu_m, east: feature.center_enu_m.east + radius,
      up: feature.center_enu_m.up + feature.height_m }));
  });
  snapshot.perception_obstacles?.forEach(obstacle => {
    points.push(toThree({ ...obstacle.center_enu_m,
      east: obstacle.center_enu_m.east - obstacle.radius_m }));
    points.push(toThree({ ...obstacle.center_enu_m,
      east: obstacle.center_enu_m.east + obstacle.radius_m }));
  });
  const surveyed = isSurveyedSandTableMap(environmentMap);
  if (surveyed) {
    // Include the photographed perimeter scenery, which deliberately sits
    // outside the measured navigation-feature rectangle.
    points.push(toThree({ east: -2.58, north: -2.18, up: 0 }));
    points.push(toThree({ east: 2.58, north: 2.18, up: 0.42 }));
  }
  if (points.length === 0) points.push(new THREE.Vector3(0, 4, 0));

  const bounds = new THREE.Box3().setFromPoints(points);
  const center = bounds.getCenter(new THREE.Vector3());
  const size = bounds.getSize(new THREE.Vector3());
  const minimumSpan = surveyed ? 5.2 : environmentMap ? 4.5 : 14;
  const span = Math.max(minimumSpan, size.x, size.z, size.y * 2);
  const distance = span * (surveyed ? 0.98 : 1.25);
  const direction = new THREE.Vector3(0.82, surveyed ? 1.02 : 0.68, 1).normalize();

  state.controls.target.copy(center);
  state.camera.position.copy(center).addScaledVector(direction, distance);
  state.camera.near = Math.max(0.1, distance / 100);
  state.camera.far = Math.max(300, distance * 8);
  state.camera.updateProjectionMatrix();
  state.controls.update();
}

export function AirspaceScene({
  snapshot,
  frames,
  selectedUavId,
  resetToken,
  viewKey,
  prediction,
  selectedPair,
  showUncertainty,
  formation,
  layers = DEFAULT_SCENE_LAYERS,
}: AirspaceSceneProps) {
  const mountRef = useRef<HTMLDivElement>(null);
  const stateRef = useRef<SceneState | null>(null);
  const snapshotRef = useRef(snapshot);
  const fittedViewRef = useRef("");
  snapshotRef.current = snapshot;
  const predictionRef = useRef(prediction);
  predictionRef.current = prediction;
  const layersRef = useRef(layers);
  layersRef.current = layers;

  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;

    const scene = new THREE.Scene();
    scene.fog = new THREE.FogExp2(0x05080d, 0.018);
    const camera = new THREE.PerspectiveCamera(48, 1, 0.1, 300);
    camera.position.set(13, 11, 14);

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setClearColor(0x05080d, 0);
    mount.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.07;
    controls.minDistance = 2.4;
    controls.maxDistance = 240;
    controls.target.set(0, 3, 0);

    scene.add(new THREE.HemisphereLight(0x8eeeff, 0x101720, 2.2));
    const keyLight = new THREE.DirectionalLight(0xffffff, 2.4);
    keyLight.position.set(8, 14, 5);
    scene.add(keyLight);

    const grid = new THREE.GridHelper(120, 30, 0x24566c, 0x17303c);
    const gridMaterials = Array.isArray(grid.material) ? grid.material : [grid.material];
    gridMaterials.forEach((material) => {
      material.transparent = true;
      material.opacity = 0.62;
    });
    scene.add(grid);
    addEnuAxes(scene);
    const dataGroup = new THREE.Group();
    scene.add(dataGroup);

    const resize = () => {
      const { clientWidth, clientHeight } = mount;
      camera.aspect = Math.max(clientWidth, 1) / Math.max(clientHeight, 1);
      camera.updateProjectionMatrix();
      renderer.setSize(clientWidth, clientHeight, false);
    };
    const observer = new ResizeObserver(resize);
    observer.observe(mount);
    resize();

    const sceneState: SceneState = {
      scene,
      camera,
      renderer,
      controls,
      dataGroup,
      pulseMaterials: [],
      frameId: 0,
    };
    stateRef.current = sceneState;

    const animate = (time: number) => {
      sceneState.frameId = requestAnimationFrame(animate);
      sceneState.controls.update();
      const pulse = 0.22 + (Math.sin(time * 0.004) + 1) * 0.14;
      sceneState.pulseMaterials.forEach((material) => {
        material.opacity = pulse;
      });
      animateSurveyedSandTableIncident(sceneState.dataGroup, time);
      renderer.render(scene, camera);
    };
    animate(0);

    return () => {
      observer.disconnect();
      cancelAnimationFrame(sceneState.frameId);
      controls.dispose();
      disposeObject(scene);
      renderer.dispose();
      renderer.domElement.remove();
      stateRef.current = null;
    };
  }, []);

  useEffect(() => {
    const state = stateRef.current;
    if (!state) return;
    disposeObject(state.dataGroup);
    state.scene.remove(state.dataGroup);
    const dataGroup = new THREE.Group();
    state.dataGroup = dataGroup;
    state.pulseMaterials = [];
    state.scene.add(dataGroup);

    if (layers.environment) addEnvironmentMap(dataGroup, snapshot);
    if (layers.perception) addPerceptionObstacles(dataGroup, snapshot);
    snapshot.uavs.forEach((uav, index) => {
      if (layers.trails) addTrajectory(dataGroup, frames, uav.uav_id, UAV_COLORS[index % UAV_COLORS.length]);
      addUavMarker(dataGroup, snapshot, index, selectedUavId, state.pulseMaterials, layers,
        isSurveyedSandTableMap(displayedEnvironmentMap(snapshot))
          ? SURVEYED_SAND_TABLE_UAV_FOOTPRINT_M : undefined);
    });
    if (prediction) addPredictions(dataGroup, prediction, selectedUavId, selectedPair, showUncertainty, snapshot);
    if (formation) addFormation(dataGroup, formation, snapshot);

    snapshot.alerts.forEach((alert) => {
      const self = snapshot.uavs.find((uav) => uav.uav_id === alert.self_id);
      const peer = snapshot.uavs.find((uav) => uav.uav_id === alert.peer_id);
      if (!self || !peer) return;
      const geometry = new THREE.BufferGeometry().setFromPoints([
        toThree(self.position_enu_m),
        toThree(peer.position_enu_m),
      ]);
      const material = new THREE.LineDashedMaterial({
        color: alertColor(alert.risk_level),
        dashSize: 0.35,
        gapSize: 0.2,
        transparent: true,
        opacity: 0.95,
      });
      const line = new THREE.Line(geometry, material);
      line.computeLineDistances();
      dataGroup.add(line);
    });

    if (snapshot.uavs.length > 0 && fittedViewRef.current !== viewKey) {
      fitSnapshot(state, snapshot, prediction, layers.projection);
      fittedViewRef.current = viewKey;
    }
  }, [snapshot, frames, selectedUavId, viewKey, prediction, selectedPair, showUncertainty, formation, layers]);

  useEffect(() => {
    const state = stateRef.current;
    if (!state) return;
    fitSnapshot(state, snapshotRef.current, predictionRef.current, layersRef.current.projection);
  }, [resetToken]);

  return <div className="airspace-canvas" ref={mountRef} aria-label="三维 ENU 空域态势图" />;
}
