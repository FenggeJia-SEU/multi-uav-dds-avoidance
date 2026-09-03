import { useEffect, useRef } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import type { EnuVector, VisualizationSnapshot } from "../types";

const UAV_COLORS = [0x47ddff, 0xf3b85c, 0xa889ff, 0x58e7a0, 0xff7897];

interface AirspaceSceneProps {
  snapshot: VisualizationSnapshot;
  frames: VisualizationSnapshot[];
  selectedUavId: number | null;
  resetToken: number;
  viewKey: string;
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

function toThree(vector: EnuVector): THREE.Vector3 {
  // Three.js is Y-up. Negating North preserves the right-handed ENU frame:
  // East -> +X, North -> -Z, Up -> +Y.
  return new THREE.Vector3(vector.east, vector.up, -vector.north);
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
  const points = frames
    .map((frame) => frame.uavs.find((uav) => uav.uav_id === uavId))
    .filter((uav) => uav !== undefined)
    .map((uav) => toThree(uav.position_enu_m));
  if (points.length < 2) return;
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const material = new THREE.LineBasicMaterial({
    color,
    transparent: true,
    opacity: 0.62,
  });
  group.add(new THREE.Line(geometry, material));
}

function addUavMarker(
  group: THREE.Group,
  snapshot: VisualizationSnapshot,
  uavIndex: number,
  selectedUavId: number | null,
  pulseMaterials: THREE.MeshBasicMaterial[],
) {
  const uav = snapshot.uavs[uavIndex];
  const color = UAV_COLORS[uavIndex % UAV_COLORS.length];
  const position = toThree(uav.position_enu_m);
  const selected = selectedUavId === uav.uav_id;
  const markerGroup = new THREE.Group();
  markerGroup.position.copy(position);

  const core = new THREE.Mesh(
    new THREE.OctahedronGeometry(selected ? 0.42 : 0.32, 0),
    new THREE.MeshStandardMaterial({
      color,
      emissive: color,
      emissiveIntensity: selected ? 1.4 : 0.65,
      roughness: 0.35,
    }),
  );
  markerGroup.add(core);

  const ring = new THREE.Mesh(
    new THREE.RingGeometry(selected ? 0.62 : 0.48, selected ? 0.68 : 0.53, 32),
    new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: uav.status === "STALE" ? 0.22 : 0.72,
      side: THREE.DoubleSide,
    }),
  );
  ring.rotation.x = -Math.PI / 2;
  markerGroup.add(ring);

  const velocity = toThree(uav.velocity_enu_mps);
  if (velocity.lengthSq() > 0.0001) {
    const arrow = new THREE.ArrowHelper(
      velocity.clone().normalize(),
      new THREE.Vector3(),
      Math.min(2.8, 0.8 + velocity.length()),
      color,
      0.35,
      0.18,
    );
    markerGroup.add(arrow);
  }

  if (
    snapshot.safety_envelope.configured &&
    snapshot.safety_envelope.horizontal_m != null &&
    snapshot.safety_envelope.vertical_m != null
  ) {
    const envelope = new THREE.Mesh(
      new THREE.CylinderGeometry(
        snapshot.safety_envelope.horizontal_m,
        snapshot.safety_envelope.horizontal_m,
        snapshot.safety_envelope.vertical_m * 2,
        40,
        1,
        true,
      ),
      new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity: 0.08,
        wireframe: true,
      }),
    );
    markerGroup.add(envelope);
  }

  if (uav.target_position_enu_m) {
    const target = toThree(uav.target_position_enu_m);
    const targetMarker = new THREE.Mesh(
      new THREE.TorusGeometry(0.22, 0.035, 8, 24),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.8 }),
    );
    targetMarker.position.copy(target);
    targetMarker.rotation.x = Math.PI / 2;
    group.add(targetMarker);
  }

  group.add(markerGroup);

  if (selected) {
    const pulseMaterial = new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.3,
      side: THREE.DoubleSide,
    });
    const pulse = new THREE.Mesh(
      new THREE.RingGeometry(0.75, 0.79, 40),
      pulseMaterial,
    );
    pulse.position.copy(position);
    pulse.rotation.x = -Math.PI / 2;
    group.add(pulse);
    pulseMaterials.push(pulseMaterial);
  }
}

function fitSnapshot(
  state: SceneState,
  snapshot: VisualizationSnapshot,
) {
  const points = snapshot.uavs.flatMap((uav) => {
    const result = [toThree(uav.position_enu_m)];
    if (uav.target_position_enu_m) {
      result.push(toThree(uav.target_position_enu_m));
    }
    return result;
  });
  if (points.length === 0) points.push(new THREE.Vector3(0, 4, 0));

  const bounds = new THREE.Box3().setFromPoints(points);
  const center = bounds.getCenter(new THREE.Vector3());
  const size = bounds.getSize(new THREE.Vector3());
  const span = Math.max(14, size.x, size.z, size.y * 2);
  const distance = span * 1.25;
  const direction = new THREE.Vector3(0.9, 0.68, 1).normalize();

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
}: AirspaceSceneProps) {
  const mountRef = useRef<HTMLDivElement>(null);
  const stateRef = useRef<SceneState | null>(null);
  const snapshotRef = useRef(snapshot);
  const fittedViewRef = useRef("");
  snapshotRef.current = snapshot;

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
    controls.minDistance = 6;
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

    snapshot.uavs.forEach((uav, index) => {
      addTrajectory(dataGroup, frames, uav.uav_id, UAV_COLORS[index % UAV_COLORS.length]);
      addUavMarker(dataGroup, snapshot, index, selectedUavId, state.pulseMaterials);
    });

    snapshot.alerts.forEach((alert) => {
      const self = snapshot.uavs.find((uav) => uav.uav_id === alert.self_id);
      const peer = snapshot.uavs.find((uav) => uav.uav_id === alert.peer_id);
      if (!self || !peer) return;
      const geometry = new THREE.BufferGeometry().setFromPoints([
        toThree(self.position_enu_m),
        toThree(peer.position_enu_m),
      ]);
      const material = new THREE.LineDashedMaterial({
        color: alert.risk_level === "CRITICAL" ? 0xff4168 : 0xffb54a,
        dashSize: 0.35,
        gapSize: 0.2,
        transparent: true,
        opacity: 0.95,
      });
      const line = new THREE.Line(geometry, material);
      line.computeLineDistances();
      dataGroup.add(line);
    });

    if (fittedViewRef.current !== viewKey) {
      fitSnapshot(state, snapshot);
      fittedViewRef.current = viewKey;
    }
  }, [snapshot, frames, selectedUavId, viewKey]);

  useEffect(() => {
    const state = stateRef.current;
    if (!state) return;
    fitSnapshot(state, snapshotRef.current);
  }, [resetToken]);

  return <div className="airspace-canvas" ref={mountRef} aria-label="三维 ENU 空域态势图" />;
}
