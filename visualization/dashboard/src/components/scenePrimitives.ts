import * as THREE from "three";
import type { EnuVector, VisualizationSnapshot } from "../types";
import { hasDisplayVelocity, horizontalHeading, type SceneLayers } from "../data/sceneDisplay";

export const UAV_COLORS = [0x47ddff, 0xf3b85c, 0xa889ff, 0x58e7a0, 0xff7897];

export function toThree(vector: EnuVector): THREE.Vector3 {
  return new THREE.Vector3(vector.east, vector.up, -vector.north);
}

export function addUavMarker(
  group: THREE.Group,
  snapshot: VisualizationSnapshot,
  uavIndex: number,
  selectedUavId: number | null,
  pulseMaterials: THREE.MeshBasicMaterial[],
  layers: SceneLayers,
) {
  const uav = snapshot.uavs[uavIndex];
  const color = UAV_COLORS[uavIndex % UAV_COLORS.length];
  const position = toThree(uav.position_enu_m);
  const selected = selectedUavId === uav.uav_id;
  const markerGroup = new THREE.Group();
  markerGroup.name = `uav-${uav.uav_id}`;
  markerGroup.position.copy(position);

  const body = new THREE.Group();
  body.name = "airframe";
  const heading = layers.velocity ? horizontalHeading(uav) : null;
  if (heading !== null) body.rotation.y = heading;
  const bodyMaterial = new THREE.MeshStandardMaterial({
    color, emissive: color, emissiveIntensity: selected ? 1.1 : 0.55,
    transparent: true, opacity: uav.status === "STALE" ? 0.35 : 1,
  });
  body.add(new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.16, 0.3), bodyMaterial));
  for (const angle of [Math.PI / 4, -Math.PI / 4]) {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.92, 0.06, 0.065), bodyMaterial);
    arm.rotation.y = angle; body.add(arm);
  }
  for (const x of [-0.32, 0.32]) for (const z of [-0.32, 0.32]) {
    const rotor = new THREE.Mesh(new THREE.TorusGeometry(0.17, 0.028, 6, 16), bodyMaterial);
    rotor.rotation.x = Math.PI / 2; rotor.position.set(x, 0, z); body.add(rotor);
  }
  if (heading !== null) {
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.1, 0.28, 3), bodyMaterial);
    nose.name = "movement-direction";
    nose.rotation.x = -Math.PI / 2; nose.position.set(0, 0.05, -0.58); body.add(nose);
  }
  if (selected) body.scale.setScalar(1.15);
  markerGroup.add(body);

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
  if (layers.velocity && hasDisplayVelocity(uav)) {
    const arrow = new THREE.ArrowHelper(
      velocity.clone().normalize(),
      new THREE.Vector3(),
      Math.min(2.8, 0.8 + velocity.length()),
      color,
      0.35,
      0.18,
    );
    arrow.name = "velocity";
    markerGroup.add(arrow);
  }

  if (
    layers.safety && snapshot.safety_envelope.configured &&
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
    envelope.name = "safety-cylinder";
    markerGroup.add(envelope);
  }

  if (uav.target_position_enu_m && !snapshot.simulation?.formation?.slots.some(s => s.uav_id === uav.uav_id)) {
    const target = toThree(uav.target_position_enu_m);
    const targetMarker = new THREE.Mesh(
      new THREE.TorusGeometry(0.22, 0.035, 8, 24),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.8 }),
    );
    targetMarker.position.copy(target);
    targetMarker.rotation.x = Math.PI / 2;
    group.add(targetMarker);
  }

  if (layers.projection) {
    const foot = new THREE.Vector3(position.x, 0, position.z);
    const projection = new THREE.Line(new THREE.BufferGeometry().setFromPoints([position, foot]),
      new THREE.LineDashedMaterial({ color, dashSize: 0.22, gapSize: 0.18,
        transparent: true, opacity: uav.status === "STALE" ? 0.2 : 0.5 }));
    projection.name = "reference-projection";
    projection.computeLineDistances(); group.add(projection);
    const footprint = new THREE.Mesh(new THREE.RingGeometry(0.12, 0.18, 20),
      new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, transparent: true, opacity: 0.55 }));
    footprint.name = "reference-footprint";
    footprint.rotation.x = -Math.PI / 2; footprint.position.copy(foot); group.add(footprint);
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
