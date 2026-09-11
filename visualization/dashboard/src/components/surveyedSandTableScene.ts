import * as THREE from "three";
import type { EnvironmentMapSnapshot, EnuVector } from "../types";
import {
  SURVEYED_SAND_TABLE_DIMENSIONS,
  surveyedSandTableFireIncident,
} from "../data/environmentMap";
import { toThree } from "./scenePrimitives";

const C = {
  asphalt: 0x20252a,
  roadEdge: 0xf4f5ef,
  lane: 0xe6b83f,
  concrete: 0x9ba2a3,
  concreteEdge: 0xe9eeee,
  grass: 0x477b3a,
  tree: 0x397a45,
  treeLight: 0x62a454,
  trunk: 0x795838,
  tank: 0xbfc7c9,
  tankRoof: 0xe5e9e8,
  hazard: 0xf2c431,
  service: 0xf0c957,
  window: 0x55bde8,
  region: 0x58e7a0,
};

const material = (color: number, roughness = 0.78, metalness = 0.04) =>
  new THREE.MeshStandardMaterial({ color, roughness, metalness });

function box(
  parent: THREE.Object3D,
  name: string,
  east: number,
  north: number,
  up: number,
  eastSize: number,
  northSize: number,
  height: number,
  color: number,
) {
  const mesh = new THREE.Mesh(
    new THREE.BoxGeometry(eastSize, height, northSize),
    material(color),
  );
  mesh.name = name;
  mesh.position.copy(toThree({ east, north, up: up + height / 2 }));
  parent.add(mesh);
  return mesh;
}

function road(parent: THREE.Object3D, feature: EnvironmentMapSnapshot["features"][number]) {
  const roadGroup = new THREE.Group();
  roadGroup.name = `surveyed-road-${feature.feature_id}`;
  roadGroup.position.copy(toThree(feature.center_enu_m));
  roadGroup.rotation.y = feature.heading_rad;
  const surface = new THREE.Mesh(
    new THREE.BoxGeometry(feature.length_m, 0.018, feature.width_m),
    material(C.asphalt, 0.92),
  );
  surface.position.y = 0.009;
  roadGroup.add(surface);
  for (const side of [-1, 1]) {
    const edge = new THREE.Mesh(
      new THREE.BoxGeometry(feature.length_m, 0.007, 0.018),
      material(C.roadEdge, 0.75),
    );
    edge.position.set(0, 0.021, side * (feature.width_m / 2 - 0.018));
    roadGroup.add(edge);
  }
  if (feature.feature_id <= 4) {
    for (let along = -feature.length_m / 2 + 0.18; along < feature.length_m / 2; along += 0.34) {
      const dash = new THREE.Mesh(new THREE.BoxGeometry(0.17, 0.006, 0.012), material(C.lane));
      dash.position.set(along, 0.023, 0);
      roadGroup.add(dash);
    }
  }
  parent.add(roadGroup);
}

function crosswalk(parent: THREE.Object3D, east: number, north: number, eastWest: boolean) {
  const stripes = new THREE.Group();
  stripes.name = `surveyed-crosswalk-${east}-${north}-${eastWest ? "ew" : "ns"}`;
  for (let index = -3; index <= 3; ++index) {
    const stripe = new THREE.Mesh(
      new THREE.BoxGeometry(eastWest ? 0.035 : 0.38, 0.006, eastWest ? 0.38 : 0.035),
      material(C.roadEdge),
    );
    stripe.position.copy(toThree({
      east: east + (eastWest ? index * 0.055 : 0),
      north: north + (eastWest ? 0 : index * 0.055),
      up: 0.026,
    }));
    stripes.add(stripe);
  }
  parent.add(stripes);
}

function tree(parent: THREE.Object3D, name: string, east: number, north: number, scale = 1) {
  const item = new THREE.Group();
  item.name = name;
  item.position.copy(toThree({ east, north, up: 0.02 }));
  const trunk = new THREE.Mesh(new THREE.CylinderGeometry(0.012 * scale, 0.016 * scale, 0.07 * scale, 7), material(C.trunk));
  trunk.position.y = 0.035 * scale;
  item.add(trunk);
  const crown = new THREE.Mesh(new THREE.ConeGeometry(0.055 * scale, 0.13 * scale, 8), material(C.tree, 0.9));
  crown.position.y = 0.12 * scale;
  item.add(crown);
  const crownTop = new THREE.Mesh(new THREE.ConeGeometry(0.038 * scale, 0.09 * scale, 8), material(C.treeLight, 0.9));
  crownTop.position.y = 0.18 * scale;
  item.add(crownTop);
  parent.add(item);
}

function building(parent: THREE.Object3D, name: string, east: number, north: number,
  eastSize: number, northSize: number, height: number, color = 0xdce4e6) {
  const item = new THREE.Group();
  item.name = name;
  const shell = box(item, "shell", 0, 0, 0.02, eastSize, northSize, height, color);
  shell.material = material(color, 0.72);
  const roof = box(item, "roof", 0, 0, 0.02 + height, eastSize * 1.04, northSize * 1.04, 0.025, 0xf2f4ef);
  roof.material = material(0xf2f4ef, 0.85);
  for (const side of [-1, 1]) {
    for (let index = -1; index <= 1; ++index) {
      box(item, "window", index * eastSize * 0.24, side * (northSize / 2 + 0.002),
        0.05 + height * 0.38, eastSize * 0.12, 0.006, height * 0.22, C.window);
    }
  }
  item.position.copy(toThree({ east, north, up: 0 }));
  parent.add(item);
}

function cylinder(parent: THREE.Object3D, name: string, east: number, north: number,
  up: number, radius: number, height: number, color: number, segments = 24) {
  const mesh = new THREE.Mesh(
    new THREE.CylinderGeometry(radius, radius, height, segments),
    material(color, 0.48, color === C.tank || color === C.tankRoof ? 0.55 : 0.08),
  );
  mesh.name = name;
  mesh.position.copy(toThree({ east, north, up: up + height / 2 }));
  parent.add(mesh);
  return mesh;
}

function pipe(parent: THREE.Object3D, name: string, from: EnuVector, to: EnuVector, radius = 0.01) {
  const start = toThree(from);
  const finish = toThree(to);
  const direction = finish.clone().sub(start);
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, direction.length(), 8), material(C.tankRoof, 0.38, 0.65));
  mesh.name = name;
  mesh.position.copy(start.clone().add(finish).multiplyScalar(0.5));
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.clone().normalize());
  parent.add(mesh);
}

function tank(parent: THREE.Object3D, name: string, east: number, north: number) {
  const item = new THREE.Group();
  item.name = name;
  item.position.copy(toThree({ east, north, up: 0.035 }));
  const shell = new THREE.Mesh(new THREE.CylinderGeometry(0.17, 0.17, 0.16, 32), material(C.tank, 0.44, 0.48));
  shell.position.y = 0.08;
  item.add(shell);
  for (const [height, color] of [[0.045, 0x171b1d], [0.082, C.hazard], [0.119, 0x171b1d]] as const) {
    const band = new THREE.Mesh(new THREE.CylinderGeometry(0.172, 0.172, 0.025, 32, 1, true), material(color, 0.68));
    band.position.y = height;
    item.add(band);
  }
  const roof = new THREE.Mesh(new THREE.CylinderGeometry(0.164, 0.174, 0.025, 32), material(C.tankRoof, 0.34, 0.62));
  roof.position.y = 0.173;
  item.add(roof);
  const rail = new THREE.Mesh(new THREE.TorusGeometry(0.15, 0.004, 5, 32), material(0xf4f7f4, 0.35, 0.72));
  rail.rotation.x = Math.PI / 2;
  rail.position.y = 0.192;
  item.add(rail);
  parent.add(item);
}

function inspectionOutline(parent: THREE.Object3D, feature: EnvironmentMapSnapshot["features"][number]) {
  const halfEast = feature.length_m / 2;
  const halfNorth = feature.width_m / 2;
  const points = [
    { east: feature.center_enu_m.east - halfEast, north: feature.center_enu_m.north - halfNorth, up: 0.04 },
    { east: feature.center_enu_m.east + halfEast, north: feature.center_enu_m.north - halfNorth, up: 0.04 },
    { east: feature.center_enu_m.east + halfEast, north: feature.center_enu_m.north + halfNorth, up: 0.04 },
    { east: feature.center_enu_m.east - halfEast, north: feature.center_enu_m.north + halfNorth, up: 0.04 },
  ].map(toThree);
  const line = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(points),
    new THREE.LineDashedMaterial({ color: C.region, dashSize: 0.06, gapSize: 0.035, transparent: true, opacity: 0.8 }));
  line.name = `surveyed-inspection-region-${feature.feature_id}`;
  line.computeLineDistances();
  parent.add(line);
}

function fireIncidentMarker(
  parent: THREE.Object3D,
  feature: EnvironmentMapSnapshot["features"][number],
) {
  const item = new THREE.Group();
  item.name = "surveyed-fire-incident";
  item.position.copy(toThree({ ...feature.center_enu_m, up: 0.045 }));
  const half = Math.max(0.13, feature.length_m * 0.7);
  const outline = new THREE.LineLoop(
    new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-half, 0, -half), new THREE.Vector3(half, 0, -half),
      new THREE.Vector3(half, 0, half), new THREE.Vector3(-half, 0, half),
    ]),
    new THREE.LineBasicMaterial({ color: 0xff3b30, transparent: true, opacity: 0.98 }),
  );
  outline.name = "surveyed-fire-ground-truth-box";
  item.add(outline);
  const glowMaterial = new THREE.MeshBasicMaterial({ color: 0xff3b30,
    transparent: true, opacity: 0.32, depthWrite: false,
    blending: THREE.AdditiveBlending });
  const glow = new THREE.Mesh(new THREE.CircleGeometry(0.24, 28), glowMaterial);
  glow.name = "surveyed-fire-glow";
  glow.rotation.x = -Math.PI / 2;
  glow.position.y = 0.008;
  item.add(glow);

  [
    [-0.035, 0.17, 0.018, 0.105, 0.19, 0xff3b30, 0.0],
    [0.038, 0.13, -0.018, 0.075, 0.145, 0xff821c, 1.7],
    [0.005, 0.10, 0.025, 0.045, 0.10, 0xffe066, 3.1],
  ].forEach(([x, y, z, radius, height, color, phase], index) => {
    const flame = new THREE.Mesh(
      new THREE.SphereGeometry(1, 14, 11),
      new THREE.MeshBasicMaterial({ color, transparent: true,
        opacity: index === 0 ? 0.78 : 0.94, depthWrite: false,
        blending: THREE.AdditiveBlending }),
    );
    flame.name = index === 0 ? "surveyed-fire-flame" : `surveyed-fire-flame-${index}`;
    flame.position.set(x, y, z);
    flame.scale.set(radius, height, radius * 0.82);
    flame.userData.fireBaseY = y;
    flame.userData.fireBaseScale = [radius, height, radius * 0.82];
    flame.userData.firePhase = phase;
    item.add(flame);
  });

  for (let index = 0; index < 5; ++index) {
    const smoke = new THREE.Mesh(
      new THREE.SphereGeometry(1, 12, 9),
      new THREE.MeshBasicMaterial({ color: index % 2 ? 0x596068 : 0x343a40,
        transparent: true, opacity: 0.26, depthWrite: false }),
    );
    smoke.name = `surveyed-fire-smoke-${index}`;
    smoke.userData.fireBaseX = (index % 2 ? 1 : -1) * 0.025;
    smoke.userData.fireBaseZ = ((index + 1) % 2 ? 1 : -1) * 0.018;
    smoke.userData.firePhase = index / 5;
    item.add(smoke);
  }
  const light = new THREE.PointLight(0xff6b22, 1.25, 1.2, 2);
  light.name = "surveyed-fire-light";
  light.position.y = 0.18;
  item.add(light);
  parent.add(item);
}

/** Flickers layered flames and raises smoke without rebuilding the scene. */
export function animateSurveyedSandTableIncident(root: THREE.Object3D, timeMs: number) {
  const fire = root.getObjectByName("surveyed-fire-incident");
  if (!fire) return;
  const glow = fire.getObjectByName("surveyed-fire-glow") as THREE.Mesh | undefined;
  if (glow) {
    const glowMaterial = glow.material as THREE.MeshBasicMaterial;
    glowMaterial.opacity = 0.24 + (Math.sin(timeMs * 0.006) + 1) * 0.09;
    const scale = 0.90 + (Math.sin(timeMs * 0.0045) + 1) * 0.08;
    glow.scale.setScalar(scale);
  }
  for (let index = 0; index < 3; ++index) {
    const name = index === 0 ? "surveyed-fire-flame" : `surveyed-fire-flame-${index}`;
    const flame = fire.getObjectByName(name) as THREE.Mesh | undefined;
    if (!flame) continue;
    const phase = Number(flame.userData.firePhase);
    const base = flame.userData.fireBaseScale as number[];
    const wave = Math.sin(timeMs * 0.011 + phase);
    flame.scale.set(base[0] * (1 + wave * 0.14),
      base[1] * (1 - wave * 0.11), base[2] * (1 - wave * 0.08));
    flame.position.y = Number(flame.userData.fireBaseY) +
      Math.sin(timeMs * 0.008 + phase) * 0.012;
  }
  for (let index = 0; index < 5; ++index) {
    const smoke = fire.getObjectByName(`surveyed-fire-smoke-${index}`) as THREE.Mesh | undefined;
    if (!smoke) continue;
    const phase = Number(smoke.userData.firePhase);
    const cycle = (timeMs * 0.00016 + phase) % 1;
    smoke.position.set(Number(smoke.userData.fireBaseX) +
        Math.sin(timeMs * 0.0018 + index) * 0.045,
      0.29 + cycle * 0.42,
      Number(smoke.userData.fireBaseZ) + Math.cos(timeMs * 0.0015 + index) * 0.025);
    smoke.scale.setScalar(0.045 + cycle * 0.095);
    (smoke.material as THREE.MeshBasicMaterial).opacity = (1 - cycle) * 0.30;
  }
  const light = fire.getObjectByName("surveyed-fire-light") as THREE.PointLight | undefined;
  if (light) light.intensity = 1.0 + (Math.sin(timeMs * 0.013) + 1) * 0.35;
}

function compound(parent: THREE.Object3D, feature: EnvironmentMapSnapshot["features"][number], index: number) {
  const east = feature.center_enu_m.east;
  const north = feature.center_enu_m.north;
  const item = new THREE.Group();
  item.name = `surveyed-tank-compound-${index + 1}`;
  box(item, "concrete-yard", east, north, 0.02, feature.length_m, feature.width_m, 0.025, C.concrete);
  const innerNorth = north > 0 ? north - 0.04 : north + 0.04;
  tank(item, "oil-tank-a", east - 0.23, innerNorth);
  tank(item, "oil-tank-b", east + 0.23, innerNorth);
  const serviceNorth = north + (north > 0 ? 0.34 : -0.34);
  building(item, "service-building", east, serviceNorth, 0.42, 0.13, 0.10, C.service);
  const siloEast = east + (east > 0 ? 0.43 : -0.43);
  cylinder(item, "process-silo-a", siloEast, north - 0.08, 0.035, 0.035, 0.17, C.tankRoof, 14);
  cylinder(item, "process-silo-b", siloEast, north + 0.08, 0.035, 0.035, 0.17, C.tankRoof, 14);
  pipe(item, "process-pipe", { east: siloEast, north: north - 0.08, up: 0.19 },
    { east: siloEast, north: north + 0.08, up: 0.19 }, 0.008);
  const treeNorth = north + (north > 0 ? 0.43 : -0.43);
  for (let offset = -0.43; offset <= 0.44; offset += 0.145)
    tree(item, `compound-tree-${offset.toFixed(2)}`, east + offset, treeNorth, 0.72);
  parent.add(item);
}

function perimeterScenery(parent: THREE.Object3D) {
  box(parent, "surveyed-sand-table-base", 0, 0, -0.035, 5.15, 4.35, 0.05, 0x394247);
  // Alternating black/yellow curb blocks reproduce the photographed hazard
  // border and make the measured road network read as a physical sand table.
  const borderEast = 2.52;
  const borderNorth = 2.12;
  for (let east = -2.43, index = 0; east <= 2.44; east += 0.18, ++index) {
    const color = index % 2 ? 0x16191a : C.hazard;
    box(parent, `surveyed-hazard-border-n-${index}`, east, borderNorth, 0,
      0.17, 0.08, 0.055, color);
    box(parent, `surveyed-hazard-border-s-${index}`, east, -borderNorth, 0,
      0.17, 0.08, 0.055, color);
  }
  for (let north = -2.01, index = 0; north <= 2.02; north += 0.18, ++index) {
    const color = index % 2 ? C.hazard : 0x16191a;
    box(parent, `surveyed-hazard-border-e-${index}`, borderEast, north, 0,
      0.08, 0.17, 0.055, color);
    box(parent, `surveyed-hazard-border-w-${index}`, -borderEast, north, 0,
      0.08, 0.17, 0.055, color);
  }
  for (let north = -1.15, index = 0; north <= 1.2; north += 0.58, ++index) {
    building(parent, `west-building-${index}`, -2.38, north, 0.34, 0.32, 0.24 + (index % 3) * 0.08);
    building(parent, `east-building-${index}`, 2.38, north + 0.12, 0.34, 0.32, 0.20 + ((index + 1) % 3) * 0.07, index % 2 ? 0xcbd7de : 0xd9e6ea);
  }
  building(parent, "south-campus-a", -0.85, -2.02, 0.62, 0.28, 0.18, 0xe1d7bd);
  building(parent, "south-campus-b", 0.82, -2.02, 0.55, 0.30, 0.24, 0xd5c79d);
  for (let east = -2.0, index = 0; east <= 2.01; east += 0.20, ++index)
    tree(parent, `north-tree-belt-${index}`, east, 1.98, 0.78 + (index % 2) * 0.08);
  for (const side of [-1, 1]) for (let north = -1.72, index = 0; north <= 1.72; north += 0.24, ++index)
    tree(parent, `side-tree-${side}-${index}`, side * 2.08, north, 0.62);
}

function trafficLight(parent: THREE.Object3D, east: number, north: number, index: number) {
  const item = new THREE.Group();
  item.name = `surveyed-traffic-light-${index}`;
  cylinder(item, "pole", east, north, 0.02, 0.012, 0.22, 0x31383c, 10);
  box(item, "signal", east, north, 0.19, 0.05, 0.04, 0.11, 0x202427);
  for (const [offset, color] of [[0.015, 0xff493f], [0.047, 0xf4c742], [0.079, 0x4edb82]] as const)
    cylinder(item, "lamp", east, north - 0.022, 0.205 + offset, 0.009, 0.007, color, 10).rotation.x = Math.PI / 2;
  parent.add(item);
}

export function addSurveyedSandTableDigitalTwin(group: THREE.Group, map: EnvironmentMapSnapshot) {
  const twin = new THREE.Group();
  twin.name = "surveyed-sand-table-digital-twin";
  perimeterScenery(twin);

  const roads = map.features.filter(feature => feature.type === "ROAD_SEGMENT");
  roads.forEach(feature => road(twin, feature));

  const halfEast = SURVEYED_SAND_TABLE_DIMENSIONS.eastWestSpanM / 2;
  const halfNorth = SURVEYED_SAND_TABLE_DIMENSIONS.northSouthSpanM / 2;
  for (const [east, north] of [[-halfEast, -halfNorth], [halfEast, -halfNorth], [-halfEast, halfNorth], [halfEast, halfNorth]] as const) {
    crosswalk(twin, east, north - 0.17 * Math.sign(north), true);
    crosswalk(twin, east - 0.17 * Math.sign(east), north, false);
  }

  const compounds = map.features.filter(feature =>
    feature.type === "OBSTACLE" && feature.feature_id >= 9 && feature.feature_id <= 12);
  compounds.forEach((feature, index) => compound(twin, feature, index));
  const fireIncident = surveyedSandTableFireIncident(map);
  map.features.filter(feature => feature.type === "INSPECTION_REGION" &&
      feature !== fireIncident)
    .forEach(feature => inspectionOutline(twin, feature));
  if (fireIncident) fireIncidentMarker(twin, fireIncident);

  // The photographed N-S lane is usable inside the oil-tank area but blocked
  // by tree rows at both ends. Render those physical closures as vegetation,
  // not as the red cuboids used by the previous generic map renderer.
  for (const north of [-1.10, 1.10]) for (let east = -0.15, index = 0; east <= 0.151; east += 0.075, ++index)
    tree(twin, `internal-road-closure-${north}-${index}`, east, north, 0.74);

  [[-1.98, -1.78], [1.98, -1.78], [-1.98, 1.78], [1.98, 1.78]].forEach(([east, north], index) =>
    trafficLight(twin, east, north, index));

  group.add(twin);
  return twin;
}
