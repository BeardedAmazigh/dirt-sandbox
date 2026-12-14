import * as THREE from 'three';
import { paintMaterial, repaint } from './paint';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import type { BedSpec } from './granular';

/**
 * Rigs for the dump trucks. Each model file has been split by a tools/prep-truck*.mjs script into
 * its moving parts, as named nodes in metres (x across with +x the truck's left, +z forward, Y
 * up). The pins and sizes in each TruckGeometry below were measured in those model coordinates.
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin between the tandem axles at axle height.
 *
 * - Chassis: frame, cab, engine and everything that does not move.
 * - Front wheels steer about their kingpins; every wheel spins. The rear tandem is two axles of
 *   twin tyres (one node each side per axle).
 * - Body: tips about the hinge pin at the back of the frame, lifted by a telescopic ram whose
 *   stages slide out of each other between its pin on the frame and its pin on the body.
 *
 * Models: "Kraz 250 dump truck" and "Magirus 290 dump truck", both by Randonavt, CC BY 4.0; see
 * public/models/CREDITS.txt. In the game they carry neutral names (no maker's names or badges).
 */
export interface TruckRig {
  model: THREE.Group;
  wheels: TruckWheel[];
  /** The tipping body: rotation.x = −tip angle (the front rises). Its origin is the hinge pin. */
  body: THREE.Group;
  /** The body's load space, in the body's frame. */
  bed: BedSpec;
  /** Hinge pin, machine frame. */
  hinge: THREE.Vector3;
  /** Kingpin of each steered wheel, machine frame (x is ± per side). */
  kingpinX: number;
  /** What the truck is: its name, size, weight and shape for the physics. */
  spec: TruckGeometry['truck'];
  pose(p: TruckPose): void;
}

export interface TruckPose {
  steerL: number; steerR: number; // front wheel angles (rad, + = towards +X: a left turn)
  tip: number; // body tip angle (rad, + raises the front)
}

export interface TruckWheel {
  obj: THREE.Group; // spins (rotation.x)
  steer: THREE.Group | null; // front wheels: turns about the kingpin (rotation.y)
  front: boolean;
  left: boolean;
  /** Tandem axle (rear wheels): 0 front axle of the pair, 1 rear. */
  tandem: number;
  centre: THREE.Vector3;
  radius: number;
  width: number;
}

type V3 = readonly [number, number, number];

/** One truck model's measurements (model coordinates unless noted). */
export interface TruckGeometry {
  axleY: number; // wheel centre height
  z0: number; // between the tandem axles
  groundY: number;
  wheels: {
    front: { x: number; z: number; width: number };
    rear: { x: number; z: readonly [number, number]; width: number };
    radius: number; kingpin: number;
  };
  hinge: V3; // body on the frame
  /** The tipping ram: its pin on the frame, its pin on the body, and its stages' parts from the
   * one that rides with the body pin to the one that stays at the frame pin. */
  ram: { base: V3; end: V3; stages: readonly string[] };
  bed: BedSpec; // model coordinates (the rig makes it relative to the hinge)
  paint: { hue: [number, number]; v: number; tint?: THREE.Color; grey?: number };
  truck: {
    name: string; model: string;
    /** kg: frame and running gear, cab and engine, body. */
    mass: { frame: number; front: number; body: number };
    /** Convex outlines (machine frame): the frame under the body, and the cab and engine. */
    frameHull: number[][]; cabHull: number[][];
    frameBottom: number; plough: [number, number];
    tipMax: number; // rad
    capacity: number; // m³, heaped
    /** Running gear scale against the first truck: tyres, engine and brakes. */
    scale: number;
  };
}

const DEG = Math.PI / 180;
const sides = (h: number, pts: number[][]) => [-h, h].flatMap((x) => pts.map(([y, z]) => [x, y, z]));

/** The six-wheeler with the long bonnet: ~12 t empty, 13 m³. */
export const TRUCK_DT25: TruckGeometry = {
  axleY: 1.155, z0: -1.915, groundY: 0.52,
  wheels: {
    front: { x: 1.26, z: 3.925, width: 0.38 },
    rear: { x: 1.195, z: [-1.075, -2.755], width: 0.79 },
    radius: 0.635, kingpin: 1.0,
  },
  hinge: [0, 1.951, -3.59],
  ram: { base: [0, 1.83, -0.81], end: [0, 2.05, -2.18], stages: ['ram2', 'ram1'] },
  bed: {
    halfW: 1.4, zTail: -4.6, zRamp: -3.98, zFront: 0.33,
    floorY: 2.33, lipY: 2.52, bottomY: 2.21, wallTop: 3.3, frontTop: 3.5, wall: 0.06,
  },
  paint: { hue: [0, 30], v: 0.8, grey: 1.5 },
  truck: {
    name: 'DUMP TRUCK', model: 'DT-25',
    mass: { frame: 3800, front: 4300, body: 3600 },
    // Undersides follow the truck's: the bumper and the frame's rear end are swept up behind the
    // tyres, giving ~30° approach and departure angles, and ~0.5 m under the frame between the
    // axles, so the truck can nose into a dip or over a heap without grounding at once.
    frameHull: sides(0.55, [[-0.15, 4.9], [-0.15, -1.2], [0.18, -2.3], [0.45, -2.3], [0.45, 4.9]]),
    cabHull: sides(1.3, [[-0.05, 3.95], [-0.05, 6.35], [0.3, 7.3], [2.15, 7.25], [2.15, 3.95]]),
    frameBottom: -0.15, plough: [-2.0, 4.6],
    tipMax: 52 * DEG, capacity: 13, scale: 1,
  },
};

/**
 * The bigger forward-control six-wheeler: a flat-fronted cab over the engine, a deep body with a
 * cab guard, and a four-stage ram standing behind the cab. ~15 t empty, about 20 m³ heaped.
 */
export const TRUCK_HT30: TruckGeometry = {
  axleY: 0.72, z0: -2.97, groundY: -0.05,
  wheels: {
    front: { x: 1.505, z: 3.10, width: 0.43 },
    rear: { x: 1.315, z: [-2.05, -3.89], width: 0.97 },
    radius: 0.77, kingpin: 1.25,
  },
  hinge: [0, 1.80, -4.56],
  ram: { base: [0, 1.60, 0.385], end: [0, 3.93, 1.0], stages: ['ram1', 'ram2', 'ram3', 'ram4'] },
  bed: {
    halfW: 1.55, zTail: -5.85, zRamp: -3.48, zFront: -0.45,
    floorY: 1.80, lipY: 2.30, bottomY: 1.68, wallTop: 3.48, frontTop: 3.95, wall: 0.06,
  },
  paint: { hue: [0, 30], v: 0.7, tint: new THREE.Color(1.0, 0.93, 0.82) },
  truck: {
    name: 'HAUL TRUCK', model: 'HT-30',
    mass: { frame: 4600, front: 5200, body: 4800 },
    frameHull: sides(0.6, [[-0.1, 7.0], [-0.1, -1.2], [0.3, -2.1], [0.96, -2.1], [0.96, 7.0]]),
    cabHull: sides(1.25, [[-0.05, 4.2], [-0.05, 7.2], [0.3, 7.85], [1.9, 7.85], [2.94, 5.8], [2.94, 4.2]]),
    frameBottom: -0.1, plough: [-1.6, 4.9],
    tipMax: 50 * DEG, capacity: 20, scale: 1.25,
  },
};

const zAxis = new THREE.Vector3(0, 0, 1);

export async function loadTruckRig(url: string, G0: TruckGeometry = TRUCK_DT25): Promise<TruckRig> {
  const { axleY: AXLE_Y, z0: Z0, wheels: WHEELS } = G0;
  /** Model (x, y, z) -> machine frame (m). */
  const M = (x: number, y: number, z: number) => new THREE.Vector3(x, y - AXLE_Y, z - Z0);
  const Mp = (p: readonly number[]) => M(p[0], p[1], p[2]);
  const G = new THREE.Matrix4().makeTranslation(0, -AXLE_Y, -Z0);
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  const need = ['chassis', 'body', ...G0.ram.stages, 'wheelFL', 'wheelFR', 'wheelML', 'wheelMR', 'wheelRL', 'wheelRR'];
  for (const n of need) if (!parts.has(n)) throw new Error(`truck model is missing part ${n}`);

  const paint = paintMaterial();
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.6 });
  /** Part geometry in the machine frame, moved so `origin` (machine frame) is its local origin. */
  const geo = (name: string, origin = new THREE.Vector3()) => {
    let g = parts.get(name)!.geometry.clone();
    g.applyMatrix4(G);
    if (g.index) g = g.toNonIndexed();
    // The fleet's worn ochre finish (see paint.ts) in place of the file's orange, soil on the
    // wheels and underside. Done in the machine frame, before the part is moved to its pivot.
    if (name !== 'glass') repaint(g, { paintHue: G0.paint.hue, paintV: G0.paint.v, tint: G0.paint.tint, greyScale: G0.paint.grey, groundY: G0.groundY - AXLE_Y, dirtHeight: 1.2 });
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    return g;
  };
  const mesh = (name: string, origin?: THREE.Vector3) => {
    const m = new THREE.Mesh(geo(name, origin), name === 'glass' ? glassMat : paint);
    m.castShadow = name !== 'glass'; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  model.add(mesh('chassis'));
  if (parts.has('glass')) model.add(mesh('glass'));

  const hinge = Mp(G0.hinge);
  const body = new THREE.Group();
  body.position.copy(hinge);
  body.add(mesh('body', hinge));
  model.add(body);

  // Tipping ram: it turns about its pin on the frame to point at the body's pin. Its stages are
  // laid along it: the first rides with the body's pin, the last stays at the frame's, and the
  // ones between share the stroke evenly, so they slide out of each other as the body rises.
  const base = Mp(G0.ram.base), end = Mp(G0.ram.end);
  const endLocal = end.clone().sub(hinge); // in the body's frame
  const rest = end.distanceTo(base);
  const toAxis = new THREE.Quaternion().setFromUnitVectors(end.clone().sub(base).normalize(), zAxis);
  const ram = new THREE.Group();
  ram.position.copy(base);
  model.add(ram);
  const stages = G0.ram.stages.map((name) => {
    const g = geo(name, base);
    g.applyQuaternion(toAxis);
    const m = new THREE.Mesh(g, paint);
    m.castShadow = true; m.receiveShadow = true;
    ram.add(m);
    return m;
  });
  const wheels: TruckWheel[] = [];
  const names = [['wheelFL', 'wheelFR'], ['wheelML', 'wheelMR'], ['wheelRL', 'wheelRR']];
  for (let k = 0; k < 3; k++) for (const left of [true, false]) {
    const side = left ? 1 : -1;
    const front = k === 0;
    const c = front ? M(WHEELS.front.x * side, AXLE_Y, WHEELS.front.z) : M(WHEELS.rear.x * side, AXLE_Y, WHEELS.rear.z[k - 1]);
    const obj = new THREE.Group();
    obj.add(mesh(names[k][left ? 0 : 1], c));
    let steer: THREE.Group | null = null;
    if (front) {
      const pin = M(WHEELS.kingpin * side, AXLE_Y, WHEELS.front.z);
      steer = new THREE.Group();
      steer.position.copy(pin);
      obj.position.copy(c).sub(pin);
      steer.add(obj);
      model.add(steer);
    } else {
      obj.position.copy(c);
      model.add(obj);
    }
    wheels.push({
      obj, steer, front, left, tandem: k - 1, centre: c, radius: WHEELS.radius,
      width: front ? WHEELS.front.width : WHEELS.rear.width,
    });
  }

  // The load space, relative to the hinge.
  const hy = G0.hinge[1], hz = G0.hinge[2], b = G0.bed;
  const bed: BedSpec = {
    halfW: b.halfW, wall: b.wall,
    zTail: b.zTail - hz, zRamp: b.zRamp - hz, zFront: b.zFront - hz,
    floorY: b.floorY - hy, lipY: b.lipY - hy, bottomY: b.bottomY - hy,
    wallTop: b.wallTop - hy, frontTop: b.frontTop - hy,
  };

  const tmp = new THREE.Vector3(), e = new THREE.Vector3();
  const pose = (p: TruckPose) => {
    for (const w of wheels) if (w.steer) w.steer.rotation.y = w.left ? p.steerL : p.steerR;
    body.rotation.x = -p.tip;
    body.updateMatrix();
    e.copy(endLocal).applyMatrix4(body.matrix);
    tmp.copy(e).sub(base);
    const stroke = tmp.length() - rest, n = stages.length;
    ram.quaternion.setFromUnitVectors(zAxis, tmp.normalize());
    stages.forEach((m, i) => { m.position.z = n > 1 ? stroke * (1 - i / (n - 1)) : stroke; });
  };
  pose({ steerL: 0, steerR: 0, tip: 0 });

  return { model, wheels, body, bed, hinge, kingpinX: WHEELS.kingpin, spec: G0.truck, pose };
}
