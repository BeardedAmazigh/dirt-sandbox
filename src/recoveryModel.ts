import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { paintMaterial, repaint } from './paint';
import { Belt } from './dozerModel';
import type { TrackLayout, TrackDrive } from './crawler';

/**
 * Rig for the crawler recovery crane (from "Military "HDTT" Goliath Transport" by Lwifff, CC BY
 * 4.0; see public/models/CREDITS.txt). tools/prep-recovery.mjs has turned the model to face +z in
 * metres, split it into its parts and painted it; positions below were measured in that file
 * (+x the machine's left, +z forward, the bottom of the tracks at y = 0).
 *
 * - Hull with its running gear: fixed. The track belts are built here, shoe by shoe, on the loop
 *   the prep recorded, and run round it.
 * - House: slews on the turntable plate (rotation.y) with the winch drum, the boxes and the
 *   platform on top.
 * - Boom: two A-frames side by side on the drum's axle, joined at the head by a shaft with a pair
 *   of sheaves at each end; it luffs about the axle (rotation.x = −luff, + raises the head).
 * - Two hook blocks, one under each end of the head shaft: bodies of their own on their ropes.
 *
 * Machine frame: +Z forward, +X left, Y up; the origin `ride` above the tracks' bottom, between
 * them, at the middle of the track length.
 */
export interface RecoverySpec {
  name: string; model: string;
  ride: number;
  halfSpan: number; shoeW: number;
  idler: { y: number; z: number; r: number };
  sprocket: { y: number; z: number; r: number };
  /** Turntable axis (x, z) at the plate's top (y); the boom's foot (y, z), its head shaft (y, z). */
  slew: [number, number, number];
  foot: [number, number];
  head: [number, number];
  /** Each hook: the sheaves it hangs from (x), where its block's top is drawn (y, z), and its throat (y). */
  hooks: { x: number; top: [number, number]; throat: number }[];
  /** The boom luffs this far below and above where it is drawn (rad). */
  luffMin: number; luffMax: number;
  /** Solids: the hull's boxes (model frame: half sizes and centre) with their masses (kg). */
  hull: { half: [number, number, number]; at: [number, number, number]; mass: number }[];
  frameMass: number;
  /** The house about the turntable (model frame box) and the boom (a box along it, half sizes). */
  houseBox: { half: [number, number, number]; at: [number, number, number]; mass: number };
  boomBox: { half: [number, number, number]; mass: number };
  hookMass: number;
  travel: TrackDrive;
  /** Rope on each hook: the least and most (m). Rating: t, and t·m. */
  hoistMin: number; hoistMax: number;
  rating: { max: number; moment: number };
}

const DEG = Math.PI / 180;

/** The recovery crane: ~54 t on its tracks, a 4.7 m A-frame boom on a slewing house, two hooks, 30 t. */
export const RECOVERY_RC30: RecoverySpec = {
  name: 'RECOVERY CRANE', model: 'RC-30',
  ride: 0.6,
  halfSpan: 1.29, shoeW: 0.58,
  idler: { y: 0.7, z: 2.85, r: 0.45 },
  sprocket: { y: 0.65, z: -2.72, r: 0.42 },
  slew: [0.005, 1.67, -0.32],
  foot: [2.415, 0.435],
  head: [5.4, 4.045],
  hooks: [
    { x: 1.06, top: [3.61, 4.11], throat: 3.12 },
    { x: -0.935, top: [3.61, 4.11], throat: 3.12 },
  ],
  luffMin: -27 * DEG, luffMax: 30 * DEG,
  hull: [
    // Upper hull over the tracks, and the belly between them.
    { half: [1.78, 0.36, 3.3], at: [0, 1.17, -0.1], mass: 24000 },
    { half: [0.95, 0.2, 2.7], at: [0, 0.66, 0], mass: 8000 },
  ],
  frameMass: 5500,
  // Boxes, drum and the counterweight under the platform.
  houseBox: { half: [1.75, 0.98, 1.8], at: [0.045, 2.63, -0.32], mass: 14000 },
  boomBox: { half: [1.2, 0.22, 2.35], mass: 2600 },
  hookMass: 420,
  travel: { maxSpeed: 2.4, turnSpeed: 0.9, motorForce: 340000, power: 280000 },
  hoistMin: 0.5, hoistMax: 10,
  rating: { max: 30, moment: 100 },
};

/** The layout of the tracks in the machine frame, for the physics. */
export function recoveryTracks(s: RecoverySpec): TrackLayout {
  return {
    ride: s.ride, halfSpan: s.halfSpan, shoeW: s.shoeW,
    idler: { ...s.idler, y: s.idler.y - s.ride },
    sprocket: { ...s.sprocket, y: s.sprocket.y - s.ride },
  };
}

export interface RecoveryRig {
  spec: RecoverySpec;
  model: THREE.Group;
  /** Turntable axis (machine frame, at the plate's top). */
  slewAxis: THREE.Vector3;
  /** Boom foot in the house's frame (origin on the slew axis). */
  boomFoot: THREE.Vector3;
  /** Head shaft's centre in the boom's frame (origin at the foot, as drawn). */
  head: THREE.Vector3;
  /** The house's box centre (house frame) and the boom box's centre (boom frame) and its slope as drawn. */
  houseCentre: THREE.Vector3;
  boomCentre: THREE.Vector3;
  boomSlope: number;
  /** Hook blocks, upright, each with its origin at its block's top (where its falls meet it). */
  hooks: THREE.Group[];
  /** For each hook, its sheaves on the head shaft (boom frame), and its throat below the block's top (m, negative). */
  sheaves: THREE.Vector3[];
  throat: number[];
  pose(p: { slew: number; luff: number }): void;
  /** Belt travel (m) per track [left (+X), right]. */
  tracks(travel: number[]): void;
}

/**
 * Track shoes round a belt's loop: a plate with a grouser bar across its outside and a guide
 * horn on its inside, each shoe its own pieces (Belt runs them round). Model frame.
 */
function beltGeometry(loop: [number, number][], x: number, width: number, thick: number) {
  const n = loop.length, cum = [0];
  for (let k = 0; k < n; k++) { const a = loop[k], b = loop[(k + 1) % n]; cum.push(cum[k] + Math.hypot(b[0] - a[0], b[1] - a[1])); }
  const len = cum[n], N = Math.round(len / 0.165), pitch = len / N;
  const at = (s: number) => {
    let k = 0;
    while (k < n - 1 && cum[k + 1] < s) k++;
    const a = loop[k], b = loop[(k + 1) % n], t = (s - cum[k]) / Math.max(1e-9, cum[k + 1] - cum[k]);
    const dy = b[0] - a[0], dz = b[1] - a[1], l = Math.hypot(dy, dz) || 1;
    return { y: a[0] + dy * t, z: a[1] + dz * t, ty: dy / l, tz: dz / l };
  };
  const pos: number[] = [], col: number[] = [], idx: number[] = [];
  const h = thick / 2;
  // Pieces of a shoe in (u along the belt, v out from the loop, x across): [u0, u1, v0, v1, x0, x1].
  const pieces = [
    [-0.46, 0.46, -0.3 * h, 0.5 * h, -width / 2, width / 2],
    [-0.13, 0.13, 0.5 * h, h, -width * 0.47, width * 0.47],
    [-0.2, 0.2, -h, -0.3 * h, -0.05, 0.05],
  ];
  const lin = (c: number) => Math.pow(c, 2.2);
  for (let i = 0; i < N; i++) {
    const p = at((i + 0.5) * pitch);
    // Outwards from the loop: the bottom run's outside faces down.
    const ny = -p.tz, nz = p.ty;
    const shade = 0.26 + 0.04 * Math.sin(i * 12.9898) * Math.sin(i * 78.233);
    for (const [u0, u1, v0, v1, x0, x1] of pieces) {
      const base = pos.length / 3;
      for (const u of [u0 * pitch, u1 * pitch]) for (const v of [v0, v1]) for (const xx of [x0, x1]) {
        pos.push(x + xx, p.y + p.ty * u + ny * v, p.z + p.tz * u + nz * v);
        const c = lin(shade);
        col.push(c * 1.04, c, c * 0.94);
      }
      // Corners: index = ui*4 + vi*2 + xi.
      const f = (a: number, b: number, c: number, d: number) => idx.push(base + a, base + b, base + c, base + a, base + c, base + d);
      f(0, 1, 3, 2); f(4, 6, 7, 5); f(0, 4, 5, 1); f(2, 3, 7, 6); f(0, 2, 6, 4); f(1, 5, 7, 3);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  g.setIndex(idx);
  return g;
}

export async function loadRecoveryRig(url: string, spec: RecoverySpec = RECOVERY_RC30): Promise<RecoveryRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  for (const n of ['hull', 'gear', 'house', 'boom', 'hookL', 'hookR']) if (!parts.has(n)) throw new Error(`recovery crane model is missing part ${n}`);
  /** Model frame -> machine frame. */
  const M = (x: number, y: number, z: number) => new THREE.Vector3(x, y - spec.ride, z);
  const paint = paintMaterial();
  const mesh = (name: string, origin: THREE.Vector3) => {
    let g = parts.get(name)!.geometry.clone();
    g.translate(0, -spec.ride, 0);
    if (g.index) g = g.toNonIndexed();
    // Its yellow onto the fleet's worn ochre; dark steel stays dark. Grime and soil towards the ground.
    repaint(g, { paintHue: [25, 60], paintV: 0.86, greyScale: 0.95, groundY: -spec.ride, dirtHeight: 1.1 });
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, paint);
    m.castShadow = true; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  const zero = new THREE.Vector3();
  model.add(mesh('hull', zero), mesh('gear', zero));

  // Track belts.
  const belt = (gltf.asset as { extras?: { belt?: { loop: [number, number][]; x: [number, number]; width: number; thickness: number } } }).extras?.belt;
  const belts: Belt[] = [];
  if (belt) {
    for (const x of [belt.x[1], belt.x[0]]) { // left (+x) first
      const g = beltGeometry(belt.loop, x, belt.width, belt.thickness);
      g.translate(0, -spec.ride, 0);
      const m = new THREE.Mesh(g, paint);
      m.castShadow = true; m.receiveShadow = true;
      m.frustumCulled = false;
      model.add(m);
      belts.push(new Belt(g, belt.loop.map(([y, z]) => [y - spec.ride, z] as [number, number])));
    }
  }

  const axis = M(spec.slew[0], spec.slew[1], spec.slew[2]);
  const house = new THREE.Group();
  house.position.copy(axis);
  house.add(mesh('house', axis));
  model.add(house);
  const foot = M(0, spec.foot[0], spec.foot[1]);
  const boom = new THREE.Group();
  boom.position.copy(foot).sub(axis);
  boom.add(mesh('boom', foot));
  house.add(boom);

  const hooks: THREE.Group[] = [], sheaves: THREE.Vector3[] = [], throat: number[] = [];
  spec.hooks.forEach((h, i) => {
    const top = M(h.x, h.top[0], h.top[1]);
    const g = new THREE.Group();
    g.add(mesh(i === 0 ? 'hookL' : 'hookR', top));
    hooks.push(g);
    // The sheaves: on the head shaft, over the block.
    sheaves.push(M(h.x, spec.head[0] - 0.12, h.top[1]).sub(foot));
    throat.push(h.throat - h.top[0]);
  });

  const head = M(0, spec.head[0], spec.head[1]).sub(foot);
  const boomSlope = Math.atan2(head.y, head.z);
  const pose = (p: { slew: number; luff: number }) => {
    house.rotation.y = p.slew;
    boom.rotation.x = -p.luff;
  };
  pose({ slew: 0, luff: 0 });
  const tracks = (travel: number[]) => { belts.forEach((b, i) => b.set(travel[i] ?? 0)); };
  tracks([0, 0]);
  return {
    spec, model, slewAxis: axis, boomFoot: foot.clone().sub(axis), head,
    houseCentre: M(...spec.houseBox.at).sub(axis),
    boomCentre: head.clone().multiplyScalar(0.5),
    boomSlope,
    hooks, sheaves, throat, pose, tracks,
  };
}
