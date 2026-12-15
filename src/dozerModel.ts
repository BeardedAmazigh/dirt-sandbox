import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { paintMaterial, repaint } from './paint';

/**
 * Rigs for the two crawler dozers: the bulldozer (from "Bulldozer" by semyon.kan) and the small
 * crawler dozer (from "DT 75" by Stanz), both CC BY 4.0; see public/models/CREDITS.txt. In the
 * game they carry neutral names and no badges. tools/prep-dozer.mjs and tools/prep-crawler.mjs
 * have already split them into the body, running gear, glass, the push arms, the moldboard, the
 * lift cylinders' barrels and rods and the two track belts (with the loop each belt runs round),
 * in their own frame (+x the machine's left, +z forward, the bottom of the tracks at y = 0).
 *
 * Machine frame: +Z forward, +X left, Y up; the origin sits `ride` metres above the bottom of the
 * tracks (the track contacts' rest length), between them, at the middle of the track length.
 */

/** A dozer's model, track layout, blade linkage and engine. Positions are in the model file's frame. */
export interface DozerSpec {
  name: string;
  model: string;
  /** Track contacts' rest length (m), and the model's z at the middle of the tracks. */
  ride: number; zMid: number;
  /** Its paint (hues and their average value), moved onto the fleet's ochre; the tracks stay steel. */
  paint: { hue: [number, number]; v: number };
  halfSpan: number; shoeW: number;
  /** Front idler and rear wheel (sprocket or idler): centre height, z and radius. */
  idler: { y: number; z: number; r: number };
  sprocket: { y: number; z: number; r: number };
  /** Push-arm trunnions, blade pins and the cutting edge's middle (y, z; on the centre line). */
  trunnion: [number, number]; pin: [number, number]; edge: [number, number];
  bladeHalfW: number; bladeH: number;
  /** Lift cylinders: top pivot (x, y, z) and the rod's eye on the blade; the model's part names. */
  cylinders: { top: [number, number, number]; eye: [number, number, number]; barrel: string; rod: string }[];
  /** Solids (half sizes and centre, model frame) and their masses (kg). */
  hull: { half: [number, number, number]; at: [number, number, number]; mass: number }[];
  frameMass: number; bladeMass: number;
  /** Travel per track: top speed (m/s), pull at a crawl (N), power at the sprocket (W). */
  travel: { maxSpeed: number; turnSpeed: number; motorForce: number; power: number };
  /** Blade lift range (deg), the most the cylinders push with (N), the HUD's rated blade load (m³). */
  liftMin: number; liftMax: number; armForce: number; capacity: number;
}

/** The bulldozer: ~24 t, a 3.9 m straight blade on push arms, two lift cylinders on the hood. */
export const DOZER_BZ24: DozerSpec = {
  name: 'BULLDOZER', model: 'BZ-24',
  ride: 0.6, zMid: 0,
  paint: { hue: [8, 60], v: 0.27 },
  halfSpan: 1.12, shoeW: 0.6,
  idler: { y: 0.45, z: 1.6, r: 0.42 },
  sprocket: { y: 0.45, z: -1.66, r: 0.42 },
  trunnion: [0.57, -0.29], pin: [0.26, 3.07], edge: [0.03, 3.86],
  bladeHalfW: 1.95, bladeH: 1.38,
  cylinders: [
    { top: [0.635, 2.52, 1.6], eye: [0.635, 0.59, 3.03], barrel: 'cylL', rod: 'rodL' },
    { top: [-0.635, 2.52, 1.6], eye: [-0.635, 0.59, 3.03], barrel: 'cylR', rod: 'rodR' },
  ],
  hull: [
    { half: [0.85, 0.35, 2.0], at: [0, 0.95, 0], mass: 7000 },
    { half: [0.75, 0.55, 0.95], at: [0, 1.75, 1.05], mass: 4500 },
    { half: [0.85, 0.65, 0.9], at: [0, 2.3, -0.55], mass: 2000 },
  ],
  frameMass: 6500, bladeMass: 3500,
  travel: { maxSpeed: 3.0, turnSpeed: 1.0, motorForce: 150000, power: 80000 },
  liftMin: -8, liftMax: 24, armForce: 260000, capacity: 7,
};

/** The small crawler dozer: ~7 t, a 2.6 m blade on long push arms, one lift cylinder at the front. */
export const DOZER_CZ7: DozerSpec = {
  name: 'CRAWLER DOZER', model: 'CZ-7',
  ride: 0.45, zMid: -0.2,
  paint: { hue: [18, 62], v: 0.45 },
  halfSpan: 0.755, shoeW: 0.42,
  idler: { y: 0.45, z: 1.12, r: 0.33 },
  sprocket: { y: 0.5, z: -1.55, r: 0.33 },
  trunnion: [0.36, -0.3], pin: [0.36, 2.3], edge: [0.2, 3.12],
  bladeHalfW: 1.28, bladeH: 1.15,
  cylinders: [{ top: [0, 2.29, 2.29], eye: [0, 0.38, 2.3], barrel: 'cyl', rod: 'rod' }],
  hull: [
    { half: [0.5, 0.25, 1.35], at: [0, 0.85, -0.25], mass: 2200 },
    { half: [0.45, 0.45, 0.9], at: [0, 1.3, 1.1], mass: 1500 },
    { half: [0.95, 0.7, 0.85], at: [0, 1.95, -1.1], mass: 800 },
  ],
  frameMass: 1900, bladeMass: 900,
  travel: { maxSpeed: 2.6, turnSpeed: 0.8, motorForce: 55000, power: 34000 },
  liftMin: -6, liftMax: 24, armForce: 70000, capacity: 2.5,
};

/** A dozer's geometry in the machine frame (what the physics uses). */
export interface DozerGeometry {
  ride: number; halfSpan: number; shoeW: number;
  idler: { y: number; z: number; r: number };
  sprocket: { y: number; z: number; r: number };
  /** Push-arm trunnions (machine frame), the blade pins relative to them, the edge relative to the pins. */
  trunnion: THREE.Vector3; pin: THREE.Vector3; edge: THREE.Vector3;
  bladeHalfW: number; bladeH: number;
}
export function dozerGeometry(s: DozerSpec): DozerGeometry {
  const [ty, tz] = s.trunnion, [py, pz] = s.pin, [ey, ez] = s.edge;
  return {
    ride: s.ride, halfSpan: s.halfSpan, shoeW: s.shoeW,
    idler: { y: s.idler.y - s.ride, z: s.idler.z - s.zMid, r: s.idler.r },
    sprocket: { y: s.sprocket.y - s.ride, z: s.sprocket.z - s.zMid, r: s.sprocket.r },
    trunnion: new THREE.Vector3(0, ty - s.ride, tz - s.zMid),
    pin: new THREE.Vector3(0, py - ty, pz - tz),
    edge: new THREE.Vector3(0, ey - py, ez - pz),
    bladeHalfW: s.bladeHalfW, bladeH: s.bladeH,
  };
}

export interface DozerPose {
  /** Push arms about their trunnions (rad, + raises the blade). */
  lift: number;
  /** Blade about its pins (rad, + tips its top forward and its edge back under it). */
  pitch: number;
  /** Blade about the machine's long axis (rad, + raises its left end). */
  tilt: number;
}

export interface DozerRig {
  spec: DozerSpec;
  model: THREE.Group;
  /** The blade's steel (moldboard only), origin at the cutting edge's middle. */
  blade: THREE.Group;
  pose(p: DozerPose): void;
  /** Belt travel (m) per track [left (+X), right]: runs the shoes round their loops. */
  tracks(travel: number[]): void;
}

/**
 * A track belt that runs round its loop: every piece of it (shoe, link, pin) is carried along
 * the loop by the belt's travel and turned with it, round the idler and sprocket.
 */
export class Belt {
  private y: Float64Array; private z: Float64Array; private ang: Float64Array; private cum: Float64Array;
  private len = 0;
  private piece: Int32Array; private a: Float32Array; private b: Float32Array;
  private s0: Float64Array;
  private ps: Float64Array; private pc: Float64Array; private py: Float64Array; private pz: Float64Array;
  private last = NaN;

  constructor(private geo: THREE.BufferGeometry, loop: [number, number][]) {
    const n = loop.length;
    this.y = new Float64Array(n); this.z = new Float64Array(n); this.cum = new Float64Array(n + 1); this.ang = new Float64Array(n + 1);
    for (let k = 0; k < n; k++) { this.y[k] = loop[k][0]; this.z[k] = loop[k][1]; }
    // Segment k runs from point k to point k+1 (the last closes the loop); angles unwrapped round it.
    const segAng = new Float64Array(n);
    for (let k = 0; k < n; k++) {
      const k1 = (k + 1) % n, dy = this.y[k1] - this.y[k], dz = this.z[k1] - this.z[k];
      this.cum[k + 1] = this.cum[k] + Math.hypot(dy, dz);
      segAng[k] = Math.atan2(dy, dz);
      if (k > 0) while (segAng[k] - segAng[k - 1] > Math.PI) segAng[k] -= 2 * Math.PI;
      if (k > 0) while (segAng[k] - segAng[k - 1] < -Math.PI) segAng[k] += 2 * Math.PI;
    }
    this.len = this.cum[n];
    // The belt's angle at each point: between its two segments' (smooth round the wheels).
    for (let k = 0; k <= n; k++) {
      const prev = k === 0 ? segAng[n - 1] - 2 * Math.PI * Math.sign(segAng[n - 1] - segAng[0] || 1) : segAng[k - 1];
      const next = k === n ? segAng[0] + (segAng[n - 1] - segAng[0] > 0 ? 2 * Math.PI : -2 * Math.PI) : segAng[k];
      this.ang[k] = (prev + next) / 2;
    }
    // The pieces: vertices joined by triangles.
    const pos = geo.attributes.position as THREE.BufferAttribute, nv = pos.count;
    const idx = geo.index!.array;
    const par = Int32Array.from({ length: nv }, (_, i) => i);
    const find = (i: number) => { while (par[i] !== i) i = par[i] = par[par[i]]; return i; };
    for (let t = 0; t < idx.length; t += 3) { const r = find(idx[t]); par[find(idx[t + 1])] = r; par[find(idx[t + 2])] = r; }
    const ids = new Map<number, number>();
    this.piece = new Int32Array(nv);
    for (let v = 0; v < nv; v++) { const r = find(v); if (!ids.has(r)) ids.set(r, ids.size); this.piece[v] = ids.get(r)!; }
    const np = ids.size, cy = new Float64Array(np), cz = new Float64Array(np), cn = new Float64Array(np);
    for (let v = 0; v < nv; v++) { const p = this.piece[v]; cy[p] += pos.getY(v); cz[p] += pos.getZ(v); cn[p]++; }
    // Each piece's place on the loop (nearest point to its centre), and its vertices in the loop's frame there.
    this.s0 = new Float64Array(np);
    const P = { y: 0, z: 0, a: 0 };
    for (let p = 0; p < np; p++) {
      const yc = cy[p] / cn[p], zc = cz[p] / cn[p];
      let best = Infinity, bs = 0;
      for (let k = 0; k < n; k++) {
        const k1 = (k + 1) % n, dy = this.y[k1] - this.y[k], dz = this.z[k1] - this.z[k], L2 = dy * dy + dz * dz || 1e-9;
        const t = Math.min(1, Math.max(0, ((yc - this.y[k]) * dy + (zc - this.z[k]) * dz) / L2));
        const d = (this.y[k] + dy * t - yc) ** 2 + (this.z[k] + dz * t - zc) ** 2;
        if (d < best) { best = d; bs = this.cum[k] + t * (this.cum[k + 1] - this.cum[k]); }
      }
      this.s0[p] = bs;
    }
    this.a = new Float32Array(nv); this.b = new Float32Array(nv);
    for (let v = 0; v < nv; v++) {
      this.at(this.s0[this.piece[v]], P);
      const dy = pos.getY(v) - P.y, dz = pos.getZ(v) - P.z, sn = Math.sin(P.a), cs = Math.cos(P.a);
      this.a[v] = dy * sn + dz * cs; this.b[v] = dy * cs - dz * sn;
    }
    this.ps = new Float64Array(np); this.pc = new Float64Array(np); this.py = new Float64Array(np); this.pz = new Float64Array(np);
  }

  /** Point and belt angle at distance s round the loop. */
  private at(s: number, o: { y: number; z: number; a: number }) {
    s = ((s % this.len) + this.len) % this.len;
    let lo = 0, hi = this.y.length - 1;
    while (lo < hi) { const m = (lo + hi + 1) >> 1; if (this.cum[m] <= s) lo = m; else hi = m - 1; }
    const k = lo, k1 = (k + 1) % this.y.length, t = (s - this.cum[k]) / Math.max(1e-9, this.cum[k + 1] - this.cum[k]);
    o.y = this.y[k] + (this.y[k1] - this.y[k]) * t;
    o.z = this.z[k] + (this.z[k1] - this.z[k]) * t;
    o.a = this.ang[k] + (this.ang[k + 1] - this.ang[k]) * t;
  }

  /** Run the belt to `travel` (m; + the machine going forwards, the bottom run moving back). */
  set(travel: number) {
    if (travel === this.last) return;
    this.last = travel;
    const P = { y: 0, z: 0, a: 0 }, np = this.s0.length;
    for (let p = 0; p < np; p++) {
      this.at(this.s0[p] - travel, P);
      this.ps[p] = Math.sin(P.a); this.pc[p] = Math.cos(P.a); this.py[p] = P.y; this.pz[p] = P.z;
    }
    const pos = this.geo.attributes.position as THREE.BufferAttribute, arr = pos.array as Float32Array;
    for (let v = 0; v < this.piece.length; v++) {
      const p = this.piece[v], a = this.a[v], b = this.b[v];
      arr[v * 3 + 1] = this.py[p] + a * this.ps[p] + b * this.pc[p];
      arr[v * 3 + 2] = this.pz[p] + a * this.pc[p] - b * this.ps[p];
    }
    pos.needsUpdate = true;
  }
}

export async function loadDozerRig(url: string, spec: DozerSpec): Promise<DozerRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  for (const n of ['body', 'arms', 'moldboard', ...spec.cylinders.flatMap((c) => [c.barrel, c.rod])]) {
    if (!parts.has(n)) throw new Error(`dozer model is missing part ${n}`);
  }
  // Model frame -> machine frame.
  const M = (x: number, y: number, z: number) => new THREE.Vector3(x, y - spec.ride, z - spec.zMid);
  const paint = paintMaterial();
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.65 });
  const mesh = (name: string, origin: THREE.Vector3) => {
    let g = parts.get(name)!.geometry.clone();
    g.translate(0, -spec.ride, -spec.zMid);
    if (g.index) g = g.toNonIndexed();
    const glass = name === 'glass';
    // The fleet's worn ochre (paint.ts) on its panels; the track gear stays steel. Grime and soil towards the ground.
    const steel = name === 'tracks';
    if (!glass) {
      repaint(g, {
        paintHue: steel ? [400, 401] : spec.paint.hue, paintV: spec.paint.v, greyScale: 0.9,
        groundY: -spec.ride, dirtHeight: name === 'moldboard' ? 1.6 : 0.9,
      });
    }
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, glass ? glassMat : paint);
    m.castShadow = !glass; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  const zero = new THREE.Vector3();
  for (const n of ['body', 'frame', 'tracks', 'glass']) if (parts.has(n)) model.add(mesh(n, zero));

  // Track belts: indexed (the pieces are found by their shared vertices); flat-shaded, so only
  // their positions move.
  const loops = (gltf.asset as { extras?: { belt?: { L: [number, number][]; R: [number, number][] } } }).extras?.belt;
  const belts: Belt[] = [];
  for (const side of ['L', 'R'] as const) {
    const src = parts.get('belt' + side);
    if (!src || !loops) continue;
    const g = src.geometry.clone();
    // The file's vertex data is interleaved; the belt rewrites its positions, so give each attribute its own array.
    for (const [name, attr] of Object.entries(g.attributes)) {
      if ((attr as THREE.InterleavedBufferAttribute).isInterleavedBufferAttribute) g.setAttribute(name, (attr as THREE.InterleavedBufferAttribute).clone());
    }
    g.translate(0, -spec.ride, -spec.zMid);
    repaint(g, { paintHue: [400, 401], paintV: 0.9, greyScale: 0.9, groundY: -spec.ride, dirtHeight: 0.9 });
    const m = new THREE.Mesh(g, paint);
    m.castShadow = true; m.receiveShadow = true;
    m.frustumCulled = false;
    model.add(m);
    belts.push(new Belt(g, loops[side].map(([y, z]) => [y - spec.ride, z - spec.zMid] as [number, number])));
  }
  const tracks = (travel: number[]) => { belts.forEach((b, i) => b.set(travel[i] ?? 0)); };

  const trunnion = M(0, ...spec.trunnion), pin = M(0, ...spec.pin), edge = M(0, ...spec.edge);
  const liftG = new THREE.Group();
  liftG.position.copy(trunnion);
  model.add(liftG);
  liftG.add(mesh('arms', trunnion));
  const pitchG = new THREE.Group();
  pitchG.position.copy(pin).sub(trunnion);
  liftG.add(pitchG);
  const tiltG = new THREE.Group();
  pitchG.add(tiltG);
  const blade = new THREE.Group();
  blade.position.copy(edge).sub(pin);
  tiltG.add(blade);
  blade.add(mesh('moldboard', edge));
  // The rods' eyes ride on the blade (beside the moldboard, so the blade group holds only steel).
  const cyl = spec.cylinders.map((c) => {
    const top = M(...c.top), eye = M(...c.eye);
    const barrel = new THREE.Group();
    barrel.position.copy(top);
    barrel.add(mesh(c.barrel, top));
    model.add(barrel);
    const rod = new THREE.Group();
    rod.position.copy(eye);
    rod.add(mesh(c.rod, eye));
    model.add(rod);
    const eyeOnBlade = new THREE.Object3D();
    eyeOnBlade.position.copy(eye).sub(pin);
    tiltG.add(eyeOnBlade);
    return { top, barrel, rod, eyeOnBlade, d0: eye.clone().sub(top).normalize() };
  });

  const e = new THREE.Vector3(), d = new THREE.Vector3(), q = new THREE.Quaternion();
  const pose = (p: DozerPose) => {
    liftG.rotation.x = -p.lift;
    pitchG.rotation.x = p.pitch;
    tiltG.rotation.z = p.tilt;
    model.updateMatrixWorld(true);
    for (const c of cyl) {
      c.eyeOnBlade.getWorldPosition(e);
      model.worldToLocal(e);
      d.copy(e).sub(c.top).normalize();
      q.setFromUnitVectors(c.d0, d);
      c.barrel.quaternion.copy(q);
      c.rod.position.copy(e);
      c.rod.quaternion.copy(q);
    }
  };
  pose({ lift: 0, pitch: 0, tilt: 0 });
  tracks([0, 0]);
  return { spec, model, blade, pose, tracks };
}
