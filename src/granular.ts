import * as THREE from 'three';
import { Terrain } from './terrain';
import { Clods } from './dirt';
import { rockGeometry } from './scenery';
import { rng } from './noise';
import { GpuGrains } from './gpu/grainsGpu';
import { REC, OP, OP_ADD, OP_MOVE, OP_SETV, OP_SPILL, MAX_SUB, Snapshot, GrainBackend } from './sim/grainLayout';
import { WorkerGrains, workersAvailable, grainThreads } from './sim/grainsWorker';

/**
 * Where the grains are solved: 'cpu' on worker threads (every core the game's own thread and the
 * browser can spare), 'gpu' with WebGPU compute, 'main' on the game's own thread (the fallback
 * when neither is there, with fewer grains).
 */
export type GrainSolver = 'cpu' | 'gpu' | 'main';

/**
 * Soil as grains: a position-based dynamics (PBD) granular simulation for all moving earth.
 *
 * The ground at rest is a layered heightfield (see terrain.ts). Wherever the bucket's steel
 * overlaps the ground, exactly that volume of earth is taken out of the heightfield and turned
 * into grains, placed where the earth was: inside the bucket's cavity, or on top of the bucket
 * when it is buried. Grains fall under gravity, collide with each other, the bucket (its real
 * cavity and shell, measured from the model) and the ground, with static and kinetic Coulomb
 * friction. Grains that come to rest on the ground merge back into it as loose soil, which
 * then slumps to its angle of repose. Volume is conserved exactly: the hole a scoop leaves is
 * the volume of the grains it made.
 */

export let GRAIN_R = 0.08; // grain radius (m)
/** Bulk soil volume one grain stands for: its share of a packed bed. */
export let GRAIN_VOL = (2 * GRAIN_R) ** 3;

/** Grain arrays (the GPU's budget); the CPU solver keeps to CPU_LIMIT of them. */
const MAX = 32768;
const CPU_LIMIT = 3400;
/** Grains each worker thread takes on at most (the budget on threads; at most MAX). */
const PER_THREAD = 3000;
/**
 * On threads, the grains in play are kept to as many as the threads solve in this share of a physics
 * step (measured as they run): more and they fall behind, and the earth trails the buckets.
 */
const THREAD_BUDGET = 0.7;
/** Fewest grains the threads are held to, however slow they run. */
const THREAD_FLOOR = 2500;
const MU_S = 0.85; // static friction, soil on soil / steel (~40°)
const MU_K = 0.55; // kinetic friction
const MU_GROUND = 0.9;
let SUBSTEPS = 2;
/** Most simulated time one solver step may carry, in physics steps (held steps add up to it). */
const MAX_STEP_T = 6;
let ITERS = 4;
const V_MAX = 6;
const V_FRESH = 2;
/**
 * Most speed (m/s) a grain may gain in one substep beyond what it had: pushing overlapping grains
 * apart, or out of the steel, moves them, but must not fire them off (60 m/s² is far more than any
 * bucket gives its load).
 */
const DV_MAX = 0.5;
/** Most a grain pouring off a dumping bucket's lip moves across (m/s). */
const SPILL_SLIDE = 0.5; // newly made grains may not be launched by overlap corrections
const PLATE = 0.06; // side plate thickness (m)
const GY = -9.81;
const HASH = 1 << 16;
/** Contact pairs are gathered once per substep out to this much beyond touching, then solved every iteration. */
const PAIR_MARGIN = 0.03;
/** Spatial hash cell: one cell's neighbours hold every grain within the pair search distance. */
let CELL_S = 2 * GRAIN_R + PAIR_MARGIN;
const MAX_PAIRS = MAX * 10;

/**
 * The GPU solver takes the same grains and solver passes as the CPU's, only ten times as many of
 * them, so a big bucket's whole load stays loose earth (finer grains, 0.06 m, were tried: they
 * spilled far more out of a digging bucket and cost twice the passes). Being the same, the game
 * can switch between the two while it runs.
 */
/** Over-relaxation of the GPU's averaged (Jacobi) grain contacts. */
let GPU_OMEGA = 1.5;

/** Debug: ?grain=radius,substeps,iterations[,omega] overrides the solver's settings. Call before any grains exist. */
export function configureGrains() {
  const o = new URLSearchParams(location.search).get('grain')?.split(',').map(Number);
  if (o && o.length >= 3 && o.every((v) => v > 0)) { GRAIN_R = o[0]; GRAIN_VOL = (2 * GRAIN_R) ** 3; SUBSTEPS = o[1] | 0; ITERS = o[2] | 0; if (o[3]) GPU_OMEGA = o[3]; }
  CELL_S = 2 * GRAIN_R + PAIR_MARGIN;
}
/** The own cell, then the 13 neighbour cells whose offset is lexicographically positive. */
const HALF_NB = (() => {
  const o = [0, 0, 0];
  for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
    if (a > 0 || (a === 0 && (b > 0 || (b === 0 && c > 0)))) o.push(a, b, c);
  }
  return new Int8Array(o);
})();
const TINTS = ['#8a4a2c', '#6e3a22', '#9c5733', '#4e2918', '#b06a3e'].map((c) => new THREE.Color(c));

/** The bucket as a collider for grains: its cross-section measured from the mesh. */
export class BucketShape {
  cx = 0; halfW = 0.5;
  gy0 = 0; gz0 = 0; gw = 0; gh = 0; res = 0.025;
  dist = new Float32Array(0); // distance to the nearest steel in the cross-section (m)
  hull: THREE.Vector2[] = []; // convex outline of the cross-section (CCW)
  cavity = new Uint8Array(0); // 1 where a grain can sit inside the bucket
  hullMask = new Uint8Array(0); // 1 inside the convex outline
  /** Struck volume of the cavity (m³). */
  cavityVolume = 0;
  chordN = new THREE.Vector2(); // outward normal of the opening
  chordD = 0; // opening line: dot(p, chordN) = chordD
  mouthEdge = 0; // index of the hull edge that spans the mouth
  ok = false;
  /** A blade, not a bucket: no side plates, so earth in front of it spills off the ends. */
  open = false;
  // bounds in bucket space
  y0 = 0; y1 = 0; z0 = 0; z1 = 0;

  constructor(bucket: THREE.Object3D, open = false) {
    this.open = open;
    bucket.updateWorldMatrix(true, true);
    const inv = bucket.matrixWorld.clone().invert();
    const tris: THREE.Vector3[] = [];
    let x0 = Infinity, x1 = -Infinity;
    const m = new THREE.Matrix4();
    bucket.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (!mesh.isMesh || (o as THREE.InstancedMesh).isInstancedMesh) return;
      m.multiplyMatrices(inv, mesh.matrixWorld);
      const g = mesh.geometry, pos = g.attributes.position as THREE.BufferAttribute;
      const idx = g.index;
      const cnt = idx ? idx.count : pos.count;
      for (let i = 0; i < cnt; i++) {
        const v = new THREE.Vector3().fromBufferAttribute(pos, idx ? idx.getX(i) : i).applyMatrix4(m);
        tris.push(v);
        x0 = Math.min(x0, v.x); x1 = Math.max(x1, v.x);
      }
    });
    this.cx = (x0 + x1) / 2;
    this.halfW = (x1 - x0) / 2 - (open ? 0 : PLATE); // inside the side plates
    // Cross-sections of the shell at a few stations across the bucket (not at the side plates).
    const segs: number[] = []; // y0, z0, y1, z1
    for (const f of [-0.3, -0.1, 0.1, 0.3]) {
      const xs = this.cx + f * (x1 - x0);
      for (let t = 0; t + 2 < tris.length; t += 3) {
        const P = [tris[t], tris[t + 1], tris[t + 2]];
        const hits: number[] = [];
        for (let e = 0; e < 3; e++) {
          const A = P[e], B = P[(e + 1) % 3];
          const da = A.x - xs, db = B.x - xs;
          if ((da < 0) !== (db < 0)) {
            const u = da / (da - db);
            hits.push(A.y + (B.y - A.y) * u, A.z + (B.z - A.z) * u);
          }
        }
        if (hits.length === 4) segs.push(...hits);
      }
    }
    if (segs.length < 40) return;
    let y0 = Infinity, y1 = -Infinity, z0 = Infinity, z1 = -Infinity;
    for (let k = 0; k < segs.length; k += 2) {
      y0 = Math.min(y0, segs[k]); y1 = Math.max(y1, segs[k]); z0 = Math.min(z0, segs[k + 1]); z1 = Math.max(z1, segs[k + 1]);
    }
    this.y0 = y0; this.y1 = y1; this.z0 = z0; this.z1 = z1;
    const pad = 0.6, res = this.res;
    this.gy0 = y0 - pad; this.gz0 = z0 - pad;
    this.gw = Math.ceil((y1 - y0 + 2 * pad) / res) + 1; this.gh = Math.ceil((z1 - z0 + 2 * pad) / res) + 1;
    const W = this.gw, H = this.gh;
    // Rasterise the steel, then a Euclidean distance transform (nearest-seed propagation).
    const ny = new Float32Array(W * H).fill(NaN), nz = new Float32Array(W * H).fill(NaN);
    const pts: THREE.Vector2[] = [];
    for (let k = 0; k < segs.length; k += 4) {
      const ay = segs[k], az = segs[k + 1], by = segs[k + 2], bz = segs[k + 3];
      const steps = Math.max(1, Math.ceil(Math.hypot(by - ay, bz - az) / (res * 0.5)));
      for (let q = 0; q <= steps; q++) {
        const y = ay + ((by - ay) * q) / steps, z = az + ((bz - az) * q) / steps;
        const iy = Math.round((y - this.gy0) / res), iz = Math.round((z - this.gz0) / res);
        const c = iz * W + iy;
        ny[c] = y; nz[c] = z;
        if (q === 0) pts.push(new THREE.Vector2(y, z));
      }
    }
    const pass = (iy: number, iz: number, dy: number, dz: number) => {
      const c = iz * W + iy, o = (iz + dz) * W + (iy + dy);
      if (Number.isNaN(ny[o])) return;
      const y = this.gy0 + iy * res, z = this.gz0 + iz * res;
      const dn = (ny[o] - y) ** 2 + (nz[o] - z) ** 2;
      if (Number.isNaN(ny[c]) || dn < (ny[c] - y) ** 2 + (nz[c] - z) ** 2) { ny[c] = ny[o]; nz[c] = nz[o]; }
    };
    for (let rep = 0; rep < 2; rep++) {
      for (let iz = 1; iz < H - 1; iz++) for (let iy = 1; iy < W - 1; iy++) { pass(iy, iz, -1, 0); pass(iy, iz, 0, -1); pass(iy, iz, -1, -1); pass(iy, iz, 1, -1); }
      for (let iz = H - 2; iz > 0; iz--) for (let iy = W - 2; iy > 0; iy--) { pass(iy, iz, 1, 0); pass(iy, iz, 0, 1); pass(iy, iz, 1, 1); pass(iy, iz, -1, 1); }
    }
    this.dist = new Float32Array(W * H);
    for (let iz = 0; iz < H; iz++) for (let iy = 0; iy < W; iy++) {
      const c = iz * W + iy;
      this.dist[c] = Number.isNaN(ny[c]) ? 1 : Math.hypot(ny[c] - (this.gy0 + iy * res), nz[c] - (this.gz0 + iz * res));
    }
    // Convex outline of the cross-section; its longest edge spans the open mouth.
    this.hull = convexHull(pts);
    let best = -1, bestLen = 0;
    for (let k = 0; k < this.hull.length; k++) {
      const l = this.hull[k].distanceTo(this.hull[(k + 1) % this.hull.length]);
      if (l > bestLen) { bestLen = l; best = k; }
    }
    this.mouthEdge = best;
    const e0 = this.hull[best], e1 = this.hull[(best + 1) % this.hull.length];
    const c = new THREE.Vector2();
    for (const h of this.hull) c.add(h);
    c.divideScalar(this.hull.length);
    const d = e1.clone().sub(e0).normalize();
    this.chordN.set(-d.y, d.x);
    if (this.chordN.dot(e0.clone().sub(c)) < 0) this.chordN.negate();
    this.chordD = this.chordN.dot(e0);
    this.hullMask = new Uint8Array(W * H);
    for (let iz = 0; iz < H; iz++) for (let iy = 0; iy < W; iy++) {
      if (this.inHullExact(this.gy0 + iy * res, this.gz0 + iz * res)) this.hullMask[iz * W + iy] = 1;
    }
    this.buildCavity(e0, e1);
    let cells = 0;
    for (let c = 0; c < W * H; c++) cells += this.cavity[c];
    this.cavityVolume = cells * res * res * 2 * this.halfW;
    this.ok = true;
  }

  /** Distance from (y, z) to the shell's steel, bilinear; large outside the measured area. */
  distAt(y: number, z: number) {
    const fy = (y - this.gy0) / this.res, fz = (z - this.gz0) / this.res;
    const iy = Math.floor(fy), iz = Math.floor(fz);
    if (iy < 0 || iz < 0 || iy >= this.gw - 1 || iz >= this.gh - 1) return 1;
    const W = this.gw, ty = fy - iy, tz = fz - iz, D = this.dist;
    const c = iz * W + iy;
    return (D[c] * (1 - ty) + D[c + 1] * ty) * (1 - tz) + (D[c + W] * (1 - ty) + D[c + W + 1] * ty) * tz;
  }

  /** The cavity: flood inward from just inside the mouth, bounded by steel, the outline and the mouth. */
  private buildCavity(e0: THREE.Vector2, e1: THREE.Vector2) {
    const W = this.gw, H = this.gh, res = this.res;
    const wall = new Uint8Array(W * H);
    for (let c = 0; c < W * H; c++) if (this.dist[c] < res * 0.75) wall[c] = 1;
    const steps = Math.ceil(e0.distanceTo(e1) / (res * 0.3));
    for (let q = 0; q <= steps; q++) {
      const y = e0.x + ((e1.x - e0.x) * q) / steps, z = e0.y + ((e1.y - e0.y) * q) / steps;
      const iy = Math.round((y - this.gy0) / res), iz = Math.round((z - this.gz0) / res);
      for (const [dy, dz] of [[0, 0], [1, 0], [0, 1], [1, 1]]) {
        const c = (iz + dz) * W + iy + dy;
        if (c >= 0 && c < W * H && wall[c] === 0) wall[c] = 2; // mouth: a wall for the flood only
      }
    }
    for (let iz = 0; iz < H; iz++) for (let iy = 0; iy < W; iy++) {
      const c = iz * W + iy;
      if (wall[c] === 0 && !this.hullMask[c]) wall[c] = 3;
    }
    const mid = e0.clone().add(e1).multiplyScalar(0.5);
    let seed = -1;
    for (let k = 1; k < 80 && seed < 0; k++) {
      const q = mid.clone().addScaledVector(this.chordN, -k * res);
      const iy = Math.round((q.x - this.gy0) / res), iz = Math.round((q.y - this.gz0) / res);
      const c = iz * W + iy;
      if (iy > 0 && iz > 0 && iy < W && iz < H && wall[c] === 0 && this.dist[c] > GRAIN_R) seed = c;
    }
    this.cavity = new Uint8Array(W * H);
    if (seed < 0) return;
    const queue = [seed];
    this.cavity[seed] = 1;
    for (let qi = 0; qi < queue.length; qi++) {
      const c = queue[qi], iy = c % W, iz = (c / W) | 0;
      for (const [dy, dz] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        const jy = iy + dy, jz = iz + dz;
        if (jy < 0 || jz < 0 || jy >= W || jz >= H) continue;
        const j = jz * W + jy;
        if (this.cavity[j] || wall[j] === 1 || wall[j] === 3) continue;
        this.cavity[j] = 1;
        if (wall[j] === 0) queue.push(j);
      }
    }
    // Keep only what can see out of the mouth: drops pockets round the hinge ears.
    for (let c = 0; c < W * H; c++) {
      if (!this.cavity[c]) continue;
      let y = this.gy0 + (c % W) * res, z = this.gz0 + ((c / W) | 0) * res;
      for (let k = 0; k < 200; k++) {
        if (y * this.chordN.x + z * this.chordN.y - this.chordD >= 0) break;
        y += this.chordN.x * res; z += this.chordN.y * res;
        const iy = Math.round((y - this.gy0) / res), iz = Math.round((z - this.gz0) / res);
        if (iy < 0 || iz < 0 || iy >= W || iz >= H) break;
        if (wall[iz * W + iy] === 1) { this.cavity[c] = 0; break; }
      }
    }
  }

  /** Inside the convex outline? (raster lookup; exact test below for building it) */
  inHull(y: number, z: number) {
    const iy = Math.round((y - this.gy0) / this.res), iz = Math.round((z - this.gz0) / this.res);
    if (iy < 0 || iz < 0 || iy >= this.gw || iz >= this.gh) return false;
    return this.hullMask[iz * this.gw + iy] === 1;
  }

  private inHullExact(y: number, z: number) {
    const H = this.hull;
    for (let k = 0; k < H.length; k++) {
      const a = H[k], b = H[(k + 1) % H.length];
      if ((b.x - a.x) * (z - a.y) - (b.y - a.y) * (y - a.x) < -1e-9) return false;
    }
    return H.length > 2;
  }

  /** Inside the bucket's cavity (bucket space y, z)? */
  inside(y: number, z: number) {
    const iy = Math.round((y - this.gy0) / this.res), iz = Math.round((z - this.gz0) / this.res);
    if (iy < 0 || iz < 0 || iy >= this.gw || iz >= this.gh) return false;
    return this.cavity[iz * this.gw + iy] === 1;
  }

  beyond(y: number, z: number) { return y * this.chordN.x + z * this.chordN.y - this.chordD; }

  /** Is (y, z), just past the opening, over the cavity (a heap above the rim)? */
  overCavity(y: number, z: number) {
    const b = this.beyond(y, z) + 0.03;
    return this.inside(y - this.chordN.x * b, z - this.chordN.y * b);
  }

  /** Could a grain centre sit here inside the bucket (clear of the steel)? */
  free(x: number, y: number, z: number) {
    return this.inside(y, z) && Math.abs(x - this.cx) < this.halfW - GRAIN_R * 0.9 && this.distAt(y, z) > GRAIN_R * 0.9;
  }

  /** Is (x, y, z) within the bucket's solid envelope (shell + cavity)? */
  inSolid(x: number, y: number, z: number) {
    return Math.abs(x - this.cx) < this.halfW + PLATE && this.inHull(y, z);
  }

  /**
   * Clip the line a + t·b (bucket space) against the bucket's solid envelope:
   * the side plates' slab and the convex outline of the cross-section. Returns [t0, t1] or null.
   */
  clip(a: THREE.Vector3, b: THREE.Vector3, out: [number, number]): boolean {
    let t0 = -1e9, t1 = 1e9;
    const w = this.halfW + PLATE;
    // slab |x - cx| <= w
    if (Math.abs(b.x) < 1e-9) { if (Math.abs(a.x - this.cx) > w) return false; } else {
      let ta = (this.cx - w - a.x) / b.x, tb = (this.cx + w - a.x) / b.x;
      if (ta > tb) { const t = ta; ta = tb; tb = t; }
      t0 = Math.max(t0, ta); t1 = Math.min(t1, tb);
    }
    const H = this.hull;
    for (let k = 0; k < H.length; k++) {
      const p = H[k], q = H[(k + 1) % H.length];
      // inside: (q-p) × (pt - p) >= 0, pt = (a.y + t b.y, a.z + t b.z)
      const ex = q.x - p.x, ez = q.y - p.y;
      const c0 = ex * (a.z - p.y) - ez * (a.y - p.x);
      const c1 = ex * b.z - ez * b.y;
      if (Math.abs(c1) < 1e-12) { if (c0 < 0) return false; continue; }
      const t = -c0 / c1;
      if (c1 > 0) t0 = Math.max(t0, t); else t1 = Math.min(t1, t);
    }
    if (t0 >= t1) return false;
    out[0] = t0; out[1] = t1;
    return true;
  }

  /**
   * Move a bucket-space point that is inside the shell's envelope (but not in the free cavity)
   * to just outside the shell: out through the nearest side plate or outline edge (not the mouth).
   */
  pushClear(p: THREE.Vector3) {
    const R = GRAIN_R * 1.15;
    const ax = Math.abs(p.x - this.cx), sgn = Math.sign(p.x - this.cx) || 1;
    const sideOut = this.halfW + PLATE - ax; // distance out through the side plate
    const d = this.pushOut(p.y, p.z, this.tmp2);
    if (sideOut < d) p.x = this.cx + sgn * (this.halfW + PLATE + R);
    else { p.y += this.tmp2.x * (d + R); p.z += this.tmp2.y * (d + R); }
  }
  private tmp2 = new THREE.Vector2();

  /** Push (y, z), inside the outline but outside the cavity and clear of steel, out through the nearest non-mouth edge. */
  pushOut(y: number, z: number, out: THREE.Vector2): number {
    const H = this.hull;
    let best = Infinity;
    for (let k = 0; k < H.length; k++) {
      if (k === this.mouthEdge) continue;
      const p = H[k], q = H[(k + 1) % H.length];
      const ex = q.x - p.x, ez = q.y - p.y, l = Math.hypot(ex, ez);
      if (l < 1e-6) continue;
      const nx = ez / l, nz = -ex / l; // outward for a CCW outline
      const d = -((y - p.x) * nx + (z - p.y) * nz); // depth inside this edge
      if (d < best) { best = d; out.set(nx, nz); }
    }
    return best;
  }
}

/** One machine's bucket, as the grains see it: its measured shape and its motion over the step. */
export class Bucket {
  readonly shape: BucketShape;
  /** Volume in the bucket (m³), from the last step. */
  load = 0;
  /** Loose earth moving with the bucket or blade (shoved ahead of it), m³, from the last step. */
  dragged = 0;
  /** Index + 1 of this bucket in the sim (grains in it carry this in inB). */
  readonly id: number;
  // pose at the start and end of the step, and per substep
  m0 = new THREE.Matrix4(); m1 = new THREE.Matrix4();
  pos0 = new THREE.Vector3(); pos1 = new THREE.Vector3();
  q0 = new THREE.Quaternion(); q1 = new THREE.Quaternion();
  mk = new THREE.Matrix4(); mkPrev = new THREE.Matrix4(); inv = new THREE.Matrix4();
  /** GPU: the pose at the step the grain positions in hand come from (they arrive a few steps late). */
  ms = new THREE.Matrix4();
  /** The pose now (inverse) and bounding-sphere centre: for grains made since the read-back's step. */
  invNow = new THREE.Matrix4(); centreNow = new THREE.Vector3();
  /** GPU: how the bucket has moved since then (now · ms⁻¹), to draw the grains in it where it is now. */
  catchUp = new THREE.Matrix4();
  /** World-space bounding sphere this substep (centre, radius) for a cheap reject. */
  centre = new THREE.Vector3(); radius = 0;
  /** Per terrain vertex: the bucket's span over it last step (world y, lo/hi at 2i, 2i+1). */
  carved = new Map<number, number>();
  /**
   * Where the last committed excavate() cut nothing (pose and ground edit count; restVer < 0: none):
   * while neither changes, another one would cut nothing too, so it is skipped.
   */
  restPose = new Float64Array(16);
  restVer = -1;
  // snapshot for underSteel() / touches()
  steelInv = new THREE.Matrix4(); steelB = new THREE.Vector3(); steelA = new THREE.Vector3(); steelOk = false;

  constructor(readonly obj: THREE.Object3D, id: number, private sim: GranularSim, open = false) {
    this.id = id;
    this.shape = new BucketShape(obj, open);
    obj.updateWorldMatrix(true, false);
    this.m0.copy(obj.matrixWorld); this.m0.decompose(this.pos0, this.q0, new THREE.Vector3());
    this.m1.copy(this.m0); this.pos1.copy(this.pos0); this.q1.copy(this.q0);
    const S = this.shape;
    if (S.ok) {
      const c = new THREE.Vector3(S.cx, (S.y0 + S.y1) / 2, (S.z0 + S.z1) / 2);
      this.localCentre.copy(c);
      this.radius = Math.hypot(S.halfW + PLATE, (S.y1 - S.y0) / 2, (S.z1 - S.z0) / 2) + 0.5;
    }
  }
  localCentre = new THREE.Vector3();

  get ok() { return this.shape.ok; }
  /** Struck volume of the cavity (m³). */
  get volume() { return this.shape.cavityVolume; }
  /** Direction the open face points, in the bucket's frame. */
  openingLocal(out: THREE.Vector3) { return out.set(0, this.shape.chordN.x, this.shape.chordN.y); }

  /** Earth the bucket's steel now overlaps leaves the ground (see GranularSim.excavate). */
  excavate(commit = true) { return this.sim.excavate(this, commit); }
  /** Does the bucket's steel envelope reach into a vertical cylinder at (x, z) between heights y0 and y1? */
  touches(x: number, z: number, r: number, y0: number, y1: number) { return this.sim.bucketTouches(this, x, z, r, y0, y1); }
  /** The bucket's outer envelope as hull points in its local frame (x, y, z triples), for a collider. */
  hullPoints(): Float32Array | null {
    const S = this.shape;
    if (!S.ok || S.hull.length < 3) return null;
    const w = S.halfW + PLATE, out: number[] = [];
    for (const x of [S.cx - w, S.cx + w]) for (const h of S.hull) out.push(x, h.x, h.y);
    return new Float32Array(out);
  }
  /** Bucket pivot in world space. */
  pos(out: THREE.Vector3) { return this.obj.getWorldPosition(out); }
  /** Debug/tests: a settled load of `volume` m³ in the bucket (taken from nowhere). */
  prefill(volume: number) { this.sim.prefill(this, volume); }

  /** Snapshot the pose for steel tests. */
  steelFrame() {
    this.steelOk = this.shape.ok;
    if (!this.steelOk) return;
    this.obj.updateWorldMatrix(true, false);
    this.steelInv.copy(this.obj.matrixWorld).invert();
    const o = this.steelA.set(0, 0, 0).applyMatrix4(this.steelInv);
    this.steelB.set(0, 1, 0).applyMatrix4(this.steelInv).sub(o);
  }
}

/**
 * The load space of a tipping body (a dump truck's), in its object's local frame: x across,
 * z along (the front wall towards +z, the open tail towards −z), y up from the hinge.
 */
export interface BedSpec {
  halfW: number; // inside half width
  zTail: number; // the tail lip
  zRamp: number; // the floor rises from here to the lip
  zFront: number; // inside face of the front wall
  floorY: number; // floor surface
  lipY: number; // top of the tail lip
  bottomY: number; // underside of the floor
  wallTop: number; // top of the side walls
  frontTop: number; // top of the front wall
  wall: number; // wall thickness
}

const BED_CELL = 0.2;
/** Loose earth's angle of repose (tangent), and the share of an over-steep step that slides per pass. */
const REPOSE = Math.tan(34 * Math.PI / 180), SLIDE = 0.22;
/** Earth waiting at an edge to pour out as grains, at most (m³ per outlet). */
const POUR_CAP = 0.25;
/** How far under a bed's floor spilt earth is still lifted onto it (m): a bucket's reach through it. */
const UNDER_FLOOR = 0.7;

/**
 * Earth carried in a tipping body. Grains that come to rest in it merge into a heap (depth per
 * cell over the floor), which costs nothing to simulate however much is loaded. The heap keeps
 * to its angle of repose in whatever direction gravity now points in the body's frame: tip the
 * body and it slides towards the tail, and what rises over the lip (or over a side wall) pours
 * out as grains again. Grains falling in land on the heap's surface.
 */
export class Bed {
  readonly nx: number; readonly nz: number;
  readonly cx: number; readonly cz: number; // cell size across / along
  /** Earth depth over the floor per cell (m), index iz * nx + ix; iz = 0 at the tail. */
  readonly h: Float32Array;
  private dh: Float32Array;
  /** Earth on its way out at each outlet: tail per column, then left wall, right wall per row (m³). */
  readonly pour: Float32Array;
  /** Earth that has poured out of the bed (m³). */
  poured = 0;
  readonly mesh: THREE.Mesh;
  private geo: THREE.BufferGeometry;
  private dirty = true;
  m0 = new THREE.Matrix4(); m1 = new THREE.Matrix4(); mk = new THREE.Matrix4(); mkPrev = new THREE.Matrix4(); inv = new THREE.Matrix4();
  /** GPU: the pose at the step the grain positions in hand come from (see Bucket.ms). */
  ms = new THREE.Matrix4();
  pos0 = new THREE.Vector3(); pos1 = new THREE.Vector3(); q0 = new THREE.Quaternion(); q1 = new THREE.Quaternion();
  centre = new THREE.Vector3(); readonly radius: number; readonly localCentre: THREE.Vector3;

  constructor(readonly obj: THREE.Object3D, readonly spec: BedSpec) {
    const s = spec;
    this.nx = Math.max(2, Math.round((2 * s.halfW) / BED_CELL));
    this.nz = Math.max(2, Math.round((s.zFront - s.zTail) / BED_CELL));
    this.cx = (2 * s.halfW) / this.nx; this.cz = (s.zFront - s.zTail) / this.nz;
    this.h = new Float32Array(this.nx * this.nz);
    this.dh = new Float32Array(this.nx * this.nz);
    this.pour = new Float32Array(this.nx + 2 * this.nz);
    this.localCentre = new THREE.Vector3(0, (s.bottomY + s.wallTop) / 2, (s.zTail + s.zFront) / 2);
    this.radius = Math.hypot(s.halfW + s.wall, (s.wallTop - s.bottomY) / 2 + 2, (s.zFront - s.zTail) / 2) + 0.3;
    obj.updateWorldMatrix(true, false);
    this.m0.copy(obj.matrixWorld); this.m0.decompose(this.pos0, this.q0, new THREE.Vector3());
    this.m1.copy(this.m0); this.pos1.copy(this.pos0); this.q1.copy(this.q0);

    // The heap's surface: a grid of vertices over the cell corners, tinted like the grains.
    const W = this.nx + 1, H = this.nz + 1;
    const pos = new Float32Array(W * H * 3), col = new Float32Array(W * H * 3), idx: number[] = [];
    const r = rng(53);
    for (let k = 0; k < W * H; k++) {
      const c = TINTS[Math.floor(r() * TINTS.length)].clone().lerp(TINTS[Math.floor(r() * TINTS.length)], 0.5);
      col[k * 3] = c.r; col[k * 3 + 1] = c.g; col[k * 3 + 2] = c.b;
    }
    for (let iz = 0; iz < this.nz; iz++) for (let ix = 0; ix < this.nx; ix++) {
      const a = iz * W + ix, b = a + 1, c = a + W, d = c + 1;
      idx.push(a, c, b, b, c, d);
    }
    this.geo = new THREE.BufferGeometry();
    this.geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    this.geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
    this.geo.setIndex(idx);
    this.mesh = new THREE.Mesh(this.geo, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1, flatShading: true }));
    this.mesh.castShadow = true; this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
    this.mesh.visible = false;
    obj.add(this.mesh);
  }

  /** Floor height at z (the tail ramp rises to the lip). */
  floorAt(z: number) {
    const s = this.spec;
    if (z >= s.zRamp) return s.floorY;
    return s.floorY + ((s.lipY - s.floorY) * (s.zRamp - Math.max(z, s.zTail))) / (s.zRamp - s.zTail);
  }
  /** Earth depth at a local point (bilinear over cell centres). */
  depthAt(x: number, z: number) {
    const s = this.spec;
    const fx = THREE.MathUtils.clamp((x + s.halfW) / this.cx - 0.5, 0, this.nx - 1);
    const fz = THREE.MathUtils.clamp((z - s.zTail) / this.cz - 0.5, 0, this.nz - 1);
    const x0 = Math.min(this.nx - 2, Math.floor(fx)), z0 = Math.min(this.nz - 2, Math.floor(fz));
    const tx = fx - x0, tz = fz - z0, H = this.h, n = this.nx;
    return (H[z0 * n + x0] * (1 - tx) + H[z0 * n + x0 + 1] * tx) * (1 - tz) + (H[(z0 + 1) * n + x0] * (1 - tx) + H[(z0 + 1) * n + x0 + 1] * tx) * tz;
  }
  /** Earth in the bed, including what is about to pour out (m³). */
  get volume() {
    let v = 0;
    for (let k = 0; k < this.h.length; k++) v += this.h[k];
    v *= this.cx * this.cz;
    for (let k = 0; k < this.pour.length; k++) v += this.pour[k];
    return v;
  }
  /** Centre of the heap's mass in the bed's frame (null when empty). */
  massCentre(out: THREE.Vector3): THREE.Vector3 | null {
    const s = this.spec;
    let m = 0, x = 0, y = 0, z = 0;
    for (let iz = 0; iz < this.nz; iz++) for (let ix = 0; ix < this.nx; ix++) {
      const d = this.h[iz * this.nx + ix];
      if (d <= 0) continue;
      const cz = s.zTail + (iz + 0.5) * this.cz;
      m += d; x += d * (-s.halfW + (ix + 0.5) * this.cx); y += d * (this.floorAt(cz) + d / 2); z += d * cz;
    }
    if (m < 1e-6) return null;
    return out.set(x / m, y / m, z / m);
  }
  /** Add earth at a local point (a grain coming to rest). */
  deposit(x: number, z: number, vol: number) {
    const s = this.spec;
    const ix = THREE.MathUtils.clamp(Math.floor((x + s.halfW) / this.cx), 0, this.nx - 1);
    const iz = THREE.MathUtils.clamp(Math.floor((z - s.zTail) / this.cz), 0, this.nz - 1);
    this.h[iz * this.nx + ix] += vol / (this.cx * this.cz);
    this.dirty = true;
  }
  /** Debug/tests: spread `vol` m³ evenly over the floor (taken from nowhere). */
  fill(vol: number) {
    const d = vol / (this.cx * this.cz * this.h.length);
    for (let k = 0; k < this.h.length; k++) this.h[k] += d;
    this.dirty = true;
  }

  /**
   * Let the heap slide to its angle of repose with gravity as it now points in the bed's frame;
   * earth above the tail lip or a side wall moves to that outlet's pour.
   */
  relax(passes = 2) {
    const s = this.spec, nx = this.nx, nz = this.nz, H = this.h, D = this.dh, area = this.cx * this.cz;
    const up = this.t.set(0, 1, 0).applyQuaternion(this.qi.copy(this.q1).invert());
    const c = Math.max(0.25, up.y);
    // Height along gravity of a point (x, y, z) in the bed frame.
    const e = (x: number, y: number, z: number) => up.x * x + up.y * y + up.z * z;
    // Horizontal (across gravity) length of a step (dx, dy, dz) in the bed frame.
    const across = (dx: number, dy: number, dz: number) => { const a = up.x * dx + up.y * dy + up.z * dz; return Math.sqrt(Math.max(1e-6, dx * dx + dy * dy + dz * dz - a * a)); };
    const xs = (ix: number) => -s.halfW + (ix + 0.5) * this.cx, zs = (iz: number) => s.zTail + (iz + 0.5) * this.cz;
    let moved = false;
    for (let pass = 0; pass < passes; pass++) {
      D.fill(0);
      const flow = (a: number, xa: number, za: number, b: number, xb: number, zb: number) => {
        const ya = this.floorAt(za) + H[a], yb = this.floorAt(zb) + H[b];
        let E = e(xa, ya, za) - e(xb, yb, zb);
        const sgn = E > 0 ? 1 : -1;
        E = Math.abs(E) - REPOSE * across(xb - xa, yb - ya, zb - za);
        if (E <= 0) return;
        const from = sgn > 0 ? a : b, to = sgn > 0 ? b : a;
        const d = Math.min(H[from] * 0.25, (SLIDE * E) / (2 * c));
        if (d <= 1e-6) return;
        D[from] -= d; D[to] += d;
      };
      for (let iz = 0; iz < nz; iz++) for (let ix = 0; ix < nx; ix++) {
        const a = iz * nx + ix;
        if (ix + 1 < nx) flow(a, xs(ix), zs(iz), a + 1, xs(ix + 1), zs(iz));
        if (iz + 1 < nz) flow(a, xs(ix), zs(iz), a + nx, xs(ix), zs(iz + 1));
      }
      // Outlets: over the tail lip, and over the side walls.
      const out = (a: number, xa: number, za: number, xl: number, yl: number, zl: number, k: number) => {
        const ya = this.floorAt(za) + H[a];
        const E = e(xa, ya, za) - e(xl, yl, zl) - REPOSE * 0.5 * across(xl - xa, yl - ya, zl - za);
        if (E <= 0) return;
        const room = POUR_CAP - this.pour[k];
        const d = Math.min(H[a] * 0.25 + D[a] * 0.25, (SLIDE * E) / c, room / area);
        if (d <= 1e-6) return;
        D[a] -= d; this.pour[k] += d * area;
      };
      for (let ix = 0; ix < nx; ix++) out(ix, xs(ix), zs(0), xs(ix), s.lipY, s.zTail, ix);
      for (let iz = 0; iz < nz; iz++) {
        out(iz * nx, xs(0), zs(iz), -s.halfW - s.wall, s.wallTop, zs(iz), nx + iz);
        out(iz * nx + nx - 1, xs(nx - 1), zs(iz), s.halfW + s.wall, s.wallTop, zs(iz), nx + nz + iz);
      }
      for (let k = 0; k < H.length; k++) {
        if (D[k] === 0) continue;
        H[k] = Math.max(0, H[k] + D[k]);
        moved = true;
      }
    }
    if (moved) this.dirty = true;
  }
  private t = new THREE.Vector3(); private qi = new THREE.Quaternion();

  /** Local point and outward direction of outlet k (for pouring grains). */
  outlet(k: number, r: number, pos: THREE.Vector3, dir: THREE.Vector3) {
    const s = this.spec, nx = this.nx, nz = this.nz;
    if (k < nx) {
      pos.set(-s.halfW + (k + r) * this.cx, s.lipY + 0.1, s.zTail - 0.12);
      dir.set(0, 0, -1);
    } else {
      const left = k < nx + nz, iz = (k - nx) % nz;
      pos.set((left ? -1 : 1) * (s.halfW + s.wall + 0.12), s.wallTop + 0.1, s.zTail + (iz + r) * this.cz);
      dir.set(left ? -1 : 1, 0, 0);
    }
  }

  /** Rebuild the heap's surface mesh if it changed. */
  sync() {
    if (!this.dirty) return;
    this.dirty = false;
    const s = this.spec, nx = this.nx, nz = this.nz, W = nx + 1;
    const pos = this.geo.attributes.position as THREE.BufferAttribute;
    let any = false;
    for (let vz = 0; vz <= nz; vz++) for (let vx = 0; vx <= nx; vx++) {
      let sum = 0, cnt = 0, mx = 0;
      for (const [ix, iz] of [[vx - 1, vz - 1], [vx, vz - 1], [vx - 1, vz], [vx, vz]]) {
        if (ix < 0 || iz < 0 || ix >= nx || iz >= nz) continue;
        const d = this.h[iz * nx + ix]; sum += d; cnt++; mx = Math.max(mx, d);
      }
      const z = s.zTail + vz * this.cz, x = -s.halfW + vx * this.cx;
      const d = sum / Math.max(1, cnt);
      // Lumps: a little noise on the surface where there is earth to show it.
      const lump = mx > 0.06 ? (Math.sin(x * 7.3 + z * 3.1) * Math.cos(z * 5.7 - x * 2.3)) * 0.03 : 0;
      const y = mx > 0.015 ? this.floorAt(z) + d + lump : this.floorAt(z) - 0.06;
      if (mx > 0.015) any = true;
      pos.setXYZ(vz * W + vx, x, y, z);
    }
    pos.needsUpdate = true;
    this.geo.computeVertexNormals();
    this.mesh.visible = any;
  }
}

/** settle()'s bucket grid: cell size (m) and cells a side (the 512 m map, and the margin past it). */
const BG = 8, BGN = 70;

/**
 * Whether a bucket's matrix is within REST_TOL of the stored one: machines that are awake jitter by
 * hundredths of a millimetre at rest. 0.5 mm is far below what excavate() cuts (it skips columns
 * shallower than 2-4 mm), and the drift is measured from the stored pose, so it never adds up.
 */
const REST_TOL = 5e-4, REST_TOL_ROT = 2e-4;
function samePose(e: ArrayLike<number>, r: Float64Array) {
  for (let k = 0; k < 12; k++) if (Math.abs(e[k] - r[k]) > REST_TOL_ROT) return false;
  for (let k = 12; k < 15; k++) if (Math.abs(e[k] - r[k]) > REST_TOL) return false;
  return true;
}

export class GranularSim {
  readonly mesh: THREE.InstancedMesh;
  private n = 0;
  private x = new Float32Array(MAX * 3);
  private p = new Float32Array(MAX * 3);
  private v = new Float32Array(MAX * 3);
  private still = new Float32Array(MAX);
  private sp0 = new Float32Array(MAX); // speed before this substep's solve
  private scores = new Float32Array(MAX);
  private age = new Float32Array(MAX);
  private inB = new Uint8Array(MAX); // id of the bucket the grain is in (cavity or heaped over it), 0 for none
  private shield = new Uint8Array(MAX); // 1: inside a bucket's envelope, so the ground surface (maybe over a buried bucket) does not apply
  private rot = new Float32Array(MAX * 4);
  private size = new Float32Array(MAX);
  private tint = new Uint8Array(MAX);
  private shownTint = new Uint8Array(MAX).fill(255);
  private r = rng(29);

  // Spatial hash (rebuilt each substep): linked lists per bucket, with each grain's cell.
  private head = new Int32Array(HASH);
  private next = new Int32Array(MAX);
  private cell = new Int32Array(MAX * 3);
  // Grain pairs near enough to touch this substep.
  private pairA = new Int32Array(MAX_PAIRS);
  private pairB = new Int32Array(MAX_PAIRS);
  private nPairs = 0;
  // Per bucket / bed: the grains near it this substep.
  private near: Int32Array[] = [];
  private nNear: number[] = [];

  private buckets: Bucket[] = [];
  private beds: Bed[] = [];
  private qk = new THREE.Quaternion(); private pk = new THREE.Vector3(); private one = new THREE.Vector3(1, 1, 1);
  private t1 = new THREE.Vector3(); private t2 = new THREE.Vector3(); private t3 = new THREE.Vector3(); private t4 = new THREE.Vector3(); private t5 = new THREE.Vector3();
  private v2 = new THREE.Vector2();
  private span: [number, number] = [0, 0];
  private steelSpan: [number, number] = [0, 0];

  /** Earth taken from the ground but not yet a whole grain (m³). */
  private carry = 0;
  /** Native ground the buckets have dug out (m³; re-handled loose soil not counted). */
  excavated = 0;
  /**
   * Told of the native soil each bucket's cut takes out of the ground: its volume (m³), where
   * (the cut's middle, by volume) and about how widely it spreads (m). For stones in the soil.
   */
  onNativeCut: ((x: number, y: number, z: number, vol: number, spread: number) => void) | null = null;

  /**
   * The solver when it runs apart from the game's thread (worker threads, sim/grainsWorker.ts, or
   * the GPU, gpu/grainsGpu.ts); null runs the solver below on the game's own thread.
   */
  private gpu: GrainBackend | null = null;
  private solver: GrainSolver = 'main';
  /** Edits to the grain list not yet sent to the GPU (OP floats each), and those sent but not yet seen in a read-back. */
  private ops: number[] = [];
  private sent: { seq: number; ops: Float32Array }[] = [];
  private shapesDirty = true;
  private stepData = new Float32Array(1 << 14);
  /** Did the last step bring fresh positions from the GPU (so resting grains can be judged)? */
  private fresh = true;

  /** The WebGPU device, if the browser has one (kept while the CPU solves, for switching back). */
  private device: GPUDevice | null;
  /** GPU: time of the steps not taken because the GPU was busy, carried into the next one. */
  private owed = 0;
  /** GPU: each bucket's and bed's pose (end of step) by step number, for the read-backs. */
  private poses: { seq: number; m: Float32Array; clock: number }[] = [];
  /** GPU / threads: time since the step the positions in hand come from (s), and that in steps. */
  private lagT = 0;
  get lag() { return Math.round(this.lagT / this.stepDt); }
  /** Simulated time so far (s): each sent step's poses are stamped with it. */
  private clock = 0;

  constructor(scene: THREE.Scene, private terrain: Terrain, private clods: Clods, device: GPUDevice | null = null, solver: GrainSolver = 'cpu') {
    this.device = device;
    this.start(this.pick(solver));
    this.limit = this.startLimit;
    this.mesh = new THREE.InstancedMesh(rockGeometry(41, 1, 0),
      new THREE.MeshStandardMaterial({ color: '#ffffff', roughness: 1, flatShading: true }), MAX);
    this.mesh.count = 0;
    this.mesh.castShadow = true; this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
    this.mesh.setColorAt(0, TINTS[0]);
    scene.add(this.mesh);
  }

  get count() { return this.n; }
  /** Where the grains are solved. */
  get backend(): GrainSolver { return this.solver; }
  /** Can the solver run on the GPU (WebGPU)? */
  get gpuAvailable() { return !!this.device; }
  /** Can it run on worker threads, and on how many? */
  get threadsAvailable() { return workersAvailable() ? grainThreads() : 0; }
  /** Threads the last step was shared among (worker threads only). */
  get threadsUsed() { return this.gpu instanceof WorkerGrains ? this.gpu.threadsUsed : 0; }
  /** Worker threads' timing of their last step (ms), for tests and the profiler. */
  get threadStats() { return this.gpu instanceof WorkerGrains ? this.gpu.stats : null; }
  /** The worker threads' slab kernel ('js', 'rust', 'check'; see sim/grainsWorker.ts), or '' off the worker threads. */
  get core() { return this.gpu instanceof WorkerGrains ? this.gpu.core : ''; }
  /** ?core=check: the kernels' comparison so far. */
  get coreCheck() { return this.gpu instanceof WorkerGrains && this.gpu.coreAsked === 'check' ? this.gpu.checkResult : null; }
  /** Grain budget of the solver in use. */
  get capacity() {
    if (this.solver === 'gpu') return MAX;
    if (this.solver === 'cpu' && this.gpu instanceof WorkerGrains) return Math.min(MAX, Math.max(CPU_LIMIT, PER_THREAD * this.gpu.threads));
    return CPU_LIMIT;
  }
  /** Most grains in play at once (at most the budget; tests on a software GPU lower it). */
  limit = MAX;
  /** The limit a solver starts with: on threads a modest one, fitted to their speed as they run. */
  private get startLimit() { return this.gpu instanceof WorkerGrains ? Math.min(this.capacity, 6000) : this.capacity; }
  /** On threads, fit limit to how fast they run (tests that set limit themselves turn this off). */
  autoLimit = true;
  /** Threads: time a grain takes them per substep (ms, smoothed). */
  private grainCost = 0;
  private tuned = 0;

  /**
   * Threads: from their timing of the step just read back, the cost of a grain per substep; every
   * quarter second, the most grains they can solve in THREAD_BUDGET of a step. The limit comes down
   * to it at once (the longest-resting grains merge into the ground), and goes up slowly.
   */
  private fitLimit() {
    if (!this.autoLimit || !(this.gpu instanceof WorkerGrains)) return;
    const st = this.gpu.stats;
    if (!st.n || st.n < 500 || !st.sub) return;
    const c = st.total / (st.n * st.sub);
    this.grainCost = this.grainCost ? this.grainCost + (c - this.grainCost) * 0.08 : c;
    if (++this.tuned % 15) return;
    const fits = (THREAD_BUDGET * this.stepDt * 1000) / (this.grainCost * SUBSTEPS);
    const want = Math.max(Math.min(THREAD_FLOOR, this.capacity), Math.min(this.capacity, fits));
    this.limit = Math.round(want < this.limit ? want : Math.min(want, this.limit * 1.05 + 50));
    if (this.n > this.limit + 200) { this.bakeOldest(this.n - this.limit); this.buildGrid(); }
  }

  private solverParams() {
    return {
      max: MAX, R: GRAIN_R, cellS: CELL_S, gy: GY, muS: MU_S, muK: MU_K, muG: MU_GROUND, omega: GPU_OMEGA,
      vMax: V_MAX, vFresh: V_FRESH, dvMax: DV_MAX, damp: 0.998, plate: PLATE, underFloor: UNDER_FLOOR, iters: ITERS,
    };
  }
  /** The solver asked for if this browser has it, else the next best. */
  private pick(want: GrainSolver): GrainSolver {
    if (want === 'gpu' && this.device) return 'gpu';
    if (want !== 'main' && workersAvailable()) return 'cpu';
    if (want !== 'main' && this.device) return 'gpu';
    return 'main';
  }
  private start(s: GrainSolver) {
    this.solver = s;
    if (s === 'gpu') this.gpu = new GpuGrains(this.device!, this.terrain, this.solverParams());
    else if (s === 'cpu') this.gpu = new WorkerGrains(this.terrain, this.solverParams());
    else this.gpu = null;
  }

  /**
   * Solve on worker threads, the GPU or the game's thread from now on, carrying on from the grains as
   * they are. Going to a solver that takes fewer grains, the longest-resting ones outside the
   * buckets merge into the ground.
   */
  setBackend(want: GrainSolver) {
    const to = this.pick(want);
    if (to === this.solver) return;
    if (this.gpu) {
      const snap = this.gpu.takeSnapshot();
      if (snap) this.applySnapshot(snap);
      this.gpu.destroy();
      this.gpu = null;
      this.ops.length = 0; this.sent.length = 0; this.poses.length = 0; this.owed = 0; this.lagT = 0;
      this.fresh = true;
      for (const bk of this.buckets) bk.catchUp.identity();
    }
    this.start(to);
    this.limit = this.startLimit;
    if (this.n > this.limit) { this.bakeOldest(this.n - this.limit); this.buildGrid(); }
    if (this.gpu) {
      this.shapesDirty = true;
      // Every grain goes over as it is.
      const { x, v } = this;
      for (let i = 0; i < this.n; i++) {
        const I = i * 3;
        this.ops.push(OP_ADD, i, 0, 0, x[I], x[I + 1], x[I + 2], 0, v[I], v[I + 1], v[I + 2], 0);
      }
      this.lagT = 0;
    }
  }
  /** Tests: wait until the GPU has caught up and its read-backs are in. */
  async gpuIdle() { if (this.gpu) await this.gpu.idle(); }
  /** Grain positions and velocities (xyz per grain, the first `count` live): read only, for effects. */
  get positions(): Readonly<Float32Array> { return this.x; }
  get velocities(): Readonly<Float32Array> { return this.v; }
  /** All earth currently in grains, plus the part-grain carry (for conservation checks). */
  get volume() { return this.n * GRAIN_VOL + this.carry + this.beds.reduce((v, b) => v + b.volume, 0); }

  /** Register a machine's bucket (the object whose children are its steel). */
  attachBucket(obj: THREE.Object3D, opts: { open?: boolean } = {}): Bucket {
    const b = new Bucket(obj, this.buckets.length + 1, this, !!opts.open);
    this.buckets.push(b);
    this.shapesDirty = true;
    return b;
  }

  /**
   * A clod of earth (GRAIN_VOL of it, which the caller has already taken from the ground) set
   * loose at (x, y, z) moving with (vx, vy, vz): earth tumbling off a dozer's heap. Returns false,
   * adding nothing, when the grains are near their budget (diggers need them more).
   */
  spill(x: number, y: number, z: number, vx: number, vy: number, vz: number): boolean {
    if (this.n >= this.limit - 400) return false;
    this.add(x, y, z, vx, vy, vz);
    return true;
  }

  /** Register a tipping body's load space (see Bed). */
  attachBed(obj: THREE.Object3D, spec: BedSpec): Bed {
    const b = new Bed(obj, spec);
    this.beds.push(b);
    return b;
  }

  private add(x: number, y: number, z: number, vx: number, vy: number, vz: number): number {
    const i = this.n++;
    const I = i * 3;
    this.x[I] = x; this.x[I + 1] = y; this.x[I + 2] = z;
    this.p[I] = x; this.p[I + 1] = y; this.p[I + 2] = z;
    this.v[I] = vx; this.v[I + 1] = vy; this.v[I + 2] = vz;
    this.still[i] = 0; this.age[i] = 0; this.inB[i] = 0; this.shield[i] = 0;
    const q = this.t1.set(this.r() * 2 - 1, this.r() * 2 - 1, this.r() * 2 - 1);
    const qq = new THREE.Quaternion().setFromAxisAngle(q.normalize(), this.r() * 6.28);
    this.rot[i * 4] = qq.x; this.rot[i * 4 + 1] = qq.y; this.rot[i * 4 + 2] = qq.z; this.rot[i * 4 + 3] = qq.w;
    this.size[i] = GRAIN_R * (1.2 + this.r() * 0.5);
    this.tint[i] = Math.floor(this.r() * TINTS.length);
    if (this.gpu) this.ops.push(OP_ADD, i, 0, 0, x, y, z, 0, vx, vy, vz, 0);
    return i;
  }

  /**
   * The bucket displaces the ground. Every terrain column that the bucket's solid envelope
   * overlaps loses the earth the steel now occupies. Earth inside the cavity was cut: it
   * becomes grains where it was, in the bucket. Earth where the shell itself now is was
   * pushed (by the back, bottom or sides): it becomes grains just outside the shell.
   * When a bucket is buried, the earth over it rests on it: only what it newly sweeps is cut.
   *
   * With `commit` false nothing changes: it only measures how much would be cut and pushed,
   * so the machine can decide whether it can do it; `pushed` is then weighted by how firm the
   * earth is (loose fill counts a tenth). Call after the bucket has moved.
   */
  excavate(bk: Bucket, commit = true): { cut: number; pushed: number; native: number } {
    const res = { cut: 0, pushed: 0, native: 0 };
    const S = bk.shape, B = bk.obj, T = this.terrain;
    if (!S.ok) return res;
    B.updateWorldMatrix(true, false);
    const M = B.matrixWorld;
    const inv = bk.inv.copy(M).invert();
    let wx0 = Infinity, wx1 = -Infinity, wz0 = Infinity, wz1 = -Infinity, wy0 = Infinity;
    const w = S.halfW + PLATE;
    for (const cx of [S.cx - w, S.cx + w]) for (const y of [S.y0, S.y1]) for (const z of [S.z0, S.z1]) {
      const c = this.t1.set(cx, y, z).applyMatrix4(M);
      wx0 = Math.min(wx0, c.x); wx1 = Math.max(wx1, c.x); wz0 = Math.min(wz0, c.z); wz1 = Math.max(wz1, c.z);
      wy0 = Math.min(wy0, c.y);
    }
    if (!T.inBounds(wx0, wz0, 2) || !T.inBounds(wx1, wz1, 2)) return res;
    if (wy0 > T.heightAt((wx0 + wx1) / 2, (wz0 + wz1) / 2) + 2) { if (commit) { bk.carved.clear(); bk.restVer = -1; } return res; }
    // A bucket at rest on ground that has not changed under it: the last pass found nothing to cut,
    // and with the same inputs (to within half a millimetre, see samePose) this one would find the same.
    const ver = T.groundVersion(wx0, wz0, wx1, wz1);
    if (bk.restVer === ver && samePose(M.elements, bk.restPose)) return res;
    const cellA = T.cellArea;
    const ix0 = Math.ceil(T.toGrid(wx0)), ix1 = Math.floor(T.toGrid(wx1));
    const iz0 = Math.ceil(T.toGrid(wz0)), iz1 = Math.floor(T.toGrid(wz1));
    // Local image of a vertical world line: a + t·b, t = world y.
    const b = this.t2.set(0, 1, 0).applyMatrix4(inv).sub(this.t3.set(0, 0, 0).applyMatrix4(inv));
    const a = new THREE.Vector3();
    const lp = new THREE.Vector3();
    if (commit) this.buildGrid(); // fresh lists for the overlap checks (grains were removed since the last substep)
    const carved = new Map<number, number>();
    const half = T.cellSize * 0.5;
    let full = false, active = false;
    let nx = 0, ny = 0, nz = 0;
    for (let iz = iz0; iz <= iz1; iz++) {
      for (let ix = ix0; ix <= ix1; ix++) {
        const wx = T.gridX(ix), wz = T.gridX(iz);
        a.set(wx, 0, wz).applyMatrix4(inv);
        if (!S.clip(a, b, this.span)) continue;
        const i = T.index(ix, iz);
        const h = T.height(i);
        const lo = this.span[0], hi = this.span[1];
        carved.set(i * 2, lo); carved.set(i * 2 + 1, hi);
        const floor = Math.max(lo, T.rock[i]);
        if (h <= floor + 0.004) continue;
        let depth: number, s0: number, s1: number;
        if (h <= hi + 0.02) { depth = h - floor; s0 = floor; s1 = h; } else {
          const p0 = bk.carved.get(i * 2), p1 = bk.carved.get(i * 2 + 1);
          depth = hi - floor;
          if (p0 !== undefined && p1 !== undefined) depth -= Math.max(0, Math.min(hi, p1) - Math.max(floor, p0));
          s0 = floor; s1 = hi;
        }
        if (depth <= 0.002) continue;
        active = true;
        if (!commit) {
          // Share of this column's cut that falls inside the cavity.
          let inCav = 0;
          for (let q = 0; q < 6; q++) {
            const y = s0 + (s1 - s0) * ((q + 0.5) / 6);
            lp.set(wx, y, wz).applyMatrix4(inv);
            if (S.free(lp.x, lp.y, lp.z)) inCav++;
          }
          const vol = depth * cellA;
          // Loose fill (spoil, slumped heaps) shoves aside far more easily than native ground.
          const looseShare = Math.min(T.loose[i], depth) / depth;
          res.cut += (vol * inCav) / 6; res.pushed += ((vol * (6 - inCav)) / 6) * (1 - 0.9 * looseShare);
          continue;
        }
        const need = Math.ceil((this.carry + depth * cellA) / GRAIN_VOL) + 1;
        if (this.n + need > this.limit && !full) {
          // A good batch at once: picking them means sorting every grain.
          this.bakeOldest(need + 150); this.buildGrid();
          full = this.n + need > this.limit;
        }
        if (full) {
          // No grains to spare: the earth heaves aside as ground, just clear of the bucket.
          const vol = T.take(ix, iz, depth);
          if (vol <= 0) continue;
          res.native += T.lastNative;
          nx += wx * T.lastNative; ny += (s0 + s1) * 0.5 * T.lastNative; nz += wz * T.lastNative;
          res.pushed += vol;
          this.shoveAside(bk, wx, wz, vol, M, inv, b);
          continue;
        }
        const vol = T.take(ix, iz, depth);
        if (vol <= 0) continue;
        res.native += T.lastNative;
        nx += wx * T.lastNative; ny += (s0 + s1) * 0.5 * T.lastNative; nz += wz * T.lastNative;
        this.carry += vol;
        const k = Math.floor(this.carry / GRAIN_VOL + 1e-9);
        if (k <= 0) continue;
        this.carry -= k * GRAIN_VOL;
        for (let g = 0; g < k; g++) {
          let px = wx + (this.r() * 2 - 1) * half, pz = wz + (this.r() * 2 - 1) * half;
          let py = s0 + (s1 - s0) * ((g + 0.5) / k);
          lp.set(px, py, pz).applyMatrix4(inv);
          if (S.inSolid(lp.x, lp.y, lp.z) && !S.free(lp.x, lp.y, lp.z)) {
            // Where the shell now is: pushed out to just outside it (back, bottom or side).
            S.pushClear(lp);
            lp.applyMatrix4(M);
            px = lp.x; py = lp.y; pz = lp.z;
            res.pushed += GRAIN_VOL;
          } else res.cut += GRAIN_VOL;
          for (let tries = 0; tries < 6 && this.occupied(px, py, pz); tries++) {
            py += GRAIN_R * 1.6; px += (this.r() - 0.5) * 0.05; pz += (this.r() - 0.5) * 0.05;
          }
          this.insert(this.add(px, py, pz, 0, 0, 0));
        }
      }
    }
    if (commit) {
      bk.carved = carved; this.excavated += res.native;
      if (active) bk.restVer = -1; else { bk.restVer = T.groundVersion(wx0, wz0, wx1, wz1); bk.restPose.set(M.elements); }
      if (res.native > 0 && this.onNativeCut) {
        this.onNativeCut(nx / res.native, ny / res.native, nz / res.native, res.native, Math.min(S.halfW, Math.max(0.15, (wx1 - wx0) * 0.25)));
      }
    }
    return res;
  }

  /** Put `vol` of earth into the ground at the nearest column outward from the bucket that it does not overlap. */
  private shoveAside(bk: Bucket, wx: number, wz: number, vol: number, M: THREE.Matrix4, inv: THREE.Matrix4, b: THREE.Vector3) {
    const S = bk.shape, T = this.terrain;
    const c = this.t4.set(S.cx, (S.y0 + S.y1) / 2, (S.z0 + S.z1) / 2).applyMatrix4(M);
    let dx = wx - c.x, dz = wz - c.z, l = Math.hypot(dx, dz);
    if (l < 1e-3) { const back = this.t5.set(0, 0, -1).transformDirection(M); dx = back.x; dz = back.z; l = Math.hypot(dx, dz) || 1; }
    dx /= l; dz /= l;
    let x = wx, z = wz;
    const lim = T.half - 1.5;
    for (let s = 0; s < 16; s++) {
      x += dx * 0.25; z += dz * 0.25;
      if (!S.clip(this.t5.set(x, 0, z).applyMatrix4(inv), b, this.steelSpan)) break;
    }
    // Heaved into a low berm a metre wide, not a spike that would slump straight back.
    for (let r = 1; r <= 4; r++) for (const side of [-0.3, 0, 0.3]) {
      const px = x + dx * 0.25 * r - dz * side, pz = z + dz * 0.25 * r + dx * side;
      T.depositAt(Math.max(-lim, Math.min(lim, px)), Math.max(-lim, Math.min(lim, pz)), vol / 12);
    }
  }

  /** Make room: merge the longest-resting grains outside the buckets into the ground. */
  private bakeOldest(k: number) {
    for (const bk of this.buckets) bk.steelFrame();
    // The score that k grains reach (a native sort of the scores, not of the grains), then those grains.
    const scores = this.scores.subarray(0, this.n);
    let m = 0;
    for (let i = 0; i < this.n; i++) if (!this.inB[i]) scores[m++] = this.still[i] + this.age[i] * 0.01;
    if (!m) return;
    const sorted = scores.subarray(0, m).sort();
    const cut = sorted[Math.max(0, m - Math.ceil(k * 1.3))]; // a margin for grains under a bucket's steel
    const pick: number[] = [];
    for (let i = 0; i < this.n && pick.length < k; i++) {
      if (this.inB[i] || this.still[i] + this.age[i] * 0.01 < cut) continue;
      // Earth merged under a bucket would land in its steel and be dug straight back up.
      if (!this.underSteel(i)) pick.push(i);
    }
    // Highest index first: removeAt() moves the last grain into the freed slot.
    for (let q = pick.length - 1; q >= 0; q--) this.bake(pick[q]);
  }

  bucketTouches(bk: Bucket, x: number, z: number, r: number, y0: number, y1: number): boolean {
    bk.steelFrame();
    if (!bk.steelOk) return false;
    const pts = [0, 0, r, 0, -r, 0, 0, r, 0, -r, r * 0.7, r * 0.7, -r * 0.7, -r * 0.7, r * 0.7, -r * 0.7, -r * 0.7, r * 0.7];
    for (let k = 0; k < pts.length; k += 2) {
      const a = bk.steelA.set(x + pts[k], 0, z + pts[k + 1]).applyMatrix4(bk.steelInv);
      if (bk.shape.clip(a, bk.steelB, this.steelSpan) && this.steelSpan[1] > y0 && this.steelSpan[0] < y1) return true;
    }
    return false;
  }

  /** Would grain i, merged into the ground where it lies, raise the ground into a bucket? (after steelFrame) */
  private underSteel(i: number): boolean {
    const I = i * 3, gx = this.x[I], gz = this.x[I + 2];
    for (const bk of this.buckets) {
      if (!bk.steelOk) continue;
      if (!bk.shape.clip(bk.steelA.set(gx, 0, gz).applyMatrix4(bk.steelInv), bk.steelB, this.steelSpan)) continue;
      const h = this.terrain.heightAt(gx, gz);
      if (h + 0.15 > this.steelSpan[0] && h < this.steelSpan[1] + 0.02) return true;
    }
    return false;
  }

  // ---------------------------------------------------------------- spatial hash

  private hash(ix: number, iy: number, iz: number) { return (((ix * 73856093) ^ (iy * 19349663) ^ (iz * 83492791)) >>> 0) & (HASH - 1); }

  private insert(i: number) {
    const cs = CELL_S, I = i * 3;
    const cx = Math.floor(this.x[I] / cs), cy = Math.floor(this.x[I + 1] / cs), cz = Math.floor(this.x[I + 2] / cs);
    this.cell[I] = cx; this.cell[I + 1] = cy; this.cell[I + 2] = cz;
    const h = this.hash(cx, cy, cz);
    this.next[i] = this.head[h]; this.head[h] = i;
  }

  private buildGrid() {
    this.head.fill(-1);
    for (let i = 0; i < this.n; i++) this.insert(i);
  }

  private occupied(x: number, y: number, z: number) {
    const cs = CELL_S, d2 = (GRAIN_R * 1.7) ** 2;
    const cx = Math.floor(x / cs), cy = Math.floor(y / cs), cz = Math.floor(z / cs);
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
      for (let j = this.head[this.hash(cx + a, cy + b, cz + c)]; j >= 0; j = this.next[j]) {
        const J = j * 3;
        const dx = this.x[J] - x, dy = this.x[J + 1] - y, dz = this.x[J + 2] - z;
        if (dx * dx + dy * dy + dz * dz < d2) return true;
      }
    }
    return false;
  }

  // ---------------------------------------------------------------- stepping

  prefill(bk: Bucket, volume: number) {
    const S = bk.shape, B = bk.obj;
    if (!S.ok) return;
    B.updateWorldMatrix(true, false);
    const sp = 2 * GRAIN_R * 1.02;
    const cand: { y: number; z: number; h: number }[] = [];
    for (let iz = 0; iz < S.gh; iz++) for (let iy = 0; iy < S.gw; iy++) {
      const y = S.gy0 + iy * S.res, z = S.gz0 + iz * S.res;
      if (!S.inside(y, z) || S.distAt(y, z) < GRAIN_R * 1.05) continue;
      cand.push({ y, z, h: this.t3.set(S.cx, y, z).applyMatrix4(B.matrixWorld).y });
    }
    cand.sort((a, b) => a.h - b.h);
    const taken: THREE.Vector2[] = [];
    let added = 0;
    for (const c of cand) {
      if (taken.some((t) => Math.abs(t.x - c.y) < sp && Math.abs(t.y - c.z) < sp)) continue;
      taken.push(new THREE.Vector2(c.y, c.z));
      for (let x = S.cx - S.halfW + GRAIN_R; x <= S.cx + S.halfW - GRAIN_R + 1e-6; x += sp) {
        if (this.n >= this.limit || added + GRAIN_VOL > volume + 1e-9) return;
        const p = this.t1.set(x, c.y, c.z).applyMatrix4(B.matrixWorld);
        const i = this.add(p.x, p.y, p.z, 0, 0, 0);
        this.inB[i] = bk.id;
        added += GRAIN_VOL;
      }
    }
  }

  /** Advance one physics step. Every machine has already moved its bucket to its new pose. */
  step(dt: number) {
    this.stepDt = dt;
    for (const bk of [...this.buckets, ...this.beds]) {
      bk.obj.updateWorldMatrix(true, false);
      bk.m1.copy(bk.obj.matrixWorld);
      bk.m1.decompose(bk.pos1, bk.q1, this.t1);
    }
    const movers = [...this.buckets, ...this.beds];
    if (this.gpu?.lost) {
      // The GPU or the threads went away: carry on from the last positions read back, solved here.
      console.warn(`${this.solver} solver lost: soil grains now solved on the game's thread`);
      if (this.solver === 'gpu') this.device = null;
      this.gpu.destroy();
      this.gpu = null; this.solver = 'main'; this.ops.length = 0; this.sent.length = 0; this.poses.length = 0; this.owed = 0; this.lagT = 0; this.fresh = true;
      this.limit = CPU_LIMIT;
      if (this.n > this.limit) { this.bakeOldest(this.n - this.limit); this.buildGrid(); }
      for (const bk of this.buckets) bk.catchUp.identity();
      this.onBackendChange?.();
    }
    let held = false;
    this.clock += dt;
    if (this.gpu) {
      const snap = this.gpu.takeSnapshot();
      this.fresh = !!snap;
      if (snap) { this.applySnapshot(snap); this.fitLimit(); }
      // The solver still busy with earlier steps: this one is not sent, and the buckets keep the pose
      // it last saw, so the next step takes the grains through the whole motion and no bucket ever
      // jumps past its load, however far behind the solver runs. A step carrying the time of held
      // ones solves it in substeps of up to a whole physics step (half the work of the usual two), so
      // a solver that has fallen behind catches up; past MAX_STEP_T the grains run slower than the
      // clock (the buckets' paths are still whole).
      const ticks = Math.round(1 + this.owed / dt);
      if (this.gpu.busy || !this.gpuStep(Math.min(dt + this.owed, MAX_STEP_T * dt), ticks > 1 ? Math.min(MAX_SUB, ticks) : SUBSTEPS)) {
        held = true; this.owed += dt;
      } else this.owed = 0;
      if (this.n > 0) this.settle(dt); else for (const bk of this.buckets) bk.load = 0;
    } else if (this.n > 0) {
      const h = dt / SUBSTEPS;
      for (const bk of movers) bk.mkPrev.copy(bk.m0);
      for (let s = 1; s <= SUBSTEPS; s++) {
        const f = s / SUBSTEPS;
        for (const bk of movers) {
          this.pk.lerpVectors(bk.pos0, bk.pos1, f);
          this.qk.slerpQuaternions(bk.q0, bk.q1, f);
          bk.mk.compose(this.pk, this.qk, this.one);
          bk.inv.copy(bk.mk).invert();
          bk.centre.copy(bk.localCentre).applyMatrix4(bk.mk);
        }
        this.substep(h);
        for (const bk of movers) bk.mkPrev.copy(bk.mk);
      }
      this.settle(dt);
    } else for (const bk of this.buckets) bk.load = 0;
    for (const bed of this.beds) { bed.relax(2); this.pourBed(bed, dt); }
    if (!held) for (const bk of movers) { bk.m0.copy(bk.m1); bk.pos0.copy(bk.pos1); bk.q0.copy(bk.q1); }
  }

  private stepDt = 1 / 60;
  /** Called when the solver moves to the CPU by itself (the GPU was lost). */
  onBackendChange: (() => void) | null = null;

  // ---------------------------------------------------------------- GPU

  /** Pack the buckets' shapes for the GPU: per bucket its distance field, masks and outline. */
  private packShapes() {
    const parts: number[] = [];
    this.shapeOff = this.buckets.map((bk) => {
      const S = bk.shape;
      if (!S.ok) return [0, 0];
      const fieldOff = parts.length;
      for (let c = 0; c < S.dist.length; c++) parts.push(S.dist[c]);
      for (let c = 0; c < S.dist.length; c++) parts.push((S.cavity[c] ? 1 : 0) + (S.hullMask[c] ? 2 : 0));
      const hullOff = parts.length;
      for (const h of S.hull) parts.push(h.x, h.y);
      return [fieldOff, hullOff];
    });
    this.gpu!.setShapes(new Float32Array(parts));
    this.shapesDirty = false;
  }
  private shapeOff: number[][] = [];

  /** Write a pose record (mk, mkPrev, inv, centre and radius) at o. */
  private writePose(D: Float32Array, o: number, mk: THREE.Matrix4, mkPrev: THREE.Matrix4, inv: THREE.Matrix4, centre: THREE.Vector3, radius: number) {
    D.set(mk.elements, o); D.set(mkPrev.elements, o + 16); D.set(inv.elements, o + 32);
    D[o + 48] = centre.x; D[o + 49] = centre.y; D[o + 50] = centre.z; D[o + 51] = radius;
  }

  /** Send this step to the GPU or the threads: the edits, the solids' poses per substep, the bed heaps. False if not taken. */
  private gpuStep(dt: number, SUB: number): boolean {
    const gpu = this.gpu!;
    if (this.shapesDirty) this.packShapes();
    const bks = this.buckets.filter((b) => b.ok), beds = this.beds;
    const nB = bks.length, nBed = beds.length;
    const bkOff = 0, bedOff = SUB * nB * REC, bedHOff = bedOff + SUB * nBed * REC;
    let heapLen = 0;
    for (const bed of beds) heapLen += bed.h.length;
    const opsOff = bedHOff + heapLen, nOps = this.ops.length / OP, len = opsOff + this.ops.length;
    if (this.stepData.length < len) this.stepData = new Float32Array(len * 2);
    const D = this.stepData;
    const movers: (Bucket | Bed)[] = [...bks, ...beds];
    for (const m of movers) m.mkPrev.copy(m.m0);
    for (let s = 1; s <= SUB; s++) {
      const f = s / SUB;
      movers.forEach((m, k) => {
        this.pk.lerpVectors(m.pos0, m.pos1, f);
        this.qk.slerpQuaternions(m.q0, m.q1, f);
        m.mk.compose(this.pk, this.qk, this.one);
        m.inv.copy(m.mk).invert();
        m.centre.copy(m.localCentre).applyMatrix4(m.mk);
        const isBed = k >= nB;
        const o = isBed ? bedOff + ((s - 1) * nBed + (k - nB)) * REC : bkOff + ((s - 1) * nB + k) * REC;
        this.writePose(D, o, m.mk, m.mkPrev, m.inv, m.centre, m.radius);
        if (!isBed) {
          const S = (m as Bucket).shape, off = this.shapeOff[(m as Bucket).id - 1];
          D[o + 52] = S.cx; D[o + 53] = S.halfW; D[o + 54] = S.gy0; D[o + 55] = S.gz0;
          D[o + 56] = S.res; D[o + 57] = S.gw; D[o + 58] = S.gh; D[o + 59] = S.open ? 1 : 0;
          D[o + 60] = S.y0; D[o + 61] = S.y1; D[o + 62] = S.z0; D[o + 63] = S.z1;
          D[o + 64] = off[0]; D[o + 65] = off[1]; D[o + 66] = S.hull.length; D[o + 67] = S.mouthEdge;
        } else {
          const b = m as Bed, sp = b.spec;
          D[o + 52] = sp.halfW; D[o + 53] = sp.zTail; D[o + 54] = sp.zRamp; D[o + 55] = sp.zFront;
          D[o + 56] = sp.floorY; D[o + 57] = sp.lipY; D[o + 58] = sp.bottomY; D[o + 59] = sp.wallTop;
          D[o + 60] = sp.frontTop; D[o + 61] = sp.wall; D[o + 62] = b.cx; D[o + 63] = b.cz;
          D[o + 64] = 0; D[o + 65] = b.nx; D[o + 66] = b.nz; D[o + 67] = 0;
        }
        m.mkPrev.copy(m.mk);
      });
    }
    let ho = 0;
    beds.forEach((bed, k) => {
      D.set(bed.h, bedHOff + ho);
      for (let s = 0; s < SUB; s++) D[bedOff + (s * nBed + k) * REC + 64] = ho;
      ho += bed.h.length;
    });
    for (let k = 0; k < this.ops.length; k++) D[opsOff + k] = this.ops[k];
    const seq = gpu.step({ n: this.n, h: dt / SUB, substeps: SUB, nB, nBed, nOps, data: D, len, bkOff, bedOff, bedHOff, opsOff });
    if (seq >= 0) {
      if (this.ops.length) this.sent.push({ seq, ops: new Float32Array(this.ops) });
      this.ops.length = 0;
      // Where every bucket and bed ends this step: the read-back of this step is judged against it.
      const all: (Bucket | Bed)[] = [...this.buckets, ...this.beds];
      const m = new Float32Array(all.length * 16);
      all.forEach((b, k) => m.set(b.m1.elements, k * 16));
      this.poses.push({ seq, m, clock: this.clock });
      if (this.poses.length > 24) this.poses.shift();
      return true;
    }
    return false;
  }
  /** Step number of the positions in hand. */
  private snapSeq = 0;

  /** GPU: set each bucket's and bed's ms (pose at the read-back's step) and catchUp (its motion since). */
  private snapPoses() {
    const all: (Bucket | Bed)[] = [...this.buckets, ...this.beds];
    const rec = this.poses.find((p) => p.seq === this.snapSeq);
    this.lagT = rec ? this.clock - rec.clock : 0;
    all.forEach((b, k) => {
      if (rec && rec.m.length >= (k + 1) * 16) b.ms.fromArray(rec.m, k * 16); else b.ms.copy(b.m1);
      if (b instanceof Bucket) b.catchUp.copy(b.m1).multiply(this.t6.copy(b.ms).invert());
    });
    while (this.poses.length && this.poses[0].seq < this.snapSeq) this.poses.shift();
  }
  private t6 = new THREE.Matrix4();

  /** Positions and velocities from the GPU, then the edits made since that step, replayed on them. */
  private applySnapshot(s: Snapshot) {
    const { x, v } = this;
    for (let i = 0; i < s.n; i++) {
      const I = i * 3, J = i * 4;
      x[I] = s.x[J]; x[I + 1] = s.x[J + 1]; x[I + 2] = s.x[J + 2];
      v[I] = s.v[J]; v[I + 1] = s.v[J + 1]; v[I + 2] = s.v[J + 2];
    }
    while (this.sent.length && this.sent[0].seq <= s.seq) this.sent.shift();
    this.snapSeq = s.seq;
    const replay = (o: ArrayLike<number>) => {
      for (let k = 0; k < o.length; k += OP) {
        const t = o[k], i = o[k + 1] * 3, j = o[k + 2] * 3;
        if (t === OP_ADD) { x[i] = o[k + 4]; x[i + 1] = o[k + 5]; x[i + 2] = o[k + 6]; v[i] = o[k + 8]; v[i + 1] = o[k + 9]; v[i + 2] = o[k + 10]; }
        else if (t === OP_MOVE) { for (let c = 0; c < 3; c++) { x[i + c] = x[j + c]; v[i + c] = v[j + c]; } }
        else if (t === OP_SETV) { v[i] = o[k + 8]; v[i + 1] = o[k + 9]; v[i + 2] = o[k + 10]; }
        else if (t === OP_SPILL) {
          const h = Math.hypot(v[i], v[i + 2]);
          if (h > o[k + 8]) { v[i] *= o[k + 8] / h; v[i + 2] *= o[k + 8] / h; }
          if (v[i + 1] > 0) v[i + 1] = 0;
        }
      }
    };
    for (const b of this.sent) replay(b.ops);
    replay(this.ops);
  }

  /** Earth over a bed's lip or walls leaves it as grains, moving with the body plus a slide outwards. */
  private pourBed(bed: Bed, dt: number) {
    const pos = this.t1, dir = this.t2, prev = this.t3;
    let budget = 24; // grains per step at most
    for (let k = 0; k < bed.pour.length && budget > 0; k++) {
      while (bed.pour[k] >= GRAIN_VOL && budget > 0 && this.n < this.limit) {
        bed.outlet(k, this.r(), pos, dir);
        pos.y += this.r() * 0.08;
        prev.copy(pos).applyMatrix4(bed.m0);
        pos.applyMatrix4(bed.m1);
        dir.transformDirection(bed.m1);
        const i = this.add(pos.x, pos.y, pos.z,
          (pos.x - prev.x) / dt + dir.x * 0.9, (pos.y - prev.y) / dt + dir.y * 0.9 - 0.3, (pos.z - prev.z) / dt + dir.z * 0.9);
        bed.pour[k] -= GRAIN_VOL;
        bed.poured += GRAIN_VOL;
        budget--;
      }
    }
  }

  private substep(h: number) {
    const { x, p, v } = this;
    const n = this.n;
    for (let i = 0; i < n; i++) {
      const k = i * 3;
      v[k + 1] += GY * h;
      v[k] *= 0.998; v[k + 1] *= 0.998; v[k + 2] *= 0.998;
      this.sp0[i] = Math.sqrt(v[k] * v[k] + v[k + 1] * v[k + 1] + v[k + 2] * v[k + 2]);
      p[k] = x[k]; p[k + 1] = x[k + 1]; p[k + 2] = x[k + 2];
      x[k] += v[k] * h; x[k + 1] += v[k + 1] * h; x[k + 2] += v[k + 2] * h;
    }
    this.buildGrid();
    this.findPairs();
    const solids: { centre: THREE.Vector3; radius: number }[] = [...this.buckets, ...this.beds];
    for (let b = 0; b < solids.length; b++) this.gatherNear(b, solids[b].centre, solids[b].radius + 0.25);
    for (let it = 0; it < ITERS; it++) {
      this.solveContacts();
      this.shield.fill(0, 0, this.n);
      this.buckets.forEach((bk, b) => { if (bk.ok) this.solveBucket(bk, this.near[b], this.nNear[b]); });
      this.beds.forEach((bed, b) => this.solveBed(bed, this.near[this.buckets.length + b], this.nNear[this.buckets.length + b]));
      this.solveGround();
    }
    const ih = 1 / h;
    for (let i = 0; i < n; i++) {
      const k = i * 3;
      let vx = (x[k] - p[k]) * ih, vy = (x[k + 1] - p[k + 1]) * ih, vz = (x[k + 2] - p[k + 2]) * ih;
      const cap = Math.min(this.age[i] < 0.2 ? V_FRESH + 2 : V_MAX, this.sp0[i] + DV_MAX);
      const sp = Math.sqrt(vx * vx + vy * vy + vz * vz);
      if (sp > cap) { const f = cap / sp; vx *= f; vy *= f; vz *= f; }
      v[k] = vx; v[k + 1] = vy; v[k + 2] = vz;
    }
  }

  /** Every pair of grains near enough that they may touch during this substep (each pair once). */
  private findPairs() {
    const { x, cell } = this;
    const r = 2 * GRAIN_R + PAIR_MARGIN, r2 = r * r;
    const A = this.pairA, B = this.pairB;
    let np = 0;
    for (let i = 0; i < this.n && np < MAX_PAIRS; i++) {
      const I = i * 3;
      const ix = cell[I], iy = cell[I + 1], iz = cell[I + 2];
      const xi = x[I], yi = x[I + 1], zi = x[I + 2];
      // Half the neighbourhood (its own cell and the 13 cells "after" it), so each pair is met once.
      for (let o = 0; o < 14; o++) {
        const cx = ix + HALF_NB[o * 3], cy = iy + HALF_NB[o * 3 + 1], cz = iz + HALF_NB[o * 3 + 2];
        for (let j = this.head[this.hash(cx, cy, cz)]; j >= 0; j = this.next[j]) {
          if (o === 0 && j <= i) continue;
          const J = j * 3;
          if (cell[J] !== cx || cell[J + 1] !== cy || cell[J + 2] !== cz) continue; // hash collision
          const dx = x[J] - xi, dy = x[J + 1] - yi, dz = x[J + 2] - zi;
          if (dx * dx + dy * dy + dz * dz >= r2 || np >= MAX_PAIRS) continue;
          A[np] = i; B[np] = j; np++;
        }
      }
    }
    this.nPairs = np;
  }

  /** The grains within `r` of a bucket's or bed's centre, for its solver this substep. */
  private gatherNear(b: number, c: THREE.Vector3, r: number) {
    let list = this.near[b];
    if (!list) list = this.near[b] = new Int32Array(MAX);
    const x = this.x, r2 = r * r;
    let k = 0;
    for (let i = 0; i < this.n; i++) {
      const I = i * 3, ex = x[I] - c.x, ey = x[I + 1] - c.y, ez = x[I + 2] - c.z;
      if (ex * ex + ey * ey + ez * ez <= r2) list[k++] = i;
    }
    this.nNear[b] = k;
  }

  /** Grain-grain: non-penetration plus static/kinetic friction. */
  private solveContacts() {
    const { x, p } = this;
    const d0 = 2 * GRAIN_R;
    const A = this.pairA, B = this.pairB;
    for (let q = 0; q < this.nPairs; q++) {
      const I = A[q] * 3, J = B[q] * 3;
      let dx = x[J] - x[I], dy = x[J + 1] - x[I + 1], dz = x[J + 2] - x[I + 2];
      const d2 = dx * dx + dy * dy + dz * dz;
      if (d2 >= d0 * d0 || d2 < 1e-12) continue;
      const d = Math.sqrt(d2);
      dx /= d; dy /= d; dz /= d;
      const pen = d0 - d, hp = pen * 0.5;
      x[I] -= dx * hp; x[I + 1] -= dy * hp; x[I + 2] -= dz * hp;
      x[J] += dx * hp; x[J + 1] += dy * hp; x[J + 2] += dz * hp;
      let rx = (x[J] - p[J]) - (x[I] - p[I]), ry = (x[J + 1] - p[J + 1]) - (x[I + 1] - p[I + 1]), rz = (x[J + 2] - p[J + 2]) - (x[I + 2] - p[I + 2]);
      const rn = rx * dx + ry * dy + rz * dz;
      rx -= rn * dx; ry -= rn * dy; rz -= rn * dz;
      const rt = Math.sqrt(rx * rx + ry * ry + rz * rz);
      if (rt < 1e-9) continue;
      const k = rt < MU_S * pen ? 1 : Math.min(1, (MU_K * pen) / rt);
      const hx = rx * k * 0.5, hy = ry * k * 0.5, hz = rz * k * 0.5;
      x[I] += hx; x[I + 1] += hy; x[I + 2] += hz;
      x[J] -= hx; x[J + 1] -= hy; x[J + 2] -= hz;
    }
  }

  /** A bucket: shell (cross-section distance field), side plates and solid pockets, with friction against the moving steel. */
  private solveBucket(bk: Bucket, list: Int32Array, count: number) {
    const S = bk.shape;
    const { x, p } = this;
    const R = GRAIN_R;
    const loc = this.t1, wPrev = this.t2, wNow = this.t3;
    const w = S.halfW + PLATE;
    const c = bk.centre, r2 = bk.radius * bk.radius;
    for (let q = 0; q < count; q++) {
      const i = list[q], I = i * 3;
      const ex = x[I] - c.x, ey = x[I + 1] - c.y, ez = x[I + 2] - c.z;
      if (ex * ex + ey * ey + ez * ez > r2) continue;
      loc.set(x[I], x[I + 1], x[I + 2]).applyMatrix4(bk.inv);
      const ax = Math.abs(loc.x - S.cx);
      if (ax < S.halfW && S.inHull(loc.y, loc.z)) this.shield[i] = 1;
      if (ax > w + R || loc.y < S.y0 - R || loc.y > S.y1 + R || loc.z < S.z0 - R || loc.z > S.z1 + R) continue;
      let nx = 0, ny = 0, nz = 0, pen = 0;
      // Shell plate across the width: keep grains a radius off the steel.
      if (ax < w) {
        const d = S.distAt(loc.y, loc.z);
        if (d < R) {
          const e = S.res;
          let gy = S.distAt(loc.y + e, loc.z) - S.distAt(loc.y - e, loc.z);
          let gz = S.distAt(loc.y, loc.z + e) - S.distAt(loc.y, loc.z - e);
          const gl = Math.hypot(gy, gz);
          if (gl > 1e-6) {
            gy /= gl; gz /= gl;
            const push = R - d;
            loc.y += gy * push; loc.z += gz * push;
            pen = push; ny = gy; nz = gz;
          }
        }
      }
      const inProf = S.inside(loc.y, loc.z);
      const inHull = S.inHull(loc.y, loc.z);
      // Side plates (within the outline): grains inside stay in, grains outside stay out.
      if (!S.open && inHull && ax > S.halfW - R && ax < w + R) {
        const sgn = Math.sign(loc.x - S.cx) || 1;
        const insideSide = ax < S.halfW + PLATE * 0.5;
        const target = insideSide ? S.halfW - R : w + R;
        const push = Math.abs(ax - target);
        loc.x = S.cx + sgn * target;
        if (push > pen) { pen = push; nx = insideSide ? -sgn : sgn; ny = 0; nz = 0; }
      } else if (inHull && !inProf && ax < S.halfW && S.distAt(loc.y, loc.z) >= R) {
        // Inside the envelope but not the cavity (behind the shell, round the hinge): out it goes.
        const d = S.pushOut(loc.y, loc.z, this.v2);
        if (d > 0 && d < 0.5) {
          loc.y += this.v2.x * (d + R); loc.z += this.v2.y * (d + R);
          if (d + R > pen) { pen = d + R; nx = 0; ny = this.v2.x; nz = this.v2.y; }
        }
      }
      if (pen <= 0) continue;
      wNow.copy(loc).applyMatrix4(bk.mk);
      wPrev.copy(loc).applyMatrix4(bk.mkPrev);
      x[I] = wNow.x; x[I + 1] = wNow.y; x[I + 2] = wNow.z;
      const nn = this.t1.set(nx, ny, nz).transformDirection(bk.mk);
      let rx = (x[I] - p[I]) - (wNow.x - wPrev.x), ry = (x[I + 1] - p[I + 1]) - (wNow.y - wPrev.y), rz = (x[I + 2] - p[I + 2]) - (wNow.z - wPrev.z);
      const rn = rx * nn.x + ry * nn.y + rz * nn.z;
      // Earth does not bounce off the steel: pushed out of it, it leaves no faster than the steel moves.
      if (rn > 0) { p[I] += nn.x * rn; p[I + 1] += nn.y * rn; p[I + 2] += nn.z * rn; }
      rx -= rn * nn.x; ry -= rn * nn.y; rz -= rn * nn.z;
      const rt = Math.sqrt(rx * rx + ry * ry + rz * rz);
      if (rt < 1e-9) continue;
      const k = rt < MU_S * pen ? 1 : Math.min(1, (MU_K * pen) / rt);
      x[I] -= rx * k; x[I + 1] -= ry * k; x[I + 2] -= rz * k;
    }
  }

  /**
   * A bed: grains rest on the heap's surface (or the floor), and the side and front walls keep
   * them in; grains outside are kept out of the walls. Friction against the moving body.
   */
  private solveBed(bed: Bed, list: Int32Array, count: number) {
    const s = bed.spec, { x, p } = this, R = GRAIN_R;
    const loc = this.t1, wPrev = this.t2, wNow = this.t3;
    const c = bed.centre, r2 = bed.radius * bed.radius;
    const outW = s.halfW + s.wall;
    for (let q = 0; q < count; q++) {
      const i = list[q];
      // Earth inside a bucket's envelope is the bucket's: a bucket lowered into the body passes
      // through the heap (the tools do not meet the truck), and two solids squeezing the same
      // grain from both sides would fire it out.
      if (this.shield[i]) continue;
      const I = i * 3;
      const ex = x[I] - c.x, ey = x[I + 1] - c.y, ez = x[I + 2] - c.z;
      if (ex * ex + ey * ey + ez * ez > r2) continue;
      loc.set(x[I], x[I + 1], x[I + 2]).applyMatrix4(bed.inv);
      const ax = Math.abs(loc.x);
      if (ax > outW + R || loc.z < s.zTail - R || loc.z > s.zFront + s.wall + R || loc.y < s.bottomY - UNDER_FLOOR) continue;
      let nx = 0, ny = 0, nz = 0, pen = 0;
      const sgn = Math.sign(loc.x) || 1;
      if (ax < s.halfW && loc.z > s.zTail && loc.z < s.zFront) {
        // Inside the bed.
        this.shield[i] = 1;
        // Earth in the floor, or just under it (spilt from a bucket whose teeth reach through the
        // floor: the tools pass through the truck), belongs on top.
        const surf = bed.floorAt(loc.z) + bed.depthAt(loc.x, loc.z) + R;
        if (loc.y < surf) { pen = surf - loc.y; loc.y = surf; ny = 1; }
        if (loc.y < s.wallTop && ax > s.halfW - R) {
          const d = ax - (s.halfW - R);
          loc.x = sgn * (s.halfW - R);
          if (d > pen) { pen = d; nx = -sgn; ny = 0; nz = 0; }
        }
        if (loc.y < s.frontTop && loc.z > s.zFront - R) {
          const d = loc.z - (s.zFront - R);
          loc.z = s.zFront - R;
          if (d > pen) { pen = d; nx = 0; ny = 0; nz = -1; }
        }
      } else if (loc.y < s.wallTop && loc.y > s.bottomY - R && loc.z > s.zTail - R) {
        // In or against a wall from outside: out to the nearest face.
        if (ax >= s.halfW && ax < outW + R) {
          const d = outW + R - ax;
          loc.x = sgn * (outW + R); pen = d; nx = sgn;
        } else if (loc.z >= s.zFront && loc.y < s.frontTop) {
          const d = s.zFront + s.wall + R - loc.z;
          loc.z = s.zFront + s.wall + R; pen = d; nz = 1;
        }
      }
      if (pen <= 0) continue;
      wNow.copy(loc).applyMatrix4(bed.mk);
      wPrev.copy(loc).applyMatrix4(bed.mkPrev);
      x[I] = wNow.x; x[I + 1] = wNow.y; x[I + 2] = wNow.z;
      const nn = this.t4.set(nx, ny, nz).transformDirection(bed.mk);
      let rx = (x[I] - p[I]) - (wNow.x - wPrev.x), ry = (x[I + 1] - p[I + 1]) - (wNow.y - wPrev.y), rz = (x[I + 2] - p[I + 2]) - (wNow.z - wPrev.z);
      const rn = rx * nn.x + ry * nn.y + rz * nn.z;
      // Earth does not bounce off the steel or the heap.
      if (rn > 0) { p[I] += nn.x * rn; p[I + 1] += nn.y * rn; p[I + 2] += nn.z * rn; rx -= rn * nn.x; ry -= rn * nn.y; rz -= rn * nn.z; }
      else { rx -= rn * nn.x; ry -= rn * nn.y; rz -= rn * nn.z; }
      const rt = Math.sqrt(rx * rx + ry * ry + rz * rz);
      if (rt < 1e-9) continue;
      const k = rt < MU_S * pen ? 1 : Math.min(1, (MU_K * pen) / rt);
      x[I] -= rx * k; x[I + 1] -= ry * k; x[I + 2] -= rz * k;
    }
  }

  /** The ground surface (heightfield), with friction. */
  private solveGround() {
    const { x, p } = this;
    const T = this.terrain, R = GRAIN_R, e = T.cellSize;
    for (let i = 0; i < this.n; i++) {
      if (this.shield[i]) continue;
      const I = i * 3;
      const gx = x[I], gz = x[I + 2];
      const hgt = T.heightAt(gx, gz);
      if (x[I + 1] - R >= hgt) continue;
      // Surface normal from the heightfield.
      let nx = T.heightAt(gx - e, gz) - T.heightAt(gx + e, gz), nz = T.heightAt(gx, gz - e) - T.heightAt(gx, gz + e), ny = 2 * e;
      const l = Math.hypot(nx, ny, nz); nx /= l; ny /= l; nz /= l;
      const pen = (hgt + R - x[I + 1]) * ny;
      x[I] += nx * pen; x[I + 1] += ny * pen; x[I + 2] += nz * pen;
      let rx = x[I] - p[I], ry = x[I + 1] - p[I + 1], rz = x[I + 2] - p[I + 2];
      const rn = rx * nx + ry * ny + rz * nz;
      // Soil does not bounce, and a grain caught under the surface is lifted out, not thrown:
      // no outward velocity comes from the push.
      if (rn > 0) { p[I] += nx * rn; p[I + 1] += ny * rn; p[I + 2] += nz * rn; }
      rx -= rn * nx; ry -= rn * ny; rz -= rn * nz;
      const rt = Math.sqrt(rx * rx + ry * ry + rz * rz);
      if (rt < 1e-9) continue;
      const k = rt < MU_GROUND * pen ? 1 : Math.min(1, (MU_K * pen) / rt);
      x[I] -= rx * k; x[I + 1] -= ry * k; x[I + 2] -= rz * k;
    }
  }

  /** Which grains are in which bucket; grains at rest on the ground merge back into it. */
  // Coarse 2D grid of the buckets near each place (BG metres a cell, BGN cells a side, clamped at
  // the edges): settle() checks a grain only against the buckets whose reach covers its cell.
  private bgrid: Bucket[][] = Array.from({ length: BGN * BGN }, () => []);
  private bgridUsed: number[] = [];
  private bucketGrid() {
    for (const c of this.bgridUsed) this.bgrid[c].length = 0;
    this.bgridUsed.length = 0;
    const h = this.terrain.half;
    const cell = (v: number) => Math.max(0, Math.min(BGN - 1, Math.floor((v + h) / BG)));
    for (const bk of this.buckets) {
      if (!bk.shape.ok) continue;
      // Everything settle() does with a bucket lies within radius + 0.8 of its centre, then or now.
      const r = bk.radius + 0.8;
      const x0 = Math.min(bk.centre.x, bk.centreNow.x) - r, x1 = Math.max(bk.centre.x, bk.centreNow.x) + r;
      const z0 = Math.min(bk.centre.z, bk.centreNow.z) - r, z1 = Math.max(bk.centre.z, bk.centreNow.z) + r;
      for (let cz = cell(z0); cz <= cell(z1); cz++) {
        for (let cx = cell(x0); cx <= cell(x1); cx++) {
          const c = cz * BGN + cx, l = this.bgrid[c];
          if (!l.length) this.bgridUsed.push(c);
          l.push(bk); // in bucket order, as the full loop went
        }
      }
    }
  }

  private settle(dt: number) {
    const T = this.terrain;
    // On the GPU the positions in hand are a few steps old: they are judged against where each
    // bucket and body was then, not where it is now (a fast-moving bucket would seem to have left
    // its load behind).
    if (this.gpu) this.snapPoses();
    const at = (b: Bucket | Bed) => (this.gpu ? b.ms : b.m1);
    for (const bk of this.buckets) {
      bk.inv.copy(at(bk)).invert(); bk.steelFrame(); bk.load = 0; bk.dragged = 0; bk.centre.copy(bk.localCentre).applyMatrix4(at(bk));
      bk.invNow.copy(bk.m1).invert(); bk.centreNow.copy(bk.localCentre).applyMatrix4(bk.m1);
    }
    for (const bed of this.beds) { bed.inv.copy(at(bed)).invert(); bed.centre.copy(bed.localCentre).applyMatrix4(at(bed)); }
    this.bucketGrid();
    const gh = T.half;
    // Grains made since the read-back's step are where they were made, not yet moved by the GPU.
    const young = this.gpu ? this.lagT + 1.5 * dt : 0;
    for (let i = this.n - 1; i >= 0; i--) {
      const I = i * 3;
      this.age[i] += dt;
      // Judged against where the buckets are now (their spawn points were); and not merged or rested yet.
      const now = this.age[i] < young;
      let near = false;
      const was = this.inB[i];
      this.inB[i] = 0;
      const gcx = Math.max(0, Math.min(BGN - 1, Math.floor((this.x[I] + gh) / BG)));
      const gcz = Math.max(0, Math.min(BGN - 1, Math.floor((this.x[I + 2] + gh) / BG)));
      for (const bk of this.bgrid[gcz * BGN + gcx]) {
        const S = bk.shape;
        const c = now ? bk.centreNow : bk.centre;
        const d2 = (this.x[I] - c.x) ** 2 + (this.x[I + 1] - c.y) ** 2 + (this.x[I + 2] - c.z) ** 2;
        // Earth on the move round a bucket or blade is being shoved by it.
        if (d2 < (bk.radius + 0.8) ** 2 && this.v[I] ** 2 + this.v[I + 2] ** 2 > 0.09) bk.dragged += GRAIN_VOL;
        if (d2 > bk.radius * bk.radius) continue;
        const loc = this.t1.set(this.x[I], this.x[I + 1], this.x[I + 2]).applyMatrix4(now ? bk.invNow : bk.inv);
        const ax = Math.abs(loc.x - S.cx);
        if (!this.inB[i] && ax < S.halfW + 0.05) {
          const bey = S.beyond(loc.y, loc.z);
          if (S.inside(loc.y, loc.z) || (bey > 0 && bey < 0.35 && S.overCavity(loc.y, loc.z))) { this.inB[i] = bk.id; bk.load += GRAIN_VOL; }
        }
        if (ax < S.halfW + PLATE + 0.3 && loc.y > S.y0 - 0.3 && loc.y < S.y1 + 0.3 && loc.z > S.z0 - 0.3 && loc.z < S.z1 + 0.3) near = true;
      }
      if (now) continue;
      if (was && !this.inB[i]) this.leaveBucket(i, this.buckets[was - 1]);
      // Positions not refreshed by the GPU this step, or a grain the GPU has not moved yet (its
      // spawn point, maybe in the ground beside a bucket): nothing can be judged at rest.
      if (!this.fresh || (this.gpu && this.age[i] < 0.1)) continue;
      if (!this.inB[i] && this.beds.length && this.intoBed(i, dt)) continue;
      const vx = this.v[I], vy = this.v[I + 1], vz = this.v[I + 2];
      const speed = Math.hypot(vx, vy, vz);
      this.still[i] = speed < 0.25 ? this.still[i] + dt : 0;
      const gx = this.x[I], gz = this.x[I + 2];
      if (!T.inBounds(gx, gz, 1)) { this.bake(i); continue; }
      const hgt = T.heightAt(gx, gz);
      const touching = this.x[I + 1] - GRAIN_R - hgt < 0.03;
      if (this.inB[i]) continue;
      if ((touching && this.still[i] > (near ? 0.25 : 0.12)) || (!near && this.still[i] > 1.5) || this.age[i] > 40 || this.x[I + 1] < hgt - 0.5) {
        if (near && this.x[I + 1] >= hgt - 0.5 && this.underSteel(i)) continue;
        this.bake(i);
      }
    }
  }

  /**
   * A grain spilling over a bucket's lip. Soil is cohesive and rubs on the steel, and a bucket
   * dumps by turning its floor away from under the load: the earth drops off the lip as a falling
   * mass, nearly straight down, not as a jet slid down the tilted floor or flung by the lip.
   */
  private leaveBucket(i: number, bk: Bucket) {
    // Only when it is pouring out (mouth turned well down), not earth rolling off a heaped load.
    const mouth = bk.openingLocal(this.t3).applyQuaternion(bk.q1);
    if (mouth.y > 0.5) return;
    const I = i * 3;
    const h = Math.hypot(this.v[I], this.v[I + 2]);
    if (h > SPILL_SLIDE) { this.v[I] *= SPILL_SLIDE / h; this.v[I + 2] *= SPILL_SLIDE / h; }
    if (this.v[I + 1] > 0) this.v[I + 1] = 0;
    // On the GPU the copy here is a few steps old: the clamp is applied to its velocity there and then.
    if (this.gpu) this.ops.push(OP_SPILL, i, 0, 0, 0, 0, 0, 0, SPILL_SLIDE, 0, 0, 0);
  }

  /** A grain at rest on a bed's heap (moving with the body) joins the heap. Returns true if it did. */
  private intoBed(i: number, dt: number): boolean {
    const I = i * 3, loc = this.t1, prev = this.t2;
    for (const bed of this.beds) {
      const s = bed.spec;
      const ex = this.x[I] - bed.centre.x, ey = this.x[I + 1] - bed.centre.y, ez = this.x[I + 2] - bed.centre.z;
      if (ex * ex + ey * ey + ez * ez > bed.radius * bed.radius) continue;
      loc.set(this.x[I], this.x[I + 1], this.x[I + 2]).applyMatrix4(bed.inv);
      if (Math.abs(loc.x) >= s.halfW || loc.z <= s.zTail || loc.z >= s.zFront) continue;
      if (loc.y < s.bottomY - UNDER_FLOOR) continue;
      const surf = bed.floorAt(loc.z) + bed.depthAt(loc.x, loc.z) + GRAIN_R;
      if (loc.y > surf + 0.08) { this.still[i] = 0; return true; }
      // Speed relative to the body under it.
      prev.copy(loc).applyMatrix4(bed.m0);
      const vx = this.v[I] - (this.x[I] - prev.x) / dt, vy = this.v[I + 1] - (this.x[I + 1] - prev.y) / dt, vz = this.v[I + 2] - (this.x[I + 2] - prev.z) / dt;
      this.still[i] = Math.hypot(vx, vy, vz) < 0.35 ? this.still[i] + dt : 0;
      if (this.still[i] > 0.15) {
        bed.deposit(loc.x, loc.z, GRAIN_VOL);
        this.removeAt(i);
      }
      return true;
    }
    return false;
  }

  /** Merge grain i into the ground where it lies (exact volume) and free it. */
  private bake(i: number) {
    const I = i * 3, T = this.terrain;
    const lim = T.half - 1.5;
    const gx = Math.max(-lim, Math.min(lim, this.x[I])), gz = Math.max(-lim, Math.min(lim, this.x[I + 2]));
    T.depositAt(gx, gz, GRAIN_VOL);
    if (this.r() < 0.12) this.clods.add(gx, gz, this.size[i] * (0.8 + this.r() * 0.6), this.tint[i]);
    this.removeAt(i);
  }

  private removeAt(i: number) {
    const last = --this.n;
    if (i === last) return;
    if (this.gpu) this.ops.push(OP_MOVE, i, last, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    for (let c = 0; c < 3; c++) {
      this.x[i * 3 + c] = this.x[last * 3 + c]; this.p[i * 3 + c] = this.p[last * 3 + c]; this.v[i * 3 + c] = this.v[last * 3 + c];
      this.cell[i * 3 + c] = this.cell[last * 3 + c];
    }
    for (let c = 0; c < 4; c++) this.rot[i * 4 + c] = this.rot[last * 4 + c];
    this.still[i] = this.still[last]; this.age[i] = this.age[last]; this.inB[i] = this.inB[last]; this.shield[i] = this.shield[last];
    this.size[i] = this.size[last]; this.tint[i] = this.tint[last];
  }

  private sq = new THREE.Quaternion(); private sdq = new THREE.Quaternion(); private sax = new THREE.Vector3();
  /** Draw the grains: lumps of soil that tumble as they move. */
  sync(dt: number) {
    const q = this.sq, dq = this.sdq, ax = this.sax;
    const te = this.mesh.instanceMatrix.array as Float32Array, R = this.rot;
    let colours = false;
    // GPU: the positions are a few steps old. Grains in a bucket are drawn carried along with it to
    // where it is now; grains in flight, carried on along their paths (not into the ground).
    const lagT = this.gpu ? Math.min(0.15, this.lagT) : 0, young = lagT + 1.5 * this.stepDt, T = this.terrain;
    for (let i = 0; i < this.n; i++) {
      const I = i * 3, Q = i * 4;
      const vx = this.v[I], vz = this.v[I + 2];
      const sp = Math.hypot(vx, vz);
      if (sp > 0.05 && !this.inB[i]) {
        q.set(R[Q], R[Q + 1], R[Q + 2], R[Q + 3]);
        ax.set(vz, 0, -vx).divideScalar(sp);
        dq.setFromAxisAngle(ax, (sp * dt) / GRAIN_R * 0.6);
        q.premultiply(dq).normalize();
        R[Q] = q.x; R[Q + 1] = q.y; R[Q + 2] = q.z; R[Q + 3] = q.w;
      }
      // The instance matrix: rotation, a flattened lump's scale, position (as Matrix4.compose).
      const x = R[Q], y = R[Q + 1], z = R[Q + 2], w = R[Q + 3];
      const x2 = x + x, y2 = y + y, z2 = z + z;
      const xx = x * x2, xy = x * y2, xz = x * z2, yy = y * y2, yz = y * z2, zz = z * z2, wx = w * x2, wy = w * y2, wz = w * z2;
      const s = this.size[i], sy = s * 0.8, o = i * 16;
      te[o] = (1 - (yy + zz)) * s; te[o + 1] = (xy + wz) * s; te[o + 2] = (xz - wy) * s; te[o + 3] = 0;
      te[o + 4] = (xy - wz) * sy; te[o + 5] = (1 - (xx + zz)) * sy; te[o + 6] = (yz + wx) * sy; te[o + 7] = 0;
      te[o + 8] = (xz + wy) * s; te[o + 9] = (yz - wx) * s; te[o + 10] = (1 - (xx + yy)) * s; te[o + 11] = 0;
      let px = this.x[I], py = this.x[I + 1], pz = this.x[I + 2];
      if (lagT > 0 && this.age[i] >= young) {
        const b = this.inB[i];
        if (b) {
          const e = this.buckets[b - 1].catchUp.elements;
          const qx = e[0] * px + e[4] * py + e[8] * pz + e[12], qy = e[1] * px + e[5] * py + e[9] * pz + e[13];
          pz = e[2] * px + e[6] * py + e[10] * pz + e[14]; px = qx; py = qy;
        } else if (sp > 0.3 || Math.abs(this.v[I + 1]) > 0.3) {
          px += vx * lagT; pz += vz * lagT;
          py = Math.max(py + this.v[I + 1] * lagT, Math.min(py, T.heightAt(px, pz) + GRAIN_R));
        }
      }
      te[o + 12] = px; te[o + 13] = py; te[o + 14] = pz; te[o + 15] = 1;
      if (this.shownTint[i] !== this.tint[i]) { this.mesh.setColorAt(i, TINTS[this.tint[i]]); this.shownTint[i] = this.tint[i]; colours = true; }
    }
    this.mesh.count = this.n;
    this.mesh.instanceMatrix.clearUpdateRanges();
    this.mesh.instanceMatrix.addUpdateRange(0, Math.max(16, this.n * 16));
    this.mesh.instanceMatrix.needsUpdate = true;
    for (const bed of this.beds) bed.sync();
    if (colours && this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
  }
}

function convexHull(points: THREE.Vector2[]): THREE.Vector2[] {
  const p = points.slice().sort((a, b) => a.x - b.x || a.y - b.y);
  const cross = (o: THREE.Vector2, a: THREE.Vector2, b: THREE.Vector2) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  const lower: THREE.Vector2[] = [], upper: THREE.Vector2[] = [];
  for (const q of p) { while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], q) <= 0) lower.pop(); lower.push(q); }
  for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], q) <= 0) upper.pop(); upper.push(q); }
  upper.pop(); lower.pop();
  return lower.concat(upper); // counter-clockwise
}
