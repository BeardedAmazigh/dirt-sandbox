// Reference data for the native soil grains (sim::GranularSim): the browser's own GranularSim
// (src/granular.ts) on the real map and Terrain, with its default solver, the soil threads: here the
// threads' very code (the coordinator of src/sim/coordPlan.ts and the slab kernel of
// src/sim/grainSlab.ts) run in this process, synchronously, on K slabs whose halos are exchanged after
// every solver iteration exactly as the threads exchange them. A step's grains come back for the next
// step, as they do in the game when the threads keep up.
//
// The scene: a column of grains dropped on the ground (a heap that spreads over four slabs); a closed
// bucket that digs a trench, curls, lifts, swings over a tipping body and dumps into it; an open blade
// that pushes through the ground; a small bucket prefilled with earth that turns over and empties; the
// body then tips and pours its load out. On the way the grain budget is cut, so the longest-resting
// grains merge into the ground and the earth a full budget leaves heaves aside.
//
// Writes data/grains_ref.f64 (f64 values): magic 'GRN1', K, steps; the shapes' triangles (per bucket:
// open, triangle vertex count, xyz each, as BucketShape sees them in the bucket's frame); the bed
// spec; the shapes as measured; the ground window; the solids' world matrices as attached; then per step the inputs (limit, the four solids' world matrices, the actions with their
// results) and the outputs (hashes of the grain arrays and the ground, loads, the bed's heap); then
// the final grains and ground in full; then V8's arc cosine on 2M generated inputs. native/tests/grains_tests.cpp replays it.
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { writeFileSync } from 'node:fs';
// GRAINS_STREAM=<dir>: also write the solver's input stream (stream.f32) and the starting ground (heights.f32)
// there, for make_grains_gpu_reference (the browser's GPU solver fed the same steps).
const streamDir = process.env.GRAINS_STREAM;
const stream: number[] = [];
import { Terrain, N } from '../../../src/terrain';
import { Clods } from '../../../src/dirt';
import { GranularSim, Bucket, Bed, BedSpec, GRAIN_R } from '../../../src/granular';
import { JsCoordinator } from '../../../src/sim/coordPlan';
import { Slab, SlabParams } from '../../../src/sim/grainSlab';
import type { GrainBackend, GpuParams, Snapshot, StepInput } from '../../../src/sim/grainLayout';

const K = 4;
const STEPS = 640;
const DT = 1 / 60;
const PAIR_MARGIN = 0.03;

await RAPIER.init();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
const t0 = Date.now();
const T = new Terrain(world);
console.log(`terrain built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

/** The soil threads, synchronously: thread 0's coordinator and K slabs, halos passed in-process. */
class SyncGrains implements GrainBackend {
  readonly max: number;
  busy = false; lost = false;
  private seq = 0;
  private snap: Snapshot | null = null;
  private C: JsCoordinator;
  private slabs: Slab[] = [];
  private H: Float32Array;
  private readonly V = N + 1;
  /** Per step: hash and length of the step data, edits, slabs used. */
  last = { dHash: 0, len: 0, nOps: 0, T: 0 };
  constructor(private terrain: Terrain, cfg: GpuParams, private K: number) {
    this.max = cfg.max;
    const prm: SlabParams = {
      R: cfg.R, cellS: cfg.cellS, gy: cfg.gy, muS: cfg.muS, muK: cfg.muK, muG: cfg.muG, omega: cfg.omega,
      vMax: cfg.vMax, vFresh: cfg.vFresh, dvMax: cfg.dvMax, damp: cfg.damp, plate: cfg.plate, underFloor: cfg.underFloor, iters: cfg.iters,
      tN: N, tV: this.V, tCell: terrain.cellSize, tHalf: terrain.half,
    };
    this.H = new Float32Array(this.V * this.V);
    for (let i = 0; i < this.H.length; i++) this.H[i] = terrain.height(i);
    terrain.takeGpuRect();
    if (streamDir) writeFileSync(`${streamDir}/heights.f32`, this.H);
    this.C = new JsCoordinator(prm);
    for (let k = 0; k < K; k++) this.slabs.push(new Slab(prm, this.H)); // every thread's copy of the map is the same
    this.iters = cfg.iters;
  }
  private iters: number;
  get lastSeq() { return this.seq; }
  private shapes: Float32Array | null = null;
  setShapes(F: Float32Array) { for (const s of this.slabs) s.F = F; this.shapes = F; }
  step(o: StepInput): number {
    const seq = ++this.seq;
    // The ground's changed rows (as WorkerGrains.ground for threads holding the whole map).
    const r = this.terrain.takeGpuRect();
    if (r) {
      const V = this.V, z0 = Math.max(0, r[1]), z1 = Math.min(V - 1, r[3]), x0 = Math.max(0, r[0]), x1 = Math.min(V - 1, r[2]);
      for (let z = z0; z <= z1; z++) for (let x = x0; x <= x1; x++) { const i = z * V + x; this.H[i] = this.terrain.height(i); }
    }
    if (streamDir) {
      // Per step: new shapes (length, or -1), the ground cells changed (rectangle and values, or -1), the step.
      if (this.shapes) { stream.push(this.shapes.length); for (const f of this.shapes) stream.push(f); this.shapes = null; } else stream.push(-1);
      if (r) {
        const V = this.V, z0 = Math.max(0, r[1]), z1 = Math.min(V - 1, r[3]), x0 = Math.max(0, r[0]), x1 = Math.min(V - 1, r[2]);
        stream.push(x0, z0, x1, z1);
        for (let z = z0; z <= z1; z++) for (let x = x0; x <= x1; x++) stream.push(this.H[z * V + x]);
      } else stream.push(-1);
      stream.push(o.n, o.h, o.substeps, o.nB, o.nBed, o.nOps, o.bkOff, o.bedOff, o.bedHOff, o.opsOff, o.len);
      for (let i = 0; i < o.len; i++) stream.push(o.data[i]);
    }
    const D = o.data.slice(0, o.len);
    this.last = { dHash: hashF32(D, D.length), len: o.len, nOps: o.nOps, T: 0 };
    const plan = this.C.plan({ n: o.n, h: o.h, sub: o.substeps, nB: o.nB, nBed: o.nBed, bkOff: o.bkOff, nOps: o.nOps, opsOff: o.opsOff, D }, this.K);
    if (!plan) { this.snap = { seq, n: 0, x: new Float32Array(0), v: new Float32Array(0) }; return seq; }
    this.last.T = plan.T;
    const S = this.slabs.slice(0, plan.T);
    // grainWorker.ts solveSlab, every slab in lock step.
    plan.slabs.forEach((p, k) => {
      const s = S[k], L = p.m + p.g;
      s.D = D; s.nB = o.nB; s.nBed = o.nBed; s.bkOff = o.bkOff; s.bedOff = o.bedOff; s.bedHOff = o.bedHOff;
      s.ensure(L); s.m = p.m; s.g = p.g;
      const st = p.state, X = s.X, V = s.V;
      for (let i = 0; i < L; i++) {
        const a = i * 8, q = i * 4;
        X[q] = st[a]; X[q + 1] = st[a + 1]; X[q + 2] = st[a + 2]; X[q + 3] = st[a + 3];
        V[q] = st[a + 4]; V[q + 1] = st[a + 5]; V[q + 2] = st[a + 6]; V[q + 3] = 0;
      }
    });
    for (let sub = 0; sub < o.substeps; sub++) {
      for (const s of S) { s.predict(o.h); s.buildHash(); s.gatherNeighbours(PAIR_MARGIN); }
      for (let it = 0; it < this.iters; it++) {
        for (const s of S) { s.contacts(); s.boundary(sub); }
        // Every slab's halos, packed after its own iteration, then taken in by their receivers.
        const sent = new Map<string, Float32Array>();
        plan.slabs.forEach((p, k) => {
          for (const snd of p.send) {
            const d = new Float32Array(snd.idx.length * 6), X = S[k].X, P = S[k].P;
            for (let j = 0; j < snd.idx.length; j++) {
              const q = snd.idx[j] * 4, w = j * 6;
              d[w] = X[q]; d[w + 1] = X[q + 1]; d[w + 2] = X[q + 2]; d[w + 3] = P[q]; d[w + 4] = P[q + 1]; d[w + 5] = P[q + 2];
            }
            sent.set(`${k}:${snd.to}`, d);
          }
        });
        plan.slabs.forEach((p, k) => {
          let at = p.m;
          for (const rcv of p.recv) {
            const d = sent.get(`${rcv.from}:${k}`)!, X = S[k].X, P = S[k].P;
            for (let j = 0; j < rcv.count; j++) {
              const q = (at + j) * 4, w = j * 6;
              X[q] = d[w]; X[q + 1] = d[w + 1]; X[q + 2] = d[w + 2]; P[q] = d[w + 3]; P[q + 1] = d[w + 4]; P[q + 2] = d[w + 5];
            }
            at += rcv.count;
          }
        });
      }
      for (const s of S) s.finish(o.h);
    }
    plan.slabs.forEach((p, k) => {
      const out = new Float32Array(p.m * 8), X = S[k].X, V = S[k].V;
      for (let i = 0; i < p.m; i++) {
        const a = i * 8, q = i * 4;
        out[a] = X[q]; out[a + 1] = X[q + 1]; out[a + 2] = X[q + 2]; out[a + 3] = X[q + 3];
        out[a + 4] = V[q]; out[a + 5] = V[q + 1]; out[a + 6] = V[q + 2];
      }
      this.C.take(k, out);
    });
    const { x, v } = this.C.snapshot(o.n);
    this.snap = { seq, n: o.n, x, v };
    return seq;
  }
  takeSnapshot() { const s = this.snap; this.snap = null; return s; }
  idle() { return Promise.resolve(); }
  destroy() {}
}

function hashF32(a: Float32Array | Uint8Array, n: number) {
  const u = a instanceof Float32Array ? new Uint32Array(a.buffer, a.byteOffset, a.length) : a;
  let h = 0x811c9dc5;
  for (let i = 0; i < n; i++) { h ^= u[i]; h = Math.imul(h, 0x01000193) >>> 0; }
  return h >>> 0;
}
const hashNums = (a: number[]) => hashF32(Float32Array.from(a), a.length);

// ---------------------------------------------------------------- the scene
const scene = new THREE.Scene();
const clodLog: number[] = [];
const clods = new Clods(scene, T);
const clodAdd = clods.add.bind(clods);
clods.add = (x: number, z: number, s: number, tint: number) => { clodLog.push(x, z, s, tint); clodAdd(x, z, s, tint); };
const sim = new GranularSim(scene, T, clods, null, 'main');
const S = sim as unknown as Record<string, unknown>;
const backend = new SyncGrains(T, (S.solverParams as () => GpuParams).call(sim), K);
S.gpu = backend; S.solver = 'cpu';
const cutLog: number[] = [];
sim.onNativeCut = (x, y, z, vol, spread) => cutLog.push(x, y, z, vol, spread);

const out: number[] = [];
const put = (...a: number[]) => { for (const x of a) out.push(x); };
put(0x314e5247, K, STEPS);

/** A curved shell across x (half width w) through the profile points (y, z), plus side plates. */
function shell(w: number, prof: [number, number][], plates: boolean): THREE.Group {
  const g = new THREE.Group();
  const pos: number[] = [], idx: number[] = [];
  const segsX = 3;
  for (let a = 0; a <= segsX; a++) for (const [y, z] of prof) pos.push(-w + (2 * w * a) / segsX, y, z);
  const P = prof.length;
  for (let a = 0; a < segsX; a++) for (let k = 0; k + 1 < P; k++) {
    const i = a * P + k, j = (a + 1) * P + k;
    idx.push(i, j, i + 1, i + 1, j, j + 1);
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  geo.setIndex(idx);
  const m = new THREE.Mesh(geo);
  m.position.set(0, 0.01, -0.02); m.rotation.x = 0.03;
  g.add(m);
  if (plates) {
    // Side plates: a fan from the profile's centre, not indexed (as some models are).
    let cy = 0, cz = 0;
    for (const [y, z] of prof) { cy += y / P; cz += z / P; }
    const pp: number[] = [];
    for (const x of [-w, w]) for (let k = 0; k + 1 < P; k++) pp.push(x, cy, cz, x, prof[k][0], prof[k][1], x, prof[k + 1][0], prof[k + 1][1]);
    const pg = new THREE.BufferGeometry();
    pg.setAttribute('position', new THREE.Float32BufferAttribute(pp, 3));
    const pm = new THREE.Mesh(pg);
    pm.position.set(0, 0.01, -0.02); pm.rotation.x = 0.03;
    g.add(pm);
  }
  // An instanced part (BucketShape leaves those out).
  g.add(new THREE.InstancedMesh(new THREE.BoxGeometry(0.1, 0.1, 0.1), undefined, 2));
  scene.add(g);
  return g;
}
const arc = (r: number, cy: number, cz: number, a0: number, a1: number, n: number) =>
  Array.from({ length: n + 1 }, (_, k) => { const a = ((a0 + ((a1 - a0) * k) / n) * Math.PI) / 180; return [cy + r * Math.cos(a), cz + r * Math.sin(a)] as [number, number]; });

const site = { x: 6, z: 4 };
const h0 = T.heightAt(site.x, site.z);
const bed0 = { x: 9.5, z: 4 };
const hb = T.heightAt(bed0.x, bed0.z);
const blade0 = { x: 2, z: -0.5 };
const hbl = T.heightAt(blade0.x, blade0.z);
const small0 = { x: 12.5, z: 7 };
const hs = T.heightAt(small0.x, small0.z);
const heap0 = { x: 4, z: 9 };
const hh = T.heightAt(heap0.x, heap0.z);

// Poses: position and rotation about x (and a yaw for the small bucket).
const objA = shell(0.5, arc(0.5, 0, 0, 60, 300, 16), true);
const objBlade = shell(1.4, [[0.9, 0.15], [0.7, 0.0], [0.45, -0.08], [0.2, -0.1], [0.0, -0.05], [-0.1, 0.1]], false);
const objB = shell(0.35, arc(0.35, 0, 0, 55, 305, 14), true);
const hinge = new THREE.Group();
const objBed = new THREE.Group();
hinge.add(objBed); scene.add(hinge);
const spec: BedSpec = { halfW: 1.1, zTail: -2.4, zRamp: -2.0, zFront: 1.6, floorY: 0.3, lipY: 0.45, bottomY: 0.15, wallTop: 1.3, frontTop: 1.6, wall: 0.08 };
objBed.position.set(0, 0, 2.4);
const lerp = (a: number, b: number, f: number) => a + (b - a) * Math.max(0, Math.min(1, f));
const deg = Math.PI / 180;
function pose(s: number) {
  // The digging bucket.
  let y: number, z = 5.5, x = site.x, al = -70;
  if (s < 40) y = lerp(h0 + 1.5, h0 - 0.35, s / 40);
  else if (s < 130) { y = h0 - 0.3; z = lerp(5.5, 3.5, (s - 40) / 90); al = lerp(-70, -40, (s - 40) / 90); }
  else if (s < 190) { z = 3.5; y = lerp(h0 - 0.3, hb + 3.2, (s - 130) / 60); al = lerp(-40, 10, (s - 130) / 60); }
  else if (s < 260) { z = lerp(3.5, bed0.z, (s - 190) / 70); x = lerp(site.x, bed0.x, (s - 190) / 70); y = hb + 3.2; al = 10; }
  else if (s < 330) { z = bed0.z; x = bed0.x; y = hb + 3.2; al = lerp(10, 150, (s - 260) / 70); }
  else { z = bed0.z; x = lerp(bed0.x, bed0.x - 3, (s - 330) / 80); y = hb + 3.2; al = lerp(150, 0, (s - 330) / 80); }
  objA.position.set(x, y, z); objA.rotation.set(al * deg, 0, 0);
  // The blade: down, a push along +z, parked in the ground (earth comes to rest against it), up; then
  // a second push through the heap's ground (loose soil, where the heap merged into it).
  let bx = blade0.x, bz: number, by: number;
  if (s < 30) { bz = blade0.z; by = lerp(hbl + 0.8, hbl - 0.12, s / 30); }
  else if (s < 250) { bz = lerp(blade0.z, blade0.z + 3.5, (s - 30) / 220); by = hbl - 0.12; }
  else if (s < 330) { bz = blade0.z + 3.5; by = hbl - 0.12; }
  else if (s < 360) { bz = blade0.z + 3.5; by = lerp(hbl - 0.12, hbl + 0.8, (s - 330) / 30); }
  else if (s < 400) { bx = heap0.x; bz = heap0.z - 2.5; by = lerp(hh + 1.2, hh - 0.05, (s - 360) / 40); }
  else if (s < 560) { bx = heap0.x; bz = lerp(heap0.z - 2.5, heap0.z + 2.5, (s - 400) / 160); by = hh - 0.05; }
  else { bx = heap0.x; bz = heap0.z + 2.5; by = lerp(hh - 0.05, hh + 1, (s - 560) / 30); }
  objBlade.position.set(bx, by, bz); objBlade.rotation.set(0, 0, 0);
  // The small bucket: still, then flipped over fast (over 3.6° a step: quaternion slerp takes its arc-cosine branch).
  // Then, upside down, lowered until its rim nearly rests on the ground, and grains poured over it: those
  // that come to rest beside and under its steel are not baked into the ground there.
  objB.position.set(small0.x, s < 260 ? hs + 1.3 : lerp(hs + 1.3, hs + 0.05, (s - 260) / 30), small0.z);
  objB.rotation.set(lerp(0, 170, (s - 200) / 8) * deg, 0.4, 0, 'YXZ');
  // The body: level, then tipped about its tail hinge.
  hinge.position.set(bed0.x, hb + 0.9, bed0.z - 2.4);
  hinge.rotation.set(-lerp(0, 55, (s - 430) / 130) * deg, 0, 0);
  scene.updateMatrixWorld(true);
}
pose(0);

// The shapes' triangles as BucketShape takes them (its own loop), for the native side.
function trisOf(obj: THREE.Object3D, open: boolean) {
  obj.updateWorldMatrix(true, true);
  const inv = obj.matrixWorld.clone().invert();
  const m = new THREE.Matrix4();
  const v: number[] = [];
  obj.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh || (o as THREE.InstancedMesh).isInstancedMesh) return;
    m.multiplyMatrices(inv, mesh.matrixWorld);
    const g = mesh.geometry, pos = g.attributes.position as THREE.BufferAttribute, ix = g.index;
    const cnt = ix ? ix.count : pos.count;
    for (let i = 0; i < cnt; i++) { const p = new THREE.Vector3().fromBufferAttribute(pos, ix ? ix.getX(i) : i).applyMatrix4(m); v.push(p.x, p.y, p.z); }
  });
  put(open ? 1 : 0, v.length / 3, ...v);
}
put(3);
trisOf(objA, false); trisOf(objBlade, true); trisOf(objB, false);
const bA = sim.attachBucket(objA), bBlade = sim.attachBucket(objBlade, { open: true }), bB = sim.attachBucket(objB);
const bed = sim.attachBed(objBed, spec);
put(spec.halfW, spec.zTail, spec.zRamp, spec.zFront, spec.floorY, spec.lipY, spec.bottomY, spec.wallTop, spec.frontTop, spec.wall);
const buckets = [bA, bBlade, bB];
for (const b of buckets) {
  const s = b.shape;
  put(s.ok ? 1 : 0, s.cx, s.halfW, s.gy0, s.gz0, s.gw, s.gh, s.hull.length, s.mouthEdge, s.cavityVolume, s.chordD,
    hashF32(s.dist, s.dist.length), hashF32(s.cavity, s.cavity.length), hashF32(s.hullMask, s.hullMask.length), b.radius);
  for (const h of s.hull) put(h.x, h.y);
}
const allObjs = [objA, objBlade, objB, objBed];

// Ground window hashed every step: round the whole scene.
const wx0 = Math.floor(T.toGrid(-3)), wx1 = Math.ceil(T.toGrid(20)), wz0 = Math.floor(T.toGrid(-4)), wz1 = Math.ceil(T.toGrid(14));
put(wx0, wx1, wz0, wz1);
for (const o of allObjs) put(...o.matrixWorld.elements); // as attached
function groundHash() {
  const a: number[] = [];
  for (let z = wz0; z <= wz1; z++) for (let x = wx0; x <= wx1; x++) { const i = T.index(x, z); a.push(T.rock[i], T.soil[i], T.loose[i]); }
  return hashNums(a);
}

let seed = 77;
const rnd = () => ((seed = (seed * 1103515245 + 12345) >>> 0) / 4294967296);
const G = S as unknown as { n: number; x: Float32Array; v: Float32Array; still: Float32Array; age: Float32Array; inB: Uint8Array; carry: number };
const tStart = Date.now();
let maxN = 0, maxT = 0, maxLoad = 0, maxBed = 0, maxLoadB = 0, maxDrag = 0, fullSteps = 0;
for (let s = 0; s < STEPS; s++) {
  pose(s);
  // The budget: generous, cut hard while the blade and bucket dig, then eased.
  const limit = s < 100 ? 4000 : s < 200 ? 900 : s < 300 ? 1400 : 4000;
  sim.limit = limit;
  put(limit);
  for (const o of allObjs) put(...o.matrixWorld.elements);
  const acts: number[] = [];
  let nAct = 0;
  // A column of grains dropped on the ground.
  if (s < 24) for (let k = 0; k < 75; k++) {
    const x = heap0.x + (rnd() - 0.5) * 1.3, z = heap0.z + (rnd() - 0.5) * 1.3, y = hh + 0.4 + s * 0.12 + rnd() * 0.15;
    const vx = (rnd() - 0.5) * 0.4, vz = (rnd() - 0.5) * 0.4;
    const ok = sim.spill(x, y, z, vx, -1, vz);
    acts.push(1, x, y, z, vx, -1, vz, ok ? 1 : 0); nAct++;
  }
  if (s >= 300 && s < 340) for (let k = 0; k < 12; k++) {
    const x = small0.x + (rnd() - 0.5) * 1.2, z = small0.z + (rnd() - 0.5) * 1.2, y = hs + 1.2 + rnd() * 0.2;
    const vx = (rnd() - 0.5) * 0.6, vz = (rnd() - 0.5) * 0.6;
    const ok = sim.spill(x, y, z, vx, -1, vz);
    acts.push(1, x, y, z, vx, -1, vz, ok ? 1 : 0); nAct++;
  }
  if (s === 5) { bB.prefill(0.18); acts.push(4, 2, 0.18); nAct++; }
  // The blade measures before it cuts.
  if ((s >= 30 && s < 260) || (s >= 400 && s < 560)) { const r = bBlade.excavate(false); acts.push(2, 1, 0, r.cut, r.pushed, r.native); nAct++; }
  for (const [k, b] of buckets.entries()) { const r = b.excavate(); acts.push(2, k, 1, r.cut, r.pushed, r.native); nAct++; }
  if (s % 2 === 1 && s < 200) {
    const p = objA.position;
    const x = p.x + (rnd() - 0.5) * 2.4, z = p.z + (rnd() - 0.5) * 2.4, r = 0.2 + rnd() * 0.8, y0 = p.y - 1.2 + rnd() * 1.2, y1 = y0 + 0.8;
    const hit = bA.touches(x, z, r, y0, y1);
    acts.push(3, 0, x, z, r, y0, y1, hit ? 1 : 0); nAct++;
  }
  put(nAct, ...acts);
  sim.step(DT);
  const n = G.n;
  maxN = Math.max(maxN, n); maxT = Math.max(maxT, backend.last.T);
  maxLoad = Math.max(maxLoad, bA.load); maxLoadB = Math.max(maxLoadB, bB.load); maxBed = Math.max(maxBed, bed.volume); maxDrag = Math.max(maxDrag, bBlade.dragged);
  if (n > limit - 20) fullSteps++;
  put(n, backend.last.len, backend.last.nOps, backend.last.dHash, backend.last.T);
  put(hashF32(G.x, n * 3), hashF32(G.v, n * 3), hashF32(G.still, n), hashF32(G.age, n), hashF32(G.inB, n));
  for (const b of buckets) put(b.load, b.dragged, b.restVer);
  put(hashF32(bed.h, bed.h.length), hashF32(bed.pour, bed.pour.length), bed.poured, sim.excavated, G.carry, sim.volume);
  put(groundHash(), clodLog.length / 4, hashNums(clodLog), cutLog.length / 5, hashNums(cutLog));
}
const n = G.n;
put(n, ...G.x.subarray(0, n * 3), ...G.v.subarray(0, n * 3), ...G.still.subarray(0, n), ...G.age.subarray(0, n), ...G.inB.subarray(0, n));
put(bed.h.length, ...bed.h, ...bed.pour);
for (let z = wz0; z <= wz1; z++) for (let x = wx0; x <= wx1; x++) { const i = T.index(x, z); put(T.rock[i], T.soil[i], T.loose[i]); }
put(clodLog.length, ...clodLog, cutLog.length, ...cutLog);
// V8's arc cosine (three.js's slerp uses it) on 2M inputs: their hash, and the first 2000 values.
{
  let a = 4711 >>> 0;
  const r = () => { a = (a + 0x6d2b79f5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  const special = [-1, 1, 0, -0, 0.5, -0.5, 0.9995, 1e-20, -1e-20, 0.4999999999999999, -0.5000000000000001, 1 - 2 ** -52];
  const n = 2000000, res = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    const x = i < special.length ? special[i] : (r() * 2 - 1) * (i % 3 ? 1 : i % 2 ? 0.4 : 1e-3);
    res[i] = Math.acos(x);
  }
  const u = new Uint32Array(res.buffer);
  let h = 0x811c9dc5;
  for (let i = 0; i < u.length; i++) { h ^= u[i]; h = Math.imul(h, 0x01000193) >>> 0; }
  put(n, h, ...res.subarray(0, 2000));
}
put(0x444e45);
const dir = process.argv[2] ?? '.';
writeFileSync(`${dir}/grains_ref.f64`, new Float64Array(out));
if (streamDir) {
  // Header: magic, steps, the solver's parameters (GpuParams, in this order).
  const c = (S.solverParams as () => GpuParams).call(sim);
  const head = [0x4753, STEPS, c.max, c.R, c.cellS, c.gy, c.muS, c.muK, c.muG, c.omega, c.vMax, c.vFresh, c.dvMax, c.damp, c.plate, c.underFloor, c.iters];
  const f = new Float32Array(stream.length + head.length);
  f.set(head); f.set(stream, head.length);
  writeFileSync(`${streamDir}/stream.f32`, f);
  console.log(`solver stream: ${stream.length} floats`);
}
console.log(`${STEPS} steps in ${((Date.now() - tStart) / 1000).toFixed(1)} s; most grains ${maxN}, most slabs ${maxT}, final ${n}; ` +
  `excavated ${sim.excavated.toFixed(3)} m³, bed poured ${bed.poured.toFixed(3)} m³, ${clodLog.length / 4} clods, ${out.length} values`);
console.log(`most in bucket ${maxLoad.toFixed(3)}, small bucket ${maxLoadB.toFixed(3)}, bed ${maxBed.toFixed(3)} m³, blade dragged ${maxDrag.toFixed(3)}; steps at the budget ${fullSteps}`);
console.log(`shapes: ${buckets.map((b) => `${b.shape.ok ? 'ok' : 'FAILED'} cavity ${b.shape.cavityVolume.toFixed(3)} hull ${b.shape.hull.length}`).join('; ')}`);
