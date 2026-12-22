// The browser's soil threads, synchronously (shared by the reference generators): thread 0's coordinator
// (src/sim/coordPlan.ts) and K slabs (src/sim/grainSlab.ts) run in this process, halos exchanged after
// every solver iteration exactly as the threads exchange them. A step's grains come back for the next step.
import { Terrain, N } from '../../../src/terrain';
import { JsCoordinator } from '../../../src/sim/coordPlan';
import { Slab, SlabParams } from '../../../src/sim/grainSlab';
import type { GrainBackend, GpuParams, Snapshot, StepInput } from '../../../src/sim/grainLayout';

const PAIR_MARGIN = 0.03;

/** The soil threads, synchronously: thread 0's coordinator and K slabs, halos passed in-process. */
export class SyncGrains implements GrainBackend {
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
  /** Told of every step before it is solved: the input, the ground rectangle refreshed, the heights, new shapes. */
  onStep: ((o: StepInput, r: [number, number, number, number] | null, H: Float32Array, shapes: Float32Array | null) => void) | null = null;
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
    this.onStep?.(o, r, this.H, this.shapes);
    this.shapes = null;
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

export function hashF32(a: Float32Array | Uint8Array, n: number) {
  const u = a instanceof Float32Array ? new Uint32Array(a.buffer, a.byteOffset, a.length) : a;
  let h = 0x811c9dc5;
  for (let i = 0; i < n; i++) { h ^= u[i]; h = Math.imul(h, 0x01000193) >>> 0; }
  return h >>> 0;
}
