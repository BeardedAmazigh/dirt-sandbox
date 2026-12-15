import { OP, OP_ADD, OP_MOVE, OP_SETV, OP_SPILL, REC } from './grainLayout';

/**
 * Thread 0's coordination of the soil threads (see grainWorker.ts): it keeps every grain, applies
 * the game's edits, and each step cuts the grains into slabs along the axis they spread most on,
 * as many as there are threads with work enough to share (each slab about the same number of
 * grains), lists each slab's ghosts, and packs each slab's grains; after the solve it gathers them.
 *
 * Two implementations with one interface: JsCoordinator (this file, the reference) and the Rust
 * core's (RustCoordinator in rustSlab.ts, engine/dirt_core/src/coord.rs, stage 4.2), which makes the
 * same slabs bit for bit. No DOM or worker globals: the Node check (engine/check) runs both.
 */

/** What planning needs of a step. */
export interface PlanStep {
  n: number; h: number; sub: number; nB: number; nBed: number; bkOff: number; nOps: number; opsOff: number;
  D: Float32Array;
}
/** One slab's work: own grains then ghosts (x, y, z, age, vx, vy, vz, 0 each), and its halo exchange. */
export interface SlabPlan {
  m: number; g: number; state: Float32Array;
  /** Ghost blocks: from thread `from`, `count` grains, in the order that thread sends them. */
  recv: { from: number; count: number }[];
  /** For each thread that holds some of ours as ghosts: our local indices, in the order it expects. */
  send: { to: number; idx: Int32Array }[];
}
export interface Plan {
  T: number; slabs: SlabPlan[];
  /** For the profiler: a typical grain's halo, the fastest grain's reach, the fastest solid's travel (m). */
  margin: number; reachTop: number; solid: number;
}
export interface CoordParams { R: number; vMax: number; dvMax: number }

export interface Coordinator {
  /** Apply the step's edits and cut its slabs for at most `threads` threads (null: no grains). */
  plan(s: PlanStep, threads: number): Plan | null;
  /** Slab k's solved own grains (x, y, z, age, vx, vy, vz, 0 each) back into the master copy. */
  take(k: number, d: Float32Array): void;
  /** Copies of the first n grains' positions and velocities (x, y, z, w each). */
  snapshot(n: number): { x: Float32Array; v: Float32Array };
}

/** Neighbours are gathered out to this much beyond touching (as grainWorker.ts / granular.ts PAIR_MARGIN). */
const PAIR_MARGIN = 0.03;
/** Fewest grains worth a thread of their own (fewer, and the messages cost more than they save). */
const MIN_PER_THREAD = 400;
const BINS = 2048;
/** A ghost's work, and a thread's syncing, against a solved grain's (for choosing how many threads). */
const GHOST_COST = 0.3, SYNC_COST = 120;

export class JsCoordinator implements Coordinator {
  /** Every grain: x, y, z, age | vx, vy, vz, 0. */
  MX = new Float32Array(0); MV = new Float32Array(0);
  private hist = new Int32Array(BINS);
  private cum = new Int32Array(BINS + 1);
  private binSlab = new Int32Array(BINS);
  /** Each grain's reach this step (m): how far it can move. */
  private reach = new Float32Array(0);
  private own: number[][] = [];

  constructor(private prm: CoordParams) {}

  private ensureReach(n: number) { if (this.reach.length < n) this.reach = new Float32Array(Math.max(n, this.reach.length * 2, 1024)); }

  private ensureMaster(n: number) {
    if (this.MX.length >= n * 4) return;
    const cap = Math.max(n, this.MX.length / 2, 1024) * 4;
    const x = new Float32Array(cap), v = new Float32Array(cap);
    x.set(this.MX); v.set(this.MV); this.MX = x; this.MV = v;
  }

  private applyEdits(D: Float32Array, off: number, nOps: number) {
    for (let k = 0; k < nOps; k++) {
      const o = off + k * OP;
      const t = D[o], i = D[o + 1] * 4, j = D[o + 2] * 4;
      this.ensureMaster(Math.max(D[o + 1], D[o + 2]) + 1);
      const MX = this.MX, MV = this.MV;
      if (t === OP_ADD) {
        MX[i] = D[o + 4]; MX[i + 1] = D[o + 5]; MX[i + 2] = D[o + 6]; MX[i + 3] = 0;
        MV[i] = D[o + 8]; MV[i + 1] = D[o + 9]; MV[i + 2] = D[o + 10]; MV[i + 3] = 0;
      } else if (t === OP_MOVE) {
        for (let c = 0; c < 4; c++) { MX[i + c] = MX[j + c]; MV[i + c] = MV[j + c]; }
      } else if (t === OP_SETV) {
        MV[i] = D[o + 8]; MV[i + 1] = D[o + 9]; MV[i + 2] = D[o + 10];
      } else if (t === OP_SPILL) {
        const lim = D[o + 8], h = Math.hypot(MV[i], MV[i + 2]);
        if (h > lim) { MV[i] *= lim / h; MV[i + 2] *= lim / h; }
        if (MV[i + 1] > 0) MV[i + 1] = 0;
      }
    }
  }

  /** How far the fastest point of any bucket or bed moves in the step (m): its centre, plus its turn times its reach. */
  private solidTravel(m: PlanStep) {
    const D = m.D, recs = m.sub * (m.nB + m.nBed);
    let most = 0;
    for (let r = 0; r < recs; r++) {
      const o = m.bkOff + r * REC; // bucket and bed records lie one after the other
      let mv = Math.hypot(D[o + 12] - D[o + 28], D[o + 13] - D[o + 29], D[o + 14] - D[o + 30]);
      let turn = 0;
      for (let c = 0; c < 3; c++) turn = Math.max(turn, Math.hypot(D[o + c * 4] - D[o + 16 + c * 4], D[o + c * 4 + 1] - D[o + 17 + c * 4], D[o + c * 4 + 2] - D[o + 18 + c * 4]));
      mv += turn * D[o + 51];
      if (mv > most) most = mv;
    }
    return most * m.sub;
  }

  plan(m: PlanStep, K: number): Plan | null {
    this.ensureMaster(m.n);
    this.applyEdits(m.D, m.opsOff, m.nOps);
    const n = m.n;
    if (n === 0) return null;
    const { MX, MV, hist, cum, binSlab, prm } = this;
    // Slabs along the axis the grains spread most on, cut where each holds n / T of them.
    // Grains touch from 2R apart (pairs are gathered PAIR_MARGIN further), and in the step each moves
    // at most its speed plus what it can gain per substep. A bucket pushing a grain moves it with the
    // steel, faster than its (capped) velocity: so each grain may also move as far as the fastest point
    // of a solid does in the step. Two grains on either side of a cut can meet if they are closer than
    // the base distance plus both their reaches: so a grain is a ghost of the next slab if it is within
    // its own reach plus the fastest grain's of the cut (one grain flying past does not widen every halo).
    const T_step = m.h * m.sub, gain = prm.dvMax * m.sub, sTr = this.solidTravel(m);
    this.ensureReach(n);
    const reach = this.reach;
    let x0 = Infinity, x1 = -Infinity, z0 = Infinity, z1 = -Infinity, reachTop = 0, reachSum = 0;
    for (let i = 0; i < n; i++) {
      const x = MX[i * 4], z = MX[i * 4 + 2];
      if (x < x0) x0 = x; if (x > x1) x1 = x; if (z < z0) z0 = z; if (z > z1) z1 = z;
      const r = Math.min(prm.vMax, Math.hypot(MV[i * 4], MV[i * 4 + 1], MV[i * 4 + 2]) + gain) * T_step + sTr;
      reach[i] = r; reachSum += r;
      if (r > reachTop) reachTop = r;
    }
    const base = 2 * prm.R + PAIR_MARGIN + 0.01 + reachTop;
    // For choosing the cuts, a typical grain's halo.
    const margin = base + reachSum / n;
    const ax = x1 - x0 >= z1 - z0 ? 0 : 2;
    const lo = ax === 0 ? x0 : z0, span = Math.max(1e-3, (ax === 0 ? x1 - x0 : z1 - z0));
    const bw = span / (BINS - 1);
    hist.fill(0);
    for (let i = 0; i < n; i++) hist[Math.min(BINS - 1, ((MX[i * 4 + ax] - lo) / bw) | 0)]++;
    cum[0] = 0;
    for (let b = 0; b < BINS; b++) cum[b + 1] = cum[b] + hist[b];
    const binAt = (c: number) => Math.max(0, Math.min(BINS, Math.floor((c - lo) / bw)));
    // Slab k covers bins [cut[k], cut[k + 1]).
    const cutsFor = (T: number) => {
      const cut = new Int32Array(T + 1);
      let k = 1;
      for (let b = 0; b < BINS && k < T; b++) while (k < T && cum[b + 1] >= (n * k) / T) cut[k++] = b + 1;
      while (k < T) cut[k++] = BINS;
      cut[T] = BINS;
      return cut;
    };
    // As many threads as finish soonest: each thread's work is its own grains plus a little per
    // ghost (copied, predicted and exchanged, but not solved), and every thread adds a sync.
    let T = 1, cut = cutsFor(1), best = n;
    for (let t = 2; t <= Math.min(K, Math.max(1, Math.floor(n / MIN_PER_THREAD))); t++) {
      const c = cutsFor(t);
      let worst = 0;
      for (let k = 0; k < t; k++) {
        const a = c[k], b = c[k + 1];
        const own = cum[b] - cum[a];
        const ghosts = (cum[a] - cum[binAt(lo + a * bw - margin)]) + (cum[Math.min(BINS, binAt(lo + b * bw + margin) + 1)] - cum[b]);
        worst = Math.max(worst, own + GHOST_COST * ghosts);
      }
      const cost = worst + SYNC_COST * t;
      if (cost < best) { best = cost; T = t; cut = c; }
    }
    for (let k2 = 0; k2 < T; k2++) for (let b = cut[k2]; b < cut[k2 + 1]; b++) binSlab[b] = k2;
    const slabLo = (k: number) => lo + cut[k] * bw, slabHi = (k: number) => lo + cut[k + 1] * bw;
    const owner = new Int32Array(n), local = new Int32Array(n);
    const own: number[][] = Array.from({ length: T }, () => []);
    for (let i = 0; i < n; i++) {
      const k = binSlab[Math.min(BINS - 1, ((MX[i * 4 + ax] - lo) / bw) | 0)];
      owner[i] = k; local[i] = own[k].length; own[k].push(i);
    }
    // ghosts[k][src]: grains of slab src that slab k needs.
    const ghosts: number[][][] = Array.from({ length: T }, () => Array.from({ length: T }, () => []));
    if (T > 1) {
      for (let i = 0; i < n; i++) {
        const c = MX[i * 4 + ax], o = owner[i], mg = base + reach[i];
        for (let k = o - 1; k >= 0 && c - mg < slabHi(k); k--) ghosts[k][o].push(i);
        for (let k = o + 1; k < T && c + mg >= slabLo(k); k++) ghosts[k][o].push(i);
      }
    }
    const slabs: SlabPlan[] = [];
    for (let k = 0; k < T; k++) {
      const recv: { from: number; count: number }[] = [];
      let g = 0;
      for (let src = 0; src < T; src++) if (ghosts[k][src].length) { recv.push({ from: src, count: ghosts[k][src].length }); g += ghosts[k][src].length; }
      const send: { to: number; idx: Int32Array }[] = [];
      for (let to = 0; to < T; to++) {
        const l = ghosts[to][k];
        if (l.length) send.push({ to, idx: Int32Array.from(l, (i) => local[i]) });
      }
      const M = own[k].length;
      const state = new Float32Array((M + g) * 8);
      let w = 0;
      const put = (i: number) => {
        const a = w * 8, o = i * 4;
        state[a] = MX[o]; state[a + 1] = MX[o + 1]; state[a + 2] = MX[o + 2]; state[a + 3] = MX[o + 3];
        state[a + 4] = MV[o]; state[a + 5] = MV[o + 1]; state[a + 6] = MV[o + 2];
        w++;
      };
      for (const i of own[k]) put(i);
      for (const r of recv) for (const i of ghosts[k][r.from]) put(i);
      slabs.push({ m: M, g, state, recv, send });
    }
    this.own = own;
    return { T, slabs, margin, reachTop, solid: sTr };
  }

  take(k: number, d: Float32Array) {
    const l = this.own[k], MX = this.MX, MV = this.MV;
    for (let q = 0; q < l.length; q++) {
      const a = q * 8, o = l[q] * 4;
      MX[o] = d[a]; MX[o + 1] = d[a + 1]; MX[o + 2] = d[a + 2]; MX[o + 3] = d[a + 3];
      MV[o] = d[a + 4]; MV[o + 1] = d[a + 5]; MV[o + 2] = d[a + 6]; MV[o + 3] = 0;
    }
  }

  snapshot(n: number) { return { x: this.MX.slice(0, n * 4), v: this.MV.slice(0, n * 4) }; }
}
