import { Terrain, N } from '../terrain';
import { GpuParams, GrainBackend, Snapshot, StepInput, OP, OP_ADD, REC } from './grainLayout';
import { TileTracker } from './groundTiles';

/**
 * Steps in the threads' queue at most: one being solved and the next waiting. More would not solve
 * any faster (the threads take them one at a time), only make the positions in hand older.
 */
const MAX_QUEUED = 2;
import type { SlabParams } from './grainSlab';

/**
 * The soil grains solved on the CPU's other cores: a pool of worker threads (grainWorker.ts) that
 * run the same solver as the GPU, each on a slab of the grains. To the game it looks just like the
 * GPU solver: each step goes off with the edits and the solids' poses, and the positions and
 * velocities come back a step or so later (never waited for), so the game's own thread only packs
 * steps and judges where the grains are.
 */

/** Threads for the grains: every core but the one the game runs on and one for the browser (and water). */
export function grainThreads() {
  const asked = typeof location !== 'undefined' ? Number(new URLSearchParams(location.search).get('threads')) : 0;
  if (asked >= 1) return Math.min(16, Math.floor(asked));
  const hc = (typeof navigator !== 'undefined' && navigator.hardwareConcurrency) || 4;
  // The desktop app has no browser to leave a core for: every core but the game's own.
  const desktop = typeof window !== 'undefined' && !!(window as unknown as { dirtDesktop?: unknown }).dirtDesktop;
  return Math.max(1, Math.min(desktop ? 32 : 16, hc - (desktop ? 1 : 2)));
}

/**
 * The soil threads' slab kernel: ?core=rust (the Rust simulation core), ?core=check (both, compared) or
 * ?core=js in the address; else the menu's SOIL SOLVER setting; else TypeScript.
 */
export function coreAsked(): 'js' | 'rust' | 'check' {
  let c = typeof location !== 'undefined' ? new URLSearchParams(location.search).get('core') : null;
  if (!c) {
    try { c = JSON.parse(localStorage.getItem('dirt-sandbox.settings') ?? '{}').core ?? null; } catch { /* storage blocked */ }
  }
  return c === 'rust' || c === 'check' ? c : 'js';
}

/** Can this browser run the solver on worker threads? */
export function workersAvailable() {
  return typeof Worker !== 'undefined' && typeof MessageChannel !== 'undefined';
}

export class WorkerGrains implements GrainBackend {
  readonly max: number;
  readonly threads: number;
  private workers: Worker[] = [];
  private behind = 0;
  private seq = 0;
  private snap: Snapshot | null = null;
  private newest = 0;
  /** The whole map's heights as the threads hold them (not kept when every thread holds tiles: ?core=rust). */
  private heights: Float32Array | null = null;
  private readonly V = N + 1;
  /** The ground window (stage 4.1): which tiles of the ground the Rust slabs hold. */
  private tiles: TileTracker | null = null;
  /** The newest grain positions back from the threads, for choosing the tiles. */
  private lastX: Float32Array | null = null; private lastN = 0;
  dropped = 0;
  lost = false;
  /** Threads the last step was shared among (fewer grains, fewer threads). */
  threadsUsed = 0;
  private waiters: (() => void)[] = [];
  /** The slab kernel asked for, and what each thread runs (it falls back to TypeScript without WebAssembly). */
  readonly coreAsked = coreAsked();
  private coreOf: string[] = [];
  private checks: { passes: number; diffs: number; first: string }[] = [];

  constructor(private terrain: Terrain, cfg: GpuParams, threads = grainThreads()) {
    this.max = cfg.max;
    this.threads = threads;
    const prm: SlabParams = {
      R: cfg.R, cellS: cfg.cellS, gy: cfg.gy, muS: cfg.muS, muK: cfg.muK, muG: cfg.muG, omega: cfg.omega,
      vMax: cfg.vMax, vFresh: cfg.vFresh, dvMax: cfg.dvMax, damp: cfg.damp, plate: cfg.plate, underFloor: cfg.underFloor, iters: cfg.iters,
      tN: N, tV: this.V, tCell: terrain.cellSize, tHalf: terrain.half,
    };
    // ?core=rust: every thread holds tiles of the ground round the grains (no whole-map copies);
    // ?core=check: the TypeScript kernel the whole map and the Rust one tiles, compared.
    const tiled = this.coreAsked !== 'js';
    if (this.coreAsked !== 'rust') {
      this.heights = new Float32Array(this.V * this.V);
      for (let i = 0; i < this.heights.length; i++) this.heights[i] = terrain.height(i);
    }
    if (tiled) this.tiles = new TileTracker(N, terrain.cellSize, terrain.half, (i) => terrain.height(i));
    terrain.takeGpuRect(); // the threads start from the ground as it is now
    for (let k = 0; k < threads; k++) {
      const w = new Worker(new URL('./grainWorker.ts', import.meta.url), { type: 'module', name: `grains-${k}` });
      w.onerror = (e) => { console.error('grain thread failed', e.message); this.lost = true; };
      w.onmessage = (e) => this.onMessage(e.data);
      this.workers.push(w);
    }
    // A channel between every pair of threads: halos go straight from slab to slab.
    const ports: [number, MessagePort][][] = this.workers.map(() => []);
    for (let a = 0; a < threads; a++) {
      for (let b = a + 1; b < threads; b++) {
        const ch = new MessageChannel();
        ports[a].push([b, ch.port1]); ports[b].push([a, ch.port2]);
      }
    }
    this.workers.forEach((w, k) => {
      w.postMessage({ t: 'init', id: k, K: threads, prm, H: this.heights, tiled, ports: ports[k], core: this.coreAsked }, ports[k].map((p) => p[1]));
    });
  }

  /** Thread 0's timing of the last step (ms): all of it, cutting into slabs, solving its slab, waiting on halos. */
  stats = { total: 0, split: 0, gather: 0, solve: 0, wait: 0, nb: 0, m: 0, g: 0, n: 0, sub: 0, groundMisses: 0, tilesLoaded: 0 };
  private onMessage(m: { t: string; seq: number; n: number; x: Float32Array; v: Float32Array; threads?: number; message?: string; stats?: WorkerGrains['stats'] }) {
    if (m.t === 'error') { console.error('grain thread error:', m.message); this.lost = true; return; }
    const r = m as unknown as { t: string; id: number; mode: string; note: string; passes: number; diffs: number; first: string };
    if (r.t === 'core') { this.coreOf[r.id] = r.mode; if (r.note) console.warn(`grain thread ${r.id}: ${r.note}`); return; }
    if (r.t === 'check') {
      const was = this.checks[r.id]?.diffs ?? 0;
      this.checks[r.id] = { passes: r.passes, diffs: r.diffs, first: r.first };
      if (r.diffs > was) console.warn(`core check, grain thread ${r.id}: ${r.diffs} of ${r.passes} passes differ; first: ${r.first}`);
      return;
    }
    if (m.t !== 'snap') return;
    this.behind--;
    if (m.seq > this.newest) {
      this.newest = m.seq;
      this.snap = { seq: m.seq, n: m.n, x: m.x, v: m.v };
      if (m.threads) this.threadsUsed = m.threads;
      if (m.stats) this.stats = m.stats;
      this.lastX = m.x; this.lastN = m.n;
    }
    if (this.behind <= 0) { const w = this.waiters; this.waiters = []; for (const f of w) f(); }
  }

  /** The kernel the threads run: 'rust', 'check', 'js', or 'mixed' while they disagree (one could not load the core). */
  get core() {
    const c = this.coreOf.filter(Boolean);
    if (c.length < this.threads) return this.coreAsked === 'js' ? 'js' : 'loading';
    return c.every((x) => x === c[0]) ? c[0] : 'mixed';
  }
  /** ?core=check: kernel passes compared on every thread, how many differed, and the first difference. */
  get checkResult() {
    const c = this.checks.filter(Boolean);
    return { passes: c.reduce((a, x) => a + x.passes, 0), diffs: c.reduce((a, x) => a + x.diffs, 0), first: c.find((x) => x.first)?.first ?? '' };
  }

  get busy() { return this.behind >= MAX_QUEUED; }
  get lastSeq() { return this.seq; }

  setShapes(data: Float32Array) {
    this.workers[0]?.postMessage({ t: 'shapes', F: data });
  }

  /**
   * Ground for this step, to every thread: whole rows of the rectangle that changed (for threads
   * holding the whole map), and/or the tiles round the grains and solids (stage 4.1): new ones,
   * ones the ground changed in, and ones to drop.
   */
  private ground(o: StepInput) {
    const r = this.terrain.takeGpuRect();
    const rows: { z0: number; rows: Float32Array }[] = [];
    const V = this.V, T = this.terrain, h = this.heights;
    if (r && h) {
      const z0 = Math.max(0, r[1]), z1 = Math.min(V - 1, r[3]);
      const x0 = Math.max(0, r[0]), x1 = Math.min(V - 1, r[2]);
      for (let z = z0; z <= z1; z++) for (let x = x0; x <= x1; x++) { const i = z * V + x; h[i] = T.height(i); }
      rows.push({ z0, rows: h.slice(z0 * V, (z1 + 1) * V) });
    }
    const tr = this.tiles;
    if (!tr) return { rows, tiles: null };
    // Round the grains (as of the newest snapshot), the grains this step adds, and every bucket and bed.
    if (this.lastX && this.lastX.length >= this.lastN * 4) tr.markGrains(this.lastX, Math.min(this.lastN, o.n));
    const D = o.data;
    for (let k = 0; k < o.nOps; k++) {
      const q = o.opsOff + k * OP;
      if (D[q] === OP_ADD) tr.mark(D[q + 4], D[q + 6]);
    }
    const recs = o.substeps * (o.nB + o.nBed);
    for (let k = 0; k < recs; k++) { const q = o.bkOff + k * REC; tr.mark(D[q + 48], D[q + 50], D[q + 51]); }
    return { rows, tiles: tr.update(r) };
  }

  step(o: StepInput): number {
    if (this.busy || this.lost) { this.dropped++; return -1; }
    const seq = ++this.seq;
    const ground = this.ground(o);
    const D = o.data.slice(0, o.len);
    const moved: Transferable[] = [D.buffer];
    for (const t of ground.tiles?.tiles ?? []) moved.push(t.d.buffer);
    this.workers[0].postMessage({
      t: 'step', seq, n: o.n, h: o.h, sub: o.substeps, nB: o.nB, nBed: o.nBed, nOps: o.nOps,
      bkOff: o.bkOff, bedOff: o.bedOff, bedHOff: o.bedHOff, opsOff: o.opsOff, D, ground,
    }, moved);
    this.behind++;
    return seq;
  }

  takeSnapshot(): Snapshot | null {
    const s = this.snap;
    this.snap = null;
    return s;
  }

  idle(): Promise<void> {
    if (this.behind <= 0 || this.lost) return Promise.resolve();
    return new Promise((r) => this.waiters.push(r));
  }

  destroy() {
    for (const w of this.workers) w.terminate();
    this.workers = [];
    const w = this.waiters; this.waiters = []; for (const f of w) f();
  }
}
