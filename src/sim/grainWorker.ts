/// <reference lib="webworker" />
import { Slab, SlabParams } from './grainSlab';
import { OP, OP_ADD, OP_MOVE, OP_SETV, OP_SPILL, REC } from './grainLayout';
import { RustSlab } from './rustSlab';
import { loadCore } from './coreWasm';
import type { TileUpdate } from './groundTiles';

/**
 * One thread of the soil grains' CPU solver (see grainsWorker.ts for the game's side).
 *
 * Every thread solves a slab of the grains (grainSlab.ts). Thread 0 also coordinates: it keeps
 * every grain, applies the game's edits, and each step cuts the grains into slabs along the axis
 * they spread most on, as many as there are threads with work enough to share (each slab about the
 * same number of grains). Each slab gets its own grains and, as ghosts, the other slabs' grains
 * within reach of its edges (contact distance plus how far grains can move in the step). After
 * every solver iteration each thread sends the grains it owns that are ghosts elsewhere to those
 * threads, straight through the MessagePorts between every pair of threads; then thread 0 gathers
 * the slabs and sends the positions and velocities to the game.
 *
 * Messages only, no shared memory: it runs in pages that are not cross-origin isolated (where
 * SharedArrayBuffer is not available), such as the sandboxed frame the game is published in.
 *
 * The slab kernel is the TypeScript one (grainSlab.ts) or, with ?core=rust, the Rust simulation
 * core's (rustSlab.ts, engine/dirt_core), which computes the same grains bit for bit. ?core=check
 * runs both in lock step on the game's own steps and reports any difference (engine migration,
 * stage 3: docs/ENGINE_MIGRATION.md).
 */

/** Which slab kernel: the TypeScript one, the Rust core's, or both compared. */
export type CoreMode = 'js' | 'rust' | 'check';

/**
 * The ground's changes for a step: whole rows of the map (for slabs holding the whole map) and/or
 * tiles (for Rust slabs holding only the ground round the grains: stage 4.1, groundTiles.ts).
 */
interface GroundMsg { rows: { z0: number; rows: Float32Array }[]; tiles: TileUpdate | null }
const hasGround = (g: GroundMsg) => g.rows.length > 0 || !!g.tiles && (g.tiles.tiles.length > 0 || g.tiles.drop.length > 0 || !!g.tiles.coarse);

interface StepMsg {
  t: 'step'; seq: number; n: number; h: number; sub: number;
  nB: number; nBed: number; nOps: number; bkOff: number; bedOff: number; bedHOff: number; opsOff: number;
  D: Float32Array; ground: GroundMsg;
}
/** A slab's work for one step, from thread 0 to a thread (and to itself). */
interface SlabMsg {
  t: 'slab'; seq: number; h: number; sub: number;
  nB: number; nBed: number; bkOff: number; bedOff: number; bedHOff: number;
  D: Float32Array; ground: GroundMsg;
  /** Own grains then ghosts: x, y, z, age, vx, vy, vz, 0 each. */
  m: number; g: number; state: Float32Array;
  /** Ghost blocks: from thread `from`, `count` grains, in the order that thread sends them. */
  recv: { from: number; count: number }[];
  /** For each thread that holds some of ours as ghosts: our local indices, in the order it expects. */
  send: { to: number; idx: Int32Array }[];
}

/** Neighbours are gathered once a substep out to this much beyond touching (as the game-thread solver's PAIR_MARGIN). */
const PAIR_MARGIN = 0.03;

const ctx = self as unknown as DedicatedWorkerGlobalScope;
let id = 0, K = 1;
let slab: Slab | RustSlab | undefined;
/** ?core=check: the Rust kernel, run beside the TypeScript one on the same input. */
let shadow: RustSlab | null = null;
let prm: SlabParams;
/** The kernel this thread runs, and why it is not the one asked for (if not). */
let coreMode: CoreMode = 'js', coreNote = '';
/** ?core=check: passes compared, passes that differed, and the first difference. */
const check = { passes: 0, diffs: 0, first: '' };
let checkSent = 0;

/** Run now if the slab is ready, else once it is (the Rust core loads asynchronously). */
function withSlab(f: () => void) {
  if (slab) f(); else { queue.push(async () => f()); pump(); }
}
const ports: MessagePort[] = [];
/** Halo messages that came before they were waited for, by "from:seq:tag". */
const inbox = new Map<string, Float32Array>();
const waiting = new Map<string, (d: Float32Array) => void>();
/** Thread 0: each thread's ground misses and tiles loaded, as of its last slab. */
const peerGround: { miss: number; tiles: number }[] = [];
/** Thread 0: slab results awaited, by thread. */
const results = new Map<number, (d: Float32Array) => void>();

function deliver(key: string, d: Float32Array) {
  const w = waiting.get(key);
  if (w) { waiting.delete(key); w(d); } else inbox.set(key, d);
}
function receive(key: string): Promise<Float32Array> {
  const d = inbox.get(key);
  if (d) { inbox.delete(key); return Promise.resolve(d); }
  return new Promise((r) => waiting.set(key, r));
}

function onPeer(from: number, e: MessageEvent) {
  const m = e.data;
  if (m.t === 'halo') deliver(`${from}:${m.seq}:${m.tag}`, m.d);
  else if (m.t === 'slab') queue.push(() => solveSlab(m as SlabMsg).then((out) => ports[0].postMessage({ t: 'res', seq: m.seq, d: out, miss: groundMisses(), tiles: tilesLoaded() }, [out.buffer])));
  else if (m.t === 'res') { peerGround[from] = { miss: m.miss, tiles: m.tiles }; const r = results.get(from); results.delete(from); r?.(m.d); }
  else if (m.t === 'shapes') withSlab(() => setShapes(m.F));
  pump();
}

// Work runs one item at a time, in order (a step's halo waits let messages in meanwhile).
const queue: (() => Promise<unknown>)[] = [];
let running = false;
async function pump() {
  if (running) return;
  running = true;
  while (queue.length) {
    try { await queue.shift()!(); } catch (err) {
      // The game gives up on the threads and solves the grains itself.
      console.error('grain thread', id, err);
      ctx.postMessage({ t: 'error', message: String(err) });
      queue.length = 0;
    }
  }
  running = false;
}

function applyGround(ground: GroundMsg) {
  for (const k of [slab, shadow]) {
    if (!k) continue;
    if (k instanceof RustSlab && k.tiled) {
      const t = ground.tiles;
      if (!t) continue;
      for (const d of t.drop) k.dropTile(d);
      for (const x of t.tiles) k.setTile(x.k, x.d);
      if (t.coarse) k.setCoarse(t.coarse.vals, t.coarse.idx ?? undefined);
    } else {
      const H = k.H;
      for (const g of ground.rows) H.set(g.rows, g.z0 * prm.tV);
    }
  }
}
/** Ground reads on this thread that found no tile loaded (they used the coarse grid): should stay 0. */
function groundMisses() { return slab instanceof RustSlab && slab.tiled ? slab.groundMisses : shadow?.tiled ? shadow.groundMisses : 0; }
function tilesLoaded() { return slab instanceof RustSlab && slab.tiled ? slab.tilesLoaded : shadow?.tiled ? shadow.tilesLoaded : 0; }
function setShapes(F: Float32Array) {
  slab!.F = F;
  if (shadow) shadow.F = F;
}

/** ?core=check: is the Rust kernel's slab the same as the TypeScript one's, bit for bit? If not, count it and carry on from the TypeScript's. */
function compare(what: string) {
  const a = slab!, b = shadow!;
  const L = (a.m + a.g) * 4;
  check.passes++;
  let diff = '';
  if (what === 'gather' && a.np !== b.np) diff = `pairs ${a.np} vs ${b.np}`;
  for (const [name, x, y] of [['X', a.X, b.X], ['P', a.P, b.P], ['V', a.V, b.V]] as const) {
    if (diff) break;
    const u = new Uint32Array(x.buffer, x.byteOffset, L), v = new Uint32Array(y.buffer, y.byteOffset, L);
    for (let k = 0; k < L; k++) {
      if (u[k] !== v[k] && !(Number.isNaN(x[k]) && Number.isNaN(y[k]))) { diff = `${name}[${k}] ${x[k]} vs ${y[k]}`; break; }
    }
  }
  if (!diff) return;
  check.diffs++;
  if (!check.first) check.first = `thread ${id} ${what}: ${diff}`;
  b.X.set(a.X.subarray(0, L)); b.P.set(a.P.subarray(0, L)); b.V.set(a.V.subarray(0, L));
}
/** Every kernel pass: on the slab, and in check mode on the shadow too, then compared. */
function pass(what: string, f: (s: Slab | RustSlab) => void) {
  f(slab!);
  if (shadow) { f(shadow); compare(what); }
}

/** Solve one slab through the step's substeps; returns its own grains (x, y, z, age, vx, vy, vz, 0 each). */
/** Time this thread spent in its last slab: solving, and waiting for other threads' halos (ms). */
let lastSolve = 0, lastWait = 0, lastNb = 0;
async function solveSlab(s: SlabMsg): Promise<Float32Array> {
  const S = slab!;
  const t0 = performance.now();
  let wait = 0;
  applyGround(s.ground);
  S.D = s.D; S.nB = s.nB; S.nBed = s.nBed; S.bkOff = s.bkOff; S.bedOff = s.bedOff; S.bedHOff = s.bedHOff;
  const L = s.m + s.g;
  S.ensure(L);
  S.m = s.m; S.g = s.g;
  const st = s.state;
  {
    const X = S.X, V = S.V;
    for (let i = 0; i < L; i++) {
      const a = i * 8, o = i * 4;
      X[o] = st[a]; X[o + 1] = st[a + 1]; X[o + 2] = st[a + 2]; X[o + 3] = st[a + 3];
      V[o] = st[a + 4]; V[o + 1] = st[a + 5]; V[o + 2] = st[a + 6]; V[o + 3] = 0;
    }
  }
  if (shadow) {
    const R = shadow;
    R.D = s.D; R.nB = s.nB; R.nBed = s.nBed; R.bkOff = s.bkOff; R.bedOff = s.bedOff; R.bedHOff = s.bedHOff;
    R.ensure(L); R.m = s.m; R.g = s.g;
    R.X.set(S.X.subarray(0, L * 4)); R.V.set(S.V.subarray(0, L * 4));
  }
  // Where each ghost block starts.
  const recvAt: number[] = [];
  let at = s.m;
  for (const r of s.recv) { recvAt.push(at); at += r.count; }
  for (let sub = 0; sub < s.sub; sub++) {
    pass('predict', (k) => k.predict(s.h));
    pass('hash', (k) => k.buildHash());
    pass('gather', (k) => k.gatherNeighbours(PAIR_MARGIN));
    for (let it = 0; it < prm.iters; it++) {
      pass('contacts', (k) => k.contacts());
      pass('boundary', (k) => k.boundary(sub));
      if (!s.send.length && !s.recv.length) continue;
      const tag = sub * prm.iters + it;
      for (const snd of s.send) {
        const d = new Float32Array(snd.idx.length * 6), X = S.X, P = S.P;
        for (let k = 0; k < snd.idx.length; k++) {
          const o = snd.idx[k] * 4, q = k * 6;
          d[q] = X[o]; d[q + 1] = X[o + 1]; d[q + 2] = X[o + 2];
          d[q + 3] = P[o]; d[q + 4] = P[o + 1]; d[q + 5] = P[o + 2];
        }
        const msg = { t: 'halo', seq: s.seq, tag, d };
        if (snd.to === id) deliver(`${id}:${s.seq}:${tag}`, d); else ports[snd.to].postMessage(msg, [d.buffer]);
      }
      const tw = performance.now();
      const got = await Promise.all(s.recv.map((r) => receive(`${r.from}:${s.seq}:${tag}`)));
      wait += performance.now() - tw;
      got.forEach((d, b) => {
        const base = recvAt[b], X = S.X, P = S.P;
        for (let k = 0; k < s.recv[b].count; k++) {
          const o = (base + k) * 4, q = k * 6;
          X[o] = d[q]; X[o + 1] = d[q + 1]; X[o + 2] = d[q + 2];
          P[o] = d[q + 3]; P[o + 1] = d[q + 4]; P[o + 2] = d[q + 5];
        }
      });
      // The shadow takes the same ghosts.
      if (shadow) { shadow.X.set(S.X.subarray(s.m * 4, L * 4), s.m * 4); shadow.P.set(S.P.subarray(s.m * 4, L * 4), s.m * 4); }
    }
    pass('finish', (k) => k.finish(s.h));
  }
  if (shadow && check.passes - checkSent >= 2000) {
    checkSent = check.passes;
    ctx.postMessage({ t: 'check', id, ...check });
  }
  lastWait = wait; lastSolve = performance.now() - t0 - wait; lastNb = s.m ? S.np / s.m : 0;
  const out = new Float32Array(s.m * 8), X = S.X, V = S.V;
  for (let i = 0; i < s.m; i++) {
    const a = i * 8, o = i * 4;
    out[a] = X[o]; out[a + 1] = X[o + 1]; out[a + 2] = X[o + 2]; out[a + 3] = X[o + 3];
    out[a + 4] = V[o]; out[a + 5] = V[o + 1]; out[a + 6] = V[o + 2];
  }
  return out;
}

// ---------------------------------------------------------------- thread 0: the coordinator

/** Every grain: x, y, z, age | vx, vy, vz, 0. */
let MX = new Float32Array(0), MV = new Float32Array(0);
/** Fewest grains worth a thread of their own (fewer, and the messages cost more than they save). */
const MIN_PER_THREAD = 400;
const BINS = 2048;
const hist = new Int32Array(BINS);
const cum = new Int32Array(BINS + 1);
/** A ghost's work, and a thread's syncing, against a solved grain's (for choosing how many threads). */
const GHOST_COST = 0.3, SYNC_COST = 120;
const binSlab = new Int32Array(BINS);
/** Each grain's reach this step (m): how far it can move. */
let reach = new Float32Array(0);
function ensureReach(n: number) { if (reach.length < n) reach = new Float32Array(Math.max(n, reach.length * 2, 1024)); }

function ensureMaster(n: number) {
  if (MX.length >= n * 4) return;
  const cap = Math.max(n, MX.length / 2, 1024) * 4;
  const x = new Float32Array(cap), v = new Float32Array(cap);
  x.set(MX); v.set(MV); MX = x; MV = v;
}

function applyEdits(D: Float32Array, off: number, nOps: number) {
  for (let k = 0; k < nOps; k++) {
    const o = off + k * OP;
    const t = D[o], i = D[o + 1] * 4, j = D[o + 2] * 4;
    ensureMaster(Math.max(D[o + 1], D[o + 2]) + 1);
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
function solidTravel(m: StepMsg) {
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

async function coordinate(m: StepMsg) {
  const tStart = performance.now();
  ensureMaster(m.n);
  applyEdits(m.D, m.opsOff, m.nOps);
  const n = m.n;
  if (n === 0) {
    applyGround(m.ground);
    if (hasGround(m.ground)) for (let k = 1; k < K; k++) ports[k].postMessage({ t: 'slab-ground', ground: m.ground });
    ctx.postMessage({ t: 'snap', seq: m.seq, n: 0, x: new Float32Array(0), v: new Float32Array(0) });
    return;
  }
  // Slabs along the axis the grains spread most on, cut where each holds n / T of them.
  // Grains touch from 2R apart (pairs are gathered PAIR_MARGIN further), and in the step each moves
  // at most its speed plus what it can gain per substep. A bucket pushing a grain moves it with the
  // steel, faster than its (capped) velocity: so each grain may also move as far as the fastest point
  // of a solid does in the step. Two grains on either side of a cut can meet if they are closer than
  // the base distance plus both their reaches: so a grain is a ghost of the next slab if it is within
  // its own reach plus the fastest grain's of the cut (one grain flying past does not widen every halo).
  const T_step = m.h * m.sub, gain = prm.dvMax * m.sub, sTr = solidTravel(m);
  ensureReach(n);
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
  const msgs: SlabMsg[] = [];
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
    msgs.push({
      t: 'slab', seq: m.seq, h: m.h, sub: m.sub, nB: m.nB, nBed: m.nBed, bkOff: m.bkOff, bedOff: m.bedOff, bedHOff: m.bedHOff,
      D: m.D, ground: m.ground, m: M, g, state, recv, send,
    });
  }
  // Threads not used this step still take the ground's changes.
  for (let k = T; k < K; k++) if (hasGround(m.ground)) ports[k].postMessage({ t: 'slab-ground', ground: m.ground });
  const pending: Promise<Float32Array>[] = [];
  for (let k = 1; k < T; k++) {
    pending.push(new Promise((r) => results.set(k, r)));
    ports[k].postMessage(msgs[k], [msgs[k].state.buffer]);
  }
  const tSplit = performance.now() - tStart;
  const mine = await solveSlab(msgs[0]);
  const outs = [mine, ...(await Promise.all(pending))];
  outs.forEach((d, k) => {
    const l = own[k];
    for (let q = 0; q < l.length; q++) {
      const a = q * 8, o = l[q] * 4;
      MX[o] = d[a]; MX[o + 1] = d[a + 1]; MX[o + 2] = d[a + 2]; MX[o + 3] = d[a + 3];
      MV[o] = d[a + 4]; MV[o + 1] = d[a + 5]; MV[o + 2] = d[a + 6]; MV[o + 3] = 0;
    }
  });
  const x = MX.slice(0, n * 4), v = MV.slice(0, n * 4);
  const stats = { total: performance.now() - tStart, split: tSplit, solve: lastSolve, wait: lastWait, nb: lastNb, m: msgs[0].m, g: msgs[0].g, margin, reachTop, solid: sTr, sub: m.sub, n, core: coreMode,
    groundMisses: groundMisses() + peerGround.reduce((a, p) => a + (p?.miss ?? 0), 0), tilesLoaded: tilesLoaded() };
  ctx.postMessage({ t: 'snap', seq: m.seq, n, x, v, threads: T, stats }, [x.buffer, v.buffer]);
}

ctx.onmessage = (e: MessageEvent) => {
  const m = e.data;
  if (m.t === 'init') {
    id = m.id; K = m.K; prm = m.prm;
    const want: CoreMode = m.core === 'rust' || m.core === 'check' ? m.core : 'js';
    // The whole map's heights (null when the Rust slab is to hold tiles of the ground only), and
    // whether the Rust slab holds tiles (stage 4.1).
    const H: Float32Array | null = m.H;
    const tiled = !!m.tiled;
    // First in the queue: everything after it finds the slab ready.
    queue.push(async () => {
      if (want !== 'js') {
        try {
          const core = await loadCore();
          if (want === 'rust') slab = new RustSlab(core, prm, tiled ? null : H);
          else { slab = new Slab(prm, H!); shadow = new RustSlab(core, prm, tiled ? null : H); }
          coreMode = want;
        } catch (err) {
          // No WebAssembly here (or it failed to start): the TypeScript kernel, which computes the same,
          // if this thread was given the whole map; if not, the game solves the grains itself.
          coreNote = String(err);
          console.warn('grain thread', id, 'Rust core unavailable, using the TypeScript kernel:', err);
          if (!H) throw new Error(`grain thread ${id}: the Rust core did not start and there are no heights for the TypeScript kernel (${coreNote})`);
        }
      }
      slab ??= new Slab(prm, H!);
      ctx.postMessage({ t: 'core', id, mode: coreMode, note: coreNote });
    });
    pump();
    for (const [peer, port] of m.ports as [number, MessagePort][]) {
      ports[peer] = port;
      port.onmessage = (ev) => {
        if (ev.data.t === 'slab-ground') { const g = ev.data.ground; withSlab(() => applyGround(g)); return; }
        onPeer(peer, ev);
      };
    }
  } else if (m.t === 'shapes') {
    withSlab(() => setShapes(m.F));
    for (let k = 1; k < K; k++) ports[k].postMessage({ t: 'shapes', F: m.F });
  } else if (m.t === 'step') {
    queue.push(() => coordinate(m as StepMsg));
    pump();
  }
};
