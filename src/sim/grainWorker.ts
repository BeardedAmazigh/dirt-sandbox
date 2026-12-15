/// <reference lib="webworker" />
import { Slab, SlabParams } from './grainSlab';
import { RustCoordinator, RustSlab } from './rustSlab';
import { JsCoordinator, type Coordinator, type Plan } from './coordPlan';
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

/**
 * Thread 0 keeps every grain and plans each step's slabs (coordPlan.ts): in TypeScript, or with
 * ?core=rust in the Rust core (stage 4.2), which plans the same slabs bit for bit. ?core=check runs
 * both and compares their plans and their copies of every grain.
 */
let C: Coordinator | null = null;
let coordShadow: RustCoordinator | null = null;
const sameBits = (a: Float32Array, b: Float32Array) => {
  if (a.length !== b.length) return false;
  const u = new Uint32Array(a.buffer, a.byteOffset, a.length), v = new Uint32Array(b.buffer, b.byteOffset, b.length);
  for (let k = 0; k < u.length; k++) if (u[k] !== v[k] && !(Number.isNaN(a[k]) && Number.isNaN(b[k]))) return false;
  return true;
};
function coordDiff(what: string) {
  check.diffs++;
  if (!check.first) check.first = `coordinator ${what}`;
}
/** ?core=check: are the two coordinators' plans the same? */
function comparePlans(a: Plan | null, b: Plan | null, seq: number) {
  check.passes++;
  if (!a || !b) { if (a !== b) coordDiff(`step ${seq}: one plan is empty`); return; }
  if (a.T !== b.T) return coordDiff(`step ${seq}: ${a.T} vs ${b.T} slabs`);
  for (const f of ['margin', 'reachTop', 'solid'] as const) if (!Object.is(a[f], b[f])) return coordDiff(`step ${seq}: ${f} ${a[f]} vs ${b[f]}`);
  for (let k = 0; k < a.T; k++) {
    const x = a.slabs[k], y = b.slabs[k];
    if (x.m !== y.m || x.g !== y.g) return coordDiff(`step ${seq} slab ${k}: ${x.m}+${x.g} vs ${y.m}+${y.g} grains`);
    if (JSON.stringify(x.recv) !== JSON.stringify(y.recv)) return coordDiff(`step ${seq} slab ${k}: ghost blocks differ`);
    if (x.send.length !== y.send.length || x.send.some((s, j) => s.to !== y.send[j].to || s.idx.length !== y.send[j].idx.length || s.idx.some((v, q) => v !== y.send[j].idx[q]))) return coordDiff(`step ${seq} slab ${k}: sends differ`);
    if (!sameBits(x.state, y.state)) return coordDiff(`step ${seq} slab ${k}: grains differ`);
  }
}

async function coordinate(m: StepMsg) {
  const tStart = performance.now();
  const step = { n: m.n, h: m.h, sub: m.sub, nB: m.nB, nBed: m.nBed, bkOff: m.bkOff, nOps: m.nOps, opsOff: m.opsOff, D: m.D };
  const plan = C!.plan(step, K);
  if (coordShadow) comparePlans(plan, coordShadow.plan(step, K), m.seq);
  const n = m.n;
  if (!plan) {
    applyGround(m.ground);
    if (hasGround(m.ground)) for (let k = 1; k < K; k++) ports[k].postMessage({ t: 'slab-ground', ground: m.ground });
    ctx.postMessage({ t: 'snap', seq: m.seq, n: 0, x: new Float32Array(0), v: new Float32Array(0) });
    return;
  }
  const T = plan.T;
  const msgs: SlabMsg[] = plan.slabs.map((s) => ({
    t: 'slab', seq: m.seq, h: m.h, sub: m.sub, nB: m.nB, nBed: m.nBed, bkOff: m.bkOff, bedOff: m.bedOff, bedHOff: m.bedHOff,
    D: m.D, ground: m.ground, m: s.m, g: s.g, state: s.state, recv: s.recv, send: s.send,
  }));
  const m0 = msgs[0].m, g0 = msgs[0].g;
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
  const tGather = performance.now();
  outs.forEach((d, k) => { C!.take(k, d); coordShadow?.take(k, d); });
  const { x, v } = C!.snapshot(n);
  if (coordShadow) {
    const r = coordShadow.master(n);
    check.passes++;
    if (!sameBits(x, r.x) || !sameBits(v, r.v)) coordDiff(`step ${m.seq}: copies of every grain differ after gathering`);
  }
  const gather = performance.now() - tGather;
  const stats = { total: performance.now() - tStart, split: tSplit, gather, solve: lastSolve, wait: lastWait, nb: lastNb, m: m0, g: g0,
    margin: plan.margin, reachTop: plan.reachTop, solid: plan.solid, sub: m.sub, n, core: coreMode,
    coordinator: C instanceof RustCoordinator ? 'rust' : 'js',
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
          // Thread 0's coordinator: the Rust core's, or in check mode the TypeScript one with the Rust beside it.
          if (id === 0) {
            if (want === 'rust') C = new RustCoordinator(core, prm);
            else coordShadow = new RustCoordinator(core, prm);
          }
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
      if (id === 0) C ??= new JsCoordinator(prm);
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
