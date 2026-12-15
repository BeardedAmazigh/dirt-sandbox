// The coordinator (stage 4.2): the TypeScript one (coordPlan.ts) and the Rust core's, run on the
// same steps (grains added, moved, given velocities and spilling; a moving bucket and a bed; 1 to 8
// threads), their plans, every slab's grains and the master copy compared bit for bit. Also
// Math.hypot (V8's, which the core copies) on random arguments. Exits 1 on any difference.
/* global process */
import { readFileSync } from 'node:fs';
import { JsCoordinator, RustCoordinator, instantiateCore } from './kernels.mjs';

const core = await instantiateCore(readFileSync(process.argv[2]), false);
let seed = 777; const rnd = () => ((seed = (seed * 1103515245 + 12345) >>> 0) / 4294967296);
let bad = null;
const fail = (m) => { bad ??= m; };

// 1. hypot
let hy = 0;
for (let k = 0; k < 1_000_000 && !bad; k++) {
  const sc = [1e-6, 1e-2, 1, 30, 1e5][k % 5];
  const a = (rnd() - 0.5) * sc, b = (rnd() - 0.5) * sc * (k % 7 === 0 ? 1e-9 : 1), c = (rnd() - 0.5) * sc, n = 2 + (k % 2);
  const js = n === 2 ? Math.hypot(a, b) : Math.hypot(a, b, c), rs = core.exports.js_hypot(a, b, c, n);
  if (!Object.is(js, rs)) fail(`hypot(${a}, ${b}${n === 3 ? `, ${c}` : ''}) js ${js} rust ${rs}`);
  hy++;
}
for (const v of [[0, 0], [3, 4], [Infinity, NaN], [NaN, 1], [-0, 0], [1e308, 1e308], [5e-324, 5e-324]]) {
  if (!Object.is(Math.hypot(...v), core.exports.js_hypot(v[0], v[1], 0, 2))) fail(`hypot(${v}) differs`);
}

// 2. coordinators
const prm = { R: 0.08, vMax: 6, dvMax: 0.5 };
const J = new JsCoordinator(prm), R = new RustCoordinator(core, prm);
const REC = 68, OP = 12;
const bits = (a) => new Uint32Array(a.buffer, a.byteOffset, a.length);
function sameF(a, b, what) {
  if (a.length !== b.length) return fail(`${what}: length ${a.length} vs ${b.length}`);
  const x = bits(a), y = bits(b);
  for (let k = 0; k < x.length; k++) if (x[k] !== y[k]) return fail(`${what}[${k}]: ${a[k]} vs ${b[k]}`);
}
let n = 0, steps = 0, slabsSeen = 0, maxT = 0, ghostsSeen = 0;
for (let st = 0; st < 400 && !bad; st++) {
  const sub = 1 + (st % 3), nB = 1, nBed = 1, bkOff = 0, recs = sub * (nB + nBed);
  const ops = [];
  // Pour at two spots, now and then remove some grains (moving the last down into the gap), set velocities, spill.
  const add = st < 250 ? 40 + Math.floor(rnd() * 60) : 0;
  for (let k = 0; k < add; k++) {
    const site = rnd() < 0.7 ? 0 : 1;
    ops.push([1, n, 0, 0, (site ? 30 : 0) + (rnd() - 0.5) * 6, 2 + rnd(), (rnd() - 0.5) * (site ? 2 : 6), 0, (rnd() - 0.5) * 3, -rnd(), (rnd() - 0.5) * 3, 0]);
    n++;
  }
  if (st % 5 === 4) for (let k = 0; k < 20 && n > 1; k++) { const i = Math.floor(rnd() * (n - 1)); ops.push([2, i, n - 1, 0, 0, 0, 0, 0, 0, 0, 0, 0]); n--; }
  for (let k = 0; k < 10 && n > 0; k++) ops.push([3, Math.floor(rnd() * n), 0, 0, 0, 0, 0, 0, (rnd() - 0.5) * 8, rnd() * 3, (rnd() - 0.5) * 8, 0]);
  for (let k = 0; k < 10 && n > 0; k++) ops.push([4, Math.floor(rnd() * n), 0, 0, 0, 0, 0, 0, 0.5 + rnd(), 0, 0, 0]);
  const opsOff = recs * REC;
  const D = new Float32Array(opsOff + ops.length * OP);
  for (let r = 0; r < recs; r++) {
    const o = r * REC, t = st * 0.05 + r * 0.01;
    for (let c = 0; c < 16; c++) { D[o + c] = c % 5 === 0 ? Math.cos(t) : 0; D[o + 16 + c] = c % 5 === 0 ? Math.cos(t - 0.02) : 0; }
    D[o + 12] = Math.sin(t) * 3; D[o + 28] = Math.sin(t - 0.02) * 3; D[o + 13] = 1.5; D[o + 29] = 1.5;
    D[o + 51] = 1.2 + 0.3 * (r % 2);
  }
  ops.forEach((op, k) => D.set(op, opsOff + k * OP));
  const step = { n, h: 1 / 120, sub, nB, nBed, bkOff, nOps: ops.length, opsOff, D };
  const K = 1 + (st % 8);
  const pj = J.plan(step, K), pr = R.plan(step, K);
  steps++;
  if (!pj || !pr) { if (!!pj !== !!pr) fail(`step ${st}: plan null mismatch`); continue; }
  if (pj.T !== pr.T) { fail(`step ${st}: T ${pj.T} vs ${pr.T}`); break; }
  for (const f of ['margin', 'reachTop', 'solid']) if (!Object.is(pj[f], pr[f])) fail(`step ${st}: ${f} ${pj[f]} vs ${pr[f]}`);
  maxT = Math.max(maxT, pj.T);
  for (let k = 0; k < pj.T; k++) {
    const a = pj.slabs[k], b = pr.slabs[k];
    slabsSeen++; ghostsSeen += a.g;
    if (a.m !== b.m || a.g !== b.g) fail(`step ${st} slab ${k}: m/g ${a.m}/${a.g} vs ${b.m}/${b.g}`);
    if (JSON.stringify(a.recv) !== JSON.stringify(b.recv)) fail(`step ${st} slab ${k}: recv differs`);
    if (JSON.stringify(a.send.map((x) => [x.to, [...x.idx]])) !== JSON.stringify(b.send.map((x) => [x.to, [...x.idx]]))) fail(`step ${st} slab ${k}: send differs`);
    sameF(a.state, b.state, `step ${st} slab ${k} state`);
  }
  // "Solve": each slab's own grains fall a little and drift (the same for both), then gather.
  for (let k = 0; k < pj.T; k++) {
    const s = pj.slabs[k], d = new Float32Array(s.m * 8);
    for (let i = 0; i < s.m; i++) {
      for (let c = 0; c < 8; c++) d[i * 8 + c] = s.state[i * 8 + c];
      d[i * 8 + 1] = Math.max(0.1, d[i * 8 + 1] - 0.05); d[i * 8] += 0.01 * Math.sin(i); d[i * 8 + 3] += 1 / 60;
      d[i * 8 + 5] -= 0.1;
    }
    J.take(k, d); R.take(k, d);
  }
  const sj = J.snapshot(n), sr = R.snapshot(n);
  sameF(sj.x, sr.x, `step ${st} master x`); sameF(sj.v, sr.v, `step ${st} master v`);
}
// 3. timing: planning a step of 12,000 grains for 6 threads, each alone
function timePlan(C) {
  const m = 12000, D = new Float32Array(2 * REC + m * OP);
  for (let i = 0; i < m; i++) D.set([1, i, 0, 0, (rnd() - 0.5) * 40, 1 + rnd(), (rnd() - 0.5) * 8, 0, rnd() - 0.5, 0, rnd() - 0.5, 0], 2 * REC + i * OP);
  D[51] = 1; D[REC + 51] = 1;
  C.plan({ n: m, h: 1 / 120, sub: 1, nB: 1, nBed: 1, bkOff: 0, nOps: m, opsOff: 2 * REC, D }, 6);
  const step = { n: m, h: 1 / 120, sub: 2, nB: 1, nBed: 0, bkOff: 0, nOps: 0, opsOff: 0, D: D.subarray(0, 2 * REC) };
  let best = 1e9;
  for (let r = 0; r < 5; r++) {
    const t0 = performance.now();
    for (let k = 0; k < 20; k++) { const p = C.plan(step, 6); for (let s = 0; s < p.T; s++) C.take(s, p.slabs[s].state.subarray(0, p.slabs[s].m * 8)); C.snapshot(m); }
    best = Math.min(best, (performance.now() - t0) / 20);
  }
  return best;
}
const tj = timePlan(new JsCoordinator(prm)), tr = timePlan(new RustCoordinator(core, prm));
console.log(JSON.stringify({ hypotCompared: hy, steps, slabsCompared: slabsSeen, maxThreads: maxT, ghostsCompared: ghostsSeen, grainsAtEnd: n, identical: !bad, firstDifference: bad }));
console.log(JSON.stringify({ coordinatorMsPerStep12k6T: { js: +tj.toFixed(3), rust: +tr.toFixed(3), speedup: +(tj / tr).toFixed(2) } }));
if (bad) process.exit(1);
