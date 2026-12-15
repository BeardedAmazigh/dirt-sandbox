// Runs the TypeScript and the Rust slab solvers side by side on the same synthetic scene (bumpy
// ground, a moving bucket with a made-up shape that opens and closes, a truck bed with a heap,
// some grains as ghosts) and compares every array bit for bit after every pass; then times each
// on its own, from the same settled pile. Exits 1 if they differ. Run through run.sh.
import { readFileSync } from 'node:fs';
import { Slab, RustSlab, instantiateCore, TileTracker } from './kernels.mjs';
/* global process */
const REC = 68, tN = 2048, tV = 2049, tCell = 0.25, tHalf = 256;
const prm = { R: 0.08, cellS: 0.19, gy: -9.81, muS: 0.85, muK: 0.55, muG: 0.9, omega: 1, vMax: 6, vFresh: 2, dvMax: 0.5,
  damp: 0.998, plate: 0.06, underFloor: 0.7, iters: 4, tN, tV, tCell, tHalf };
const H = new Float32Array(tV * tV);
for (let z = 0; z < tV; z++) for (let x = 0; x < tV; x++) H[z * tV + x] = 1 + 0.6 * Math.sin(x * 0.05) * Math.cos(z * 0.07) + 0.05 * Math.sin(x * 1.3 + z * 0.7);
let seed = 12345; const rnd = () => ((seed = (seed * 1103515245 + 12345) >>> 0) / 4294967296);

// Bucket shape: a distance field and a mask on a 24 x 24 grid, and a 5-point outline (cf. GranularSim.packShapes).
const gw = 24, gh = 24, res = 0.06;
const F = new Float32Array(16 + gw * gh * 2 + 10);
const fOff = 16, hOff = fOff + gw * gh * 2;
for (let iz = 0; iz < gh; iz++) for (let iy = 0; iy < gw; iy++) {
  const y = iy * res - 0.7, z = iz * res - 0.7, r = Math.hypot(y, z);
  F[fOff + iz * gw + iy] = Math.abs(r - 0.55) - 0.02;            // steel: a curved shell
  F[fOff + gw * gh + iz * gw + iy] = (r < 0.55 ? 1 : 0) | (r < 0.65 ? 2 : 0);
}
const outline = [[-0.6, -0.6], [0.6, -0.6], [0.65, 0.2], [0, 0.65], [-0.65, 0.2]];
outline.forEach(([a, b], k) => { F[hOff + 2 * k] = a; F[hOff + 2 * k + 1] = b; });

function mat(tx, ty, tz, ang) { // column-major rotation about x, then translation
  const c = Math.cos(ang), s = Math.sin(ang);
  return [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, tx, ty, tz, 1];
}
function inv(tx, ty, tz, ang) { const c = Math.cos(ang), s = Math.sin(ang);
  // R^T and -R^T t
  return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, -tx, -(c * ty + s * tz), -(-s * ty + c * tz), 1]; }
function records(step, sub) {
  const nB = 1, nBed = 1, bkOff = 0, bedOff = sub * nB * REC, bedHOff = bedOff + sub * nBed * REC;
  const hx = 8, hz = 8; // heap grid
  const D = new Float32Array(bedHOff + hx * hz);
  for (let s = 0; s < sub; s++) {
    const t = (step * sub + s) / 240, tp = (step * sub + s - 1) / 240;
    const pose = (t) => [Math.sin(t) * 1.5, 1.3 + 0.4 * Math.sin(t * 1.7), Math.cos(t * 0.8) * 1.5, 0.6 * Math.sin(t * 0.9)];
    const o = bkOff + s * REC, P = pose(t), Q = pose(tp);
    D.set(mat(...P), o); D.set(mat(...Q), o + 16); D.set(inv(...P), o + 32);
    D.set([P[0], P[1], P[2], 1.6], o + 48);
    D.set([0, 0.5, -0.7, -0.7], o + 52); D.set([res, gw, gh, step % 400 < 200 ? 0 : 1], o + 56);
    D.set([-0.7, 0.7, -0.7, 0.7], o + 60); D.set([fOff, hOff, 5, 3], o + 64);
    // bed: still, beside the pile
    const b = bedOff + s * REC;
    D.set(mat(3.5, 1.2, 0, 0), b); D.set(mat(3.5, 1.2, 0, 0), b + 16); D.set(inv(3.5, 1.2, 0, 0), b + 32);
    D.set([3.5, 1.2, 0, 3.5], b + 48);
    D.set([1.0, -1.5, -1.2, 1.5], b + 52); D.set([0.1, 0.3, 0.0, 0.8], b + 56);
    D.set([0.9, 0.06, 0.25, 0.375], b + 60); D.set([0, hx, hz, 0], b + 64);
  }
  for (let k = 0; k < hx * hz; k++) D[bedHOff + k] = 0.05 * (k % 3);
  return { D, nB: 1, nBed: 1, bkOff, bedOff, bedHOff };
}
function seedGrains(S, n, gFrac) {
  const g = Math.floor(n * gFrac), m = n - g;
  S.ensure(n); S.m = m; S.g = g;
  const sq = Math.ceil(Math.cbrt(n));
  for (let i = 0; i < n; i++) {
    const a = i % sq, b = Math.floor(i / sq) % sq, c = Math.floor(i / (sq * sq));
    S.X[i * 4] = a * 0.17 - sq * 0.085 + rnd() * 0.01; S.X[i * 4 + 1] = 2.2 + c * 0.17; S.X[i * 4 + 2] = b * 0.17 - sq * 0.085 + rnd() * 0.01; S.X[i * 4 + 3] = rnd() * 0.4;
    S.V[i * 4] = rnd() - 0.5; S.V[i * 4 + 1] = -rnd(); S.V[i * 4 + 2] = rnd() - 0.5; S.V[i * 4 + 3] = 0;
  }
}
function copyState(from, to) { const L = (from.m + from.g) * 4; to.ensure(from.m + from.g); to.m = from.m; to.g = from.g;
  to.X.set(from.X.subarray(0, L)); to.P.set(from.P.subarray(0, L)); to.V.set(from.V.subarray(0, L)); }
function same(a, b, L, what) {
  const ua = new Uint32Array(a.buffer, a.byteOffset, L), ub = new Uint32Array(b.buffer, b.byteOffset, L);
  for (let k = 0; k < L; k++) if (ua[k] !== ub[k] && !(Number.isNaN(a[k]) && Number.isNaN(b[k]))) return `${what}[${k}] js ${a[k]} rust ${b[k]}`;
  return null;
}
const n = Number(process.argv[2] ?? 3000), steps = Number(process.argv[3] ?? 300), gFrac = Number(process.argv[4] ?? 0.1);
const core = await instantiateCore(readFileSync(process.argv[5]), false);
const sub = 2, h = 1 / 60 / sub;

// 1. Lock-step comparison: A TypeScript, B Rust with the whole map, C Rust with tiles of the ground
// (stage 4.1) chosen each step by the game's TileTracker round the grains and solids.
const A = new Slab(prm, H.slice()), B = new RustSlab(core, prm, H), C = new RustSlab(core, prm, null);
A.F = F; B.F = F; C.F = F;
seedGrains(A, n, gFrac); copyState(A, B); copyState(A, C);
const tracker = new TileTracker(tN, tCell, tHalf, (i) => H[i]);
let maxTiles = 0;
function feedTiles(rect) {
  tracker.markGrains(A.X, A.m + A.g);
  const u = tracker.update(rect);
  for (const t of u.tiles) C.setTile(t.k, t.d);
  for (const k of u.drop) C.dropTile(k);
  if (u.coarse) C.setCoarse(u.coarse.vals, u.coarse.idx ?? undefined);
  maxTiles = Math.max(maxTiles, C.tilesLoaded);
}
function dig(st) { // a pit under the pile, as a bucket would cut: the same heights in every copy
  const x0 = 1018, x1 = 1030, z0 = 1012, z1 = 1022;
  for (let z = z0; z <= z1; z++) for (let x = x0; x <= x1; x++) { const v = H[z * tV + x] - 0.002 * st; H[z * tV + x] = v; A.H[z * tV + x] = v; B.H[z * tV + x] = v; }
  return [x0, z0, x1, z1];
}
let bad = null, passes = 0, pairs = 0;
const check = (what) => { passes++; const L = (A.m + A.g) * 4;
  bad ??= same(A.X, B.X, L, what + ' X') ?? same(A.P, B.P, L, what + ' P') ?? same(A.V, B.V, L, what + ' V');
  bad ??= same(A.X, C.X, L, what + ' tiles X') ?? same(A.P, C.P, L, what + ' tiles P') ?? same(A.V, C.V, L, what + ' tiles V');
  if (bad) throw new Error(bad); };
try {
  for (let st = 0; st < steps; st++) {
    const r = records(st, sub);
    feedTiles(st >= steps / 2 && st % 10 === 0 ? dig(st) : null);
    for (let b = 0; b < 2; b++) tracker.mark(r.D[b === 0 ? r.bkOff + 48 : r.bedOff + 48], r.D[b === 0 ? r.bkOff + 50 : r.bedOff + 50], r.D[(b === 0 ? r.bkOff : r.bedOff) + 51]);
    for (const S of [A, B, C]) { S.D = r.D; S.nB = r.nB; S.nBed = r.nBed; S.bkOff = r.bkOff; S.bedOff = r.bedOff; S.bedHOff = r.bedHOff; }
    for (let s = 0; s < sub; s++) {
      A.predict(h); B.predict(h); C.predict(h); check(`step ${st} sub ${s} predict`);
      A.buildHash(); B.buildHash(); C.buildHash();
      A.gatherNeighbours(0.03); B.gatherNeighbours(0.03); C.gatherNeighbours(0.03);
      if (A.np !== B.np || A.np !== C.np) throw new Error(`step ${st} pairs js ${A.np} rust ${B.np} tiles ${C.np}`);
      pairs += A.np;
      for (let it = 0; it < prm.iters; it++) {
        A.contacts(); B.contacts(); C.contacts(); check(`step ${st} sub ${s} it ${it} contacts`);
        A.boundary(s); B.boundary(s); C.boundary(s); check(`step ${st} sub ${s} it ${it} boundary`);
      }
      A.finish(h); B.finish(h); C.finish(h); check(`step ${st} sub ${s} finish`);
    }
  }
} catch (e) { bad = e.message; }
// How far the pile got (so the test is not of grains at rest only).
let lo = 1e9, hi = -1e9, inBed = 0, nan = 0; for (let i = 0; i < A.m; i++) { const y = A.X[i * 4 + 1]; if (Number.isNaN(y)) nan++; lo = Math.min(lo, y); hi = Math.max(hi, y); if (A.X[i * 4] > 2.5 && Math.abs(A.X[i * 4 + 2]) < 1.5 && y > 1.2) inBed++; }
console.log(JSON.stringify({ tilesLoadedMax: maxTiles, tileMB: +(maxTiles * 65 * 65 * 4 / 1048576).toFixed(2), wholeMapMB: +(tV * tV * 4 / 1048576).toFixed(1), groundMisses: C.groundMisses }));
console.log(JSON.stringify({ n, steps, passes, avgPairsPerGrain: +(pairs / (steps * sub) / A.m).toFixed(2), identical: !bad, firstDifference: bad, pileY: [+lo.toFixed(2), +hi.toFixed(2)], grainsOnBed: inBed, nan }));

// 2. Timing, each alone, from the same start (a settled pile from step 1, the bucket keeps moving).
function time(S, label) {
  const T = { predict: 0, hash: 0, gather: 0, contacts: 0, boundary: 0, finish: 0 };
  const t0 = performance.now();
  for (let st = steps; st < steps + 200; st++) {
    const r = records(st, sub);
    S.D = r.D; S.nB = r.nB; S.nBed = r.nBed; S.bkOff = r.bkOff; S.bedOff = r.bedOff; S.bedHOff = r.bedHOff;
    for (let s = 0; s < sub; s++) {
      let t = performance.now(), u;
      S.predict(h); u = performance.now(); T.predict += u - t; t = u;
      S.buildHash(); u = performance.now(); T.hash += u - t; t = u;
      S.gatherNeighbours(0.03); u = performance.now(); T.gather += u - t; t = u;
      for (let it = 0; it < prm.iters; it++) {
        S.contacts(); u = performance.now(); T.contacts += u - t; t = u;
        S.boundary(s); u = performance.now(); T.boundary += u - t; t = u;
      }
      S.finish(h); T.finish += performance.now() - t;
    }
  }
  const total = performance.now() - t0;
  const per = Object.fromEntries(Object.entries(T).map(([k, v]) => [k, +(v / 200).toFixed(3)]));
  return { label, msPerStep: +(total / 200).toFixed(3), ...per };
}
const start = new Slab(prm, H.slice()); start.F = F; copyState(A, start);
const runs = [];
for (let rep = 0; rep < 3; rep++) {
  const J = new Slab(prm, H.slice()); J.F = F; copyState(start, J);
  const Rr = new RustSlab(core, prm, H); Rr.F = F; copyState(start, Rr);
  const Rt = new RustSlab(core, prm, null); Rt.F = F; copyState(start, Rt);
  const tt = new TileTracker(tN, tCell, tHalf, (i) => H[i]); tt.mark(0, 0, 20);
  const u = tt.update(null); for (const t of u.tiles) Rt.setTile(t.k, t.d); Rt.setCoarse(u.coarse.vals);
  runs.push(time(J, 'js'), time(Rr, 'rust'), time(Rt, 'rust-tiles'));
}
const best = (l) => runs.filter((r) => r.label === l).sort((a, b) => a.msPerStep - b.msPerStep)[0];
const j = best('js'), r = best('rust'), rt = best('rust-tiles');
console.log(JSON.stringify(j)); console.log(JSON.stringify(r)); console.log(JSON.stringify(rt));
console.log(`speed-up ${(j.msPerStep / r.msPerStep).toFixed(2)}x (whole map), ${(j.msPerStep / rt.msPerStep).toFixed(2)}x (tiles)`);
if (bad || C.groundMisses) process.exit(1);
