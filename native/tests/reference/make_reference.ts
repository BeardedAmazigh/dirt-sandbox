// Records what the browser game's own simulation code computes, for the native build's tests to
// compare against: (1) Rapier, as @dimforge/rapier3d-compat 0.21 runs in the browser; (2) the soil
// grains' slab solver, src/sim/grainSlab.ts. Each file holds the scene's inputs and the results,
// so the native test feeds exactly the same numbers. Run: native/tests/reference/make.sh
/* global process */
import RAPIER from '@dimforge/rapier3d-compat';
import { writeFileSync } from 'node:fs';
import { Slab } from '../../../src/sim/grainSlab';

const out: number[] = [];
const f32 = (x: number) => Math.fround(x);
const put = (...a: number[]) => { for (const x of a) out.push(f32(x)); };
let seed = 2024;
const rnd = () => ((seed = (seed * 1103515245 + 12345) >>> 0) / 4294967296);

// ---- 1. Rapier: a terrain tile and a pile of balls and boxes dropped on it, then rays.
await RAPIER.init();
{
  out.length = 0;
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.timestep = 1 / 60;
  const nr = 32, nc = 32, scale = { x: 8, y: 1, z: 8 };
  const hts = new Float32Array((nr + 1) * (nc + 1));
  for (let c = 0; c <= nc; c++) for (let r = 0; r <= nr; r++) hts[c * (nr + 1) + r] = 0.3 * Math.sin(r * 0.4) * Math.cos(c * 0.3);
  const ground = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, 0, 0));
  world.createCollider(RAPIER.ColliderDesc.heightfield(nr, nc, hts, scale).setFriction(0.9), ground);
  put(nr, nc, scale.x, scale.y, scale.z); for (const h of hts) put(h);
  const N = 24, bodies: RAPIER.RigidBody[] = [];
  put(N);
  for (let i = 0; i < N; i++) {
    const box = i % 2, half = box ? [0.3, 0.2, 0.25] : [0.2, 0, 0];
    const pos = [((i % 6) - 2.5) * 0.9 + rnd() * 0.1, 1.5 + Math.floor(i / 6) * 0.8, (((i / 6) | 0) - 1.5) * 0.9 + rnd() * 0.1];
    let q = [rnd() - 0.5, rnd() - 0.5, rnd() - 0.5, 1];
    const l = Math.hypot(...q); q = q.map((v) => f32(v / l));
    const vel = [rnd() - 0.5, 0, rnd() - 0.5];
    const b = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(pos[0], pos[1], pos[2])
      .setRotation({ x: q[0], y: q[1], z: q[2], w: q[3] }).setLinvel(vel[0], vel[1], vel[2]));
    const cd = (box ? RAPIER.ColliderDesc.cuboid(half[0], half[1], half[2]) : RAPIER.ColliderDesc.ball(half[0]))
      .setDensity(1 + i * 0.1).setFriction(0.6).setRestitution(0.1);
    world.createCollider(cd, b);
    bodies.push(b);
    put(box, ...half, ...pos, ...q, ...vel, 1 + i * 0.1, 0.6, 0.1);
  }
  const SNAP = 10, EVERY = 30;
  put(SNAP, EVERY);
  for (let s = 0; s < SNAP; s++) {
    for (let k = 0; k < EVERY; k++) world.step();
    for (const b of bodies) { const t = b.translation(), r = b.rotation(); put(t.x, t.y, t.z, r.x, r.y, r.z, r.w); }
  }
  const NR = 16;
  put(NR);
  for (let k = 0; k < NR; k++) {
    const o = [((k % 4) - 1.5) * 1.1, 5, ((k >> 2) - 1.5) * 1.1], d = [0, -1, 0];
    const hit = world.castRay(new RAPIER.Ray({ x: o[0], y: o[1], z: o[2] }, { x: d[0], y: d[1], z: d[2] }), 10, true);
    put(...o, ...d, hit ? hit.timeOfImpact : -1);
  }
  writeFileSync(process.argv[2] + '/rapier_ref.f32', Buffer.from(new Float32Array(out).buffer));
  console.log('rapier_ref.f32', out.length, 'floats');
}

// ---- 2. The grain slab solver: a pile on bumpy ground, a moving bucket, a truck bed (as engine/check/compare.mjs).
{
  out.length = 0;
  const REC = 68, tN = 128, tV = 129, tCell = 0.25, tHalf = 16;
  const prm = { R: 0.08, cellS: 0.19, gy: -9.81, muS: 0.85, muK: 0.55, muG: 0.9, omega: 1, vMax: 6, vFresh: 2, dvMax: 0.5,
    damp: 0.998, plate: 0.06, underFloor: 0.7, iters: 4, tN, tV, tCell, tHalf };
  const H = new Float32Array(tV * tV);
  for (let z = 0; z < tV; z++) for (let x = 0; x < tV; x++) H[z * tV + x] = 1 + 0.6 * Math.sin(x * 0.05) * Math.cos(z * 0.07) + 0.05 * Math.sin(x * 1.3 + z * 0.7);
  const gw = 24, gh = 24, res = 0.06;
  const F = new Float32Array(16 + gw * gh * 2 + 10);
  const fOff = 16, hOff = fOff + gw * gh * 2;
  for (let iz = 0; iz < gh; iz++) for (let iy = 0; iy < gw; iy++) {
    const y = iy * res - 0.7, z = iz * res - 0.7, r = Math.hypot(y, z);
    F[fOff + iz * gw + iy] = Math.abs(r - 0.55) - 0.02;
    F[fOff + gw * gh + iz * gw + iy] = (r < 0.55 ? 1 : 0) | (r < 0.65 ? 2 : 0);
  }
  [[-0.6, -0.6], [0.6, -0.6], [0.65, 0.2], [0, 0.65], [-0.65, 0.2]].forEach(([a, b], k) => { F[hOff + 2 * k] = a; F[hOff + 2 * k + 1] = b; });
  const mat = (tx: number, ty: number, tz: number, ang: number) => { const c = Math.cos(ang), s = Math.sin(ang); return [1, 0, 0, 0, 0, c, s, 0, 0, -s, c, 0, tx, ty, tz, 1]; };
  const inv = (tx: number, ty: number, tz: number, ang: number) => { const c = Math.cos(ang), s = Math.sin(ang); return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, -tx, -(c * ty + s * tz), -(-s * ty + c * tz), 1]; };
  const sub = 2, h = 1 / 60 / sub;
  const records = (step: number) => {
    const bkOff = 0, bedOff = sub * REC, bedHOff = bedOff + sub * REC, hx = 8, hz = 8;
    const D = new Float32Array(bedHOff + hx * hz);
    for (let s = 0; s < sub; s++) {
      const t = (step * sub + s) / 240, tp = (step * sub + s - 1) / 240;
      const pose = (t: number): [number, number, number, number] => [Math.sin(t) * 1.5, 1.3 + 0.4 * Math.sin(t * 1.7), Math.cos(t * 0.8) * 1.5, 0.6 * Math.sin(t * 0.9)];
      const o = bkOff + s * REC, P = pose(t), Q = pose(tp);
      D.set(mat(...P), o); D.set(mat(...Q), o + 16); D.set(inv(...P), o + 32);
      D.set([P[0], P[1], P[2], 1.6], o + 48);
      D.set([0, 0.5, -0.7, -0.7], o + 52); D.set([res, gw, gh, step % 400 < 200 ? 0 : 1], o + 56);
      D.set([-0.7, 0.7, -0.7, 0.7], o + 60); D.set([fOff, hOff, 5, 3], o + 64);
      const b = bedOff + s * REC;
      D.set(mat(3.5, 1.2, 0, 0), b); D.set(mat(3.5, 1.2, 0, 0), b + 16); D.set(inv(3.5, 1.2, 0, 0), b + 32);
      D.set([3.5, 1.2, 0, 3.5], b + 48);
      D.set([1.0, -1.5, -1.2, 1.5], b + 52); D.set([0.1, 0.3, 0.0, 0.8], b + 56);
      D.set([0.9, 0.06, 0.25, 0.375], b + 60); D.set([0, hx, hz, 0], b + 64);
    }
    for (let k = 0; k < hx * hz; k++) D[bedHOff + k] = 0.05 * (k % 3);
    return { D, bkOff, bedOff, bedHOff };
  };
  const S = new Slab(prm, H);
  S.F = F;
  const n = 800, g = 80, m = n - g, steps = 100;
  S.ensure(n); S.m = m; S.g = g;
  const sq = Math.ceil(Math.cbrt(n));
  for (let i = 0; i < n; i++) {
    const a = i % sq, b = Math.floor(i / sq) % sq, c = Math.floor(i / (sq * sq));
    S.X[i * 4] = a * 0.17 - sq * 0.085 + rnd() * 0.01; S.X[i * 4 + 1] = 2.2 + c * 0.17; S.X[i * 4 + 2] = b * 0.17 - sq * 0.085 + rnd() * 0.01; S.X[i * 4 + 3] = rnd() * 0.4;
    S.V[i * 4] = rnd() - 0.5; S.V[i * 4 + 1] = -rnd(); S.V[i * 4 + 2] = rnd() - 0.5; S.V[i * 4 + 3] = 0;
  }
  // Header: params, ground, shape, grains in.
  put(prm.R, prm.cellS, prm.gy, prm.muS, prm.muK, prm.muG, prm.vMax, prm.vFresh, prm.dvMax, prm.damp, prm.plate, prm.underFloor, tN, tV, tCell, tHalf);
  put(sub, h * 1e6, prm.iters, 0.03, steps, m, g);
  for (const v of H) put(v);
  put(F.length); for (const v of F) put(v);
  for (let i = 0; i < n * 4; i++) put(S.X[i]);
  for (let i = 0; i < n * 4; i++) put(S.V[i]);
  const pairs: number[] = [];
  for (let st = 0; st < steps; st++) {
    const r = records(st);
    S.D = r.D; S.nB = 1; S.nBed = 1; S.bkOff = r.bkOff; S.bedOff = r.bedOff; S.bedHOff = r.bedHOff;
    put(r.D.length, r.bkOff, r.bedOff, r.bedHOff); for (const v of r.D) put(v);
    for (let s = 0; s < sub; s++) {
      S.predict(h); S.buildHash(); S.gatherNeighbours(0.03); pairs.push(S.np);
      for (let it = 0; it < prm.iters; it++) { S.contacts(); S.boundary(s); }
      S.finish(h);
    }
  }
  put(pairs.length, ...pairs);
  for (const A of [S.X, S.P, S.V]) for (let i = 0; i < n * 4; i++) put(A[i]);
  writeFileSync(process.argv[2] + '/slab_ref.f32', Buffer.from(new Float32Array(out).buffer));
  console.log('slab_ref.f32', out.length, 'floats');
}
