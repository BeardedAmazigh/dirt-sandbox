// Reference data for the native game loop (sim::World): the browser's own pieces on the real map, run in
// the browser's own order (src/main.ts physicsStep and frame): what drives the ground, grains.step,
// world.step, terrain.relax(4) every fixed step (at most two a frame, from the frame's dt); then per frame
// Terrain.update (the changed surface handed to the water, collider tiles rebuilt at most every 0.1 s).
// The ground reads "under water" from the starting water (WaterSim.depthAt > 0.08), which is not stepped
// here: the native loop leaves the water to the GPU.
//
// The scene, on a river bank: a trench dug from the land towards the water, its spoil heaped beside it
// (it slumps, as mud where it is under water); grains poured onto the spoil (they land, settle and bake
// into the ground); bodies dropped along the trench and later into it (Rapier on the colliders the
// digging keeps changing). Every call the scene makes is recorded with its result, so the native test
// replays the very same calls.
//
// Writes data/world_ref.f64 (f64 values): magic 'WLD1', frames, steps; site x, z, toward-water z sign,
// window x0, z0, W (vertices); then per frame: dt, steps run, and per step: ops (count, then code and
// arguments and result each), bodies (count, 7 pose values each), grains (count, hash of positions),
// window hash (soil then loose); then the frame's surface rectangle (x0, z0, x1, z1, or -1). At the
// end: the total material, the grains' positions, the window's soil and loose.
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { writeFileSync } from 'node:fs';
import { Terrain, N, CELL, HALF } from '../../../src/terrain';
import { Clods } from '../../../src/dirt';
import { GranularSim } from '../../../src/granular';
import { WaterSim } from '../../../src/water';
import { S as WS, WC } from '../../../src/sim/waterCore';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';

const K = 4, STEPS = 600, PHYSICS_DT = 1 / 60, V = N + 1, W = 160;
const DTS = [1 / 60, 1 / 60, 1 / 30, 1 / 144, 1 / 75, 0.05, 1 / 60, 0.12, 1 / 90, 1 / 60, 1 / 40];

await RAPIER.init();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
world.timestep = PHYSICS_DT;
const t0 = Date.now();
const T = new Terrain(world);
const water = new WaterSim(T);
T.submerged = (ix, iz) => water.depthAt(ix * CELL - HALF, iz * CELL - HALF) > 0.08;
console.log(`terrain and water built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

// The site: a river cell well under water, then out across the bank to dry land.
let site: { x: number; z: number; dir: number } | null = null;
search: for (let a = WS / 2 - 120; a < WS / 2 + 120; a += 16) for (let b = 40; b < WS - 40; b++) {
  const i = b * WS + a;
  if (water.depth[i] < 0.5) continue;
  for (const dir of [1, -1]) {
    let k = b;
    while (k > 0 && k < WS - 1 && water.depth[k * WS + a] > 0) k += dir;
    // Dry for 12 m beyond the edge, and not steep.
    let ok = true;
    for (let j = 0; j < 24 && ok; j++) ok = water.depth[(k + dir * j) * WS + a] === 0;
    if (!ok) continue;
    const x = (a + 0.5) * WC - HALF, z = (k + 0.5) * WC - HALF + dir * 6;
    if (Math.abs(T.heightAt(x, z + dir * 3) - T.heightAt(x, z - dir * 3)) > 1.5) continue;
    site = { x, z, dir: -dir }; // dir: towards the water, along z
    break search;
  }
}
if (!site) throw new Error('no river bank found');
const ix0 = Math.round((site.x + HALF) / CELL) - W / 2, iz0 = Math.round((site.z + HALF) / CELL) - W / 2;
console.log(`site (${site.x.toFixed(2)}, ${site.z.toFixed(2)}), water towards ${site.dir > 0 ? '+' : '-'}z`);

const scene = new THREE.Scene();
const clods = new Clods(scene, T);
const sim = new GranularSim(scene, T, clods, null, 'main');
const SS = sim as unknown as Record<string, unknown>;
SS.gpu = new SyncGrains(T, (SS.solverParams as () => GpuParams).call(sim), K); SS.solver = 'cpu';

let seed = 1234567;
const rnd = () => { seed = (seed + 0x6d2b79f5) | 0; let t = seed; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const f32 = Math.fround;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const bodies: RAPIER.RigidBody[] = [];

function addBody(ops: number[], box: number, x: number, y: number, z: number) {
  let q = [rnd() - 0.5, rnd() - 0.5, rnd() - 0.5, 1];
  const l = Math.hypot(...q); q = q.map((v) => f32(v / l));
  const vel = [f32(rnd() - 0.5), 0, f32(rnd() - 0.5)];
  const half = box ? [0.3, 0.2, 0.25] : [0.22, 0, 0];
  const density = f32(1 + bodies.length * 0.1), friction = f32(0.6), restitution = f32(0.1);
  const b = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(f32(x), f32(y), f32(z))
    .setRotation({ x: q[0], y: q[1], z: q[2], w: q[3] }).setLinvel(vel[0], vel[1], vel[2]));
  world.createCollider((box ? RAPIER.ColliderDesc.cuboid(half[0], half[1], half[2]) : RAPIER.ColliderDesc.ball(half[0]))
    .setDensity(density).setFriction(friction).setRestitution(restitution), b);
  bodies.push(b);
  ops.push(3, box, f32(x), f32(y), f32(z), ...q, ...vel, ...half.map(f32), density, friction, restitution, 0);
}

/** What drives the ground at step s (the machines' place in physicsStep). */
function actors(s: number, ops: number[]) {
  const { x: sx, z: sz, dir } = site!;
  const len = 10;
  if (s < 240) {
    // The trench: 3 x 3 vertices taken 3 cm at its head, which advances towards the water.
    const cz = sz + dir * (s / 240) * len;
    const ix = Math.round((sx + HALF) / CELL), iz = Math.round((cz + HALF) / CELL);
    let vol = 0;
    for (let dz = -1; dz <= 1; dz++) for (let dx = -1; dx <= 1; dx++) {
      const got = T.take(ix + dx, iz + dz, 0.03);
      vol += got;
      ops.push(0, ix + dx, iz + dz, 0.03, got);
    }
    // The spoil, beside it.
    if (vol > 0) { T.deposit(sx + 2.5, cz, vol); ops.push(1, sx + 2.5, cz, vol, 0); }
  }
  if (s >= 30 && s < 270 && s % 3 === 0) {
    const cz = sz + dir * (s / 270) * len;
    for (let k = 0; k < 5; k++) {
      const x = sx + 2.5 + (rnd() - 0.5) * 0.8, z = cz + (rnd() - 0.5) * 0.8, y = T.heightAt(x, z) + 1.2 + k * 0.12;
      const vx = (rnd() - 0.5) * 0.6, vy = -rnd() * 0.5, vz = (rnd() - 0.5) * 0.6;
      const ok = sim.spill(x, y, z, vx, vy, vz);
      ops.push(2, x, y, z, vx, vy, vz, ok ? 1 : 0);
    }
  }
  if (s === 0) for (let i = 0; i < 10; i++) {
    const x = sx - 1.5 + (i % 2) * 0.8, z = sz + dir * (i * 1.0 + 0.5);
    addBody(ops, (i >> 1) % 2, x, T.heightAt(x, z) + 1.2 + (i % 3) * 0.5, z);
  }
  if (s === 320) for (let i = 0; i < 6; i++) {
    const x = sx + (i % 2 ? 0.3 : -0.3), z = sz + dir * (2 + i * 1.3);
    addBody(ops, i % 2, x, T.heightAt(x, z) + 1.5, z);
  }
}

function windowHash() {
  const a = new Float32Array(W * W * 2);
  for (let z = 0; z < W; z++) for (let x = 0; x < W; x++) {
    const i = (iz0 + z) * V + ix0 + x;
    a[z * W + x] = T.soil[i]; a[W * W + z * W + x] = T.loose[i];
  }
  return hashF32(a, a.length);
}

let rect: number[] | null = null;
T.onSurfaceChanged = (x0, z0, x1, z1) => { rect = [x0, z0, x1, z1]; };
put(0x31444c57, 0, STEPS, site.x, site.z, site.dir, ix0, iz0, W);
let acc = 0, steps = 0, frames = 0;
const t1 = Date.now();
while (steps < STEPS) {
  const raw = DTS[frames % DTS.length];
  const dt = Math.min(0.1, raw);
  acc += dt;
  let n = 0;
  const frameOut: number[] = [];
  while (acc >= PHYSICS_DT && n < 2) {
    const ops: number[] = [];
    const before = out.length;
    actors(steps, ops);
    sim.step(PHYSICS_DT);
    world.step();
    T.relax(4);
    frameOut.push(ops.length, ...ops);
    frameOut.push(bodies.length);
    for (const b of bodies) { const p = b.translation(), r = b.rotation(); frameOut.push(p.x, p.y, p.z, r.x, r.y, r.z, r.w); }
    frameOut.push(sim.count, hashF32(sim.positions as Float32Array, sim.count * 3), windowHash());
    void before;
    acc -= PHYSICS_DT;
    n++; steps++;
  }
  if (n === 2) acc = Math.min(acc, PHYSICS_DT);
  rect = null;
  T.update(dt);
  put(raw, n, ...frameOut);
  const r = rect as number[] | null;
  if (r) put(...r); else put(-1);
  frames++;
}
out[1] = frames;
put(T.totalMaterial(), sim.count);
for (let i = 0; i < sim.count * 3; i++) put(sim.positions[i]);
for (let z = 0; z < W; z++) for (let x = 0; x < W; x++) put(T.soil[(iz0 + z) * V + ix0 + x]);
for (let z = 0; z < W; z++) for (let x = 0; x < W; x++) put(T.loose[(iz0 + z) * V + ix0 + x]);
writeFileSync(`${process.argv[2]}/world_ref.f64`, new Float64Array(out));
let wet = 0;
for (let z = 0; z < W; z++) for (let x = 0; x < W; x++) if (T.submerged!(ix0 + x, iz0 + z)) wet++;
console.log(`${frames} frames, ${steps} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; ${sim.count} grains left, ${bodies.length} bodies; ` +
  `${wet} window vertices under water; ${out.length} values`);
