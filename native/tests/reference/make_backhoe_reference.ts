// Reference data for the native backhoe loader (native/src/machines/backhoe.hpp): the browser's own BackhoeLoader
// (src/backhoe.ts) with its real rig (public/models/backhoe.glb) at its spawn spot in the game, run in the
// browser's own step order (src/main.ts physicsStep): the machine's step, grains.step, world.step,
// terrain.relax(4); then per frame Terrain.update and updateVisual.
//
// Facing forward the operator lowers the loader bucket, digs into the ground, rolls the bucket back and lifts the
// load, backs up turning and stops. Then they turn the seat round (C), let the stabilisers down (T) until the
// rear tyres lift, dig with the backhoe (boom down and dipper out, curl in, lift, swing aside, dump, swing back),
// raise the stabilisers (G), turn the seat back and drive off. The inputs, the seat toggle among them, are
// written out, so the native test replays them exactly. Out of this scene, as out of the native port so far:
// props, trees, boulders, stones (no onNativeCut), tyre prints (drawing).
//
// Writes data/backhoe_ref.f64 (f64 values): magic 'BHL1'; the rig as the machine reads it (see `rig`); steps;
// per step: the inputs (8: throttle, steer, swing, boom, stick, bucket, aux1, seat toggle), the machine's state
// (see `state`), grains count and hash. At the end: total material, hash of soil, loose and pressed.
// The tyre and track prints (traces_ref.ts) follow each step's terrain update every 60 steps, and come last of all.
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { readFileSync, writeFileSync } from 'node:fs';
import { basename } from 'node:path';
import { Terrain } from '../../../src/terrain';
import { Clods } from '../../../src/dirt';
import { GranularSim } from '../../../src/granular';
import { WaterSim } from '../../../src/water';
import { TruckChassis } from '../../../src/chassis';
import { BackhoeLoader } from '../../../src/backhoe';
import type { ExcavatorInput } from '../../../src/excavator';
import { loadBackhoeRig } from '../../../src/backhoeModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';
import { startTraces, stepTraces, putTraces } from './traces_ref';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = Number(process.argv[3] ?? 2200), PHYSICS_DT = 1 / 60, K = 4;
const DEG = Math.PI / 180;

await RAPIER.init();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
world.timestep = PHYSICS_DT;
const t0 = Date.now();
const T = new Terrain(world);
startTraces(T);
const water = new WaterSim(T);
T.submerged = (ix, iz) => water.depthAt(ix * T.cellSize - T.half, iz * T.cellSize - T.half) > 0.08;
TruckChassis.waterAt = (x, z) => water.depthAt(x, z);
console.log(`terrain and water built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

const scene = new THREE.Scene();
const clods = new Clods(scene, T);
const grains = new GranularSim(scene, T, clods, null, 'main');
const GS = grains as unknown as Record<string, unknown>;
GS.gpu = new SyncGrains(T, (GS.solverParams as () => GpuParams).call(grains), K); GS.solver = 'cpu';

// The backhoe at its spot in the game (src/main.ts).
export const BACKHOE_AT = { x: 9, z: 17, yaw: Math.PI * 0.4 };
const brig = await loadBackhoeRig('backhoe.glb');
const bh = new BackhoeLoader(scene, world, T, grains, brig, BACKHOE_AT.x, BACKHOE_AT.z, BACKHOE_AT.yaw);

type Any = Record<string, unknown>;
const B = bh as unknown as Any;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);
type ToolT = { h: { shape: { cx: number; halfW: number; cavityVolume: number; hull: unknown[] }; volume: number; load: number; hullPoints(): Float32Array | null };
  cutResist: number; cutting: boolean; prevTip: THREE.Vector3 };
const tools = () => [bh.loader as unknown as ToolT, bh.hoe as unknown as ToolT];

/** The rig as the machine reads it, and the buckets as the grains and Rapier see them. */
function rig() {
  v3(brig.ldrTipLocal); v3(brig.hoeTipLocal); put(brig.axleHeight);
  put(brig.padLocal.length); for (const p of brig.padLocal) v3(p);
  put(brig.hoeProbes.length); for (const p of brig.hoeProbes) v3(p);
  put(brig.wheels.length);
  for (const w of brig.wheels) { v3(w.centre); put(w.radius, w.width, w.front ? 1 : 0, w.left ? 1 : 0); }
  for (const t of tools()) {
    const S = t.h.shape;
    put(S.cx, S.halfW, S.cavityVolume, S.hull.length, t.h.volume);
    const hull = t.h.hullPoints()!;
    put(hull.length, hashF32(hull, hull.length));
    v3(t.prevTip);
  }
  put(bh.totalMass);
}

/** Pose (7), velocities (6); steer, arm, bucketF, swing, boom, dipper, bucket with their speeds (14); stabilisers
 *  (2), their speed, pad forces (2); command, dug, held steps, seat; per tool cut resistance, cutting, load, last
 *  penetration, last tip (7); per wheel angle, w, hold, jl, jt, spin, comp, comp rate, n (9); per tool push totals (3). */
function state() {
  const b = bh.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  put(bh.steer, bh.steerVel, bh.arm, bh.armVel, bh.bucketF, bh.bucketFVel, bh.swing, bh.swingVel, bh.boom, bh.boomVel,
    bh.dipper, bh.dipperVel, bh.bucket, bh.bucketVel);
  put(bh.stab[0], bh.stab[1], bh.stabVel, bh.padN[0], bh.padN[1]);
  put(B.cmd as number, bh.moved, bh.hoeHeld, bh.seat === 'loader' ? 0 : 1);
  for (const t of tools()) { put(t.cutResist, t.cutting ? 1 : 0, t.h.load, (t as unknown as Any).prevPen as number); v3(t.prevTip); }
  for (const wh of B.wheels as { angle: number; w: number; hold: number; jl: number; jt: number; spin: number; comp: number; compRate: number; n: number }[])
    put(wh.angle, wh.w, wh.hold, wh.jl, wh.jt, wh.spin, wh.comp, wh.compRate, wh.n);
  for (const t of tools()) {
    const s = ((t as unknown as Any).push as { stats: { impulse: number; stalls: number; steps: number } }).stats;
    put(s.impulse, s.stalls, s.steps);
  }
}

// ------------------------------------------------------------------ the operator
type In = ExcavatorInput & { toggle: number };
const idle = (): In => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0, toggle: 0 });
type Phase = { name: string; input: (t: number) => Partial<In>; until: (t: number) => boolean };
const steps = (n: number) => (t: number) => t >= n;
/** The loader's bucket key that brings the bucket's angle to the ground towards `deg` (U/O: + dumps). */
const holdLevel = (deg: number) => Math.max(-1, Math.min(1, (bh.bucketF - deg * DEG) / (8 * DEG)));
const phases: Phase[] = [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'lower', input: () => ({ boom: -1, bucket: holdLevel(-6) }), until: (t) => bh.arm <= -2.5 * DEG || t > 150 },
  { name: 'dig', input: () => ({ throttle: 0.6, boom: -0.2, bucket: holdLevel(-6) }), until: steps(160) },
  { name: 'crowd', input: () => ({ throttle: 0.3, bucket: -1, boom: 0.5 }), until: steps(90) },
  { name: 'lift', input: () => ({ boom: 1 }), until: steps(70) },
  { name: 'back', input: () => ({ throttle: -1, steer: 0.5 }), until: steps(150) },
  { name: 'stop', input: () => ({}), until: steps(60) },
  { name: 'turn round', input: (t) => ({ toggle: t === 0 ? 1 : 0 }), until: steps(1) },
  { name: 'stabilisers down', input: () => ({ aux1: 1 }), until: (t) => (t > 60 && bh.stabVel === 0) || t > 300 },
  { name: 'boom down, dipper out', input: () => ({ boom: -1, stick: 1, bucket: 1 }), until: steps(130) },
  { name: 'curl in', input: () => ({ stick: -1, bucket: -1, boom: -0.3 }), until: steps(140) },
  { name: 'lift', input: () => ({ boom: 1, bucket: -0.3 }), until: steps(100) },
  { name: 'swing aside', input: () => ({ swing: 1 }), until: steps(80) },
  { name: 'dump', input: () => ({ bucket: 1, stick: 0.5 }), until: steps(70) },
  { name: 'swing back', input: () => ({ swing: -1, bucket: -0.5 }), until: steps(80) },
  { name: 'fold', input: () => ({ boom: 1, stick: -1, bucket: -1 }), until: steps(120) },
  { name: 'stabilisers up', input: () => ({ aux1: -1 }), until: steps(220) },
  { name: 'turn back', input: (t) => ({ toggle: t === 0 ? 1 : 0 }), until: steps(1) },
  { name: 'drive off', input: () => ({ throttle: 0.7, steer: -0.3 }), until: steps(200) },
];
let k = 0, from = 0;
function operate(s: number): In {
  while (k < phases.length && phases[k].until(s - from)) { k++; from = s; console.log(`  step ${s}: ${k < phases.length ? phases[k].name : 'idle'}`); }
  return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
}

put(0x314c4842);
rig();
put(STEPS);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const i = operate(s);
  put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket, i.aux1 ?? 0, i.toggle);
  if (i.toggle) bh.toggleSeat();
  bh.step(PHYSICS_DT, i);
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  state();
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  stepTraces(PHYSICS_DT);
  if (s % 60 === 0) putTraces(put);
  bh.updateVisual();
  if (s % 60 === 0) {
    const p = bh.body.translation();
    console.log(`step ${s}: backhoe (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) ${bh.seat} ${(bh.speed * 3.6).toFixed(1)} km/h arm ${(bh.arm / DEG).toFixed(1)} boom ${(bh.boom / DEG).toFixed(1)} dipper ${(bh.dipper / DEG).toFixed(1)} bucket ${(bh.bucket / DEG).toFixed(1)} swing ${(bh.swing / DEG).toFixed(1)} stab ${bh.stab[0].toFixed(2)}/${bh.stab[1].toFixed(2)} pads ${bh.padN[0].toFixed(0)}/${bh.padN[1].toFixed(0)} loads ${bh.loader.h.load.toFixed(2)}/${bh.hoe.h.load.toFixed(2)} dug ${bh.moved.toFixed(2)} held ${bh.hoeHeld}; ${grains.count} grains`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
putTraces(put);
writeFileSync(`${process.argv[2]}/backhoe_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; dug ${bh.moved.toFixed(3)} m3; held ${bh.hoeHeld}; ${out.length} values`);
