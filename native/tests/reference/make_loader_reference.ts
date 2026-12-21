// Reference data for the native wheel loader (native/src/machines/loader.hpp): the browser's own WheelLoader
// (src/loader.ts) with its real rig (public/models/loader.glb) at its spawn spot in the game, and a DT-25 dump
// truck (src/truck.ts) parked within reach, run in the browser's own step order (src/main.ts physicsStep): each
// machine's step, grains.step, world.step, terrain.relax(4); then per frame Terrain.update and the machines'
// updateVisual.
//
// The loader lowers its bucket, drives it into the meadow and digs, crowds and lifts a load, backs up turning,
// drives to the truck with the bucket up, dumps over its side, lowers the bucket and drives into the truck so
// the bucket pushes it (machineContact.ts), then backs off. The inputs are written out, so the native test
// replays them exactly. Out of this scene, as out of the native port so far: props, trees, boulders, stones
// (no onNativeCut), tyre prints (drawing).
//
// Writes data/loader_ref.f64 (f64 values): magic 'LDR1'; the rig as the machine reads it (see `rig`); steps;
// per step: the inputs (6), the loader's state (see `state`), the truck's state, grains count and hash. At the
// end: total material, hash of soil, loose and pressed.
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
import { DumpTruck } from '../../../src/truck';
import { WheelLoader } from '../../../src/loader';
import type { ExcavatorInput } from '../../../src/excavator';
import { loadTruckRig } from '../../../src/truckModel';
import { loadLoaderRig } from '../../../src/loaderModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';
import { startTraces, stepTraces, putTraces } from './traces_ref';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = Number(process.argv[3] ?? 2400), PHYSICS_DT = 1 / 60, K = 4;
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

// The loader at its spot in the game (src/main.ts); the truck parked off to its side, side on.
export const LOADER_AT = { x: -7, z: 13, yaw: -Math.PI * 0.25 };
export const TRUCK_AT = { x: -22, z: 20, yaw: Math.PI * 0.2 };
const lrig = await loadLoaderRig('loader.glb');
const loader = new WheelLoader(scene, world, T, grains, lrig, LOADER_AT.x, LOADER_AT.z, LOADER_AT.yaw);
const truck = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck.glb'), TRUCK_AT.x, TRUCK_AT.z, TRUCK_AT.yaw);

type Any = Record<string, unknown>;
const L = loader as unknown as Any;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);

/** The rig as the machine reads it, and the bucket as the grains and Rapier see it. */
function rig() {
  v3(lrig.tipLocal); v3(lrig.armPivot); v3(lrig.bucketPin); put(lrig.armRest, lrig.wheels.length);
  for (const w of lrig.wheels) { v3(w.centre); put(w.radius, w.width, w.front ? 1 : 0, w.left ? 1 : 0); }
  const bh = loader.bucketH, S = bh.shape;
  put(S.cx, S.halfW, S.cavityVolume, S.hull.length, bh.volume);
  const hull = bh.hullPoints()!;
  put(hull.length, hashF32(hull, hull.length));
  put(loader.totalMass);
  v3(L.prevTip as THREE.Vector3); v3(L.prevBucketW as THREE.Vector3);
}

/** Loader: pose (7), velocities (6), steer, arm and tilt with their speeds (6), command, cut resistance,
 *  cutting, dug, load, last penetration (6), the tip's and bucket's last places (6); per wheel w, hold, jl, jt,
 *  spin, comp, comp rate, n (8); the bucket's tool push totals (3). */
function state() {
  const b = loader.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  put(loader.steer, loader.steerVel, loader.arm, loader.armVel, loader.tilt, loader.tiltVel);
  put(L.cmd as number, L.cutResist as number, loader.cutting ? 1 : 0, loader.moved, loader.load, L.prevPen as number);
  v3(L.prevTip as THREE.Vector3); v3(L.prevBucketW as THREE.Vector3);
  for (const wh of L.wheels as { w: number; hold: number; jl: number; jt: number; spin: number; comp: number; compRate: number; n: number }[])
    put(wh.w, wh.hold, wh.jl, wh.jt, wh.spin, wh.comp, wh.compRate, wh.n);
  const push = L.push as { stats: { impulse: number; stalls: number; steps: number } } | null;
  put(push ? push.stats.impulse : 0, push ? push.stats.stalls : 0, push ? push.stats.steps : 0);
}
/** Truck: pose, velocities, steering, drive, tip and payload, as the driving reference. */
function truckState() {
  const M = truck as unknown as Any;
  const p = truck.body.translation(), r = truck.body.rotation(), v = truck.body.linvel(), w = truck.body.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  put(truck.steer, truck.steerVel, M.torque as number, M.brakePedal as number, M.holdPedal as number, M.gear as number);
  put(truck.tip, truck.tipVel, M.payloadMass as number, truck.bed.volume);
}

// ------------------------------------------------------------------ the operator
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
/** Steering (+ right) that heads the loader at a world point, and how far away it is. */
function heading(x: number, z: number) {
  const p = loader.body.translation(), r = loader.body.rotation();
  const q = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert();
  const v = new THREE.Vector3(x - p.x, 0, z - p.z).applyQuaternion(q);
  return { steer: Math.max(-1, Math.min(1, Math.atan2(-v.x, v.z) * 2)), dist: Math.hypot(v.x, v.z) };
}
const pushSteps = () => { const push = L.push as { stats: { steps: number } } | null; return push ? push.stats.steps : 0; };
type Phase = { name: string; input: (t: number) => Partial<ExcavatorInput>; until: (t: number) => boolean };
const steps = (n: number) => (t: number) => t >= n;
/** The bucket key that brings the bucket's angle to the frame towards `deg` (U/O: + dumps, the angle falls). */
const holdTilt = (deg: number) => Math.max(-1, Math.min(1, (loader.tilt - deg * DEG) / (8 * DEG)));
const phases: Phase[] = [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'lower', input: () => ({ boom: -1, bucket: holdTilt(-8) }), until: (t) => loader.arm <= -2.5 * DEG || t > 120 },
  { name: 'dig', input: () => ({ throttle: 0.6, boom: -0.2, bucket: holdTilt(-8) }), until: steps(170) },
  { name: 'crowd', input: () => ({ throttle: 0.3, bucket: -1, boom: 0.5 }), until: steps(100) },
  { name: 'lift', input: () => ({ boom: 1 }), until: steps(120) },
  { name: 'back', input: () => ({ throttle: -1, steer: 0.6 }), until: steps(220) },
  {
    name: 'to the truck',
    input: () => { const t = truck.body.translation(); return { throttle: 0.7, steer: heading(t.x, t.z).steer, boom: loader.arm < 50 * DEG ? 1 : 0 }; },
    until: (t) => { const p = truck.body.translation(); return heading(p.x, p.z).dist < 8 || pushSteps() > 0 || t > 900; },
  },
  { name: 'dump', input: () => ({ bucket: 1 }), until: steps(170) },
  { name: 'lower', input: () => ({ boom: -1, bucket: -1 }), until: steps(150) },
  {
    name: 'push the truck',
    input: () => { const t = truck.body.translation(); return { throttle: 0.6, steer: heading(t.x, t.z).steer }; },
    until: (t) => (pushSteps() > 0 && t > 60 && pushSteps() > 200) || t > 500,
  },
  { name: 'back off', input: () => ({ throttle: -0.8 }), until: steps(200) },
];
let k = 0, from = 0;
function operate(s: number): ExcavatorInput {
  while (k < phases.length && phases[k].until(s - from)) { k++; from = s; console.log(`  step ${s}: ${k < phases.length ? phases[k].name : 'idle'}`); }
  return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
}

put(0x3152444c);
rig();
put(STEPS);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const i = operate(s);
  put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket);
  loader.step(PHYSICS_DT, i);
  truck.step(PHYSICS_DT, idle());
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  state();
  truckState();
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  stepTraces(PHYSICS_DT);
  if (s % 60 === 0) putTraces(put);
  loader.updateVisual();
  if (s % 60 === 0) {
    const p = loader.body.translation(), tp = truck.body.translation();
    console.log(`step ${s}: loader (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) ${(loader.speed * 3.6).toFixed(1)} km/h steer ${(loader.steer / DEG).toFixed(1)} arm ${(loader.arm / DEG).toFixed(1)} tilt ${(loader.tilt / DEG).toFixed(1)} load ${loader.load.toFixed(2)} dug ${loader.moved.toFixed(2)}; truck (${tp.x.toFixed(2)}, ${tp.z.toFixed(2)}) payload ${((truck as unknown as Any).payloadMass as number).toFixed(0)}; push ${pushSteps()}; ${grains.count} grains`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
putTraces(put);
writeFileSync(`${process.argv[2]}/loader_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; dug ${loader.moved.toFixed(3)} m3; push ${pushSteps()} steps; ${out.length} values`);
