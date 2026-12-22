// Reference data for the native recovery crane (native/src/machines/recovery.hpp): the browser's own RecoveryCrane
// (src/recovery.ts), the RC-30 with its real rig (public/models/recovery.glb) at its spawn spot in the game, run in
// the browser's own step order (src/main.ts physicsStep): each machine's step, grains.step, world.step,
// terrain.relax(4); then per frame Terrain.update and updateVisual.
//
// The crane drives a little way on its tracks and stops, lowers its boom and pays out both hooks; a site car is
// parked across under them; the hooks are lowered onto its roof and take hold (both on the car: it hangs level),
// it is hoisted, slewed round (the limiter watching), lowered and let go; the hooks are reeled in, the boom raised
// and the crane drives off turning. The inputs are written out, so the native test replays them exactly.
//
// Writes data/recovery_ref.f64 (f64 values): magic 'RCV1'; the rig as the crane reads it (see `rig`); steps; per
// step: the car's spot when it is parked (a flag and x, z, yaw), the inputs (8: throttle, steer, swing, boom, stick,
// bucket, aux1, aux2), the crane's state (see `state`), the car's when there is one, grains count and hash. At the
// end: total material, hash of soil, loose and pressed.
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
import { RecoveryCrane } from '../../../src/recovery';
import { Car, SITE_CAR } from '../../../src/car';
import type { ExcavatorInput } from '../../../src/excavator';
import { loadRecoveryRig } from '../../../src/recoveryModel';
import { loadCarRig } from '../../../src/carModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = Number(process.argv[3] ?? 2600), PHYSICS_DT = 1 / 60, K = 4;
const DEG = Math.PI / 180;

await RAPIER.init();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
world.timestep = PHYSICS_DT;
const t0 = Date.now();
const T = new Terrain(world);
const water = new WaterSim(T);
T.submerged = (ix, iz) => water.depthAt(ix * T.cellSize - T.half, iz * T.cellSize - T.half) > 0.08;
TruckChassis.waterAt = (x, z) => water.depthAt(x, z);
console.log(`terrain and water built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

const scene = new THREE.Scene();
const clods = new Clods(scene, T);
const grains = new GranularSim(scene, T, clods, null, 'main');
const GS = grains as unknown as Record<string, unknown>;
GS.gpu = new SyncGrains(T, (GS.solverParams as () => GpuParams).call(grains), K); GS.solver = 'cpu';

// The recovery crane at its spot in the game (src/main.ts).
const RECOVERY_AT = { x: -28, z: 20, yaw: -Math.PI * 0.5 };
const rrig = await loadRecoveryRig('recovery.glb');
const crane = new RecoveryCrane(scene, world, T, rrig, RECOVERY_AT.x, RECOVERY_AT.z, RECOVERY_AT.yaw);
const carRig = await loadCarRig('car.glb');
let car: Car | null = null;

type Any = Record<string, unknown>;
const M = crane as unknown as Any;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);

function rig() {
  v3(rrig.slewAxis); v3(rrig.boomFoot); v3(rrig.head); v3(rrig.houseCentre); v3(rrig.boomCentre); put(rrig.boomSlope);
  put(rrig.sheaves.length);
  rrig.sheaves.forEach((s, i) => { v3(s); put(rrig.throat[i]); });
  const contacts = M.contacts as { local: THREE.Vector3; dir: THREE.Vector3; tan: THREE.Vector3 }[];
  put(contacts.length);
  for (const c of contacts) { v3(c.local); v3(c.dir); v3(c.tan); }
  put(M.segLen as number, crane.totalMass);
}
function bodyState(b: RAPIER.RigidBody) {
  const p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
}
type HookS = { body: RAPIER.RigidBody; ropeLen: number; sling: unknown; load: RAPIER.RigidBody | null };
/** Body (13), belts, commands, holds, travel, slips (10), slew, luff, hoist with their speeds (6), capacity,
 *  overload, load, delivered (4), per hook its block (13), rope length, slung; per contact jl, jt, n. */
function state() {
  bodyState(crane.body);
  const belt = M.belt as number[], cmd = M.beltCmd as number[], hold = M.beltHold as number[], trav = M.beltTravel as number[];
  put(belt[0], belt[1], cmd[0], cmd[1], hold[0], hold[1], trav[0], trav[1], crane.slip[0], crane.slip[1]);
  put(crane.slew, crane.slewVel, crane.luff, crane.luffVel, crane.hoist, crane.hoistVel);
  put(crane.capacity, crane.overload ? 1 : 0, crane.load, crane.moved);
  for (const h of M.hooks as HookS[]) { bodyState(h.body); put(h.ropeLen, h.sling ? 1 : 0); }
  for (const ct of M.contacts as { jl: number; jt: number; n: number }[]) put(ct.jl, ct.jt, ct.n);
}

// ------------------------------------------------------------------ the operator
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
type Phase = { name: string; input: (t: number) => Partial<ExcavatorInput>; until: (t: number) => boolean; enter?: () => void };
const steps = (n: number) => (t: number) => t >= n;
const throat = (i: number) => (M.hookPoint as (i: number, y: number, o: THREE.Vector3) => THREE.Vector3).call(crane, i, rrig.throat[i], new THREE.Vector3());
let carAt: { x: number; z: number; yaw: number } | null = null;
const phases: Phase[] = [
  { name: 'settle', input: () => ({}), until: steps(40) },
  { name: 'drive', input: () => ({ throttle: 0.5 }), until: steps(120) },
  { name: 'stop', input: () => ({}), until: steps(60) },
  { name: 'boom down', input: () => ({ boom: -1 }), until: steps(150) },
  { name: 'pay out', input: () => ({ stick: 1 }), until: steps(140) },
  { name: 'hold', input: () => ({}), until: steps(60) },
  {
    name: 'car parked under the hooks', input: () => ({}), until: steps(90),
    enter: () => {
      const a = throat(0), b = throat(1);
      carAt = { x: (a.x + b.x) / 2, z: (a.z + b.z) / 2, yaw: Math.atan2(a.x - b.x, a.z - b.z) };
    },
  },
  { name: 'lower onto the car', input: () => ({ stick: 1 }), until: (t) => Math.max(throat(0).y, throat(1).y) < (car ? car.body.translation().y + 1.2 : -1e9) || t > 400 },
  { name: 'take hold', input: (t) => ({ bucket: t < 10 ? -1 : 0 }), until: steps(30) },
  { name: 'hoist', input: () => ({ stick: -1 }), until: steps(200) },
  { name: 'slew', input: () => ({ swing: 1 }), until: steps(300) },
  { name: 'lower', input: () => ({ stick: 1 }), until: steps(200) },
  { name: 'let go', input: (t) => ({ bucket: t < 10 ? 1 : 0 }), until: steps(30) },
  { name: 'reel in', input: () => ({ stick: -1 }), until: steps(150) },
  { name: 'slew back, boom up', input: () => ({ swing: -1, boom: 1 }), until: steps(300) },
  { name: 'drive off', input: () => ({ throttle: 0.6, steer: 0.5 }), until: steps(240) },
];
let k = 0, from = 0;
const op = (s: number): ExcavatorInput => {
  while (k < phases.length && phases[k].until(s - from)) {
    k++; from = s;
    console.log(`  step ${s}: ${k < phases.length ? phases[k].name : 'idle'}`);
    if (k < phases.length) phases[k].enter?.();
  }
  return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
};

put(0x31564352);
rig();
put(STEPS);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const i = op(s);
  if (carAt && !car) {
    car = new Car(scene, world, T, carRig, SITE_CAR, carAt.x, carAt.z, carAt.yaw);
    put(1, carAt.x, carAt.z, carAt.yaw);
  } else put(0, 0, 0, 0);
  put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket, i.aux1 ?? 0, i.aux2 ?? 0);
  crane.step(PHYSICS_DT, i);
  car?.step(PHYSICS_DT, idle());
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  state();
  if (car) {
    bodyState(car.body);
    const C = car as unknown as Any;
    put(car.steer, car.steerVel, C.torque as number, C.brakePedal as number, C.holdPedal as number, C.gear as number);
  }
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  crane.updateVisual();
  car?.updateVisual();
  if (s % 60 === 0) {
    const p = crane.body.translation(), a = throat(0), b = throat(1), cp = car?.body.translation();
    console.log(`step ${s}: (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) slew ${(crane.slew / DEG).toFixed(1)} luff ${(crane.luff / DEG).toFixed(1)} hoist ${crane.hoist.toFixed(2)} cap ${crane.capacity.toFixed(1)} load ${crane.load.toFixed(2)} throats ${a.y.toFixed(2)} ${b.y.toFixed(2)}${cp ? ` car (${cp.x.toFixed(2)}, ${cp.y.toFixed(2)}, ${cp.z.toFixed(2)})` : ''}`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2]}/recovery_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; delivered ${crane.moved.toFixed(2)} t; ${out.length} values`);
