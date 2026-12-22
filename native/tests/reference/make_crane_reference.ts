// Reference data for the native wheeled cranes (native/src/machines/crane.hpp): the browser's own TruckCrane
// (src/crane.ts), the TC-16 truck crane and the MC-60 mobile crane with their real rigs (public/models/crane.glb,
// crane2.glb) at their spawn spots in the game, run in the browser's own step order (src/main.ts physicsStep): each
// machine's step, grains.step, world.step, terrain.relax(4); then per frame Terrain.update and updateVisual.
//
// The TC-16 drives a little way and stops, sets up on its outriggers, luffs its boom up, slews, pays the hook out
// and reels it in, slews back and lowers its boom onto the rest, brings its outriggers in and drives off. The
// MC-60 sets up on its outriggers and luffs up; a site car is parked under its hook, which is lowered onto the
// car's roof and takes hold of it; the car is hoisted, slewed round (the limiter watching), set down and let go.
// The inputs are written out, so the native test replays them exactly. As main.ts has it, the TC-16 does not lift
// machines (noLift), the MC-60 may.
//
// Writes data/crane_ref.f64 (f64 values): magic 'CRN1'; the rigs as the cranes read them (see `rig`); steps;
// per step: the car's spot when it is parked (a flag and x, z, yaw), each crane's inputs (8: throttle, steer,
// swing, boom, stick, bucket, aux1, aux2), each crane's state (see `state`), the car's when there is one, grains
// count and hash. At the end: total material, hash of soil, loose and pressed.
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
import { TruckCrane } from '../../../src/crane';
import { Car, SITE_CAR } from '../../../src/car';
import type { ExcavatorInput } from '../../../src/excavator';
import { loadCraneRig, CRANE_TC16, CRANE_MC25 } from '../../../src/craneModel';
import { loadCarRig } from '../../../src/carModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = Number(process.argv[3] ?? 3000), PHYSICS_DT = 1 / 60, K = 4;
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

// The cranes at their spots in the game (src/main.ts).
export const CRANE_AT = { x: 24, z: 8, yaw: Math.PI * 0.5 };
export const MOBILE_CRANE_AT = { x: -8, z: 24, yaw: Math.PI * 0.5 };
const rig1 = await loadCraneRig('crane.glb', CRANE_TC16);
const rig2 = await loadCraneRig('crane2.glb', CRANE_MC25);
const crane = new TruckCrane(scene, world, T, rig1, CRANE_AT.x, CRANE_AT.z, CRANE_AT.yaw);
const crane2 = new TruckCrane(scene, world, T, rig2, MOBILE_CRANE_AT.x, MOBILE_CRANE_AT.z, MOBILE_CRANE_AT.yaw);
const carRig = await loadCarRig('car.glb');
let car: Car | null = null;
crane.noLift.add(crane.body.handle); crane.noLift.add(crane2.body.handle);
const cranes = [crane, crane2];

type Any = Record<string, unknown>;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);

function rig(r: typeof rig1) {
  v3(r.slewAxis); v3(r.boomPivot); put(r.boomRest); v3(r.tip); v3(r.luffBlock); v3(r.houseSheave);
  v3(r.houseBox.centre); v3(r.houseBox.half); v3(r.boomBox.centre); v3(r.boomBox.half);
  put(r.hookTop, r.hookThroat, r.stroke, r.kingpinX, r.outriggers.length);
  for (const o of r.outriggers) { v3(o.jack); put(o.left ? 1 : 0, o.front ? 1 : 0); }
  put(r.wheels.length);
  for (const w of r.wheels) { v3(w.centre); put(w.radius, w.width, w.front ? 1 : 0, w.left ? 1 : 0); }
}
function bodyState(b: RAPIER.RigidBody) {
  const p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
}
/** Body (13), steer and drive (6), slew, luff, hoist with their speeds (6), beam, capacity, overload, set up,
 *  delivered, load (6), hook block (13), per leg ram, n, comp, comp rate, reach, hit (6), per wheel (9). */
function state(c: TruckCrane) {
  const M = c as unknown as Any;
  bodyState(c.body);
  put(c.steer, c.steerVel, M.torque as number, M.brakePedal as number, M.holdPedal as number, M.gear as number);
  put(c.slew, c.slewVel, c.luff, c.luffVel, c.hoist, c.hoistVel);
  put(c.beam, c.capacity, c.overload ? 1 : 0, c.onOutriggers ? 1 : 0, c.moved, c.load);
  bodyState(c.hook);
  for (const l of M.legs as { ram: number; n: number; comp: number; compRate: number; reach: number; hit: boolean }[])
    put(l.ram, l.n, l.comp, l.compRate, l.reach, l.hit ? 1 : 0);
  for (const x of M.wheels as Any[])
    put(x.w as number, x.comp as number, x.compRate as number, x.jl as number, x.jt as number, x.n as number, x.spin as number, x.abs as number, x.hold as number);
}

// ------------------------------------------------------------------ the operators
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
type Phase = { name: string; input: (t: number) => Partial<ExcavatorInput>; until: (t: number) => boolean; enter?: () => void };
const steps = (n: number) => (t: number) => t >= n;
const throat = (c: TruckCrane) => (c as unknown as { hookPoint(y: number, o: THREE.Vector3): THREE.Vector3 }).hookPoint(c === crane ? rig1.hookThroat : rig2.hookThroat, new THREE.Vector3());
const tc16: Phase[] = [
  { name: 'settle', input: () => ({}), until: steps(40) },
  { name: 'drive', input: () => ({ throttle: 0.5 }), until: steps(150) },
  { name: 'stop', input: () => ({}), until: steps(90) },
  { name: 'outriggers out', input: () => ({ aux1: 1 }), until: (t) => crane.onOutriggers && t > 30 || t > 600 },
  { name: 'luff up', input: () => ({ boom: 1 }), until: steps(240) },
  { name: 'slew', input: () => ({ swing: 1 }), until: steps(300) },
  { name: 'pay out', input: () => ({ stick: 1 }), until: steps(200) },
  { name: 'reel in', input: () => ({ stick: -1 }), until: steps(160) },
  { name: 'slew back', input: () => ({ swing: -1 }), until: (t) => Math.abs(Math.atan2(Math.sin(crane.slew), Math.cos(crane.slew))) < 1.5 * DEG || t > 500 },
  { name: 'boom down', input: () => ({ boom: -1 }), until: (t) => crane.luff <= 0 || t > 600 },
  { name: 'outriggers in', input: () => ({ aux1: -1 }), until: (t) => crane.beam <= 0 || t > 600 },
  { name: 'drive off', input: () => ({ throttle: 0.6, steer: 0.4 }), until: steps(200) },
];
let carAt: { x: number; z: number; yaw: number } | null = null;
const mc60: Phase[] = [
  { name: 'settle', input: () => ({}), until: steps(40) },
  { name: 'outriggers out', input: () => ({ aux1: 1 }), until: (t) => crane2.onOutriggers && t > 30 || t > 700 },
  { name: 'luff up', input: () => ({ boom: 1 }), until: steps(150) },
  { name: 'hold', input: () => ({}), until: steps(60) },
  {
    name: 'car parked under the hook', input: () => ({}), until: steps(90),
    enter: () => { const p = throat(crane2); carAt = { x: p.x, z: p.z, yaw: 0.3 }; },
  },
  { name: 'lower onto the car', input: () => ({ stick: 1 }), until: (t) => throat(crane2).y < (car ? car.body.translation().y + 1.2 : -1e9) || t > 400 },
  { name: 'take hold', input: (t) => ({ bucket: t < 10 ? -1 : 0 }), until: steps(30) },
  { name: 'hoist', input: () => ({ stick: -1 }), until: steps(240) },
  { name: 'slew', input: () => ({ swing: 1 }), until: steps(360) },
  { name: 'lower', input: () => ({ stick: 1 }), until: steps(220) },
  { name: 'let go', input: (t) => ({ bucket: t < 10 ? 1 : 0 }), until: steps(30) },
  { name: 'reel in', input: () => ({ stick: -1 }), until: steps(120) },
];
const ops = [tc16, mc60].map((phases, n) => {
  let k = 0, from = 0;
  return (s: number): ExcavatorInput => {
    while (k < phases.length && phases[k].until(s - from)) {
      k++; from = s;
      console.log(`  step ${s}: ${n ? 'MC-60' : 'TC-16'} ${k < phases.length ? phases[k].name : 'idle'}`);
      if (k < phases.length) phases[k].enter?.();
    }
    return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
  };
});

put(0x314e5243);
rig(rig1); rig(rig2);
put(STEPS);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const ins = ops.map((f) => f(s));
  if (carAt && !car) {
    car = new Car(scene, world, T, carRig, SITE_CAR, carAt.x, carAt.z, carAt.yaw);
    crane.noLift.add(car.body.handle);
    put(1, carAt.x, carAt.z, carAt.yaw);
  } else put(0, 0, 0, 0);
  for (const i of ins) put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket, i.aux1 ?? 0, i.aux2 ?? 0);
  cranes.forEach((c, k) => c.step(PHYSICS_DT, ins[k]));
  car?.step(PHYSICS_DT, idle());
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  for (const c of cranes) state(c);
  if (car) {
    bodyState(car.body);
    const M = car as unknown as Any;
    put(car.steer, car.steerVel, M.torque as number, M.brakePedal as number, M.holdPedal as number, M.gear as number);
  }
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  for (const c of cranes) c.updateVisual();
  car?.updateVisual();
  if (s % 60 === 0) {
    const f = (c: TruckCrane) => { const p = c.body.translation(), h = throat(c); return `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) slew ${(c.slew / DEG).toFixed(1)} luff ${(c.luff / DEG).toFixed(1)} hoist ${c.hoist.toFixed(2)} beam ${c.beam.toFixed(2)} up ${c.onOutriggers} cap ${c.capacity.toFixed(1)} load ${c.load.toFixed(2)} throat (${h.x.toFixed(1)}, ${h.y.toFixed(2)}, ${h.z.toFixed(1)})`; };
    const cp = car?.body.translation();
    console.log(`step ${s}: TC-16 ${f(crane)}\n          MC-60 ${f(crane2)}${cp ? `\n          car (${cp.x.toFixed(2)}, ${cp.y.toFixed(2)}, ${cp.z.toFixed(2)})` : ''}`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2]}/crane_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; delivered ${crane2.moved.toFixed(2)} t; ${out.length} values`);
