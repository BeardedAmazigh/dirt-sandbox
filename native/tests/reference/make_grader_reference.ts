// Reference data for the native motor grader (native/src/machines/grader.hpp): the browser's own MotorGrader
// (src/grader.ts) with its real rig (public/models/grader.glb) at its spawn spot in the game, and a DT-25 dump
// truck (src/truck.ts) parked in its way, run in the browser's own step order (src/main.ts physicsStep): each
// machine's step, grains.step, world.step, terrain.relax(4); then per frame Terrain.update and the machines'
// updateVisual.
//
// The grader lowers its moldboard, turns the circle and grades a strip (leaving a windrow), banks and shifts the
// blade, lifts it, lets the ripper down and rips, raises it, backs up turning, lowers the push blade, drives to
// the truck and pushes it with the push blade (machineContact.ts), then backs off. The inputs are written out
// (all eight: the ripper and the push blade have their own keys), so the native test replays them exactly. Out
// of this scene, as out of the native port so far: props, trees, boulders, tyre prints (drawing).
//
// Writes data/grader_ref.f64 (f64 values): magic 'GRD1'; the rig as the machine reads it (see `rig`); steps;
// per step: the inputs (8), the grader's state (see `state`), the truck's state, grains count and hash. At the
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
import { MotorGrader } from '../../../src/grader';
import type { ExcavatorInput } from '../../../src/excavator';
import { loadTruckRig } from '../../../src/truckModel';
import { loadGraderRig } from '../../../src/graderModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';
import { startTraces, stepTraces, putTraces } from './traces_ref';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = Number(process.argv[3] ?? 1900), PHYSICS_DT = 1 / 60, K = 4;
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

// The grader at its spot in the game (src/main.ts); the truck parked side on across its way.
export const GRADER_AT = { x: -16, z: 2, yaw: -Math.PI * 0.5 };
export const TRUCK_AT = { x: -37, z: 1, yaw: 0.1 };
const grig = await loadGraderRig('grader.glb');
const grader = new MotorGrader(scene, world, T, grains, grig, GRADER_AT.x, GRADER_AT.z, GRADER_AT.yaw);
const truck = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck.glb'), TRUCK_AT.x, TRUCK_AT.z, TRUCK_AT.yaw);

type Any = Record<string, unknown>;
const G = grader as unknown as Any;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);
type Blade = { name: string; bucket: { shape: Record<string, number> & { hull: unknown[] }; volume: number; load: number; dragged: number; hullPoints(): Float32Array | null };
  tip: THREE.Vector3; prevTip: THREE.Vector3; prevW: THREE.Vector3; prevPen: number; normal: THREE.Vector3 };

/** The rig as the machine reads it, and the blades as the grains and Rapier see them. */
function rig() {
  v3(grig.moldTip); v3(grig.pushTip); put(grig.kingpinX, grig.ripperTips.length);
  for (const t of grig.ripperTips) v3(t);
  put(grig.wheels.length);
  for (const w of grig.wheels) { v3(w.centre); put(w.radius, w.width, w.front ? 1 : 0, w.left ? 1 : 0, w.tandem); }
  for (const b of grader.blades as unknown as Blade[]) {
    const S = b.bucket.shape;
    put(S.cx, S.halfW, S.cavityVolume, S.hull.length, b.bucket.volume);
    const hull = b.bucket.hullPoints()!;
    put(hull.length, hashF32(hull, hull.length));
    v3(b.normal); v3(b.prevTip); v3(b.prevW);
  }
  put(grader.totalMass, G.wheelbase as number);
}

/** Grader: pose (7), velocities (6), steer and its speed (2), joints (6 positions, 6 speeds), command, cut
 *  resistance, cutting, dug, ripped, load (6); per blade its load, dragged, last penetration, the tip's and the
 *  blade's last places (9); per wheel w, hold, jl, jt, spin, comp, comp rate, n (8); the tool push totals (3). */
const JN = ['lift', 'bank', 'circle', 'shift', 'push', 'ripper'] as const;
function state() {
  const b = grader.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  put(grader.steer, grader.steerVel);
  for (const k of JN) put(grader.j[k]);
  for (const k of JN) put(grader.jv[k]);
  put(G.cmd as number, G.cutResist as number, grader.cutting ? 1 : 0, grader.moved, grader.ripped, grader.load);
  for (const bl of grader.blades as unknown as Blade[]) { put(bl.bucket.load, bl.bucket.dragged, bl.prevPen); v3(bl.prevTip); v3(bl.prevW); }
  for (const wh of G.wheels as { w: number; hold: number; jl: number; jt: number; spin: number; comp: number; compRate: number; n: number }[])
    put(wh.w, wh.hold, wh.jl, wh.jt, wh.spin, wh.comp, wh.compRate, wh.n);
  const push = G.push as { stats: { impulse: number; stalls: number; steps: number } } | null;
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
/** Steering (+ right) that heads the grader at a world point, and how far away it is. */
function heading(x: number, z: number) {
  const p = grader.body.translation(), r = grader.body.rotation();
  const q = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert();
  const v = new THREE.Vector3(x - p.x, 0, z - p.z).applyQuaternion(q);
  return { steer: Math.max(-1, Math.min(1, Math.atan2(-v.x, v.z) * 2)), dist: Math.hypot(v.x, v.z) };
}
const pushSteps = () => { const push = G.push as { stats: { steps: number } } | null; return push ? push.stats.steps : 0; };
type Phase = { name: string; input: (t: number) => Partial<ExcavatorInput>; until: (t: number) => boolean };
const steps = (n: number) => (t: number) => t >= n;
const phases: Phase[] = [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'lower', input: () => ({ boom: -1 }), until: (t) => grader.j.lift <= -0.06 || t > 150 },
  { name: 'angle', input: () => ({ stick: 1 }), until: steps(60) },
  { name: 'grade', input: () => ({ throttle: 0.5 }), until: steps(300) },
  { name: 'bank and shift', input: () => ({ throttle: 0.5, bucket: -1, swing: 1 }), until: steps(50) },
  { name: 'lift', input: () => ({ boom: 1, stick: -1 }), until: steps(90) },
  { name: 'ripper down', input: () => ({ aux2: -1 }), until: steps(150) },
  { name: 'rip', input: () => ({ throttle: 0.6 }), until: steps(220) },
  { name: 'ripper up', input: () => ({ aux2: 1 }), until: steps(140) },
  { name: 'back', input: () => ({ throttle: -0.7, steer: 0.5, swing: -1, bucket: 1 }), until: steps(200) },
  { name: 'push blade down', input: () => ({ aux1: -1 }), until: steps(150) },
  {
    name: 'to the truck',
    input: () => { const t = truck.body.translation(); return { throttle: 0.6, steer: heading(t.x, t.z).steer }; },
    until: (t) => pushSteps() > 0 || t > 900,
  },
  { name: 'push the truck', input: () => ({ throttle: 0.8 }), until: steps(240) },
  { name: 'back off', input: () => ({ throttle: -0.7 }), until: steps(150) },
];
let k = 0, from = 0;
function operate(s: number): ExcavatorInput {
  while (k < phases.length && phases[k].until(s - from)) { k++; from = s; console.log(`  step ${s}: ${k < phases.length ? phases[k].name : 'idle'}`); }
  return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
}

put(0x31445247);
rig();
put(STEPS);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const i = operate(s);
  put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket, i.aux1 ?? 0, i.aux2 ?? 0);
  grader.step(PHYSICS_DT, i);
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
  grader.updateVisual();
  if (s % 60 === 0) {
    const p = grader.body.translation(), tp = truck.body.translation();
    console.log(`step ${s}: grader (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) ${(grader.speed * 3.6).toFixed(1)} km/h steer ${(grader.steer / DEG).toFixed(1)} lift ${grader.j.lift.toFixed(3)} circle ${(grader.j.circle / DEG).toFixed(1)} push ${(grader.j.push / DEG).toFixed(1)} ripper ${(grader.j.ripper / DEG).toFixed(1)} load ${grader.load.toFixed(2)} dug ${grader.moved.toFixed(2)} ripped ${grader.ripped.toFixed(2)}; truck (${tp.x.toFixed(2)}, ${tp.z.toFixed(2)}); push ${pushSteps()}; ${grains.count} grains`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
putTraces(put);
writeFileSync(`${process.argv[2]}/grader_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; dug ${grader.moved.toFixed(3)} m3, ripped ${grader.ripped.toFixed(3)} m3; push ${pushSteps()} steps; ${out.length} values`);
