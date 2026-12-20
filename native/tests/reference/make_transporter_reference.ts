// Reference data for the native transporter (native/src/machines/transporter.hpp): the browser's own Transporter
// (src/transporter.ts), the TL-60 with its real rig (public/models/transporter.glb) at its spawn spot in the game,
// run in the browser's own step order (src/main.ts physicsStep): updateCarried, the machine's step, grains.step,
// world.step, terrain.relax(4); then per frame Terrain.update and updateVisual.
//
// It drives off along the road and round a bend, brakes to a stop, lets its ramps down onto the ground (their tips
// finding it), waits, folds them up again, backs up a little and drives on. The inputs are written out, so the
// native test replays them exactly.
//
// Writes data/transporter_ref.f64 (f64 values): magic 'TRN1'; the rig as the machine reads it (see `rig`); steps;
// per step: the inputs (8), the state (see `state`), grains count and hash. At the end: total material, hash of
// soil, loose and pressed.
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
import { Transporter } from '../../../src/transporter';
import type { ExcavatorInput } from '../../../src/excavator';
import { loadTransporterRig } from '../../../src/transporterModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';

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
const water = new WaterSim(T);
T.submerged = (ix, iz) => water.depthAt(ix * T.cellSize - T.half, iz * T.cellSize - T.half) > 0.08;
TruckChassis.waterAt = (x, z) => water.depthAt(x, z);
console.log(`terrain and water built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

const scene = new THREE.Scene();
const clods = new Clods(scene, T);
const grains = new GranularSim(scene, T, clods, null, 'main');
const GS = grains as unknown as Record<string, unknown>;
GS.gpu = new SyncGrains(T, (GS.solverParams as () => GpuParams).call(grains), K); GS.solver = 'cpu';

// The transporter at its spot in the game (src/main.ts).
const AT = { x: -24.6, z: 57, yaw: 0.19 };
const trig = await loadTransporterRig('transporter.glb');
const tl = new Transporter(scene, world, T, trig, AT.x, AT.z, AT.yaw);

type Any = Record<string, unknown>;
const M = tl as unknown as Any;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };

function rig() {
  put(trig.wheels.length);
  for (const w of trig.wheels) { put(w.centre.x, w.centre.y, w.centre.z, w.radius, w.width, w.front ? 1 : 0, w.left ? 1 : 0); }
  put(trig.axles.length);
  for (const a of trig.axles) put(a.z, a.y, a.r);
  put(M.bogieZ as number, tl.totalMass);
}
function bodyState(b: RAPIER.RigidBody) {
  const p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
}
/** Tractor (13), steer and drive (6), per wheel (9), trailer (13), ramps and their speeds (4), ramps down, jt, jl,
 *  axle spin (4), per trailer contact comp, comp rate, n (3), load, hauled. */
function state() {
  bodyState(tl.body);
  put(tl.steer, tl.steerVel, M.torque as number, M.brakePedal as number, M.holdPedal as number, M.gear as number);
  for (const x of M.wheels as Any[])
    put(x.w as number, x.comp as number, x.compRate as number, x.jl as number, x.jt as number, x.n as number, x.spin as number, x.abs as number, x.hold as number);
  bodyState(tl.trailer);
  const rv = M.rampVel as number[];
  put(tl.ramps[0], tl.ramps[1], rv[0], rv[1], tl.rampsDown ? 1 : 0, M.jt as number, M.jl as number, M.axleSpin as number);
  for (const c of M.contacts as { comp: number; compRate: number; n: number }[]) put(c.comp, c.compRate, c.n);
  put(tl.load, tl.moved);
}

// ------------------------------------------------------------------ the driver
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
type Phase = { name: string; input: (t: number) => Partial<ExcavatorInput>; until: (t: number) => boolean };
const steps = (n: number) => (t: number) => t >= n;
const phases: Phase[] = [
  { name: 'settle', input: () => ({}), until: steps(60) },
  { name: 'drive', input: () => ({ throttle: 0.6 }), until: steps(240) },
  { name: 'bend', input: () => ({ throttle: 0.5, steer: -0.5 }), until: steps(180) },
  { name: 'straight', input: () => ({ throttle: 0.5 }), until: steps(120) },
  { name: 'brake', input: () => ({ throttle: -1 }), until: (t) => tl.speed < 0.05 && t > 20 || t > 300 },
  { name: 'stand', input: () => ({}), until: steps(40) },
  { name: 'ramps down', input: (t) => ({ boom: t < 10 ? -1 : 0 }), until: steps(360) },
  { name: 'ramps up', input: (t) => ({ boom: t < 10 ? 1 : 0 }), until: steps(300) },
  { name: 'back up', input: () => ({ throttle: -0.5 }), until: steps(200) },
  { name: 'stop', input: () => ({}), until: steps(90) },
  { name: 'drive on', input: () => ({ throttle: 0.7, steer: 0.3 }), until: steps(300) },
];
let k = 0, from = 0;
const op = (s: number): ExcavatorInput => {
  while (k < phases.length && phases[k].until(s - from)) {
    k++; from = s;
    console.log(`  step ${s}: ${k < phases.length ? phases[k].name : 'idle'}`);
  }
  return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
};

put(0x314e5254);
rig();
put(STEPS);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const i = op(s);
  put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket, i.aux1 ?? 0, i.aux2 ?? 0);
  tl.updateCarried([tl.body]);
  tl.step(PHYSICS_DT, i);
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  state();
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  tl.updateVisual();
  if (s % 60 === 0) {
    const p = tl.body.translation(), q = tl.trailer.translation();
    console.log(`step ${s}: tractor (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) ${(tl.speed * 3.6).toFixed(1)} km/h trailer (${q.x.toFixed(2)}, ${q.y.toFixed(2)}, ${q.z.toFixed(2)}) ramps ${(tl.ramps[0] / DEG).toFixed(1)} ${(tl.ramps[1] / DEG).toFixed(1)}`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2]}/transporter_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; ${out.length} values`);
