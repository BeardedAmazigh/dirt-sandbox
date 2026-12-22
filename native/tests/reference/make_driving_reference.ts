// Reference data for the native wheeled machines (native/src/machines/chassis.hpp, car.hpp, truck.hpp): the
// browser's own Car and DumpTruck classes (src/car.ts, src/truck.ts, src/chassis.ts) on the real map, with
// their real rigs (public/models), driven by scripted inputs in the browser's own step order (src/main.ts
// physicsStep): each machine's step, grains.step, world.step, terrain.relax(4); then per frame Terrain.update.
// The site car, the crew wagon and the two dump trucks stand at their spawn spots in the game. The machines
// drive off, steer, brake, are held on the brake, reverse; grains are poured into the small truck's body and
// tipped out again. Water depth (wet ground) is the starting water's (WaterSim, not stepped), as in the
// native loop until the GPU's depths come back.
//
// Out of this scene, as out of the native port so far: props, trees, boulders, the other machines, the
// sleeper; tyre traces (drawing only).
//
// Writes data/driving_ref.f64 (f64 values): magic 'DRV1', steps, machines; per machine: kind (0 car, 1 wagon,
// 2 truck DT-25, 3 truck HT-30); then per step: spills (count, then x, y, z, vx, vy, vz, ok each), and per
// machine the state after the step (see `state`); then grains count and hash. At the end: total material, hash of soil, loose and pressed.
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
import { Car, SITE_CAR, CREW_WAGON } from '../../../src/car';
import { DumpTruck } from '../../../src/truck';
import { loadTruckRig, TRUCK_HT30 } from '../../../src/truckModel';
import { loadCarRig, CAR_CW } from '../../../src/carModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import type { ExcavatorInput } from '../../../src/excavator';
import { SyncGrains, hashF32 } from './sync_grains';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = 720, PHYSICS_DT = 1 / 60, K = 4;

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

// The machines at their spots in the game (src/main.ts), in the game's order of creation.
const truck = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck.glb'), 12, -4, Math.PI * 0.62);
const hauler = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck2.glb', TRUCK_HT30), 19, -11, Math.PI * 0.62);
const car = new Car(scene, world, T, await loadCarRig('car.glb'), SITE_CAR, -3, -1, -Math.PI * 0.3);
const wagon = new Car(scene, world, T, await loadCarRig('wagon.glb', CAR_CW), CREW_WAGON, -16, -12, -Math.PI * 0.75);
const machines: { m: Car | DumpTruck; kind: number }[] = [{ m: truck, kind: 2 }, { m: hauler, kind: 3 }, { m: car, kind: 0 }, { m: wagon, kind: 1 }];

const input = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
/** What each machine's driver does at step s. */
function drive(kind: number, s: number): ExcavatorInput {
  const i = input();
  const at = (a: number, b: number) => s >= a && s < b;
  if (kind === 0) { // the site car: away, a bend, braked hard, held, backed round, off again
    if (at(20, 200)) i.throttle = 1;
    else if (at(200, 320)) { i.throttle = 1; i.steer = 0.6; }
    else if (at(320, 380)) i.throttle = -1;
    else if (at(380, 440)) i.throttle = 0;
    else if (at(440, 560)) { i.throttle = -1; i.steer = -0.5; }
    else if (at(560, 720)) { i.throttle = 0.5; i.steer = 1; }
  } else if (kind === 1) { // the crew wagon: a slow start, a long bend, part throttle, a reverse
    if (at(40, 260)) { i.throttle = 0.7; i.steer = -0.3; }
    else if (at(260, 330)) i.throttle = -0.6;
    else if (at(330, 500)) { i.throttle = -1; i.steer = 0.8; }
    else if (at(500, 720)) i.throttle = 1;
  } else if (kind === 2) { // the DT-25: loaded while it waits, drives off, turns, brakes, tips, drives
    if (at(150, 300)) i.throttle = 1;
    else if (at(300, 360)) { i.throttle = 1; i.steer = -1; }
    else if (at(360, 440)) i.throttle = -0.8;
    else if (at(440, 600)) i.boom = 1;
    else if (s >= 600) { i.boom = -1; i.throttle = 0.6; }
  } else { // the HT-30: straight off, a weave, then backs up
    if (at(10, 260)) i.throttle = 0.8;
    else if (at(260, 400)) { i.throttle = 0.8; i.steer = Math.sin(s / 20); }
    else if (at(400, 470)) i.throttle = -1;
    else if (at(470, 720)) { i.throttle = -1; i.steer = 0.4; }
  }
  return i;
}

let seed = 4242;
const rnd = () => { seed = (seed + 0x6d2b79f5) | 0; let t = seed; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
type Any = Record<string, unknown>;
/** A machine's state: body pose (7), velocities (6), steering, drive; tip and payload (trucks); each wheel. */
function state(m: Car | DumpTruck) {
  const M = m as unknown as Any;
  const p = m.body.translation(), r = m.body.rotation(), v = m.body.linvel(), w = m.body.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  put(m.steer, m.steerVel, M.torque as number, M.brakePedal as number, M.holdPedal as number, M.gear as number);
  if (m instanceof DumpTruck) put(m.tip, m.tipVel, M.payloadMass as number, m.bed.volume);
  else put(0, 0, 0, 0);
  const wheels = M.wheels as Any[];
  put(wheels.length);
  for (const x of wheels) put(x.w as number, x.comp as number, x.compRate as number, x.jl as number, x.jt as number, x.n as number, x.spin as number, x.abs as number, x.hold as number);
}

put(0x31565244, STEPS, machines.length, ...machines.map((x) => x.kind));
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  for (const { m, kind } of machines) m.step(PHYSICS_DT, drive(kind, s));
  // Earth poured into the DT-25's body while it waits (as a bucket would): a few grains a step from above it.
  const spills: number[] = [];
  if (s >= 20 && s < 140 && s % 2 === 0) {
    const b = truck.bed.spec, body = (truck as unknown as Any).rig as { body: THREE.Object3D };
    body.body.updateWorldMatrix(true, false);
    for (let k = 0; k < 6; k++) {
      const p = new THREE.Vector3((rnd() - 0.5) * b.halfW * 1.4, b.floorY + 1.0 + k * 0.1, b.zTail + (b.zFront - b.zTail) * (0.25 + rnd() * 0.5)).applyMatrix4(body.body.matrixWorld);
      const vx = (rnd() - 0.5) * 0.4, vy = -rnd() * 0.5, vz = (rnd() - 0.5) * 0.4;
      const ok = grains.spill(p.x, p.y, p.z, vx, vy, vz);
      spills.push(p.x, p.y, p.z, vx, vy, vz, ok ? 1 : 0);
    }
  }
  put(spills.length / 7, ...spills);
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  for (const { m } of machines) state(m);
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  if (s % 120 === 0) console.log(`step ${s}: ${machines.map(({ m }) => { const p = m.body.translation(); return `(${p.x.toFixed(1)}, ${p.y.toFixed(1)}, ${p.z.toFixed(1)}) ${m.speed.toFixed(1)} m/s`; }).join('; ')}; ${grains.count} grains, bed ${truck.bed.volume.toFixed(3)} m3`);
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2]}/driving_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; truck poured ${truck.bed.poured.toFixed(3)} m3; ${out.length} values`);
