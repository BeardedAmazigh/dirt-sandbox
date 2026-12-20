// Reference data for the native excavator (native/src/machines/excavator.hpp, tracks.hpp, tool_push.hpp): the
// browser's own Excavator (src/excavator.ts, src/tracks.ts, src/machineContact.ts) with its real rig
// (public/models/excavator.glb) at its spawn spot in the game, and a DT-25 dump truck (src/truck.ts) parked
// beside it, run in the browser's own step order (src/main.ts physicsStep): each machine's step, grains.step,
// world.step, terrain.relax(4); then per frame Terrain.update.
//
// The excavator drives forward, turns, swings its arm round to the side, digs, swings back over the
// truck's body and dumps: a full loading cycle, twice. An operator here is a small controller that reads
// the machine's joints; the inputs it gave each step are written out, so the native test replays them
// exactly. Then the excavator's bucket is pressed onto the truck's side, so the arm pushes the truck
// (machineContact.ts).
//
// Math.random (the soil a spinning track throws) is mulberry32 seeded 0x5eed, as the native test seeds the
// machine's `random`. Out of this scene, as out of the native port so far: props, trees, boulders, stones
// (no onNativeCut), the sleeper, track prints (drawing only).
//
// Writes data/excavator_ref.f64 (f64 values): magic 'EXC1'; the rig as the machine reads it (see `rig`);
// steps; per step: the inputs (6), the excavator's state (see `excState`), the truck's (see `truckState`),
// grains count and hash. At the end: total material, hash of soil, loose and pressed.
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
import { Excavator, type ExcavatorInput } from '../../../src/excavator';
import { loadTruckRig } from '../../../src/truckModel';
import { loadExcavatorRig } from '../../../src/excavatorModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = Number(process.argv[3] ?? 3600), PHYSICS_DT = 1 / 60, K = 4;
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

// The excavator at its spot in the game (src/main.ts), then the truck parked where the excavator can reach
// its body once it has driven up: to its right, facing the same way.
export const EXC_AT = { x: 4, z: 6, yaw: Math.PI * 0.85 };
export const TRUCK_AT = { x: 10.3, z: 4.5, yaw: Math.PI * 0.85 };
const exRig = await loadExcavatorRig('excavator.glb');
const exc = new Excavator(scene, world, T, grains, EXC_AT.x, EXC_AT.z, EXC_AT.yaw, exRig);
const truck = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck.glb'), TRUCK_AT.x, TRUCK_AT.z, TRUCK_AT.yaw);

type Any = Record<string, unknown>;
const E = exc as unknown as Any;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);

/** The rig as the machine reads it, and the bucket as the grains and Rapier see it. */
function rig() {
  v3(exRig.tipLocal); v3(exRig.mouthLocal); v3(exRig.openingLocal); put(exRig.bucketWidth);
  put(exRig.rest.boom, exRig.rest.stick, exRig.rest.bucket);
  const t = exRig.tracks!;
  put(t.halfSpan, t.shoeWidth, t.idler.y, t.idler.z, t.idler.r, t.sprocket.y, t.sprocket.z, t.sprocket.r, t.contacts.length);
  for (const c of t.contacts) v3(c);
  const bh = exc.bucketH, S = bh.shape;
  put(S.cx, S.halfW, S.cavityVolume, S.hull.length, bh.volume);
  const hull = bh.hullPoints()!;
  put(hull.length, hashF32(hull, hull.length));
  const contacts = E.contacts as { local: THREE.Vector3; dir: THREE.Vector3; tan: THREE.Vector3 }[];
  put(contacts.length);
  for (const c of contacts) { v3(c.local); v3(c.dir); v3(c.tan); }
  put(E.segLen as number, E.carW as number, E.tipBase as number, E.digScale as number);
}

/** Excavator: pose (7), velocities (6), joints (4 × angle, vel), belts, commands, holds, travel (8), cut
 *  resistance, relief, dug, cutting, load, last penetration, slips (2); per contact jl, jt, n; the bucket's
 *  tool push totals. */
function excState() {
  const b = exc.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  for (const j of [exc.swing, exc.boomJ, exc.stickJ, exc.bucketJ]) put(j.angle, j.vel);
  const belt = E.belt as number[], cmd = E.beltCmd as number[], hold = E.beltHold as number[], trav = E.beltTravel as number[];
  put(belt[0], belt[1], cmd[0], cmd[1], hold[0], hold[1], trav[0], trav[1]);
  put(E.cutResist as number, exc.relief, exc.moved, exc.cutting ? 1 : 0, exc.load, E.prevPen as number, exc.slip[0], exc.slip[1]);
  const contacts = E.contacts as { jl: number; jt: number; n: number }[];
  for (const c of contacts) put(c.jl, c.jt, c.n);
  const push = E.push as { stats: { impulse: number; stalls: number; steps: number } } | null;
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
const towards = (now: number, target: number, band = 2 * DEG) => Math.abs(target - now) < band ? 0 : Math.sign(target - now) * Math.min(1, Math.abs(target - now) / (10 * DEG) + 0.25);
/** The bucket's place relative to the machine: its tip, world. */
function tip() {
  const bk = (E.bucket as THREE.Object3D);
  bk.updateWorldMatrix(true, false);
  return (exRig.tipLocal.clone()).applyMatrix4(bk.matrixWorld);
}
/** The swing angle that points the arm at a world point. */
/** The bucket's mouth (the cavity's centre), world. */
function mouth() {
  const bk = (E.bucket as THREE.Object3D);
  bk.updateWorldMatrix(true, false);
  return (exRig.mouthLocal.clone()).applyMatrix4(bk.matrixWorld);
}
function swingTo(x: number, z: number) {
  const p = exc.body.translation(), r = exc.body.rotation();
  const q = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert();
  const d = new THREE.Vector3(x - p.x, 0, z - p.z).applyQuaternion(q);
  let a = Math.atan2(d.x, d.z);
  // The nearest way round from where the house is.
  while (a - exc.swing.angle > Math.PI) a -= 2 * Math.PI;
  while (a - exc.swing.angle < -Math.PI) a += 2 * Math.PI;
  return a;
}
function bedCentre() {
  const body = (truck as unknown as Any).rig as { body: THREE.Object3D };
  body.body.updateWorldMatrix(true, false);
  const s = truck.bed.spec;
  return new THREE.Vector3(0, s.floorY, (s.zTail + s.zFront) / 2).applyMatrix4(body.body.matrixWorld);
}

let phase = 'drive', phaseAt = 0, cycle = 0, digSwing = 0;
const go = (p: string, s: number) => { phase = p; phaseAt = s; };
function operate(s: number): ExcavatorInput {
  const i = idle();
  const since = s - phaseAt;
  if (phase === 'drive') { // forward, with a little steering at the end
    i.throttle = 1;
    if (since > 150) i.steer = 0.5;
    if (since >= 220) go('settle', s);
  } else if (phase === 'settle') {
    if (since >= 30) { digSwing = exc.swing.angle + 80 * DEG; go('toDig', s); }
  } else if (phase === 'toDig') { // swing round to the left with the boom up, stick out, bucket open
    // After a dump: lift clear and curl the bucket before swinging away from the truck.
    if (cycle > 0 && since < 60) { i.boom = 0.8; i.bucket = -1; return i; }
    i.boom = exc.boomJ.angle < 50 * DEG ? towards(exc.boomJ.angle, 50 * DEG) : 0;
    i.swing = exc.boomJ.angle > 45 * DEG ? towards(exc.swing.angle, digSwing) : 0;
    i.stick = exc.boomJ.angle > 35 * DEG && Math.abs(exc.swing.angle - digSwing) < 40 * DEG ? towards(exc.stickJ.angle, -80 * DEG) : 0;
    i.bucket = towards(exc.bucketJ.angle, -20 * DEG);
    if ((i.swing === 0 && i.boom === 0 && i.stick === 0 && i.bucket === 0) || since > 600) go('lower', s);
  } else if (phase === 'lower') { // into the ground
    const t = tip();
    i.boom = -1;
    if (t.y < T.heightAt(t.x, t.z) - 0.35 || since > 150) go('dig', s);
  } else if (phase === 'dig') { // stick in and curl: a full bucket
    i.stick = -1; i.bucket = since > 40 ? -1 : 0; i.boom = since > 70 ? 0.4 : 0;
    if (exc.bucketJ.angle < -140 * DEG || exc.load > 0.9 * exc.bucketCapacity || since > 220) go('lift', s);
  } else if (phase === 'lift') {
    i.bucket = exc.bucketJ.angle > -150 * DEG ? -1 : 0;
    i.boom = exc.bucketJ.angle < -100 * DEG ? 1 : 0.2;
    const t = tip(), bed = bedCentre();
    if (t.y > bed.y + 3.4 || since > 240) go('toTruck', s);
  } else if (phase === 'toTruck') { // swing back over the truck's body, reaching out to it
    const bed = bedCentre();
    i.swing = towards(exc.swing.angle, swingTo(bed.x, bed.z), 1.5 * DEG);
    const p = exc.body.translation();
    const reach = Math.hypot(bed.x - p.x, bed.z - p.z), t = mouth(), now = Math.hypot(t.x - p.x, t.z - p.z);
    i.stick = Math.abs(reach - now) < 0.4 ? 0 : Math.sign(reach - now) * 0.6;
    i.boom = t.y < bed.y + 2.9 ? 0.6 : t.y > bed.y + 3.7 ? -0.5 : 0;
    if ((i.swing === 0 && i.stick === 0 && i.boom === 0) || since > 400) go('dump', s);
  } else if (phase === 'dump') {
    i.bucket = 1;
    if (since === 1) { const t = mouth(), bed = bedCentre(); console.log(`  dump ${cycle}: mouth (${t.x.toFixed(2)}, ${t.y.toFixed(2)}, ${t.z.toFixed(2)}), bed (${bed.x.toFixed(2)}, ${bed.y.toFixed(2)}, ${bed.z.toFixed(2)}), load ${exc.load.toFixed(2)}`); }
    if (since > 220) {
      cycle++;
      if (cycle < 2) { go('toDig', s); }
      else go('press', s);
    }
  } else if (phase === 'press') { // bucket down onto the truck's side: the arm pushes the truck
    const p = truck.body.translation();
    i.swing = towards(exc.swing.angle, swingTo(p.x, p.z), 1 * DEG);
    i.boom = since > 60 && since < 200 ? -0.4 : 0;
    i.bucket = -0.3;
  }
  return i;
}

put(0x31435845);
rig();
put(STEPS);
let seed = 0x5eed;
Math.random = () => { seed = (seed + 0x6d2b79f5) | 0; let t = seed; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const i = operate(s);
  put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket);
  exc.step(PHYSICS_DT, i);
  truck.step(PHYSICS_DT, idle());
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  excState();
  truckState();
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  if (s % 60 === 0) {
    const p = exc.body.translation(), t = tip(), tp = truck.body.translation();
    console.log(`step ${s} ${phase}: exc (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) swing ${(exc.swing.angle / DEG).toFixed(0)} boom ${(exc.boomJ.angle / DEG).toFixed(0)} stick ${(exc.stickJ.angle / DEG).toFixed(0)} bucket ${(exc.bucketJ.angle / DEG).toFixed(0)}; tip (${t.x.toFixed(1)}, ${t.y.toFixed(1)}, ${t.z.toFixed(1)}) ground ${T.heightAt(t.x, t.z).toFixed(1)}; load ${exc.load.toFixed(2)} dug ${exc.moved.toFixed(2)}; truck (${tp.x.toFixed(2)}, ${tp.z.toFixed(2)}) bed ${truck.bed.volume.toFixed(3)}; ${grains.count} grains`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2]}/excavator_ref.f64`, new Float64Array(out));
const push = E.push as { stats: { impulse: number; stalls: number; steps: number } } | null;
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; dug ${exc.moved.toFixed(3)} m3; truck bed ${truck.bed.volume.toFixed(3)} m3; push ${push ? `${push.stats.steps} steps, ${push.stats.impulse.toFixed(0)} N s` : 'none'}; ${out.length} values`);
