// Reference data for the native walking excavator (native/src/machines/legs.hpp, walker_rig.hpp and excavator.hpp's
// walker parts): the browser's own Excavator (src/excavator.ts) with its legs (src/legs.ts) and its real rig
// (public/models/walker.glb, src/walkerModel.ts) at its spawn spot in the game with the game's WALKER_SPEC, run in
// the browser's own step order (src/main.ts physicsStep): the machine's step, grains.step, world.step,
// terrain.relax(4); then per frame Terrain.update.
//
// The walker stands, walks forward, walks on a curve, stops (its feet re-centre with a few steps), swings its arm
// round, digs, lifts, then sweeps the bucket low round past its own legs with the stick drawn in (the arm is
// held off the legs: keepArmClear) while dumping, and backs away on a curve. The inputs given each step are
// written out, so the native test replays them exactly.
//
// Math.random is mulberry32 seeded 0x5eed (the walker has no tracks to throw soil, but nothing is left to chance).
//
// Writes data/walker_ref.f64 (f64 values): magic 'WLK1'; the rig and legs as the machine reads them (see `rig`);
// steps; per step: the inputs (6), the walker's state (see `state`), grains count and hash. At the end: total
// material, hash of soil, loose and pressed.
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
import { Excavator, type ExcavatorInput } from '../../../src/excavator';
import { loadWalkerRig } from '../../../src/walkerModel';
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

// The walker at its spot in the game, with the game's spec (src/main.ts WALKER_AT, WALKER_SPEC).
export const WALKER_AT = { x: -4, z: -14, yaw: Math.PI * 0.15 };
export const WALKER_SPEC = {
  name: 'WALKING EXCAVATOR', model: 'STRIDER', travelLabel: 'LEGS', special: true,
  mass: 100000, armMass: 12000, armForce: 640000, swingTorque: 480000, bucketOpen: 65,
};
const wrig = await loadWalkerRig('walker.glb');
const exc = new Excavator(scene, world, T, grains, WALKER_AT.x, WALKER_AT.z, WALKER_AT.yaw, wrig, WALKER_SPEC);

type Any = Record<string, unknown>;
const E = exc as unknown as Any;
const L = exc.legs as unknown as Any;
interface LegS {
  home: THREE.Vector3; foot: THREE.Vector3; planted: boolean; want: THREE.Vector3; swing: number; load: number;
  yaw0: number; thighAng0: number; shinAng0: number; L1: number; L2: number; reach: [number, number];
}
const legStates = L.legs as LegS[];
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);

/** The rig and the legs as the machine reads them, and the bucket as the grains and Rapier see it. */
function rig() {
  v3(wrig.tipLocal); v3(wrig.mouthLocal); v3(wrig.openingLocal); put(wrig.bucketWidth);
  put(wrig.rest.boom, wrig.rest.stick, wrig.rest.bucket);
  put(wrig.legs.length);
  for (const l of wrig.legs) { v3(l.Y); v3(l.H); v3(l.K); v3(l.A); v3(l.axis); put(l.soleBelowAnkle); }
  put(wrig.legHulls.length);
  for (const h of wrig.legHulls) {
    v3(h.centre); put(h.radius, h.spheres.length);
    for (const s of h.spheres) { v3(s.c); put(s.r); }
  }
  put(wrig.armProbes.length);
  for (const p of wrig.armProbes) {
    v3(p.centre); put(p.radius, p.pts.length);
    for (const q of p.pts) v3(q);
  }
  for (const l of legStates) { v3(l.home); put(l.yaw0, l.thighAng0, l.shinAng0, l.L1, l.L2, l.reach[0], l.reach[1]); v3(l.foot); }
  v3(L.centre as THREE.Vector3); put(exc.legs!.tipBase);
  const bh = exc.bucketH, S = bh.shape;
  put(S.cx, S.halfW, S.cavityVolume, S.hull.length, bh.volume);
  const hull = bh.hullPoints()!;
  put(hull.length, hashF32(hull, hull.length));
  put(E.tipBase as number, E.digScale as number, exc.bucketJ.max);
}

/** The walker: pose (7), velocities (6), joints (4 × angle, vel), cut resistance, relief, dug, cutting, load,
 *  last penetration, arm held; the legs' phase, command, sway, speed, footfalls; per foot planted, swing, load,
 *  foot, want; the bucket's tool push totals. */
function state() {
  const b = exc.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  for (const j of [exc.swing, exc.boomJ, exc.stickJ, exc.bucketJ]) put(j.angle, j.vel);
  put(E.cutResist as number, exc.relief, exc.moved, exc.cutting ? 1 : 0, exc.load, E.prevPen as number, exc.armHeld);
  const cmd = L.cmd as { v: number; w: number };
  put(L.phase as number, cmd.v, cmd.w, L.swayOn as number, exc.legs!.speed, exc.legs!.footfalls);
  for (const l of legStates) { put(l.planted ? 1 : 0, l.swing, l.load); v3(l.foot); v3(l.want); }
  const push = E.push as { stats: { impulse: number; stalls: number; steps: number } } | null;
  put(push ? push.stats.impulse : 0, push ? push.stats.stalls : 0, push ? push.stats.steps : 0);
}

// ------------------------------------------------------------------ the operator
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
const towards = (now: number, target: number, band = 2 * DEG) => Math.abs(target - now) < band ? 0 : Math.sign(target - now) * Math.min(1, Math.abs(target - now) / (10 * DEG) + 0.25);
function tip() {
  const bk = (E.bucket as THREE.Object3D);
  bk.updateWorldMatrix(true, false);
  return (wrig.tipLocal.clone()).applyMatrix4(bk.matrixWorld);
}

let phase = 'settle', phaseAt = 0, digSwing = 0;
const go = (p: string, s: number) => { phase = p; phaseAt = s; };
function operate(s: number): ExcavatorInput {
  const i = idle();
  const since = s - phaseAt;
  if (phase === 'settle') {
    if (since >= 60) go('walk', s);
  } else if (phase === 'walk') {
    i.throttle = 1;
    if (since >= 500) go('turn', s);
  } else if (phase === 'turn') {
    i.throttle = 0.6; i.steer = 0.8;
    if (since >= 300) go('stop', s);
  } else if (phase === 'stop') {
    if (since >= 200) { digSwing = exc.swing.angle + 80 * DEG; go('toDig', s); }
  } else if (phase === 'toDig') { // boom up and the stick reached out clear of the legs, then swing round
    i.boom = towards(exc.boomJ.angle, 50 * DEG);
    i.stick = exc.boomJ.angle > 35 * DEG ? towards(exc.stickJ.angle, -70 * DEG) : 0;
    i.swing = exc.stickJ.angle > -85 * DEG ? towards(exc.swing.angle, digSwing) : 0;
    i.bucket = towards(exc.bucketJ.angle, -20 * DEG);
    if ((i.swing === 0 && i.boom === 0 && i.stick === 0 && i.bucket === 0) || since > 500) go('lower', s);
  } else if (phase === 'lower') {
    const t = tip();
    i.boom = -1;
    if (t.y < T.heightAt(t.x, t.z) - 0.5 || since > 240) go('dig', s);
  } else if (phase === 'dig') {
    i.stick = -1; i.bucket = since > 40 ? -1 : 0; i.boom = since > 70 ? 0.4 : 0;
    if (exc.bucketJ.angle < -140 * DEG || exc.load > 0.9 * exc.bucketCapacity || since > 220) go('lift', s);
  } else if (phase === 'lift') {
    i.bucket = exc.bucketJ.angle > -150 * DEG ? -1 : 0;
    i.boom = exc.bucketJ.angle < -100 * DEG ? 1 : 0.2;
    if (since > 160) go('sweep', s);
  } else if (phase === 'sweep') { // the bucket low and drawn in, swung round past the legs, dumping
    i.swing = -1;
    i.stick = 1;
    i.boom = exc.boomJ.angle > 5 * DEG ? -0.8 : 0;
    i.bucket = since > 200 ? 1 : 0;
    if (since >= 420) go('back', s);
  } else if (phase === 'back') {
    i.throttle = -0.7; i.steer = 0.3;
    i.boom = towards(exc.boomJ.angle, 40 * DEG);
    if (since >= 360) go('rest', s);
  }
  return i;
}

put(0x314b4c57);
rig();
put(STEPS);
let seed = 0x5eed;
Math.random = () => { seed = (seed + 0x6d2b79f5) | 0; let t = seed; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const i = operate(s);
  put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket);
  exc.step(PHYSICS_DT, i);
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  state();
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  if (s % 60 === 0) {
    const p = exc.body.translation(), t = tip();
    const feet = legStates.map((l) => (l.planted ? 'v' : '^')).join('');
    console.log(`step ${s} ${phase}: walker (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) feet ${feet} footfalls ${exc.legs!.footfalls} swing ${(exc.swing.angle / DEG).toFixed(0)} boom ${(exc.boomJ.angle / DEG).toFixed(0)} stick ${(exc.stickJ.angle / DEG).toFixed(0)} bucket ${(exc.bucketJ.angle / DEG).toFixed(0)}; tip (${t.x.toFixed(1)}, ${t.y.toFixed(1)}, ${t.z.toFixed(1)}) ground ${T.heightAt(t.x, t.z).toFixed(1)}; load ${exc.load.toFixed(2)} dug ${exc.moved.toFixed(2)}; held ${exc.armHeld}; ${grains.count} grains`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2]}/walker_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; dug ${exc.moved.toFixed(3)} m3; footfalls ${exc.legs!.footfalls}; arm held ${exc.armHeld} times; ${out.length} values`);
