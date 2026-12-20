// Reference data for the native dozers (native/src/machines/crawler.hpp, dozer.hpp, stones.hpp): the
// browser's own Dozer (src/dozer.ts, src/crawler.ts, src/stones.ts) with the real rigs of the BZ-24 bulldozer
// and the CZ-7 crawler dozer (public/models/dozer.glb, crawler.glb) at their spawn spots in the game, and a
// DT-25 dump truck (src/truck.ts) parked in the CZ-7's way, run in the browser's own step order
// (src/main.ts physicsStep): each machine's step, grains.step, world.step, terrain.relax(4); then per frame
// Terrain.update and the machines' updateVisual.
//
// The BZ-24 lowers its blade, cuts and pushes a heap across the meadow, steering a little, lifts, backs up,
// tilts and pitches its blade, cuts again and back-drags. The CZ-7 cuts a strip, lifts its blade, heads for
// the truck and pushes it sideways (machineContact.ts), then backs off. Their inputs are written out, so the
// native test replays them exactly.
//
// One Stones for both (as main.ts), its boulders left out (Boulders.spawn makes none, as the native world has
// no boulders yet): the stones' count, sizes and random draws still run as in the game. Out of this scene, as
// out of the native port so far: props, trees, boulders, track prints (drawing).
//
// Writes data/dozer_ref.f64 (f64 values): magic 'DOZ1'; per dozer the rig as the machine reads it (see
// `rig`); steps; per step: per dozer the inputs (6) and state (see `state`), the truck's state, grains count
// and hash. At the end: the stones' count, total material, hash of soil, loose and pressed.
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
import { Dozer } from '../../../src/dozer';
import { Stones } from '../../../src/stones';
import type { Boulders } from '../../../src/scenery';
import type { ExcavatorInput } from '../../../src/excavator';
import { loadTruckRig } from '../../../src/truckModel';
import { loadDozerRig, DOZER_BZ24, DOZER_CZ7 } from '../../../src/dozerModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

const STEPS = Number(process.argv[3] ?? 2400), PHYSICS_DT = 1 / 60, K = 4;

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
const stones = new Stones(T, { spawn: () => null } as unknown as Boulders);

// The two dozers at their spots in the game (src/main.ts), the truck parked across the CZ-7's way.
export const DOZER_AT = { x: 30, z: -1.5, yaw: Math.PI * 0.25 };
export const CRAWLER_AT = { x: 33, z: -6, yaw: Math.PI * 0.25 };
export const TRUCK_AT = { x: 47, z: 8, yaw: Math.PI * 0.75 };
const dozer = new Dozer(scene, world, T, grains, stones, await loadDozerRig('dozer.glb', DOZER_BZ24), DOZER_AT.x, DOZER_AT.z, DOZER_AT.yaw);
const crawler = new Dozer(scene, world, T, grains, stones, await loadDozerRig('crawler.glb', DOZER_CZ7), CRAWLER_AT.x, CRAWLER_AT.z, CRAWLER_AT.yaw);
const truck = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck.glb'), TRUCK_AT.x, TRUCK_AT.z, TRUCK_AT.yaw);
const dozers = [dozer, crawler];

type Any = Record<string, unknown>;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const v3 = (v: THREE.Vector3) => put(v.x, v.y, v.z);

/** The machine as it reads its rig: the track contacts, the blade's grains shape and hull. */
function rig(d: Dozer) {
  const M = d as unknown as Any;
  const contacts = M.contacts as { local: THREE.Vector3; dir: THREE.Vector3; tan: THREE.Vector3 }[];
  put(contacts.length);
  for (const c of contacts) { v3(c.local); v3(c.dir); v3(c.tan); }
  put(M.segLen as number, d.totalMass);
  const S = d.bladeH.shape;
  put(S.cx, S.halfW, S.cavityVolume, S.hull.length, d.bladeH.volume);
  const hull = d.bladeH.hullPoints();
  put(hull ? hull.length : 0, hull ? hashF32(hull, hull.length) : 0);
  v3(M.prevEdge as THREE.Vector3);
}

/** A dozer: pose (7), velocities (6), joints (3 angles, 3 speeds), belts, commands, holds, travel, slips (10),
 *  load, dug, stones, cutting, relief, last penetration, hold reference (NaN: none), spill debt, the blade's
 *  cut (9), the edge's last place (3), per contact jl, jt, n; the blade's tool push totals. */
function state(d: Dozer) {
  const M = d as unknown as Any;
  const b = d.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  put(d.j.lift, d.j.pitch, d.j.tilt, d.jv.lift, d.jv.pitch, d.jv.tilt);
  const belt = M.belt as number[], cmd = M.beltCmd as number[], hold = M.beltHold as number[], trav = M.beltTravel as number[];
  put(belt[0], belt[1], cmd[0], cmd[1], hold[0], hold[1], trav[0], trav[1], d.slip[0], d.slip[1]);
  const holdRef = M.holdRef as number | null;
  put(d.load, d.moved, d.stones, d.cutting ? 1 : 0, d.relief, M.prevPen as number, holdRef === null ? NaN : holdRef, M.spillDebt as number);
  const c = M.cut as Record<string, number>;
  put(c.loose, c.native, c.areaNative, c.areaLoose, c.heap, c.onRock, c.nx, c.nz, c.nv);
  v3(M.prevEdge as THREE.Vector3);
  for (const ct of M.contacts as { jl: number; jt: number; n: number }[]) put(ct.jl, ct.jt, ct.n);
  const push = M.push as { stats: { impulse: number; stalls: number; steps: number } } | null;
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

// ------------------------------------------------------------------ the operators
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
/** The blade's edge below the ground under it (m; + below). */
function bite(d: Dozer) {
  const e = (d as unknown as Any).prevEdge as THREE.Vector3;
  return T.heightAt(e.x, e.z) - e.y;
}
/** A dozer's operator: a list of phases, each until a condition or a step count. */
type Phase = { name: string; input: (s: number, d: Dozer) => Partial<ExcavatorInput>; until: (since: number, d: Dozer) => boolean };
function operator(d: Dozer, phases: Phase[]) {
  let k = 0, from = 0;
  return (s: number): ExcavatorInput => {
    while (k < phases.length && phases[k].until(s - from, d)) { k++; from = s; console.log(`  step ${s}: ${d.model} ${k < phases.length ? phases[k].name : 'idle'}`); }
    return { ...idle(), ...(k < phases.length ? phases[k].input(s - from, d) : {}) };
  };
}
const lower = (depth: number): Phase => ({ name: 'lower', input: () => ({ boom: -1 }), until: (t, d) => bite(d) > depth || t > 180 });
const steps = (n: number) => (t: number) => t >= n;
/** The BZ-24: cut and push, steer a little, lift, back up, tilt and pitch, cut again, back-drag. */
const bulldoze = operator(dozer, [
  { name: 'settle', input: () => ({}), until: steps(30) },
  lower(0.15),
  { name: 'push', input: (t) => ({ throttle: 1, steer: t > 300 && t < 420 ? 0.25 : 0 }), until: steps(600) },
  { name: 'lift', input: () => ({ boom: 1 }), until: steps(60) },
  { name: 'back', input: () => ({ throttle: -1, steer: 0.3 }), until: steps(240) },
  { name: 'tilt', input: () => ({ swing: 1 }), until: steps(40) },
  { name: 'pitch', input: () => ({ bucket: 1 }), until: steps(40) },
  lower(0.1),
  { name: 'push again', input: () => ({ throttle: 0.8 }), until: steps(390) },
  { name: 'down', input: () => ({ boom: -0.4 }), until: steps(20) },
  { name: 'back-drag', input: () => ({ throttle: -0.6 }), until: steps(200) },
  { name: 'square up', input: () => ({ swing: -1, bucket: -1 }), until: steps(40) },
]);
/** The CZ-7: cut a strip, lift, head for the truck and push it, then back off. */
const crawl = operator(crawler, [
  { name: 'settle', input: () => ({}), until: steps(40) },
  lower(0.12),
  { name: 'cut', input: () => ({ throttle: 1 }), until: steps(400) },
  { name: 'lift', input: () => ({ boom: 1 }), until: steps(50) },
  {
    name: 'to the truck',
    input: () => {
      const p = crawler.body.translation(), r = crawler.body.rotation(), t = truck.body.translation();
      const q = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert();
      const v = new THREE.Vector3(t.x - p.x, 0, t.z - p.z).applyQuaternion(q);
      const a = Math.atan2(-v.x, v.z); // + to the right (the machine's +X is its left)
      return { throttle: 0.7, steer: Math.max(-1, Math.min(1, a * 2)) };
    },
    until: (t) => { const push = (crawler as unknown as Any).push as { stats: { steps: number } } | null; return (!!push && push.stats.steps > 0) || t > 1200; },
  },
  { name: 'push the truck', input: () => ({ throttle: 1 }), until: steps(360) },
  { name: 'back off', input: () => ({ throttle: -0.8 }), until: steps(240) },
]);

put(0x315a4f44);
for (const d of dozers) rig(d);
put(STEPS);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const ins = [bulldoze(s), crawl(s)];
  for (let k = 0; k < 2; k++) {
    const i = ins[k];
    put(i.throttle, i.steer, i.swing, i.boom, i.stick, i.bucket);
    dozers[k].step(PHYSICS_DT, i);
  }
  truck.step(PHYSICS_DT, idle());
  grains.step(PHYSICS_DT);
  world.step();
  T.relax(4);
  for (const d of dozers) state(d);
  truckState();
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  T.update(PHYSICS_DT);
  for (const d of dozers) d.updateVisual();
  if (s % 60 === 0) {
    const f = (d: Dozer) => { const p = d.body.translation(); return `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) ${(d.speed * 3.6).toFixed(1)} km/h lift ${(d.j.lift * 180 / Math.PI).toFixed(1)} heap ${d.load.toFixed(2)} dug ${d.moved.toFixed(2)} slip ${d.slip[0].toFixed(2)}`; };
    const tp = truck.body.translation(), push = (crawler as unknown as Any).push as { stats: { steps: number; impulse: number } } | null;
    console.log(`step ${s}: BZ ${f(dozer)}; CZ ${f(crawler)}; truck (${tp.x.toFixed(2)}, ${tp.z.toFixed(2)}); push ${push ? push.stats.steps : 0}; ${grains.count} grains; stones ${stones.count}/${dozer.stones + crawler.stones}`);
  }
}
put((stones as unknown as Any).count as number, (stones as unknown as Any).debt as number);
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2]}/dozer_ref.f64`, new Float64Array(out));
const push = (crawler as unknown as Any).push as { stats: { impulse: number; stalls: number; steps: number } } | null;
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; BZ dug ${dozer.moved.toFixed(3)} m3, CZ dug ${crawler.moved.toFixed(3)} m3; push ${push ? `${push.stats.steps} steps, ${push.stats.impulse.toFixed(0)} N s` : 'none'}; ${out.length} values`);
