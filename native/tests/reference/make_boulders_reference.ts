// Reference data for the native boulders and rocks as bodies (native/src/scenery/boulders.hpp) and the machines'
// tools meeting them (propReaction in native/src/machines/dozer.hpp and excavator.hpp, Stones.fromBucket): the
// browser's own Boulders, Rocks and Stones (src/scenery.ts, src/stones.ts) on the real map with the real rock pack
// (public/models/rocks.glb), the BZ-24 bulldozer and the excavator with their real rigs, in the browser's own step
// order (src/main.ts physicsStep): each machine's step, grains.step, world.step, boulders.surface,
// terrain.relax(4); then per frame Terrain.update and the machines' updateVisual.
//
// The BZ-24 comes down the quarry floor with its blade in the ground into the rubble pile at the foot of the
// face, pushes, lifts, backs up, and pushes again; the excavator, beside the pile, digs among the boulders and
// dumps to its side, three times. Their inputs are written out, so the native test replays them exactly. The
// stones they turn up are real boulders (Boulders.spawn), and the grains report their native cuts to Stones
// (grains.onNativeCut, as main.ts).
//
// Math.random (the soil a spinning track throws) is mulberry32 seeded 0x5eed, as the native excavator's
// `random`. Out of this scene, as out of the native port so far: props, trees, track prints (drawing).
//
// Writes data/boulders_ref.f64 (f64 values): magic 'BLD1'; the boulders as placed (count; per boulder variant,
// slot, size, pose as Rapier's floats); the rocks' collider count; steps; per step: per machine the inputs (6),
// then the dozer's and the excavator's state (see `dozerState`, `excState`), the boulders' count, unearthed,
// stones, awake count and pose hash, grains count and hash; every 30 steps every boulder's variant, slot, size,
// dug flag and pose. At the end: total material, hash of soil, loose and pressed.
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
import { Dozer } from '../../../src/dozer';
import { Excavator, type ExcavatorInput } from '../../../src/excavator';
import { Stones } from '../../../src/stones';
import { Boulders, Rocks } from '../../../src/scenery';
import type { Vegetation } from '../../../src/vegetation';
import { loadDozerRig, DOZER_BZ24 } from '../../../src/dozerModel';
import { loadExcavatorRig } from '../../../src/excavatorModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';

const root = process.cwd();
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

// loadModelPack (src/vegetation.ts), from bytes instead of a URL (as make_rocks_reference.ts).
async function pack(file: string): Promise<Vegetation> {
  const buf = readFileSync(file);
  const gltf = await new GLTFLoader().parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
  const geo = new Map<string, THREE.BufferGeometry>();
  gltf.scene.updateMatrixWorld(true);
  gltf.scene.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh) return;
    let g = mesh.geometry.clone();
    g.applyMatrix4(mesh.matrixWorld);
    if (g.index) g = g.toNonIndexed();
    for (const k of Object.keys(g.attributes)) if (k !== 'position' && k !== 'color') g.deleteAttribute(k);
    g.computeVertexNormals();
    g.computeBoundingSphere();
    geo.set(mesh.name || o.parent?.name || '', g);
  });
  const extras = (gltf.parser.json.asset?.extras ?? {}) as { dims?: Vegetation['dims'] };
  return { geo, dims: extras.dims ?? {} };
}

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
// As main.ts: the boulders, the stones that come up as boulders, the bedded rocks.
const rockPack = await pack(`${root}/public/models/rocks.glb`);
const boulders = new Boulders(scene, world, T, rockPack);
const stones = new Stones(T, boulders);
grains.onNativeCut = (x, y, z, vol, spread) => stones.fromBucket(x, y, z, vol, spread);
const before = world.colliders.len();
new Rocks(scene, world, T, rockPack);
const rockColliders = world.colliders.len() - before;

// The BZ-24 on the quarry floor facing the rubble pile; the excavator beside the pile, its arm towards it.
export const DOZER_AT = { x: -6, z: -15, yaw: Math.PI };
export const EXC_AT = { x: 9, z: -21, yaw: Math.PI * 1.1 };
const dozer = new Dozer(scene, world, T, grains, stones, await loadDozerRig('dozer.glb', DOZER_BZ24), DOZER_AT.x, DOZER_AT.z, DOZER_AT.yaw);
const exRig = await loadExcavatorRig('excavator.glb');
const exc = new Excavator(scene, world, T, grains, EXC_AT.x, EXC_AT.z, EXC_AT.yaw, exRig);

type Any = Record<string, unknown>;
const E = exc as unknown as Any;
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };

/** The dozer: pose (7), velocities (6), joints (3 angles, 3 speeds), load, dug, stones, relief, cutting. */
function dozerState() {
  const b = dozer.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  put(dozer.j.lift, dozer.j.pitch, dozer.j.tilt, dozer.jv.lift, dozer.jv.pitch, dozer.jv.tilt);
  put(dozer.load, dozer.moved, dozer.stones, dozer.relief, dozer.cutting ? 1 : 0);
}
/** The excavator: pose (7), velocities (6), joints (4 × angle, vel), relief, dug, load, cutting. */
function excState() {
  const b = exc.body, p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
  for (const j of [exc.swing, exc.boomJ, exc.stickJ, exc.bucketJ]) put(j.angle, j.vel);
  put(exc.relief, exc.moved, exc.load, exc.cutting ? 1 : 0);
}
/** Every boulder's pose (translation, rotation), in the items' order, as floats. */
function poses() {
  const a = new Float32Array(boulders.items.length * 7);
  boulders.items.forEach((b, i) => {
    const t = b.body.translation(), q = b.body.rotation();
    a.set([t.x, t.y, t.z, q.x, q.y, q.z, q.w], i * 7);
  });
  return a;
}
function listBoulders(withDug: boolean) {
  put(boulders.items.length);
  for (const b of boulders.items) {
    const t = b.body.translation(), q = b.body.rotation();
    put(b.variant, b.slot, b.size);
    if (withDug) put(b.dug ? 1 : 0);
    put(t.x, t.y, t.z, q.x, q.y, q.z, q.w);
  }
}

// ------------------------------------------------------------------ the operators
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
/** The blade's edge below the ground under it (m; + below). */
function bite() {
  const e = (dozer as unknown as Any).prevEdge as THREE.Vector3;
  return T.heightAt(e.x, e.z) - e.y;
}
type Phase = { name: string; input: (s: number) => Partial<ExcavatorInput>; until: (since: number) => boolean };
function operator(who: string, phases: Phase[]) {
  let k = 0, from = 0;
  return (s: number): ExcavatorInput => {
    while (k < phases.length && phases[k].until(s - from)) { k++; from = s; console.log(`  step ${s}: ${who} ${k < phases.length ? phases[k].name : 'idle'}`); }
    return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
  };
}
const lower = (depth: number): Phase => ({ name: 'lower', input: () => ({ boom: -1 }), until: (t) => bite() > depth || t > 180 });
const steps = (n: number) => (t: number) => t >= n;
/** The BZ-24: into the rubble with the blade in the ground, lift, back up, again. */
const bulldoze = operator('BZ-24', [
  { name: 'settle', input: () => ({}), until: steps(30) },
  lower(0.12),
  { name: 'push', input: (t) => ({ throttle: 1, steer: t > 400 && t < 480 ? -0.2 : 0 }), until: steps(760) },
  { name: 'lift', input: () => ({ boom: 1 }), until: steps(60) },
  { name: 'back', input: () => ({ throttle: -1 }), until: steps(300) },
  lower(0.08),
  { name: 'push again', input: () => ({ throttle: 0.9, steer: 0.15 }), until: steps(600) },
  { name: 'lift', input: () => ({ boom: 1 }), until: steps(40) },
  { name: 'back', input: () => ({ throttle: -0.8 }), until: steps(240) },
]);

const towards = (now: number, target: number, band = 2 * DEG) => Math.abs(target - now) < band ? 0 : Math.sign(target - now) * Math.min(1, Math.abs(target - now) / (10 * DEG) + 0.25);
function tip() {
  const bk = (E.bucket as THREE.Object3D);
  bk.updateWorldMatrix(true, false);
  return (exRig.tipLocal.clone()).applyMatrix4(bk.matrixWorld);
}
function swingTo(x: number, z: number) {
  const p = exc.body.translation(), r = exc.body.rotation();
  const q = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert();
  const d = new THREE.Vector3(x - p.x, 0, z - p.z).applyQuaternion(q);
  let a = Math.atan2(d.x, d.z);
  while (a - exc.swing.angle > Math.PI) a -= 2 * Math.PI;
  while (a - exc.swing.angle < -Math.PI) a += 2 * Math.PI;
  return a;
}
/** Where the excavator digs: among the boulders at the east end of the pile, a little further each cycle. */
const DIG_AT = [{ x: 4, z: -27.5 }, { x: 5.5, z: -28 }, { x: 3, z: -28.5 }];
let phase = 'settle', phaseAt = 0, cycle = 0, digSwing = 0;
const go = (p: string, s: number) => { phase = p; phaseAt = s; console.log(`  step ${s}: excavator ${p}`); };
function operate(s: number): ExcavatorInput {
  const i = idle();
  const since = s - phaseAt;
  if (phase === 'settle') {
    if (since >= 40) { digSwing = swingTo(DIG_AT[0].x, DIG_AT[0].z); go('toDig', s); }
  } else if (phase === 'toDig') { // boom up, stick out, swing to the dig, bucket open
    if (cycle > 0 && since < 60) { i.boom = 0.8; i.bucket = -1; return i; }
    i.boom = exc.boomJ.angle < 45 * DEG ? towards(exc.boomJ.angle, 45 * DEG) : 0;
    i.stick = exc.boomJ.angle > 30 * DEG ? towards(exc.stickJ.angle, -70 * DEG) : 0;
    i.swing = exc.boomJ.angle > 40 * DEG && exc.stickJ.angle < -50 * DEG ? towards(exc.swing.angle, digSwing) : 0;
    i.bucket = towards(exc.bucketJ.angle, -20 * DEG);
    if ((i.swing === 0 && i.boom === 0 && i.stick === 0 && i.bucket === 0) || since > 600) go('lower', s);
  } else if (phase === 'lower') {
    const t = tip();
    i.boom = -1;
    if (t.y < T.heightAt(t.x, t.z) - 0.3 || since > 150) go('dig', s);
  } else if (phase === 'dig') {
    i.stick = -1; i.bucket = since > 40 ? -1 : 0; i.boom = since > 70 ? 0.4 : 0;
    if (exc.bucketJ.angle < -140 * DEG || exc.load > 0.9 * exc.bucketCapacity || since > 220) go('lift', s);
  } else if (phase === 'lift') {
    i.bucket = exc.bucketJ.angle > -150 * DEG ? -1 : 0;
    i.boom = exc.bucketJ.angle < -100 * DEG ? 1 : 0.2;
    if (exc.boomJ.angle > 40 * DEG || since > 200) go('toDump', s);
  } else if (phase === 'toDump') { // swing round to the side, away from the pile
    i.swing = towards(exc.swing.angle, digSwing + 90 * DEG);
    if (i.swing === 0 || since > 400) go('dump', s);
  } else if (phase === 'dump') {
    i.bucket = 1;
    if (since > 150) {
      cycle++;
      if (cycle < DIG_AT.length) { digSwing = swingTo(DIG_AT[cycle].x, DIG_AT[cycle].z); go('toDig', s); }
      else go('rest', s);
    }
  }
  return i;
}

put(0x31444c42);
listBoulders(false);
put(rockColliders);
console.log(`${boulders.items.length} boulders, ${rockColliders} rock colliders`);
put(STEPS);
let seed = 0x5eed;
Math.random = () => { seed = (seed + 0x6d2b79f5) | 0; let t = seed; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const di = bulldoze(s), ei = operate(s);
  put(di.throttle, di.steer, di.swing, di.boom, di.stick, di.bucket);
  put(ei.throttle, ei.steer, ei.swing, ei.boom, ei.stick, ei.bucket);
  dozer.step(PHYSICS_DT, di);
  exc.step(PHYSICS_DT, ei);
  grains.step(PHYSICS_DT);
  world.step();
  boulders.surface(T, PHYSICS_DT);
  T.relax(4);
  dozerState();
  excState();
  const awake = boulders.items.filter((b) => !b.body.isSleeping()).length;
  const ps = poses();
  put(boulders.items.length, boulders.unearthed, stones.count, awake, hashF32(ps, ps.length));
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  if (s % 30 === 29) listBoulders(true);
  T.update(PHYSICS_DT);
  dozer.updateVisual();
  exc.updateVisual();
  if (s % 60 === 0) {
    const d = dozer.body.translation(), e = exc.body.translation(), t = tip();
    console.log(`step ${s}: BZ (${d.x.toFixed(2)}, ${d.y.toFixed(2)}, ${d.z.toFixed(2)}) heap ${dozer.load.toFixed(2)} dug ${dozer.moved.toFixed(2)} stones ${dozer.stones}; exc (${e.x.toFixed(2)}, ${e.z.toFixed(2)}) ${phase} tip (${t.x.toFixed(1)}, ${t.y.toFixed(1)}, ${t.z.toFixed(1)}) load ${exc.load.toFixed(2)} relief ${exc.relief.toFixed(2)}; boulders ${boulders.items.length} awake ${awake} unearthed ${boulders.unearthed}; ${grains.count} grains`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; ${boulders.items.length} boulders, ${boulders.unearthed} unearthed, stones ${stones.count}`);
writeFileSync(`${process.argv[2]}/boulders_ref.f64`, new Float64Array(out));
console.log(`wrote ${process.argv[2]}/boulders_ref.f64 (${out.length} values)`);
