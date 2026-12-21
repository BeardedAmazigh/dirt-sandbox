// Reference data for the native props as bodies (native/src/scenery/props.hpp): the browser's own Props
// (src/props.ts) on the real map, built where main.ts builds it (after the forest, the boulders, the stones and the
// bedded rocks, before the machines), and four machines driven into it in the browser's own step order (src/main.ts
// physicsStep): each machine's step, grains.step, forest.beforeStep, world.step with the forest's hooks,
// boulders.surface, forest.step, props.step, terrain.relax(4); then per frame Terrain.update (which tells the forest
// and the props where the ground changed) and the machines' updateVisual.
//
// The BZ-24 pushes through the yard's perimeter panels and the sign at the gate and on into the yard; the DT-25
// drives in through the gate into the stacked concrete pipes, backs out and goes again; the excavator swings its
// bucket through a power-line pole beside the road and round into the panels behind it; the site car drives
// through the corn field's fence and the farm's fence towards the bales. The hitters are as main.ts builds them:
// every machine's tools, then the machines with none.
//
// Math.random (the soil a spinning track throws) is mulberry32 seeded 0x5eed, from the first step.
//
// Writes data/props_ref.f64 (f64 values): magic 'PRP1'; steps; after building: bodies, colliders, breakables,
// movers, loose, boxes, total material, each crop mesh's count and matrices' hash, then the list (below); per step the inputs (6 per machine), each machine's
// pose and velocities (13), the props' broken and debris counts, hashes of the movers', loose bodies' and debris'
// poses (f32), the forest's knocked and pieces, the boulders' poses hash, grains count and hash; every 30 steps the
// list: each breakable's broken flag, each mover's, loose body's and debris body's pose (7). At the end: the crops'
// counts and hashes, total material, hash of soil, loose and pressed.
// The tyre and track prints (traces_ref.ts) follow each step's terrain update every 60 steps, and come last of all, then the tread textures' hashes.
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
import { DumpTruck } from '../../../src/truck';
import { loadTruckRig } from '../../../src/truckModel';
import { Forest, type TreeHitters } from '../../../src/trees';
import { Props } from '../../../src/props';
import { Car, SITE_CAR } from '../../../src/car';
import { loadCarRig } from '../../../src/carModel';
import type { GpuParams } from '../../../src/sim/grainLayout';
import { SyncGrains, hashF32 } from './sync_grains';
import { startTraces, stepTraces, putTraces, putTreads } from './traces_ref';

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

const STEPS = Number(process.argv[3] ?? 2400), PHYSICS_DT = 1 / 60, K = 4;
const DEG = Math.PI / 180;

// The wood's end-grain texture (woodcut.ts ringTexture) is drawn on a canvas, which node has not: a canvas that
// draws nothing (the picture is not part of the simulation).
const ctx2d = new Proxy({}, { get: (_t, k) => (k === 'createRadialGradient' || k === 'createLinearGradient' ? () => ({ addColorStop() {} }) : () => {}), set: () => true });
(globalThis as unknown as Record<string, unknown>).document = { createElement: () => ({ width: 0, height: 0, getContext: () => ctx2d }) };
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
// As main.ts: the forest first, with the vegetation pack's models and measured sizes.
const veg = await pack(`${root}/public/models/vegetation.glb`);
const forest = new Forest(scene, world, T, veg);
const clods = new Clods(scene, T);
const grains = new GranularSim(scene, T, clods, null, 'main');
const GS = grains as unknown as Record<string, unknown>;
GS.gpu = new SyncGrains(T, (GS.solverParams as () => GpuParams).call(grains), K); GS.solver = 'cpu';
// As main.ts: the boulders, the stones that come up as boulders, the bedded rocks.
const rockPack = await pack(`${root}/public/models/rocks.glb`);
const boulders = new Boulders(scene, world, T, rockPack);
const stones = new Stones(T, boulders);
grains.onNativeCut = (x, y, z, vol, spread) => stones.fromBucket(x, y, z, vol, spread);
new Rocks(scene, world, T, rockPack);

const P = new Props(scene, world, T);
T.onSurfaceChanged = (x0, z0, x1, z1) => { forest.onSurfaceChanged(x0, z0, x1, z1); P.onSurfaceChanged(x0, z0, x1, z1); };

export const EXC_AT = { x: -27, z: 41, yaw: Math.PI / 2 };
export const DOZER_AT = { x: -24, z: 23.4, yaw: -Math.PI / 2 };
export const TRUCK_AT = { x: -22, z: 30.2, yaw: -Math.PI / 2 };
export const CAR_AT = { x: 30, z: 139.5, yaw: Math.PI / 2 };
const exRig = await loadExcavatorRig('excavator.glb');
const exc = new Excavator(scene, world, T, grains, EXC_AT.x, EXC_AT.z, EXC_AT.yaw, exRig);
const dozer = new Dozer(scene, world, T, grains, stones, await loadDozerRig('dozer.glb', DOZER_BZ24), DOZER_AT.x, DOZER_AT.z, DOZER_AT.yaw);
const truck = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck.glb'), TRUCK_AT.x, TRUCK_AT.z, TRUCK_AT.yaw);
const car = new Car(scene, world, T, await loadCarRig('car.glb'), SITE_CAR, CAR_AT.x, CAR_AT.z, CAR_AT.yaw);
const machines = [exc, dozer, truck, car];
const hitters: TreeHitters[] = machines.flatMap((m) => m.tools.map((tool) => ({
  bucketTouches: (x: number, z: number, r: number, y0: number, y1: number) => tool.touches(x, z, r, y0, y1),
  bucketPos: (out: THREE.Vector3) => tool.pos(out),
  body: m.body,
  get swingSpeed() { return m.swingSpeed; },
})));
for (const m of machines) {
  if (m.tools.length) continue;
  hitters.push({
    bucketTouches: () => false,
    bucketPos: (out: THREE.Vector3) => { const t = m.body.translation(); return out.set(t.x, t.y, t.z); },
    body: m.body,
    get swingSpeed() { return m.swingSpeed; },
  });
}
const stepEvents = new RAPIER.EventQueue(true);

type Any = Record<string, unknown>;
const E = exc as unknown as Any;
const F = forest as unknown as Any;
const PA = P as unknown as Any;
type Breakable = { broken: boolean };
const breakables = PA.breakables as Breakable[];
const movers = PA.movers as { body: RAPIER.RigidBody }[];
const looseList = PA.loose as { body: RAPIER.RigidBody }[];
const debris = PA.debris as { body: RAPIER.RigidBody }[];
const cropMeshes = (PA.crops as Any).meshes as THREE.InstancedMesh[];
const cropHashes = () => { for (const m of cropMeshes) put(m.count, hashF32(m.instanceMatrix.array as Float32Array, m.count * 16)); };
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
function machineState(b: RAPIER.RigidBody) {
  const p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
}
function poseHash(list: { body: RAPIER.RigidBody }[]) {
  const a = new Float32Array(list.length * 7);
  list.forEach((l, i) => { const t = l.body.translation(), q = l.body.rotation(); a.set([t.x, t.y, t.z, q.x, q.y, q.z, q.w], i * 7); });
  return hashF32(a, a.length);
}
function listAll() {
  put(breakables.length);
  for (const b of breakables) put(b.broken ? 1 : 0);
  for (const list of [movers, looseList, debris]) {
    put(list.length);
    for (const l of list) { const t = l.body.translation(), q = l.body.rotation(); put(t.x, t.y, t.z, q.x, q.y, q.z, q.w); }
  }
}
function boulderPoses() {
  const a = new Float32Array(boulders.items.length * 7);
  boulders.items.forEach((b, i) => { const t = b.body.translation(), q = b.body.rotation(); a.set([t.x, t.y, t.z, q.x, q.y, q.z, q.w], i * 7); });
  return hashF32(a, a.length);
}

// ------------------------------------------------------------------ the operators
const idle = (): ExcavatorInput => ({ throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 });
type Phase = { name: string; input: (s: number) => Partial<ExcavatorInput>; until: (since: number) => boolean };
function operator(who: string, phases: Phase[]) {
  let k = 0, from = 0;
  return (s: number): ExcavatorInput => {
    while (k < phases.length && phases[k].until(s - from)) { k++; from = s; console.log(`  step ${s}: ${who} ${k < phases.length ? phases[k].name : 'idle'}`); }
    return { ...idle(), ...(k < phases.length ? phases[k].input(s - from) : {}) };
  };
}
const steps = (n: number) => (t: number) => t >= n;
/** The DT-25: in through the gate into the pipes, back out, and in again. */
const haul = operator('DT-25', [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'drive', input: () => ({ throttle: 1 }), until: (t) => truck.body.translation().x < -47 || t > 600 },
  { name: 'push', input: () => ({ throttle: 1 }), until: steps(90) },
  { name: 'back', input: () => ({ throttle: -1, steer: -0.2 }), until: (t) => truck.body.translation().x > -32 || t > 700 },
  { name: 'stop', input: () => ({ throttle: 0 }), until: steps(90) },
  { name: 'again', input: () => ({ throttle: 0.8, steer: 0.1 }), until: steps(500) },
]);
/** The BZ-24: through the panels and the sign, into the yard; back; and again a little to the north. */
const bulldoze = operator('BZ-24', [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'push', input: () => ({ throttle: 1 }), until: steps(900) },
  { name: 'back', input: () => ({ throttle: -1 }), until: steps(300) },
  { name: 'push again', input: () => ({ throttle: 1, steer: 0.25 }), until: steps(700) },
]);
/** The site car: east through the corn field's fence and the farm's, towards the bales. */
const drive = operator('car', [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'drive', input: () => ({ throttle: 0.8 }), until: (t) => car.body.translation().x > 54 || t > 900 },
  { name: 'brake', input: () => ({ throttle: 0 }), until: steps(200) },
  { name: 'back', input: () => ({ throttle: -0.6, steer: 0.3 }), until: steps(300) },
]);
const towards = (now: number, target: number, band = 2 * DEG) => Math.abs(target - now) < band ? 0 : Math.sign(target - now) * Math.min(1, Math.abs(target - now) / (10 * DEG) + 0.25);
function swingTo(x: number, z: number) {
  const p = exc.body.translation(), r = exc.body.rotation();
  const q = new THREE.Quaternion(r.x, r.y, r.z, r.w).invert();
  const d = new THREE.Vector3(x - p.x, 0, z - p.z).applyQuaternion(q);
  let a = Math.atan2(d.x, d.z);
  while (a - exc.swing.angle > Math.PI) a -= 2 * Math.PI;
  while (a - exc.swing.angle < -Math.PI) a += 2 * Math.PI;
  return a;
}
function tip() {
  const bk = (E.bucket as THREE.Object3D);
  bk.updateWorldMatrix(true, false);
  return (exRig.tipLocal.clone()).applyMatrix4(bk.matrixWorld);
}
/** The excavator: arm out, down to a metre over the ground, swung through the pole; out again, and round behind into the panels. */
const SWEEPS = [{ from: { x: -22, z: 47 }, to: { x: -22, z: 35 } }, { from: { x: -22, z: 35 }, to: { x: -33, z: 36 } }];
let phase = 'settle', phaseAt = 0, cycle = 0, target = 0;
const go = (p: string, s: number) => { phase = p; phaseAt = s; console.log(`  step ${s}: excavator ${p}`); };
function operate(s: number): ExcavatorInput {
  const i = idle();
  const since = s - phaseAt;
  if (phase === 'settle') {
    if (since >= 40) { target = swingTo(SWEEPS[0].from.x, SWEEPS[0].from.z); go('out', s); }
  } else if (phase === 'out') {
    i.boom = towards(exc.boomJ.angle, 40 * DEG);
    i.stick = exc.boomJ.angle > 25 * DEG ? towards(exc.stickJ.angle, -40 * DEG) : 0;
    i.swing = exc.boomJ.angle > 30 * DEG ? towards(exc.swing.angle, target) : 0;
    i.bucket = towards(exc.bucketJ.angle, -30 * DEG);
    if ((i.swing === 0 && i.boom === 0 && i.stick === 0 && i.bucket === 0) || since > 600) go('lower', s);
  } else if (phase === 'lower') {
    const t = tip();
    i.boom = -0.6;
    if (t.y < T.heightAt(t.x, t.z) + 1.0 || since > 200) { target = swingTo(SWEEPS[cycle].to.x, SWEEPS[cycle].to.z); go('sweep', s); }
  } else if (phase === 'sweep') {
    i.swing = towards(exc.swing.angle, target);
    if (i.swing === 0 || since > 500) {
      cycle++;
      if (cycle < SWEEPS.length) { target = swingTo(SWEEPS[cycle].from.x, SWEEPS[cycle].from.z); go('out', s); } else go('rest', s);
    }
  } else if (phase === 'rest') {
    i.boom = since < 80 ? 0.5 : 0;
  }
  return i;
}

put(0x31505250);
put(STEPS);
put(world.bodies.len(), world.colliders.len(), breakables.length, movers.length, looseList.length, (PA.boxes as THREE.InstancedMesh).count, T.totalMaterial());
cropHashes();
listAll();
console.log(`props: ${world.bodies.len()} bodies, ${world.colliders.len()} colliders, ${breakables.length} breakables, ${movers.length} movers, ${looseList.length} loose`);
let seed = 0x5eed;
Math.random = () => { seed = (seed + 0x6d2b79f5) | 0; let t = seed; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const ins = [operate(s), bulldoze(s), haul(s), drive(s)];
  for (const x of ins) put(x.throttle, x.steer, x.swing, x.boom, x.stick, x.bucket);
  machines.forEach((m, k) => m.step(PHYSICS_DT, ins[k]));
  grains.step(PHYSICS_DT);
  forest.beforeStep(hitters);
  world.step(stepEvents, forest.hooks);
  boulders.surface(T, PHYSICS_DT);
  forest.step(PHYSICS_DT, hitters);
  P.step(PHYSICS_DT, hitters);
  T.relax(4);
  for (const m of machines) machineState(m.body);
  put(P.broken, debris.length, poseHash(movers), poseHash(looseList), poseHash(debris));
  put(forest.knocked, (F.pieces as unknown[]).length);
  put(boulderPoses(), grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  if (s % 30 === 29) listAll();
  T.update(PHYSICS_DT);
  stepTraces(PHYSICS_DT);
  if (s % 60 === 0) putTraces(put);
  for (const m of machines) m.updateVisual();
  if (s % 60 === 0) {
    const d = dozer.body.translation(), k = truck.body.translation(), c = car.body.translation(), v = truck.body.linvel(), t = tip();
    console.log(`step ${s}: exc ${phase} tip (${t.x.toFixed(1)}, ${t.y.toFixed(1)}, ${t.z.toFixed(1)}); BZ (${d.x.toFixed(1)}, ${d.z.toFixed(1)}); DT (${k.x.toFixed(1)}, ${k.z.toFixed(1)}) ${Math.hypot(v.x, v.z).toFixed(1)} m/s; car (${c.x.toFixed(1)}, ${c.z.toFixed(1)}); broken ${P.broken} debris ${debris.length} knocked ${forest.knocked}`);
  }
}
cropHashes();
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
putTraces(put);
putTreads(put);
writeFileSync(`${process.argv[2] ?? 'native/tests/data'}/props_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; ${out.length} values; broken ${P.broken}, debris ${debris.length}`);
