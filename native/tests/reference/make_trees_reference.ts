// Reference data for the native trees as bodies (native/src/scenery/trees.hpp): the browser's own Forest
// (src/trees.ts) with the vegetation pack on the real map, beside the boulders, stones and rocks main.ts builds,
// and three machines driven into the broadleaf stand south-west of the start site, in the browser's own step
// order (src/main.ts physicsStep): each machine's step, grains.step, forest.beforeStep, world.step with the
// forest's hooks, boulders.surface, forest.step, terrain.relax(4); then per frame Terrain.update (which tells
// the forest where the ground changed), the machines' updateVisual and forest.update (the chips' lives).
//
// The DT-25 dump truck drives through the trees at speed (they snap at its bumper: the contact filter), brakes
// and backs over the logs (its tyres press them: propLoad); the BZ-24 drives into a trunk and leans on it until
// it goes over, and pushes the log; the excavator swings its arm and bucket through the trees beside it. The
// hitters are as main.ts builds them: every machine's tools, then the machines with none.
//
// Math.random (the chips, the soil a spinning track throws) is mulberry32 seeded 0x5eed.
//
// Writes data/trees_ref.f64 (f64 values): magic 'TRE1'; steps; per step the inputs (6 per machine), each
// machine's pose and velocities (13), the forest's knocked, broken, pieces, chips, hash of the pieces' poses,
// hash of the map trees' strains (f64 bytes), the boulders awake and their poses' hash, grains count and hash;
// every 30 steps every piece (tree index, y0, y1, body, log, pose, strain, quiet, age) and every standing
// tree near the scene (index, strain). At the end: total material, hash of soil, loose and pressed.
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

// The wood's end-grain texture (woodcut.ts ringTexture) is drawn on a canvas, which node has not: a canvas that
// draws nothing (the picture is not part of the simulation).
const ctx2d = new Proxy({}, { get: (_t, k) => (k === 'createRadialGradient' || k === 'createLinearGradient' ? () => ({ addColorStop() {} }) : () => {}), set: () => true });
(globalThis as unknown as Record<string, unknown>).document = { createElement: () => ({ width: 0, height: 0, getContext: () => ctx2d }) };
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
// As main.ts: the forest first, with the vegetation pack's models and measured sizes.
const veg = await pack(`${root}/public/models/vegetation.glb`);
const forest = new Forest(scene, world, T, veg);
T.onSurfaceChanged = (x0, z0, x1, z1) => forest.onSurfaceChanged(x0, z0, x1, z1);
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
void before;



// On the clear strip west of the broadleaf stand at x -20 to -5, z -180 to -150, facing east (+x) into it.
export const EXC_AT = { x: -27, z: -157.5, yaw: Math.PI / 2 };
export const DOZER_AT = { x: -32, z: -164.5, yaw: Math.PI / 2 };
export const TRUCK_AT = { x: -42, z: -173, yaw: Math.PI / 2 };
const exRig = await loadExcavatorRig('excavator.glb');
const exc = new Excavator(scene, world, T, grains, EXC_AT.x, EXC_AT.z, EXC_AT.yaw, exRig);
const dozer = new Dozer(scene, world, T, grains, stones, await loadDozerRig('dozer.glb', DOZER_BZ24), DOZER_AT.x, DOZER_AT.z, DOZER_AT.yaw);
const truck = new DumpTruck(scene, world, T, grains, await loadTruckRig('truck.glb'), TRUCK_AT.x, TRUCK_AT.z, TRUCK_AT.yaw);
const machines = [exc, dozer, truck];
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
const out: number[] = [];
const put = (...v: number[]) => { for (const x of v) out.push(x); };
const f64hash = (a: number[]) => { const f = new Float64Array(a); return hashF32(new Float32Array(f.buffer), f.length * 2); };
function machineState(b: RAPIER.RigidBody) {
  const p = b.translation(), r = b.rotation(), v = b.linvel(), w = b.angvel();
  put(p.x, p.y, p.z, r.x, r.y, r.z, r.w, v.x, v.y, v.z, w.x, w.y, w.z);
}
type Piece = { t: Any; y0: number; y1: number; body: RAPIER.RigidBody | null; log: RAPIER.Collider | null; strain: number; quiet: number; age: number };
const pieces = () => F.pieces as Piece[];
const trees = forest.trees as unknown as { x: number; z: number; collider: unknown; fallen: boolean; strain: number }[];
const mapTrees = trees.map((t, i) => [t, i] as const).filter(([t]) => t.collider);
const nearTrees = mapTrees.filter(([t]) => t.x > -45 && t.x < 0 && t.z > -185 && t.z < -145);
console.log(`${trees.length} trees, ${mapTrees.length} with trunks, ${nearTrees.length} near the scene`);
function piecePoses() {
  const a: number[] = [];
  for (const pc of pieces()) if (pc.body) { const t = pc.body.translation(), q = pc.body.rotation(); a.push(t.x, t.y, t.z, q.x, q.y, q.z, q.w); }
  const f = new Float32Array(a);
  return hashF32(f, f.length);
}
function listPieces() {
  put(pieces().length);
  for (const pc of pieces()) {
    put(trees.indexOf(pc.t as never), pc.y0, pc.y1, pc.body ? 1 : 0, pc.log ? 1 : 0);
    if (pc.body) { const t = pc.body.translation(), q = pc.body.rotation(); put(t.x, t.y, t.z, q.x, q.y, q.z, q.w); } else put(0, 0, 0, 0, 0, 0, 0);
    put(pc.strain, pc.quiet, pc.age);
  }
  put(nearTrees.length);
  for (const [t, i] of nearTrees) put(i, t.fallen ? 1 : 0, t.strain);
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
/** The DT-25: through the trees at speed, brake, back over the logs, and forward again. */
const haul = operator('DT-25', [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'drive', input: () => ({ throttle: 1 }), until: (t) => truck.body.translation().x > -3 || t > 600 },
  { name: 'brake and back', input: () => ({ throttle: -1, steer: 0.1 }), until: (t) => truck.body.translation().x < -30 || t > 900 },
  { name: 'stop', input: () => ({ throttle: 0 }), until: steps(120) },
  { name: 'forward', input: () => ({ throttle: 0.7 }), until: steps(500) },
]);
/** The BZ-24: into a trunk, leaning on it until it goes, pushing on; back, and again. */
const bulldoze = operator('BZ-24', [
  { name: 'settle', input: () => ({}), until: steps(30) },
  { name: 'push', input: (t) => ({ throttle: 1, steer: t > 500 && t < 560 ? 0.3 : 0 }), until: steps(1100) },
  { name: 'back', input: () => ({ throttle: -1 }), until: steps(300) },
  { name: 'push again', input: () => ({ throttle: 1, steer: -0.2 }), until: steps(700) },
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
/** The excavator: arm out to one side, down to trunk height, then swung through the trees, and back. */
const SWEEPS = [{ from: { x: -21, z: -162 }, to: { x: -21, z: -149 } }, { from: { x: -22, z: -150 }, to: { x: -20, z: -162 } }, { from: { x: -21, z: -162 }, to: { x: -24, z: -151 } }];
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
    if (t.y < T.heightAt(t.x, t.z) + 1.2 || since > 200) { target = swingTo(SWEEPS[cycle].to.x, SWEEPS[cycle].to.z); go('sweep', s); }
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

put(0x31455254);
put(STEPS);
let seed = 0x5eed;
Math.random = () => { seed = (seed + 0x6d2b79f5) | 0; let t = seed; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const view = new THREE.Vector3(-20, 0, -165);
const t1 = Date.now();
for (let s = 0; s < STEPS; s++) {
  const ins = [operate(s), bulldoze(s), haul(s)];
  for (const x of ins) put(x.throttle, x.steer, x.swing, x.boom, x.stick, x.bucket);
  machines.forEach((m, k) => m.step(PHYSICS_DT, ins[k]));
  grains.step(PHYSICS_DT);
  forest.beforeStep(hitters);
  world.step(stepEvents, forest.hooks);
  boulders.surface(T, PHYSICS_DT);
  forest.step(PHYSICS_DT, hitters);
  T.relax(4);
  for (const m of machines) machineState(m.body);
  put(forest.knocked, forest.broken, pieces().length, ((F.chips as Any).parts as unknown[]).length, piecePoses());
  put(f64hash(mapTrees.map(([t]) => t.strain)));
  put(boulders.items.filter((b) => !b.body.isSleeping()).length, boulderPoses());
  put(grains.count, hashF32(grains.positions as Float32Array, grains.count * 3));
  if (s % 30 === 29) listPieces();
  T.update(PHYSICS_DT);
  for (const m of machines) m.updateVisual();
  forest.update(PHYSICS_DT, view);
  if (s % 60 === 0) {
    const e = exc.body.translation(), d = dozer.body.translation(), k = truck.body.translation(), v = truck.body.linvel(), t = tip();
    console.log(`step ${s}: exc ${phase} tip (${t.x.toFixed(1)}, ${t.y.toFixed(1)}, ${t.z.toFixed(1)}) swing ${(exc.swing.angle / DEG).toFixed(0)}; BZ (${d.x.toFixed(1)}, ${d.z.toFixed(1)}); DT (${k.x.toFixed(1)}, ${k.z.toFixed(1)}) ${Math.hypot(v.x, v.z).toFixed(1)} m/s; knocked ${forest.knocked} broken ${forest.broken} pieces ${pieces().length} chips ${((F.chips as Any).parts as unknown[]).length}`);
  }
}
put(T.totalMaterial(), hashF32(T.soil, T.soil.length), hashF32(T.loose, T.loose.length), hashF32(T.pressed as unknown as Uint8Array, T.pressed.length));
writeFileSync(`${process.argv[2] ?? 'native/tests/data'}/trees_ref.f64`, new Float64Array(out));
console.log(`${STEPS} steps in ${((Date.now() - t1) / 1000).toFixed(1)} s; ${out.length} values; knocked ${forest.knocked}, broken ${forest.broken}, ${pieces().length} pieces`);
