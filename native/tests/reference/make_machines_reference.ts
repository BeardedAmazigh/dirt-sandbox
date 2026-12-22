// Reference data for the native machine rigs (native/src/machines/*): each machine model as the browser's rig
// loader builds it (src/*Model.ts), at its rest pose, read off the three.js scene graph.
// Writes data/machines_ref.bin; native/tests/machines_tests.cpp reads it.
//
// Layout (little-endian): u32 magic 'MCH1'; u32 rigs; per rig: name length (u32), name, u32 meshes; per mesh,
// in Object3D.traverse order:
//   material: colour r, g, b (f64), roughness, metalness, opacity (f64), u8 transparent, u8 vertexColors,
//             u8 flatShading, u8 double-sided;
//   u8 castShadow, u8 receiveShadow; matrixWorld (16 x f64, column-major);
//   u32 vertices (unshared: an indexed geometry is expanded with toNonIndexed), u64 FNV-1a hashes of the
//   position, colour and normal Float32Arrays (0 when absent); f32 x 9 of the first vertex (position, colour,
//   normal; 0 when absent);
//   u32 instances (0 for a plain mesh), u64 hash of the instance matrices (Float32Array).
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { readFileSync, writeFileSync } from 'node:fs';
import { basename } from 'node:path';
import { loadTruckRig, TRUCK_HT30 } from '../../../src/truckModel';
import { loadBackhoeRig } from '../../../src/backhoeModel';
import { loadDozerRig, DOZER_BZ24, DOZER_CZ7 } from '../../../src/dozerModel';
import { loadRecoveryRig } from '../../../src/recoveryModel';
import { loadTransporterRig } from '../../../src/transporterModel';
import { loadExcavatorRig } from '../../../src/excavatorModel';
import { loadWalkerRig } from '../../../src/walkerModel';
import { loadCraneRig, CRANE_MC25 } from '../../../src/craneModel';
import { loadGraderRig } from '../../../src/graderModel';
import { loadLoaderRig } from '../../../src/loaderModel';
import { loadCarRig, CAR_CW } from '../../../src/carModel';

const root = process.cwd();
// The loaders fetch their model by URL; here, from public/models.
GLTFLoader.prototype.loadAsync = function (url: string) {
  const buf = readFileSync(`${root}/public/models/${basename(url)}`);
  return this.parseAsync(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength), '');
};

function fnv(a: ArrayLike<number> | undefined | null): bigint {
  if (!a) return 0n;
  const f = a instanceof Float32Array ? a : new Float32Array(a as ArrayLike<number>);
  const b = new Uint8Array(f.buffer, f.byteOffset, f.byteLength);
  let h = 0xcbf29ce484222325n;
  for (let i = 0; i < b.length; i++) { h ^= BigInt(b[i]); h = (h * 0x100000001b3n) & 0xffffffffffffffffn; }
  return h;
}
const vals = (attr: THREE.BufferAttribute | THREE.InterleavedBufferAttribute | undefined) => {
  if (!attr) return null;
  const out = new Float32Array(attr.count * 3);
  for (let i = 0; i < attr.count; i++) { out[i * 3] = attr.getX(i); out[i * 3 + 1] = attr.getY(i); out[i * 3 + 2] = attr.getZ(i); }
  return out;
};

const chunks: Buffer[] = [];
const u8 = (v: number) => chunks.push(Buffer.from([v ? 1 : 0]));
const u32 = (v: number) => { const b = Buffer.alloc(4); b.writeUInt32LE(v); chunks.push(b); };
const u64 = (v: bigint) => { const b = Buffer.alloc(8); b.writeBigUInt64LE(v); chunks.push(b); };
const f64 = (v: number) => { const b = Buffer.alloc(8); b.writeDoubleLE(v); chunks.push(b); };
const f32 = (v: number) => { const b = Buffer.alloc(4); b.writeFloatLE(v); chunks.push(b); };
const str = (s: string) => { const b = Buffer.from(s, 'utf8'); u32(b.length); chunks.push(b); };

function dump(name: string, model: THREE.Object3D) {
  model.updateMatrixWorld(true);
  const meshes: THREE.Mesh[] = [];
  model.traverse((o) => { if ((o as THREE.Mesh).isMesh) meshes.push(o as THREE.Mesh); });
  str(name);
  u32(meshes.length);
  for (const m of meshes) {
    const mat = m.material as THREE.MeshStandardMaterial;
    f64(mat.color.r); f64(mat.color.g); f64(mat.color.b);
    f64(mat.roughness); f64(mat.metalness); f64(mat.opacity);
    u8(mat.transparent ? 1 : 0); u8(mat.vertexColors ? 1 : 0); u8(mat.flatShading ? 1 : 0); u8(mat.side === THREE.DoubleSide ? 1 : 0);
    u8(m.castShadow ? 1 : 0); u8(m.receiveShadow ? 1 : 0);
    let shown = true;
    for (let o: THREE.Object3D | null = m; o; o = o === model ? null : o.parent) shown &&= o.visible;
    u8(shown ? 1 : 0);
    for (const e of m.matrixWorld.elements) f64(e);
    const g = m.geometry.index ? m.geometry.toNonIndexed() : m.geometry;
    const p = vals(g.attributes.position as THREE.BufferAttribute), c = vals(g.attributes.color as THREE.BufferAttribute),
      n = vals(g.attributes.normal as THREE.BufferAttribute);
    u32(p ? p.length / 3 : 0);
    u64(fnv(p)); u64(fnv(c)); u64(fnv(n));
    for (const a of [p, c, n]) for (let k = 0; k < 3; k++) f32(a ? a[k] : 0);
    const im = m as THREE.InstancedMesh;
    if (im.isInstancedMesh) { u32(im.count); u64(fnv(im.instanceMatrix.array.slice(0, im.count * 16) as Float32Array)); }
    else { u32(0); u64(0n); }
  }
  console.log(`${name}: ${meshes.length} meshes`);
}

const rigs: [string, () => Promise<THREE.Object3D>][] = [
  ['truck DT-25', async () => (await loadTruckRig('truck.glb')).model],
  ['truck HT-30', async () => (await loadTruckRig('truck2.glb', TRUCK_HT30)).model],
  ['car SC-4', async () => (await loadCarRig('car.glb')).model],
  ['car CW', async () => (await loadCarRig('wagon.glb', CAR_CW)).model],
  ['loader', async () => (await loadLoaderRig('loader.glb')).model],
  ['grader', async () => (await loadGraderRig('grader.glb')).model],
  ['crane TC-16', async () => (await loadCraneRig('crane.glb')).model],
  ['crane TC-16 hook', async () => (await loadCraneRig('crane.glb')).hook],
  ['crane MC-60', async () => (await loadCraneRig('crane2.glb', CRANE_MC25)).model],
  ['crane MC-60 hook', async () => (await loadCraneRig('crane2.glb', CRANE_MC25)).hook],
  ['backhoe', async () => (await loadBackhoeRig('backhoe.glb')).model],
  ['dozer BZ-24', async () => (await loadDozerRig('dozer.glb', DOZER_BZ24)).model],
  ['dozer CZ-7', async () => (await loadDozerRig('crawler.glb', DOZER_CZ7)).model],
  ['recovery', async () => (await loadRecoveryRig('recovery.glb')).model],
  ['recovery hook L', async () => (await loadRecoveryRig('recovery.glb')).hooks[0]],
  ['recovery hook R', async () => (await loadRecoveryRig('recovery.glb')).hooks[1]],
  ['transporter', async () => (await loadTransporterRig('transporter.glb')).model],
  ['transporter trailer', async () => (await loadTransporterRig('transporter.glb')).trailer],
  ['excavator', async () => (await loadExcavatorRig('excavator.glb')).model],
  ['walker', async () => (await loadWalkerRig('walker.glb')).model],
];
u32(0x3148434d);
u32(rigs.length);
for (const [name, load] of rigs) dump(name, await load());
writeFileSync(`${process.argv[2]}/machines_ref.bin`, Buffer.concat(chunks));
