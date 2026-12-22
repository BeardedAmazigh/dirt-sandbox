// Reference data for the native rocks and far terrain, from the browser's own code on the real map:
//   - the loose boulders the Boulders constructor seats on the ground (src/scenery.ts), as their bodies hold
//     them (variant, size, translation and rotation as Rapier's floats);
//   - the big fixed rocks of the Rocks constructor, as the instance matrices it draws them with;
//   - the land beyond the map (createFarTerrain): vertex count, index count, hashes of its positions,
//     colours, rockiness and normals, and its five colours (three.js linear values).
// Writes data/rocks_ref.bin; native/tests/rocks_tests.cpp reads it.
//
// Layout (little-endian): u32 magic 'RCK1'; u32 boulders; per boulder u32 variant, f64 size, f32 x, y, z,
// f32 qx, qy, qz, qw; u32 rock variants; per variant u32 count, count x 16 f32 (column-major matrices);
// far terrain: u32 vertices, u32 indices, u64 hashes of positions, colours, rocky, normals, u64 of the index
// list (as u32), then 5 x 3 f64 colours (a, b, forest, snow, bed).
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { readFileSync, writeFileSync } from 'node:fs';
import { Terrain } from '../../../src/terrain';
import { Boulders, Rocks, createFarTerrain } from '../../../src/scenery';
import type { Vegetation } from '../../../src/vegetation';

await RAPIER.init();

// loadModelPack (src/vegetation.ts), from bytes instead of a URL.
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

const bytes: Uint8Array[] = [];
const dv = (n: number, f: (d: DataView) => void) => { const b = new Uint8Array(n); f(new DataView(b.buffer)); bytes.push(b); };
const u32 = (v: number) => dv(4, (d) => d.setUint32(0, v, true));
const u64 = (v: bigint) => dv(8, (d) => d.setBigUint64(0, v, true));
const f64 = (v: number) => dv(8, (d) => d.setFloat64(0, v, true));
const f32 = (v: number) => dv(4, (d) => d.setFloat32(0, v, true));
function fnv(a: ArrayBufferView) {
  const b = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
  let h = 0xcbf29ce484222325n;
  for (let i = 0; i < b.length; i++) { h ^= BigInt(b[i]); h = (h * 0x100000001b3n) & 0xffffffffffffffffn; }
  return h;
}

const rocks = await pack(`${process.cwd()}/public/models/rocks.glb`);
const t0 = Date.now();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
const terrain = new Terrain(world);
const bScene = new THREE.Scene(), rScene = new THREE.Scene(), fScene = new THREE.Scene();
const boulders = new Boulders(bScene, world, terrain, rocks);
new Rocks(rScene, world, terrain, rocks);
const far = createFarTerrain(fScene);
console.log(`built in ${((Date.now() - t0) / 1000).toFixed(1)} s: ${boulders.items.length} boulders`);

u32(0x314b4352);  // 'RCK1'
u32(boulders.items.length);
for (const b of boulders.items) {
  const t = b.body.translation(), q = b.body.rotation();
  u32(b.variant); f64(b.size);
  for (const v of [t.x, t.y, t.z, q.x, q.y, q.z, q.w]) f32(v);
}
const ims = rScene.children.filter((o) => (o as THREE.InstancedMesh).isInstancedMesh) as THREE.InstancedMesh[];
// Rocks adds a mesh per variant that has rocks, in variant order: find each one's variant by its geometry.
const order = [...Array(11).keys()].map((v) => rocks.geo.get(`rock${v}`));
u32(order.length);
for (const g of order) {
  const im = ims.find((m) => m.geometry === g);
  u32(im ? im.count : 0);
  if (im) for (let i = 0; i < im.count * 16; i++) f32(im.instanceMatrix.array[i]);
}
const g = far.geometry;
const pos = g.getAttribute('position'), col = g.getAttribute('color'), rocky = g.getAttribute('rocky'), nrm = g.getAttribute('normal');
u32(pos.count); u32(g.index!.count);
for (const a of [pos, col, rocky, nrm]) u64(fnv(a.array as Float32Array));
u64(fnv(new Uint32Array(Array.from(g.index!.array))));
for (const h of ['#4f7a30', '#7b9a42', '#2f5228', '#f4f6f8', '#5d6650']) { const c = new THREE.Color(h); f64(c.r); f64(c.g); f64(c.b); }

const total = bytes.reduce((s, b) => s + b.length, 0);
const all = new Uint8Array(total);
let at = 0;
for (const b of bytes) { all.set(b, at); at += b.length; }
writeFileSync(`${process.argv[2]}/rocks_ref.bin`, all);
console.log(`rocks_ref.bin: ${total} bytes`);
