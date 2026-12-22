// Reference data for the native trees and model packs:
//   - every tree the browser's Forest constructor places (src/trees.ts), on the real map, before any play;
//   - each node of the two flat-coloured model packs (public/models/vegetation.glb and rocks.glb) as the
//     browser's loadModelPack leaves it (non-indexed, positions, colours and computed normals), as
//     vertex counts and FNV-1a hashes of the Float32Array bytes, plus the packs' measured tree sizes.
// Writes data/forest_ref.bin; native/tests/forest_tests.cpp reads it.
//
// Layout (little-endian): u32 magic 'FOR1'; u32 trees; per tree x, z, base, yaw, s (f64), species,
// variant, tint (u8 each, tint an index into TINTS below), u8 in_map; u32 packs; per pack: name length
// (u32), name, u32 nodes; per node: name length (u32), name, u32 vertices, u64 hash of positions, u64 of
// colours, u64 of normals, then f32 x 9 of its first vertex (position, colour, normal); then u32 dims
// count, per dims: species name length (u32), name, trunkR, trunkH, crownY, crownR, crownH, top (f64).
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { readFileSync, writeFileSync } from 'node:fs';
import { Terrain } from '../../../src/terrain';
import { Forest } from '../../../src/trees';
import type { Vegetation } from '../../../src/vegetation';
import { MAP_HALF } from '../../../src/mapgen';

await RAPIER.init();
const TINTS = ['#ffffff', '#e3efd2', '#f6f3d8', '#d3e4cc', '#fff3d6', '#e9f5e0', '#f0e6c8', '#cfdcc6'].map((c) => new THREE.Color(c).getHex());

// loadModelPack (src/vegetation.ts), from bytes instead of a URL.
async function pack(file: string): Promise<{ veg: Vegetation; names: string[] }> {
  const buf = readFileSync(file);
  const ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength);
  const gltf = await new GLTFLoader().parseAsync(ab, '');
  const geo = new Map<string, THREE.BufferGeometry>();
  const names: string[] = [];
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
    const name = mesh.name || o.parent?.name || '';
    geo.set(name, g);
    names.push(name);
  });
  const extras = (gltf.parser.json.asset?.extras ?? {}) as { dims?: Vegetation['dims'] };
  return { veg: { geo, dims: extras.dims ?? {} }, names };
}

function fnv(a: Float32Array) {
  const b = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
  let h = 0xcbf29ce484222325n;
  for (let i = 0; i < b.length; i++) { h ^= BigInt(b[i]); h = (h * 0x100000001b3n) & 0xffffffffffffffffn; }
  return h;
}

const root = process.cwd();
const veg = await pack(`${root}/public/models/vegetation.glb`);
const rocks = await pack(`${root}/public/models/rocks.glb`);

const t0 = Date.now();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
const terrain = new Terrain(world);
const forest = new Forest(new THREE.Scene(), world, terrain, veg.veg);
console.log(`terrain and forest built in ${((Date.now() - t0) / 1000).toFixed(1)} s: ${forest.trees.length} trees`);

const out: number[] = [];
const bytes: Uint8Array[] = [];
const u32 = (v: number) => { const b = new Uint8Array(4); new DataView(b.buffer).setUint32(0, v, true); bytes.push(b); };
const u64 = (v: bigint) => { const b = new Uint8Array(8); new DataView(b.buffer).setBigUint64(0, v, true); bytes.push(b); };
const f64 = (v: number) => { const b = new Uint8Array(8); new DataView(b.buffer).setFloat64(0, v, true); bytes.push(b); };
const f32 = (v: number) => { const b = new Uint8Array(4); new DataView(b.buffer).setFloat32(0, v, true); bytes.push(b); };
const u8 = (v: number) => bytes.push(Uint8Array.of(v));
const str = (s: string) => { const e = new TextEncoder().encode(s); u32(e.length); bytes.push(e); };
void out;

u32(0x31524f46);  // 'FOR1'
u32(forest.trees.length);
for (const t of forest.trees) {
  f64(t.x); f64(t.z); f64(t.base); f64(t.yaw); f64(t.s);
  u8(t.species); u8(t.variant);
  const ti = TINTS.indexOf(t.tint.getHex());
  if (ti < 0) throw new Error('unknown tint');
  u8(ti);
  u8(Math.abs(t.x) < MAP_HALF + 4 && Math.abs(t.z) < MAP_HALF + 4 ? 1 : 0);
}
u32(2);
for (const [name, p] of [['vegetation', veg], ['rocks', rocks]] as const) {
  str(name);
  u32(p.names.length);
  for (const n of p.names) {
    const g = p.veg.geo.get(n)!;
    // The packs interleave positions and colours in one buffer: read each attribute's own values.
    const flat = (name: string) => {
      const a = g.getAttribute(name);
      const f = new Float32Array(a.count * 3);
      for (let i = 0; i < a.count; i++) { f[i * 3] = a.getX(i); f[i * 3 + 1] = a.getY(i); f[i * 3 + 2] = a.getZ(i); }
      return f;
    };
    const pos = flat('position'), col = flat('color'), nrm = flat('normal');
    str(n);
    u32(g.getAttribute('position').count);
    u64(fnv(pos)); u64(fnv(col)); u64(fnv(nrm));
    for (const a of [pos, col, nrm]) for (let k = 0; k < 3; k++) f32(a[k]);
  }
}
const dims = Object.entries(veg.veg.dims);
u32(dims.length);
for (const [sp, d] of dims) { str(sp); for (const v of [d!.trunkR, d!.trunkH, d!.crownY, d!.crownR, d!.crownH, d!.top]) f64(v); }

const total = bytes.reduce((s, b) => s + b.length, 0);
const all = new Uint8Array(total);
let at = 0;
for (const b of bytes) { all.set(b, at); at += b.length; }
writeFileSync(`${process.argv[2]}/forest_ref.bin`, all);
console.log(`forest_ref.bin: ${total} bytes`);
