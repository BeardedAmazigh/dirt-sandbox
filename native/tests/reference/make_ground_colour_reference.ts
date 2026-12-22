// Reference data for the native ground colours: the browser's own per-vertex colours (Terrain.colorFor
// and the extra attributes fillChunk stores beside them), on the real map, in six windows chosen by
// what lies there (road, yard, field, beach, river bank, bare rock), before and after a fixed script of
// cuts, bites and dumps; and over the whole map at a stride. Writes data/ground_colour_ref.bin;
// native/tests/ground_colour_tests.cpp reads it.
//
// Layout (little-endian): u32 magic 'GCL1', u32 count of colour constants, then each as name length
// (u32), name bytes, r, g, b (f64; three.js linear values); u32 windows, u32 W; per window i32 x0, z0,
// u32 kind, then W x W x 6 f32 before the script and W x W x 6 f32 after it (r, g, b, rocky, looseness,
// bare: what fillChunk writes into its Float32Arrays); then u32 stride, u32 count, count x 6 f32 over
// the whole map (vertices 0, stride, 2 stride, ...).
import RAPIER from '@dimforge/rapier3d-compat';
import * as THREE from 'three';
import { writeFileSync } from 'node:fs';
import { Terrain } from '../../../src/terrain';
import { N, CELL, HALF } from '../../../src/sim/grid';

await RAPIER.init();
const V = N + 1, W = 96, DEEP = 120, STRIDE = 389;
const t0 = Date.now();
const t = new Terrain(new RAPIER.World({ x: 0, y: -9.81, z: 0 }));
console.log(`terrain built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const T = t as any;

const KINDS = ['road', 'yard', 'field', 'beach', 'riverbank', 'rock'] as const;
const has = (k: string, i: number) => {
  switch (k) {
    case 'road': return t.paved[i] === 1 && t.pavedK[i] > 250;
    case 'yard': return t.paved[i] === 2 || t.paved[i] === 3;
    case 'field': return t.paved[i] >= 4;
    case 'beach': return t.sand[i] > 200 && !Number.isFinite(t.water[i]);
    case 'riverbank': return Number.isFinite(t.water[i]) && Number.isFinite(t.water[i + 24]) === false;
    case 'rock': return t.soil[i] - (t.rock[i] < t.bed[i] - 60 ? DEEP : 0) < 0.05 && t.rock[i] > t.bed[i] - 60;
  }
  return false;
};
const wins: { x0: number; z0: number; kind: number }[] = [];
for (let k = 0; k < KINDS.length; k++) {
  search: for (let iz = 200; iz < N - 200; iz += 16) for (let ix = 200; ix < N - 200; ix += 16) {
    if (!has(KINDS[k], iz * V + ix)) continue;
    if (wins.some((w) => Math.abs(w.x0 + W / 2 - ix) < W + 16 && Math.abs(w.z0 + W / 2 - iz) < W + 16)) continue;
    wins.push({ x0: ix - W / 2, z0: iz - W / 2, kind: k });
    break search;
  }
}
console.log('windows:', wins.map((w) => `${KINDS[w.kind]}@${w.x0},${w.z0}`).join(' '));

const buf: Buffer[] = [];
const u32 = (v: number) => { const b = Buffer.alloc(4); b.writeUInt32LE(v >>> 0); buf.push(b); };
const i32 = (v: number) => { const b = Buffer.alloc(4); b.writeInt32LE(v); buf.push(b); };
const f64 = (v: number) => { const b = Buffer.alloc(8); b.writeDoubleLE(v); buf.push(b); };

// The colour constants, as three.js holds them (linear), for the native table to be checked against.
const HEX: Record<string, string> = {
  GRASS_A: '#4f7a30', GRASS_B: '#7b9a42', GRASS_DRY: '#a39c58', GRASS_LUSH: '#3d6a2a', GRAVEL: '#a59c88',
  GRAVEL_D: '#857c6a', YARD: '#9a927f', FARMYARD: '#a18c68', FURROW: '#6e4e33', FURROW_L: '#8b6844',
  STUBBLE: '#b9a05e', DIRT_A: '#985532', DIRT_B: '#7c4127', CUT: '#6a3920', PILE: '#8a4a2c', MOSS: '#6f7f4a',
  TOPSOIL: '#9a6a42', WET: '#6d5a44', DEEP: '#4f5a4c', SAND: '#c4a979', ROCK_HIGH: '#cbc7bd', DUNE: '#d6bd86',
  DUNE_D: '#bfa070', HEATHER: '#7f6a5a', BEACH: '#dcc795',
};
u32(0x314c4347);
u32(Object.keys(HEX).length);
for (const [name, hex] of Object.entries(HEX)) {
  const c = new THREE.Color(hex);
  u32(name.length); buf.push(Buffer.from(name, 'latin1'));
  f64(c.r); f64(c.g); f64(c.b);
}

// What fillChunk stores for vertex (ix, iz).
const col = new THREE.Color();
const vertex = (out: Buffer, at: number, ix: number, iz: number) => {
  const i = iz * V + ix;
  T.colorFor(i, ix, iz, col);
  const v = [col.r, col.g, col.b, T.rocky, Math.min(1, t.loose[i] / 0.12), T.bare];
  for (let k = 0; k < 6; k++) out.writeFloatLE(Math.fround(v[k]), at + k * 4);
};
const window = (w: { x0: number; z0: number }) => {
  const b = Buffer.alloc(W * W * 24);
  for (let z = 0; z < W; z++) for (let x = 0; x < W; x++) vertex(b, (z * W + x) * 24, w.x0 + x, w.z0 + z);
  buf.push(b);
};

u32(wins.length);
u32(W);
for (const w of wins) {
  i32(w.x0); i32(w.z0); u32(w.kind);
  window(w);
  const cx = (w.x0 + W / 2) * CELL - HALF, cz = (w.z0 + W / 2) * CELL - HALF;
  const relax = (n: number) => { for (let k = 0; k < n; k++) t.relax(4); };
  // A trench of bucket cuts (fresh cut walls), single bites, a heap of dumps, a pile of exact drops.
  for (let s = 0; s < 14; s++) {
    const x = cx - 4 + s * 0.4, z = cz + 3;
    t.cut(x, z, 0.8, 0.6, 0.45, 0.3, t.heightAt(x, z) - 0.6, 0.25);
    relax(1);
  }
  for (let s = 0; s < 6; s++) t.take(w.x0 + 20 + s, w.z0 + 30, 0.3);
  for (let s = 0; s < 6; s++) t.deposit(cx + 4, cz - 4, 0.5);
  for (let s = 0; s < 8; s++) t.depositAt(cx - 3 + s * 0.13, cz - 6, s % 2 ? 0.01 : 0.4);
  relax(3);
  window(w);
}

const all: Buffer[] = [];
let count = 0;
for (let i = 0; i < V * V; i += STRIDE) {
  const b = Buffer.alloc(24);
  vertex(b, 0, i % V, Math.floor(i / V));
  all.push(b);
  count++;
}
u32(STRIDE); u32(count);
buf.push(...all);

const outDir = process.argv[2] ?? '.';
writeFileSync(`${outDir}/ground_colour_ref.bin`, Buffer.concat(buf));
console.log(`wrote ${outDir}/ground_colour_ref.bin: ${wins.length} windows of ${W}^2, ${count} map samples`);
