// Reference data for the native starting water (src/water/water_init.cpp): the browser's own WaterSim
// (src/water.ts), built over the browser's real map and Terrain in node.
// Writes data/water_init_ref.bin; native/tests/water_init_tests.cpp reads it.
//
// Layout (little-endian): u32 magic 'WIN1', u32 S (coarse cells per side); 9 x u32 FNV-1a hashes of
// the arrays' bytes (bed, depth, river, outLevel, rough, fxp, fxn, fzp, fzn); u32 count, then per
// cell holding water or a held level: u32 index, 8 x f32 (depth, river, outLevel, rough, fxp, fxn,
// fzp, fzn).
import RAPIER from '@dimforge/rapier3d-compat';
import { writeFileSync } from 'node:fs';
import { Terrain } from '../../../src/terrain';
import { WaterSim } from '../../../src/water';
import { S, NONE } from '../../../src/sim/waterCore';

await RAPIER.init();
const t0 = Date.now();
const terrain = new Terrain(new RAPIER.World({ x: 0, y: -9.81, z: 0 }));
const w = new WaterSim(terrain);
console.log(`terrain and water built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

const fnv = (a: Float32Array) => {
  const b = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
  let h = 0x811c9dc5;
  for (let i = 0; i < b.length; i++) h = Math.imul(h ^ b[i], 0x01000193) >>> 0;
  return h;
};
const arrays = [w.bed, w.depth, w.river, w.outLevel, w.rough, w.fxp, w.fxn, w.fzp, w.fzn];
const cells: number[] = [];
for (let i = 0; i < S * S; i++) if (w.depth[i] > 0 || w.river[i] > NONE || w.outLevel[i] > NONE) cells.push(i);
const out = new ArrayBuffer(4 * (2 + 9 + 1 + cells.length * 9));
const u = new Uint32Array(out), f = new Float32Array(out);
let k = 0;
u[k++] = 0x314e4957; u[k++] = S;
for (const a of arrays) u[k++] = fnv(a);
u[k++] = cells.length;
for (const i of cells) {
  u[k++] = i;
  for (const a of arrays.slice(1)) f[k++] = a[i];
}
const dir = process.argv[2];
writeFileSync(`${dir}/water_init_ref.bin`, new Uint8Array(out));
let vol = 0;
for (const i of cells) vol += w.depth[i];
console.log(`water_init_ref.bin: ${cells.length} cells, ${(vol * 0.25).toFixed(1)} m³ of water`);
