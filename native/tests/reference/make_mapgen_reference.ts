// Reference data for the native map generation: the browser's own map (src/mapgen.ts, src/noise.ts and
// the Terrain constructor), built for real. Writes data/mapgen_ref.bin; native/tests/mapgen_tests.cpp
// reads it.
//
// Layout (little-endian): u32 magic 'MAP1', u32 V (vertices per side), u32 bands, u32 rows per band;
// then for each of the 11 fields (rock, bed, soil, loose, fresh, water, disturbed, pressed, paved,
// pavedK, sand) and each band, the u32 FNV-1a hash of the band's bytes; then u32 stride, u32 count and
// count f64: every field's value at every stride-th vertex; then u32 n and n f64 probe results (see
// probes below, replayed in the same order by the test); then the trig check (see trig below): u32 n,
// u32 hashes of sin, cos and atan2 over n inputs, and u32 k, k f64 (x, sin, cos, y, atan2) of the first k.
import RAPIER from '@dimforge/rapier3d-compat';
import { writeFileSync } from 'node:fs';
import { Terrain } from '../../../src/terrain';
import { N } from '../../../src/sim/grid';
import * as M from '../../../src/mapgen';
import { fbm, valueNoise } from '../../../src/noise';

await RAPIER.init();
const V = N + 1, ROWS = 32, BANDS = Math.ceil(V / ROWS), STRIDE = 97;
const t0 = Date.now();
const t = new Terrain(new RAPIER.World({ x: 0, y: -9.81, z: 0 }));
console.log(`map built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

const buf: Buffer[] = [];
const u32 = (v: number) => { const b = Buffer.alloc(4); b.writeUInt32LE(v >>> 0); buf.push(b); };
const f64s = (a: number[]) => { const b = Buffer.alloc(a.length * 8); a.forEach((v, k) => b.writeDoubleLE(v, k * 8)); buf.push(b); };

const fields = [t.rock, t.bed, t.soil, t.loose, t.fresh, t.water, t.disturbed, t.pressed, t.paved, t.pavedK, t.sand];
u32(0x3150414d); u32(V); u32(BANDS); u32(ROWS);
for (const f of fields) {
  const bytes = new Uint8Array(f.buffer, f.byteOffset, f.byteLength), row = V * f.BYTES_PER_ELEMENT;
  for (let b = 0; b < BANDS; b++) {
    let h = 0x811c9dc5;
    const end = Math.min(V, (b + 1) * ROWS) * row;
    for (let i = b * ROWS * row; i < end; i++) { h ^= bytes[i]; h = Math.imul(h, 0x01000193); }
    u32(h);
  }
}
const sample: number[] = [];
for (let i = 0; i < V * V; i += STRIDE) for (const f of fields) sample.push(f[i]);
u32(STRIDE); u32(sample.length); f64s(sample);

// Probes: each mapgen function at fixed pseudo-random points, on the map and out to the distant
// scenery (|x|, |z| up to 900 m), plus the road and river paths and the pads.
let a = 20251217 >>> 0;
const rnd = () => {
  a = (a + 0x6d2b79f5) >>> 0; let q = a;
  q = Math.imul(q ^ (q >>> 15), q | 1); q ^= q + Math.imul(q ^ (q >>> 7), q | 61);
  return ((q ^ (q >>> 14)) >>> 0) / 4294967296;
};
const res: number[] = [];
const r = (...v: number[]) => res.push(...v);
const probe = (x: number, z: number) => {
  const s = M.surfaceAt(x, z), slope = rnd() * 1.2, extra = (rnd() - 0.5) * 4;
  const ri = M.riverAt(x, z); r(ri.sd, ri.halfW, ri.level);
  const L = M.lakeAt(x, z); r(L.level, L.d);
  const rd = M.roadAt(x, z); r(rd.d, rd.d < 1e8 ? rd.y : 0);
  const pad = M.padAt(x, z, 1.5), fld = M.fieldAt(x, z, 0.5);
  r(s, M.landAt(x, z), M.waterAt(x, z), M.heathAt(x, z), M.oldForestAt(x, z), M.outcrop(x, z), M.soilNoise(x, z));
  r(pad ? M.PADS.indexOf(pad) : -1, fld ? M.FIELDS.indexOf(fld) : -1, +M.developed(x, z), +M.developed(x, z, 4));
  r(+M.fertile(x, z, s, slope), M.soilDepthAt(x, z, s, slope, M.outcrop(x, z), M.soilNoise(x, z)));
  r(M.finishSurface(x, z, M.landAt(x, z) + extra), fbm(x * 0.37, z * 0.41, 5), valueNoise(x * 3.1, -z * 2.7));
};
for (let k = 0; k < 6000; k++) probe((rnd() - 0.5) * 600, (rnd() - 0.5) * 600);
for (let k = 0; k < 1500; k++) probe((rnd() - 0.5) * 1800, (rnd() - 0.5) * 1800);
const road = M.roadPath();
for (let k = 0; k < road.length; k += 3) probe(road[k].x + (rnd() - 0.5) * 12, road[k].z + (rnd() - 0.5) * 12);
r(road.length);
for (const p of road) r(p.x, p.z, p.y, p.dx, p.dz, p.s);
const river = M.riverPath(-320, 320, 3);
r(river.length);
for (const p of river) r(p.x, p.z, p.level, p.halfW, p.dx, p.dz);
for (const p of M.PADS) r(p.y);
u32(res.length); f64s(res);

// Trig: Math.sin, Math.cos and Math.atan2 on 2 million inputs from the same generator: kernel edges
// near pi/4 and 3pi/4, ordinary and medium-large arguments, tiny ones; atan2 in every quadrant, axes and
// zeros included. Hashed as u32 words of the doubles' bits.
{
  const n = 2000000, K = 2000, inp = new Float64Array(3);
  const words = new Uint32Array(inp.buffer);
  const hs = [0x811c9dc5, 0x811c9dc5, 0x811c9dc5];
  const mix = (j: number, v: number) => { inp[0] = v; for (let w = 0; w < 2; w++) { hs[j] ^= words[w]; hs[j] = Math.imul(hs[j], 0x01000193); } };
  const first: number[] = [];
  for (let i = 0; i < n; i++) {
    const u = rnd(), m = i % 8;
    const x = m === 0 ? Math.PI / 4 + (u - 0.5) * 0.01 : m === 1 ? 3 * Math.PI / 4 + (u - 0.5) * 0.01
      : m === 2 ? (u - 0.5) * 8 : m === 3 ? (u - 0.5) * 60 : m === 4 ? (u - 0.5) * 2e5
      : m === 5 ? (u - 0.5) * 1e-6 : m === 6 ? 0.78125 + u * 0.0042 : (u - 0.5) * 2000;
    const yq = rnd(), xq = rnd(), sel = i % 16;
    const y = sel === 0 ? 0 : sel === 1 ? -0 : (yq - 0.5) * (sel < 8 ? 600 : 2);
    const xx = sel === 2 ? 0 : sel === 3 ? 1 : (xq - 0.5) * (sel % 2 ? 600 : 3);
    const sn = Math.sin(x), cs = Math.cos(x), at = Math.atan2(y, xx);
    mix(0, sn); mix(1, cs); mix(2, at);
    if (i < K) first.push(x, sn, cs, y, xx, at);
  }
  u32(n); u32(hs[0]); u32(hs[1]); u32(hs[2]); u32(K); f64s(first);
}

const out = process.argv[2] ?? '.';
const all = Buffer.concat(buf);
writeFileSync(`${out}/mapgen_ref.bin`, all);
console.log(`mapgen_ref.bin: ${(all.length / 1e6).toFixed(2)} MB, ${res.length} probe values, in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
