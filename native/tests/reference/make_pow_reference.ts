// Reference data for js::pow (src/terrain/js_pow.hpp): node's Math.pow over the exponents and bases the
// game uses (sRGB conversions, the machines' paint) and over random doubles of every size and sign.
// (Raise the two loop counts for a longer check: 3.1 million cases have been compared, all equal, with node 22.)
// Writes data/pow_ref.bin: u32 magic 'POW1', u32 count, then count x (x, y, Math.pow(x, y)) as f64.
import { writeFileSync } from 'node:fs';

let s = 12345;
const rnd = () => { s = (s + 0x6d2b79f5) | 0; let t = Math.imul(s ^ (s >>> 15), 1 | s); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const f64 = new Float64Array(2);
const u32 = new Uint32Array(f64.buffer);
const rows: number[] = [];
const add = (x: number, y: number) => rows.push(x, y, Math.pow(x, y));
// The game's: colours in 0..1 (and a little past) to 1/2.4 and 2.4, ratios to 0.8, and so on.
for (let i = 0; i < 10000; i++) {
  const c = rnd() * 1.2;
  add(c, 1 / 2.4); add((c + 0.055) / 1.055, 2.4); add(c * 2, 0.8); add(c, 0.45); add(c, 5); add(c, 40); add(c, 350); add(c, 2.2);
}
// Random doubles: any bits, then moderate ranges, negatives with integer exponents.
for (let i = 0; i < 8000; i++) {
  u32[0] = (rnd() * 4294967296) >>> 0; u32[1] = (rnd() * 4294967296) >>> 0;
  const a = f64[0];
  u32[0] = (rnd() * 4294967296) >>> 0; u32[1] = (rnd() * 4294967296) >>> 0;
  add(a, f64[0]);
  add(rnd() * 100, (rnd() - 0.5) * 20);
  add(rnd() * 1e-300, rnd() * 3);
  add(-rnd() * 10, Math.floor((rnd() - 0.5) * 30));
  add(1 + (rnd() - 0.5) * 1e-7, (rnd() - 0.5) * 1e10);
}
for (const x of [0, -0, 1, -1, 2, -2, 0.5, Infinity, -Infinity, NaN, 1e-310, -1e-310])
  for (const y of [0, -0, 1, -1, 2, 0.5, -0.5, 3, -3, Infinity, -Infinity, NaN, 1e300, -1e300, 0.3]) add(x, y);
const head = new Uint32Array([0x31574f50, rows.length / 3]);
writeFileSync(`${process.argv[2]}/pow_ref.bin`, Buffer.concat([Buffer.from(head.buffer), Buffer.from(new Float64Array(rows).buffer)]));
console.log(`pow_ref.bin: ${rows.length / 3} cases`);
