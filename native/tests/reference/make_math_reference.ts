// Reference data for js::exp, js::expm1, js::tanh, js::tan and js::atan (src/terrain/js_exp.hpp): node's Math
// functions over the arguments the machines use (chassis.ts: tyre shear, rolling resistance, steering)
// and over random doubles of every size and sign. (Raise the loop counts for a longer check: 720,000
// cases have been compared, all equal, with node 22.)
// Writes data/math_ref.bin: u32 magic 'MTH1', u32 count, then count x (f, x, result) as f64, where f is
// 0 exp, 1 expm1, 2 tanh, 3 tan, 4 atan.
import { writeFileSync } from 'node:fs';

let s = 777;
const rnd = () => { s = (s + 0x6d2b79f5) | 0; let t = Math.imul(s ^ (s >>> 15), 1 | s); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
const f64 = new Float64Array(1);
const u32 = new Uint32Array(f64.buffer);
const fns = [Math.exp, Math.expm1, Math.tanh, Math.tan, Math.atan];
const rows: number[] = [];
const add = (x: number) => { for (let f = 0; f < 5; f++) rows.push(f, x, fns[f](x)); };
// The game's: exp(-m) for shear m in 0..4, tanh(w / 0.05) for wheel speeds, tan of steering angles.
for (let i = 0; i < 5000; i++) {
  add(-rnd() * 4); add((rnd() - 0.5) * 2000); add((rnd() - 0.5) * 1.3); add((rnd() - 0.5) * 1e-3);
}
for (let i = 0; i < 5000; i++) {
  u32[0] = (rnd() * 4294967296) >>> 0; u32[1] = (rnd() * 4294967296) >>> 0;
  add(f64[0]);
  add((rnd() - 0.5) * 1500);
  add((rnd() - 0.5) * 100);
  add((rnd() - 0.5) * 1e6);
  add((rnd() - 0.5) * Math.pow(2, -30 * rnd() * 2));
}
for (const x of [0, -0, 1, -1, 2, 0.5, Math.PI / 4, -Math.PI / 4, Math.PI / 2, 22, -22, 709.78, -745.2, 710, -746, 56 * Math.LN2,
  Math.LN2 / 2, 1.5 * Math.LN2, Infinity, -Infinity, NaN, 1e-310, -1e-310, 2 ** -28, 2 ** -54, 1e300]) add(x);
const head = new Uint32Array([0x3148544d, rows.length / 3]);
writeFileSync(`${process.argv[2]}/math_ref.bin`, Buffer.concat([Buffer.from(head.buffer), Buffer.from(new Float64Array(rows).buffer)]));
console.log(`math_ref.bin: ${rows.length / 3} cases`);
