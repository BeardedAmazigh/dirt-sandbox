// Runs the bundled grains_gpu_page.ts in headless Chromium (WebGPU on its software adapter) RUNS times on
// the solver stream, and writes data/grains_gpu_ref.f32 and data/grains_stream.f32.
//   node run_grains_gpu_reference.mjs <bundle.js> <stream dir> <data dir>
// The browser's solver does not repeat itself, so run A is the reference and the other runs say how far
// apart two runs come: the native test allows a few times the farthest of them from run A. With only
// one other run, that spread was itself a draw (the means of position and height above the ground
// failed for about one in 50 of the browser's own runs, judged against another pair); with five, none of
// 10 browser runs failed against any choice of reference and spread runs.
// The file: magic 0x4748, steps, measures per step (M), runs (RUNS), the KEEP steps (count, then each),
// the starting ground's hash (two 16-bit halves); then per step: n, each run's M measures (run A first),
// and at a KEEP step run A's positions (n x 4) and velocities (n x 4), then the largest |difference|
// between run A's positions and any other run's there.
import { createRequire } from 'node:module';
const { chromium } = createRequire(import.meta.url)('playwright');
import { readFileSync, writeFileSync, copyFileSync } from 'node:fs';
import http from 'node:http';

const [bundle, streamDir, dataDir] = process.argv.slice(2);
const files = { '/page.js': [readFileSync(bundle), 'text/javascript'], '/stream.f32': [readFileSync(`${streamDir}/stream.f32`), 'application/octet-stream'],
  '/heights.f32': [readFileSync(`${streamDir}/heights.f32`), 'application/octet-stream'], '/': [Buffer.from('<!doctype html><html><body></body></html>'), 'text/html'] };
const server = http.createServer((q, s) => {
  const f = files[q.url];
  if (!f) { s.statusCode = 404; s.end(); return; }
  s.setHeader('content-type', f[1]); s.end(f[0]);
}).listen(0, '127.0.0.1');
await new Promise((r) => server.once('listening', r));
const url = `http://127.0.0.1:${server.address().port}`;
const browser = await chromium.launch({ args: ['--enable-unsafe-webgpu', '--use-webgpu-adapter=swiftshader', '--enable-features=Vulkan'] });
const page = await browser.newPage();
page.on('console', (m) => console.log('page:', m.text()));
page.on('pageerror', (e) => console.log('page error:', e.message));
await page.goto(url + '/');
await page.addScriptTag({ url: url + '/page.js' });
const RUNS = 6;
const runs = [];
for (let r = 0; r < RUNS; r++) {
  const t0 = Date.now();
  const b64 = await page.evaluate(async () => {
    const get = async (u) => new Float32Array(await (await fetch(u)).arrayBuffer());
    const recs = await window.runGrainsGpu(await get('/stream.f32'), await get('/heights.f32'));
    let len = 0;
    for (const a of recs) len += a.length + 1;
    const all = new Float32Array(len);
    let p = 0;
    for (const a of recs) { all[p++] = a.length; all.set(a, p); p += a.length; }
    const u8 = new Uint8Array(all.buffer);
    let s = '';
    for (let i = 0; i < u8.length; i += 0x8000) s += String.fromCharCode(...u8.subarray(i, i + 0x8000));
    return btoa(s);
  }, undefined, { timeout: 0 });
  const buf = Buffer.from(b64, 'base64');
  const all = new Float32Array(buf.buffer, buf.byteOffset, buf.length / 4);
  const recs = [];
  for (let p = 0; p < all.length;) { const l = all[p++]; recs.push(all.subarray(p, p + l)); p += l; }
  runs.push(recs);
  console.log(`run ${r}: ${recs.length} steps in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
}
await browser.close();
server.close();

const KEEP = [1, 2, 3, 4, 6, 8, 12, 16, 17, 24, 32, 33, 48, 64, 65, 96, 128, 129, 192, 256, 257, 320, 321, 384, 385, 448, 449, 512, 513, 576, 577, 639];
const M = 12;
const H = new Uint32Array(readFileSync(`${streamDir}/heights.f32`).buffer.slice(0));
let h = 0x811c9dc5;
for (let i = 0; i < H.length; i++) { h ^= H[i]; h = Math.imul(h, 0x01000193) >>> 0; }
const [A, B] = runs;
for (const R of runs) for (let s = 0; s < A.length; s++) if (R[s][0] !== A[s][0]) throw new Error(`step ${s}: runs differ in grain count`);
const out = [0x4748, A.length, M, RUNS, KEEP.length, ...KEEP, h & 0xffff, h >>> 16];
let firstDiff = -1, same = 0;
for (let s = 0; s < A.length; s++) {
  const a = A[s], b = B[s], n = a[0];
  out.push(n);
  for (const R of runs) for (let k = 0; k < M; k++) out.push(R[s][1 + k]);
  let identical = a.length === b.length;
  for (let k = 0; identical && k < a.length; k++) if (a[k] !== b[k] && !(Number.isNaN(a[k]) && Number.isNaN(b[k]))) identical = false;
  if (identical) same++; else if (firstDiff < 0) firstDiff = s;
  if (KEEP.includes(s)) {
    for (let k = 0; k < n * 8; k++) out.push(a[1 + M + k]);
    let d = 0;
    for (const R of runs.slice(1)) for (let i = 0; i < n; i++) for (let c = 0; c < 3; c++) d = Math.max(d, Math.abs(a[1 + M + i * 4 + c] - R[s][1 + M + i * 4 + c]));
    out.push(d);
    console.log(`step ${s}: n ${n}, run A vs the others: largest position difference ${d.toExponential(2)} m; mean y ${a[2].toFixed(4)} / ${b[2].toFixed(4)}; rms speed ${a[4].toFixed(4)} / ${b[4].toFixed(4)}`);
  }
}
console.log(`runs A and B: ${same} of ${A.length} steps identical${firstDiff >= 0 ? `, first difference at step ${firstDiff}` : ''}`);
writeFileSync(`${dataDir}/grains_gpu_ref.f32`, Float32Array.from(out));
copyFileSync(`${streamDir}/stream.f32`, `${dataDir}/grains_stream.f32`);
console.log(`grains_gpu_ref.f32: ${out.length} floats`);
