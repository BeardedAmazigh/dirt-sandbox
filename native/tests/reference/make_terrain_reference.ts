// Reference data for the native terrain: the browser's own Terrain (src/terrain.ts), built for real
// (the generated map, with a Rapier world), then edited by a fixed script of every ground function
// in six windows chosen by what lies there (road, yard, field, beach, river bank, bare rock).
// Writes data/terrain_ref.bin; native/tests/terrain_tests.cpp reads it (layout below).
//
// Layout (little-endian): u32 magic 'TRN1', u32 windows, u32 W (window side, vertices), then per
// window: i32 x0, z0, u32 kind; the 11 fields over W x W before the script (rock, bed, soil, loose,
// fresh, water as f32; disturbed, pressed, paved, pavedK, sand as u8); u32 n, n f64 results; the 11
// fields after. Then the whole map's statistics (u32 count, count f64), see stats() below.
import RAPIER from '@dimforge/rapier3d-compat';
import { writeFileSync } from 'node:fs';
import { Terrain, type BladeCut } from '../../../src/terrain';
import { N, CELL, HALF } from '../../../src/sim/grid';

await RAPIER.init();
const V = N + 1, W = 128, TILE = 32, DEEP = 120;
const t0 = Date.now();
const t = new Terrain(new RAPIER.World({ x: 0, y: -9.81, z: 0 }));
console.log(`terrain built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

// Windows: the first vertex (scanning a coarse grid, row-major) where each kind of ground lies.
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
    // Not overlapping an earlier window.
    if (wins.some((w) => Math.abs(w.x0 + W / 2 - ix) < W + 8 && Math.abs(w.z0 + W / 2 - iz) < W + 8)) continue;
    wins.push({ x0: ix - W / 2, z0: iz - W / 2, kind: k });
    break search;
  }
}
console.log('windows:', wins.map((w) => `${KINDS[w.kind]}@${w.x0},${w.z0}`).join(' '));

const out: number[] = [];  // bytes as numbers, assembled at the end
const buf: Buffer[] = [];
const u32 = (v: number) => { const b = Buffer.alloc(4); b.writeUInt32LE(v >>> 0); buf.push(b); };
const i32 = (v: number) => { const b = Buffer.alloc(4); b.writeInt32LE(v); buf.push(b); };
const fields = (w: { x0: number; z0: number }) => {
  for (const f of [t.rock, t.bed, t.soil, t.loose, t.fresh, t.water] as Float32Array[]) {
    const b = Buffer.alloc(W * W * 4);
    for (let z = 0; z < W; z++) for (let x = 0; x < W; x++) b.writeFloatLE(f[(w.z0 + z) * V + w.x0 + x], (z * W + x) * 4);
    buf.push(b);
  }
  for (const f of [t.disturbed, t.pressed, t.paved, t.pavedK, t.sand]) {
    const b = Buffer.alloc(W * W);
    for (let z = 0; z < W; z++) for (let x = 0; x < W; x++) b[z * W + x] = f[(w.z0 + z) * V + w.x0 + x];
    buf.push(b);
  }
};

u32(0x314e5254);
u32(wins.length);
u32(W);
for (const w of wins) {
  i32(w.x0); i32(w.z0); u32(w.kind);
  fields(w);
  const res: number[] = [];
  const r = (...v: number[]) => res.push(...v);
  const cx = (w.x0 + W / 2) * CELL - HALF, cz = (w.z0 + W / 2) * CELL - HALF;
  // Mud on the -x half of the beach window (as the water simulation would say).
  t.submerged = KINDS[w.kind] === 'beach' ? (ix: number) => ix < w.x0 + W / 2 : null;
  const probe = () => {
    for (let a = -4; a <= 4; a++) for (let b = -4; b <= 4; b++) {
      const x = cx + a * 1.37 + 0.11, z = cz + b * 1.29 - 0.07;
      r(t.heightAt(x, z), t.rockAt(x, z), t.waterAt(x, z));
      const i = t.index(Math.round(t.toGrid(x)), Math.round(t.toGrid(z)));
      r(t.topsoil(i), t.height(i));
    }
    r(t.groundVersion(cx - 8, cz - 8, cx + 8, cz + 8));
    const g = t.takeGpuRect();
    r(...(g ?? [-1, -1, -1, -1]));
  };
  const relax = (n: number) => { for (let k = 0; k < n; k++) t.relax(4); };
  probe();
  // Bucket cuts along a trench, and single bites.
  for (let s = 0; s < 12; s++) {
    const x = cx - 3 + s * 0.35, z = cz + 2;
    r(t.cut(x, z, 0.8, 0.6, 0.45, 0.3, t.heightAt(x, z) - 0.45, 0.25));
    relax(1);
  }
  for (let s = 0; s < 6; s++) { r(t.take(w.x0 + 40 + s, w.z0 + 70, 0.3), t.lastNative); }
  relax(2);
  probe();
  // Dumps: a splat, small and large exact drops.
  for (let s = 0; s < 5; s++) t.deposit(cx + 3, cz - 3, 0.4);
  for (let s = 0; s < 8; s++) t.depositAt(cx - 2.3 + s * 0.13, cz - 4.1, s % 2 ? 0.01 : 0.5);
  relax(3);
  // A ripper line.
  for (let s = 0; s < 10; s++) { const x = cx - 4 + s * 0.3; r(t.loosen(x, cz + 5, t.heightAt(x, cz + 5) - 0.4)); }
  relax(1);
  probe();
  // A dozer: forward along (0.8, 0.6), then backing up.
  const bc: BladeCut = { loose: 0, native: 0, areaNative: 0, areaLoose: 0, heap: 0, onRock: 0, nx: 0, nz: 0, nv: 0 };
  for (let s = 0; s < 24; s++) {
    const back = s >= 18, d = back ? 18 - (s - 18) : s;
    const x = cx - 6 + 0.8 * d * 0.12, z = cz - 1 + 0.6 * d * 0.12, e = t.heightAt(x, z) - 0.12;
    t.bladeCut(x, z, 0.8, 0.6, 1.4, 0.5, e, s % 3 === 0 ? 0.05 : 0, e + 1.1, back ? -1 : 1, bc);
    r(bc.loose, bc.native, bc.areaNative, bc.areaLoose, bc.heap, bc.onRock, bc.nx, bc.nz, bc.nv);
    relax(1);
  }
  probe();
  // Tracks pressing in, both ways, and trampling.
  for (let s = 0; s < 20; s++) {
    const x = cx + 4 - s * 0.2, z = cz + 6;
    r(t.press(x, z, -1, 0, 0.25, 0.4, 0.09, 0.012), t.press(x, z + 1.6, -1, 0, 0.25, 0.4, 0.09, 0.012));
  }
  for (let s = 0; s < 15; s++) t.trample(cx - 5 + s * 0.27, cz + 7.5);
  // Road and yard edges: steps and presses around the vertices whose pavedK is nearest 121 and 120,
  // either side of the cut-off (> 120 is hard ground).
  for (const target of [121, 120]) {
  let ex = -1, ez = -1, ek = 1e9;
  for (let iz = w.z0 + 8; iz < w.z0 + W - 8; iz++) for (let ix = w.x0 + 8; ix < w.x0 + W - 8; ix++) {
    const i = t.index(ix, iz), p = t.paved[i];
    if (p >= 1 && p <= 3 && Math.abs(t.pavedK[i] - target) < ek) { ek = Math.abs(t.pavedK[i] - target); ex = ix; ez = iz; }
  }
  r(ex, ez, ek);
  if (ex >= 0) {
    for (let a = -3; a <= 3; a++) for (let b = -3; b <= 3; b++) t.trample((ex + a) * CELL - HALF, (ez + b) * CELL - HALF);
    for (let s = 0; s < 13; s++) r(t.press((ex - 6 + s) * CELL - HALF, ez * CELL - HALF, 1, 0, 0.25, 0.4, 0.09, 0.012));
  }
  }
  relax(30);
  probe();
  u32(res.length);
  const b = Buffer.alloc(res.length * 8);
  res.forEach((v, k) => b.writeDoubleLE(v, k * 8));
  buf.push(b);
  fields(w);
}

// The whole map: what a compact layout can count on.
function stats(): number[] {
  let water = 0, paved = 0, pavedK = 0, sand = 0, rockDerived = 0, deep = 0, fresh01 = 0;
  for (let i = 0; i < V * V; i++) {
    const isDeep = t.rock[i] < t.bed[i] - 60;
    if (isDeep) deep++;
    if (t.rock[i] === Math.fround(t.bed[i] - (isDeep ? DEEP : 0))) rockDerived++;
    if (t.fresh[i] === 0 || t.fresh[i] === 1) fresh01++;
  }
  // Tiles of TILE x TILE vertices (the native sparse layers' tiling: ceil(V / TILE) per side)
  // holding anything but the default.
  const TS = Math.ceil(V / TILE);
  for (let tz = 0; tz < TS; tz++) for (let tx = 0; tx < TS; tx++) {
    let w = 0, p = 0, k = 0, s = 0;
    for (let z = tz * TILE; z < Math.min(V, tz * TILE + TILE); z++) for (let x = tx * TILE; x < Math.min(V, tx * TILE + TILE); x++) {
      const i = z * V + x;
      if (t.water[i] !== -Infinity) w = 1;
      if (t.paved[i]) p = 1;
      if (t.pavedK[i]) k = 1;
      if (t.sand[i]) s = 1;
    }
    water += w; paved += p; pavedK += k; sand += s;
  }
  return [V * V, Math.ceil(V / TILE) ** 2, water, paved, pavedK, sand, rockDerived, deep, fresh01];
}
const st = stats();
console.log('map stats [vertices, tiles, tiles with water, paved, pavedK, sand, rock = bed - deep, deep, fresh 0/1]:', st.join(' '));
u32(st.length);
const sb = Buffer.alloc(st.length * 8);
st.forEach((v, k) => sb.writeDoubleLE(v, k * 8));
buf.push(sb);
const all = Buffer.concat(buf);
writeFileSync(`${process.argv[2] ?? '.'}/terrain_ref.bin`, all);
console.log(`terrain_ref.bin: ${(all.length / 1048576).toFixed(2)} MB in ${((Date.now() - t0) / 1000).toFixed(1)} s`);
void out;
