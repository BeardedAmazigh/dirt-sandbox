import * as THREE from 'three';
import { fbm } from './noise';

/**
 * The world's shape, as pure functions of (x, z) in metres. The playable map is the square
 * |x|, |z| < MAP_HALF; the same functions continue outside it for the distant scenery.
 *
 * Layout (−z is north):
 *   - start meadow around the origin, with the quarry's rock bench just to the north
 *   - a mountain massif to the north-east, rolling wooded hills to the west
 *   - a lake in a basin to the north-west, with sandy beaches
 *   - an old, dense forest in the far west
 *   - a sandy heath with low dunes and a few pines to the south-west
 *   - a river crossing the south from west to east, through gaps in the ring of mountains
 *   - farmland beyond the river to the south and south-east
 *   - a ring of high mountains along the map edge
 */
export const MAP_HALF = 256;

const smooth = THREE.MathUtils.smoothstep;
const clamp = THREE.MathUtils.clamp;

/** 1 on ridges, 0 in valleys: sharp crests for mountains. */
function ridged(x: number, z: number, oct: number) {
  let sum = 0, amp = 1, freq = 1, norm = 0;
  for (let i = 0; i < oct; i++) {
    const n = 1 - Math.abs(fbm(x * freq + i * 17.3, z * freq - i * 9.1, 1));
    sum += n * n * amp; norm += amp; amp *= 0.5; freq *= 2.03;
  }
  return sum / norm;
}

// ------------------------------------------------------------------ river

const R_X0 = -900, R_X1 = 900, R_STEP = 4;
const R_COUNT = (R_X1 - R_X0) / R_STEP + 1;
/** Centre line z(x) of the river, and its water level, sampled along x. */
const riverZ = new Float32Array(R_COUNT);
const riverW = new Float32Array(R_COUNT);
let riverReady = false;

function centreZ(x: number) {
  return 78 + 22 * Math.sin(x * 0.0125 + 1.0) + 14 * fbm(x * 0.008 + 5, 2.5, 3);
}
/** Half-width of the channel (m). */
function riverHalfWidth(x: number) { return 5 + 1.6 * fbm(x * 0.02, 7.7, 2); }
const RIVER_DEPTH = 1.1;

function initRiver() {
  if (riverReady) return;
  riverReady = true;
  for (let i = 0; i < R_COUNT; i++) riverZ[i] = centreZ(R_X0 + i * R_STEP);
  // Water level: the ground along the centre line, smoothed, never rising downstream (west → east).
  const g = new Float32Array(R_COUNT);
  for (let i = 0; i < R_COUNT; i++) g[i] = landform(R_X0 + i * R_STEP, riverZ[i]);
  const s = new Float32Array(R_COUNT);
  const K = 4;
  for (let i = 0; i < R_COUNT; i++) {
    let m = Infinity;
    for (let k = -K; k <= K; k++) m = Math.min(m, g[clamp(i + k, 0, R_COUNT - 1)]);
    s[i] = m;
  }
  // Downstream of the map's west edge the level never rises; upstream it just follows the land.
  const i0 = Math.round((-MAP_HALF - 40 - R_X0) / R_STEP);
  let level = Infinity;
  for (let i = 0; i < R_COUNT; i++) {
    if (i < i0) { riverW[i] = s[i] - 0.7; continue; }
    level = Math.min(level, s[i] - 0.7);
    riverW[i] = level;
  }
}

export interface RiverInfo { sd: number; halfW: number; level: number; }
const RI: RiverInfo = { sd: 0, halfW: 0, level: 0 };
/** Signed distance across the river (m, + is south), its half-width and water level here. */
export function riverAt(x: number, z: number): RiverInfo {
  initRiver();
  const f = clamp((x - R_X0) / R_STEP, 0, R_COUNT - 1.001);
  const i = Math.floor(f), t = f - i;
  const zc = riverZ[i] + (riverZ[i + 1] - riverZ[i]) * t;
  const slope = (riverZ[i + 1] - riverZ[i]) / R_STEP;
  RI.sd = (z - zc) / Math.sqrt(1 + slope * slope);
  RI.halfW = riverHalfWidth(x);
  RI.level = riverW[i] + (riverW[i + 1] - riverW[i]) * t;
  return RI;
}

/** Water surface height at (x, z), or -Infinity where there is no water. */
export function waterAt(x: number, z: number): number {
  const r = riverAt(x, z);
  if (Math.abs(r.sd) < r.halfW + 2.5) return r.level;
  if (lakeD(x, z) < 1.25) return lakeSurface();
  return -Infinity;
}

/** River centre line (for the water mesh): points every `step` m between x0 and x1. */
export function riverPath(x0: number, x1: number, step: number) {
  initRiver();
  const pts: { x: number; z: number; level: number; halfW: number; dx: number; dz: number }[] = [];
  for (let x = x0; x <= x1 + 1e-6; x += step) {
    const z = centreZ(x), z2 = centreZ(x + 0.5);
    const l = Math.hypot(0.5, z2 - z);
    const r = riverAt(x, z);
    pts.push({ x, z, level: r.level, halfW: r.halfW, dx: 0.5 / l, dz: (z2 - z) / l });
  }
  return pts;
}

// ------------------------------------------------------------------ land

/** Quarry: a rock bench north of the start, ~80 m wide, with ramps at both ends. */
const NO_QUARRY = { t: 0, h: 0, full: 0 };
function quarry(x: number, z: number) {
  const span = smooth(x, -75, -45) * (1 - smooth(x, 35, 65)); // ramps down at both ends
  const back = 1 - smooth(-z, 95, 125); // bench merges into the hills further north
  if (span * back <= 0 || z > -20) return NO_QUARRY;
  const edge = -34 + fbm(x * 0.05, 11.0, 3) * 5; // wavy cliff line
  const t = clamp((edge - z) / 2.0, 0, 1); // ~2 m wide steep face
  const h = (7.5 + fbm(x * 0.03, z * 0.03, 2) * 1.5) * span * back;
  return { t, h: t * h, full: span * back };
}

// ------------------------------------------------------------------ lake, heath, old forest

/** The lake: a basin to the north-west with a lobed shoreline. */
const LAKE = { x: -168, z: -150, r: 42, depth: 3.2 };
let lakeLevel: number | null = null;
/** Distance from the lake's centre scaled so the shore is at 1 (the shoreline wanders). */
function lakeD(x: number, z: number) {
  const dx = x - LAKE.x, dz = z - LAKE.z;
  const a = Math.atan2(dz, dx);
  const wob = 1 + 0.16 * Math.sin(a * 3 + 0.7) + 0.08 * Math.sin(a * 5 - 1.3) + 0.12 * fbm(Math.cos(a) * 1.5 + 4, Math.sin(a) * 1.5, 2);
  return Math.hypot(dx, dz) / (LAKE.r * wob);
}
/** The lake's water level: a little below the lowest of the land round its shore. */
function lakeSurface() {
  if (lakeLevel !== null) return lakeLevel;
  let m = Infinity;
  for (let k = 0; k < 64; k++) {
    const a = (k / 64) * Math.PI * 2;
    for (const f of [1.05, 1.25]) {
      // the shore at this angle: walk out to where lakeD reaches f
      let lo = 0, hi = LAKE.r * 3;
      for (let it = 0; it < 20; it++) { const mid = (lo + hi) / 2; if (lakeD(LAKE.x + Math.cos(a) * mid, LAKE.z + Math.sin(a) * mid) < f) lo = mid; else hi = mid; }
      m = Math.min(m, landBase(LAKE.x + Math.cos(a) * lo, LAKE.z + Math.sin(a) * lo));
    }
  }
  lakeLevel = m - 0.5;
  return lakeLevel;
}
/** Where the lake is: water level, and how far in from the shore (≤ 1 is water). */
export function lakeAt(x: number, z: number) {
  return { level: lakeSurface(), d: lakeD(x, z) };
}

/** The sandy heath: 0 outside, 1 in its heart. */
const HEATH = { x: -150, z: 168, r: 62 };
export function heathAt(x: number, z: number) {
  const d = Math.hypot((x - HEATH.x) * 0.85, z - HEATH.z) + fbm(x * 0.02 + 30, z * 0.02 - 8, 3) * 22;
  return 1 - smooth(d, HEATH.r * 0.55, HEATH.r);
}

/** The old forest in the far west: 0 outside, 1 deep inside. */
const OLDWOOD = { x: -200, z: 10, r: 70 };
export function oldForestAt(x: number, z: number) {
  const d = Math.hypot(x - OLDWOOD.x, (z - OLDWOOD.z) * 0.8) + fbm(x * 0.015 - 12, z * 0.015 + 3, 3) * 25;
  return 1 - smooth(d, OLDWOOD.r * 0.5, OLDWOOD.r);
}

/** Distance from the map centre in the "square" sense, wobbled so the ring is not a box. */
function edgeDist(x: number, z: number) {
  return Math.max(Math.abs(x), Math.abs(z)) + fbm(x * 0.01 + 3, z * 0.01 - 2, 3) * 18;
}

/** Height of the land before the river is cut into it. */
function landform(x: number, z: number): number {
  let h = landBase(x, z);
  // Low dunes on the heath, their crests running across the westerly wind.
  const hz = heathAt(x, z);
  if (hz > 0) h += hz * (1.6 * ridged(x * 0.03 + 2, z * 0.012 - 5, 2) + 0.6 * fbm(x * 0.05, z * 0.05, 2) - 0.7);
  // The lake basin: a beach shelving gently to the water, then a bowl.
  const L = lakeD(x, z);
  if (L < 1.8) {
    const lv = lakeSurface();
    const t = L < 1 ? lv - LAKE.depth * (1 - L * L) - 0.15 : lv - 0.15 + (L - 1) * LAKE.r * 0.09;
    h = Math.min(h, t);
  }
  return h;
}

/** The land's shape before the lake and the heath's dunes. */
function landBase(x: number, z: number): number {
  const r = Math.hypot(x - 4, z - 6);
  // Meadow undulation (as the original plot), rolling hills further out.
  // Near the river the land settles into a broad, gently tilted valley floor (west high, east low).
  const v = smooth(Math.abs(z - centreZ(x)), 22, 95);
  let h = fbm(x * 0.012 + 3.1, z * 0.012 - 7.3, 4) * 3.0 * (0.35 + 0.65 * v);
  h += fbm(x * 0.0055 - 4, z * 0.0055 + 8, 3) * 9 * smooth(r, 45, 110) * v;
  h += (1 - v) * (-0.006 * x - 0.4);
  // North-east massif.
  const m = Math.hypot(x - 118, z + 112);
  const massif = (1 - smooth(m, 25, 95)) * (24 + 30 * ridged(x * 0.012, z * 0.012, 4));
  h += massif * smooth(r, 60, 110);
  // A lower western ridge.
  const w = Math.hypot((x + 120) * 0.7, z + 30);
  h += (1 - smooth(w, 10, 60)) * (10 + 12 * ridged(x * 0.015 + 4, z * 0.015, 3));
  // Ring of high mountains along the map edge; the river runs through gaps in it.
  const e = smooth(edgeDist(x, z), 200, 262);
  if (e > 0) {
    const gapK = smooth(Math.abs(z - centreZ(x)), 22, 120);
    h += e * (38 + 42 * ridged(x * 0.007 + 1, z * 0.007 - 3, 5)) * gapK;
  }
  return h;
}

/** Outcrop field: 0 most places, up to 1 on knobs of bare rock. */
export function outcrop(x: number, z: number) {
  const o = clamp((fbm(x * 0.028 + 50, z * 0.028 - 20, 3) - 0.42) / 0.5, 0, 1);
  return o * smooth(Math.hypot(x - 4, z - 6), 40, 70);
}

/** The smooth, large-scale part of the ground (safe to sample on a coarse grid and interpolate). */
export function landAt(x: number, z: number): number {
  return landform(x, z) + outcrop(x, z) * 2.5;
}

/** Add the fine detail, the quarry and the river channel to the large-scale land height. */
export function finishSurface(x: number, z: number, land: number): number {
  let b = land + fbm(x * 0.06, z * 0.06, 3) * 0.35 + quarry(x, z).h;
  b = buildUp(x, z, b);
  const r = riverAt(x, z);
  const d = Math.abs(r.sd), W = r.halfW, wl = r.level;
  if (d < W + 60) {
    // Channel profile: bed below the water, banks just above it, then steep walls up to the land.
    const bankTop = wl + 0.45;
    const P = d < W + 3.5
      ? wl - RIVER_DEPTH + (RIVER_DEPTH + 0.45) * smooth(d, 0.15 * W, W + 3.5) // shelving, fordable shores
      : bankTop + (d - W - 3.5) * 0.42; // banks a machine can drive down
    // Low land beside the river gets a natural levee so the water stays in its channel.
    const levee = bankTop - Math.max(0, d - W - 3.5) * 0.3;
    b = Math.min(Math.max(b, levee), P);
  }
  return b;
}

/** Ground surface height (before any digging). */
export function surfaceAt(x: number, z: number): number {
  return finishSurface(x, z, landAt(x, z));
}

/** Soil-depth noise (smooth: sample coarsely). */
export function soilNoise(x: number, z: number) { return fbm(x * 0.05 + 40, z * 0.05, 3); }

/** Depth of diggable earth over the bedrock at a vertex, given the local slope (rise/run). */
export function soilDepthAt(x: number, z: number, surf: number, slope: number, outc: number, noise: number): number {
  const q = quarry(x, z);
  if (q.t > 0 && q.t < 1 && q.full > 0.5) return 0; // the quarry face itself is bare rock
  if (q.t >= 1 && q.full > 0.5) return 0.35; // bench top: thin soil cap
  let s = 2.6 + noise * 0.8;
  s -= Math.max(0, slope - 0.7) * 4.5; // steep ground sheds its soil
  s -= Math.max(0, surf - 30) * 0.05; // thin on the heights
  s += noise * Math.min(1, slope) * 1.2; // grassy ledges among the crags
  s -= outc * 6;
  return clamp(s, 0, 3.4);
}

/** Free of water, rock and steep ground, and away from the start site: somewhere a tree could grow. */
export function fertile(x: number, z: number, surf: number, slope: number) {
  // Mountain pines cling to steeper ground than the lowland trees.
  if (slope > (surf > 14 ? 0.95 : 0.6)) return false;
  if (developed(x, z, 4)) return false;
  const r = riverAt(x, z);
  if (Math.abs(r.sd) < r.halfW + 3) return false;
  if (lakeD(x, z) < 1.12) return false;
  if (outcrop(x, z) > 0.2) return false;
  const q = quarry(x, z);
  if (q.t > 0 && q.t < 1 && q.full > 0.3) return false;
  return surf < 70;
}

// ------------------------------------------------------------------ roads, yards, fields

/**
 * Where people have built: a gravel road from the quarry bench past the contractor's yard,
 * over the river on a bridge, past the farm and out down the river valley to the east.
 */
const ROAD_KNOTS: [number, number][] = [
  [-64, -66], [-61, -44], [-52, -20], [-40, -2], [-31, 14], [-28, 40], [-23, 66], [-17, 92],
  [-12, 112], [0, 125], [40, 130], [80, 124], [120, 120], [160, 112], [200, 104], [260, 100], [330, 98],
];
export const ROAD_HALF = 3.2;
const ROAD_BLEND = 7;

export interface Pad { cx: number; cz: number; hx: number; hz: number; y: number; kind: 'yard' | 'farm'; }
/** Levelled gravel pads: the contractor's yard and the farmyard. */
export const PADS: Pad[] = [
  { cx: -50, cz: 30, hx: 16, hz: 12, y: 0, kind: 'yard' },
  { cx: 62, cz: 145, hx: 20, hz: 11, y: 0, kind: 'farm' },
];
export interface Field { x0: number; z0: number; x1: number; z1: number; crop: 'corn' | 'wheat'; }
/** Ploughed fields with their crop in rows along x. */
export const FIELDS: Field[] = [
  { x0: -8, z0: 136, x1: 36, z1: 160, crop: 'corn' },
  { x0: 92, z0: 128, x1: 136, z1: 154, crop: 'wheat' },
  { x0: 150, z0: 132, x1: 192, z1: 158, crop: 'corn' },
  { x0: 20, z0: 170, x1: 64, z1: 192, crop: 'wheat' },
  { x0: 96, z0: 166, x1: 140, z1: 190, crop: 'corn' },
];

export interface RoadPoint { x: number; z: number; y: number; dx: number; dz: number; s: number; }
let roadPts: RoadPoint[] | null = null;
const RG = 2, RG_HALF = 340, RGN = (2 * RG_HALF) / RG + 1;
let roadDist: Float32Array | null = null;
let roadY: Float32Array | null = null;

/** The road's centre line every metre, with its smoothed grade. */
export function roadPath(): RoadPoint[] {
  if (roadPts) return roadPts;
  const pts: RoadPoint[] = [];
  const K = ROAD_KNOTS;
  for (let i = 0; i < K.length - 1; i++) {
    const p0 = K[Math.max(0, i - 1)], p1 = K[i], p2 = K[i + 1], p3 = K[Math.min(K.length - 1, i + 2)];
    const len = Math.hypot(p2[0] - p1[0], p2[1] - p1[1]);
    const steps = Math.ceil(len);
    for (let s = 0; s < steps; s++) {
      const t = s / steps, t2 = t * t, t3 = t2 * t;
      const cr = (a: number, b: number, c: number, d: number) =>
        0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3);
      pts.push({ x: cr(p0[0], p1[0], p2[0], p3[0]), z: cr(p0[1], p1[1], p2[1], p3[1]), y: 0, dx: 0, dz: 0, s: 0 });
    }
  }
  const last = K[K.length - 1];
  pts.push({ x: last[0], z: last[1], y: 0, dx: 0, dz: 0, s: 0 });
  let s = 0;
  const raw = pts.map((p) => landform(p.x, p.z) + quarry(p.x, p.z).h);
  for (let i = 0; i < pts.length; i++) {
    const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)];
    const l = Math.hypot(b.x - a.x, b.z - a.z) || 1;
    pts[i].dx = (b.x - a.x) / l; pts[i].dz = (b.z - a.z) / l;
    if (i > 0) s += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].z - pts[i - 1].z);
    pts[i].s = s;
    // Grade: the land along the line, averaged over ±18 m so the road rides over bumps.
    let sum = 0, n = 0;
    for (let k = -18; k <= 18; k++) { const j = i + k; if (j >= 0 && j < pts.length) { sum += raw[j]; n++; } }
    pts[i].y = sum / n;
  }
  // Where the road crosses the river it is carried on the bridge at the banks' height.
  for (const p of pts) {
    const r = riverAt(p.x, p.z);
    const near = 1 - smooth(Math.abs(r.sd), r.halfW + 6, r.halfW + 26);
    if (near > 0) p.y = THREE.MathUtils.lerp(p.y, r.level + 1.3, near);
  }
  roadPts = pts;
  return pts;
}

function initRoadGrid() {
  if (roadDist) return;
  initRiver();
  const pts = roadPath();
  roadDist = new Float32Array(RGN * RGN).fill(1e9);
  roadY = new Float32Array(RGN * RGN);
  const R = ROAD_HALF + ROAD_BLEND + 4, rc = Math.ceil(R / RG);
  for (const p of pts) {
    const gx = Math.round((p.x + RG_HALF) / RG), gz = Math.round((p.z + RG_HALF) / RG);
    for (let dz = -rc; dz <= rc; dz++) for (let dx = -rc; dx <= rc; dx++) {
      const ix = gx + dx, iz = gz + dz;
      if (ix < 0 || iz < 0 || ix >= RGN || iz >= RGN) continue;
      const x = ix * RG - RG_HALF, z = iz * RG - RG_HALF;
      // Distance across the road (perpendicular to its heading), not to the sample point.
      const ex = x - p.x, ez = z - p.z;
      const along = ex * p.dx + ez * p.dz;
      if (Math.abs(along) > 0.75) continue;
      const d = Math.abs(ex * -p.dz + ez * p.dx);
      const k = iz * RGN + ix;
      if (d < roadDist[k]) { roadDist[k] = d; roadY[k] = p.y; }
    }
  }
}

const RD = { d: 1e9, y: 0 };
/** Distance from the road's centre line (m) and its surface height there. */
export function roadAt(x: number, z: number) {
  initRoadGrid();
  const fx = (x + RG_HALF) / RG, fz = (z + RG_HALF) / RG;
  const ix = Math.floor(fx), iz = Math.floor(fz);
  if (ix < 0 || iz < 0 || ix >= RGN - 1 || iz >= RGN - 1) { RD.d = 1e9; return RD; }
  const tx = fx - ix, tz = fz - iz, k = iz * RGN + ix;
  const D = roadDist!, Y = roadY!;
  const ks = [k, k + 1, k + RGN, k + RGN + 1], ws = [(1 - tx) * (1 - tz), tx * (1 - tz), (1 - tx) * tz, tx * tz];
  let d = 0, y = 0, wsum = 0, far = false;
  for (let j = 0; j < 4; j++) {
    if (D[ks[j]] > 1e8) { far = true; continue; }
    d += D[ks[j]] * ws[j]; y += Y[ks[j]] * ws[j]; wsum += ws[j];
  }
  if (wsum < 1e-6) { RD.d = 1e9; return RD; }
  RD.d = d / wsum + (far ? 2 : 0); RD.y = y / wsum;
  return RD;
}

function padDist(p: Pad, x: number, z: number) {
  const dx = Math.max(0, Math.abs(x - p.cx) - p.hx), dz = Math.max(0, Math.abs(z - p.cz) - p.hz);
  return Math.hypot(dx, dz);
}
let padsReady = false;
function initPads() {
  if (padsReady) return;
  padsReady = true;
  for (const p of PADS) {
    let s = 0, n = 0;
    for (let z = -p.hz; z <= p.hz; z += 4) for (let x = -p.hx; x <= p.hx; x += 4) { s += landform(p.cx + x, p.cz + z); n++; }
    p.y = s / n + 0.1;
  }
}
/** The pad at (x, z) if any (within `margin` m of its edge). */
export function padAt(x: number, z: number, margin = 0): Pad | null {
  initPads();
  for (const p of PADS) if (padDist(p, x, z) <= margin) return p;
  return null;
}
export function fieldAt(x: number, z: number, margin = 0): Field | null {
  for (const f of FIELDS) if (x > f.x0 - margin && x < f.x1 + margin && z > f.z0 - margin && z < f.z1 + margin) return f;
  return null;
}
/** Built on, farmed or driven on: no trees, shrubs or boulders here. */
export function developed(x: number, z: number, margin = 0) {
  return roadAt(x, z).d < ROAD_HALF + 2.5 + margin || !!padAt(x, z, 2 + margin) || !!fieldAt(x, z, 1.5 + margin);
}

/** Level the land under the road and the pads (before the river is cut in). */
function buildUp(x: number, z: number, b: number) {
  initPads();
  for (const p of PADS) {
    const d = padDist(p, x, z);
    if (d < 9) b = THREE.MathUtils.lerp(b, p.y, 1 - smooth(d, 0, 9));
  }
  const r = roadAt(x, z);
  if (r.d < ROAD_HALF + ROAD_BLEND) {
    const crown = r.y + 0.12 - Math.min(r.d, ROAD_HALF) * 0.03;
    b = THREE.MathUtils.lerp(b, crown, 1 - smooth(r.d, ROAD_HALF, ROAD_HALF + ROAD_BLEND));
  }
  return b;
}
