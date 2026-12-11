import * as THREE from 'three';
import { fbm } from './noise';

/**
 * The world's shape, as pure functions of (x, z) in metres. The playable map is the square
 * |x|, |z| < MAP_HALF; the same functions continue outside it for the distant scenery.
 *
 * Layout (−z is north):
 *   - start meadow around the origin, with the quarry's rock bench just to the north
 *   - a mountain massif to the north-east, rolling wooded hills to the west
 *   - a river crossing the south from west to east, through gaps in the ring of mountains
 *   - a ring of high mountains along the map edge
 */
export const MAP_HALF = 192;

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
  return Math.abs(r.sd) < r.halfW + 2.5 ? r.level : -Infinity;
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

/** Distance from the map centre in the "square" sense, wobbled so the ring is not a box. */
function edgeDist(x: number, z: number) {
  return Math.max(Math.abs(x), Math.abs(z)) + fbm(x * 0.01 + 3, z * 0.01 - 2, 3) * 18;
}

/** Height of the land before the river is cut into it. */
function landform(x: number, z: number): number {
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
  const e = smooth(edgeDist(x, z), 145, 205);
  if (e > 0) {
    const gapK = smooth(Math.abs(z - centreZ(x)), 18, 70);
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
  if (slope > 0.6) return false;
  const r = riverAt(x, z);
  if (Math.abs(r.sd) < r.halfW + 3) return false;
  if (outcrop(x, z) > 0.2) return false;
  const q = quarry(x, z);
  if (q.t > 0 && q.t < 1 && q.full > 0.3) return false;
  return surf < 60;
}
