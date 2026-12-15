// Prepares the crawler recovery crane for the game.
//
//   node tools/prep-recovery.mjs <source.glb> public/models/recovery.glb
//
// Source: "Military "HDTT" Goliath Transport" by Lwifff (Sketchfab), CC BY 4.0. See
// public/models/CREDITS.txt. The file is one untextured mesh of ~1.1 M triangles. For the game we:
//  - turn it to face +z, scale it to metres (3.65 m across the tracks) and stand it on y = 0,
//  - split it into the parts that move: the hull with its running gear, the house that slews on
//    the turntable plate (boxes, winch drum, platform and railings, ladder), the boom (both
//    A-frames, the head shaft with its sheaves and the hoist ropes along it) and the two hook
//    blocks,
//  - drop the falls from the head to the hooks (the game hangs the hooks on ropes of its own),
//    the bolt heads and other specks too small to see, and the track links (they are welded into
//    long runs with the road wheels, so the game builds belts of its own on the loop recorded
//    in asset extras.belt),
//  - paint it, as the fleet is painted: ochre over the house, boom, hook blocks and the hull's
//    sides, dark steel on the deck plates, running gear, platform grating and the winch's rope,
//  - simplify it (to under a tenth).
// Output: x across with +x the machine's left, +z forward, Y up, the bottom of the tracks at y = 0.
// Pivots and measurements are in src/recoveryModel.ts.
import { io, gather, splitPieces, regroup, writeParts, bounds } from './lib-prep.mjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-recovery.mjs <source.glb> <out.glb>'); process.exit(1); }
const doc = await io().read(src);
if (doc.getRoot().listMeshes().length !== 12) throw new Error(`unexpected source model (${doc.getRoot().listMeshes().length} meshes)`);

// The source faces 30° off its x axis, in centimetre-ish units, with the tracks' bottom at y 6.888.
const S = 0.065, F = [-0.5, Math.sqrt(3) / 2], L = [Math.sqrt(3) / 2, 0.5], Y0 = 6.888;
const parts = gather(doc, () => 'all', (_, q) => [(q[0] * L[0] + q[2] * L[1]) * S, (q[1] - Y0) * S, (q[0] * F[0] + q[2] * F[1]) * S]);

// Measured in the turned, scaled frame.
const PIVOT = [2.415, 0.435]; // the winch drum's axle (y, z): the boom's foot
const TIP = [5.40, 4.045]; // the head shaft
const BOOM_LEN = Math.hypot(TIP[0] - PIVOT[0], TIP[1] - PIVOT[1]);
const TRACK_X = [1.0, 1.58]; // the track band (|x|)
const TRACK_TOP = 1.12;

const ext = (b) => [b.hi[0] - b.lo[0], b.hi[1] - b.lo[1], b.hi[2] - b.lo[2]];
const mid = (b) => [(b.lo[0] + b.hi[0]) / 2, (b.lo[1] + b.hi[1]) / 2, (b.lo[2] + b.hi[2]) / 2];
/** Distance (y, z) from the boom's centre line, and how far along it (m from the foot). */
function onBoom(c) {
  const dy = TIP[0] - PIVOT[0], dz = TIP[1] - PIVOT[1];
  const t = ((c[1] - PIVOT[0]) * dy + (c[2] - PIVOT[1]) * dz) / BOOM_LEN;
  const py = PIVOT[0] + (dy * t) / BOOM_LEN, pz = PIVOT[1] + (dz * t) / BOOM_LEN;
  return { d: Math.hypot(c[1] - py, c[2] - pz), t };
}

splitPieces(parts, 'all', (b) => {
  const e = ext(b), c = mid(b), ax = Math.abs(c[0]);
  if (Math.max(...e) < 0.06) return null; // bolt heads, rivets, specks
  // Falls from the head down to the hooks (thin and vertical, under the head).
  if (c[2] > 3.6 && e[1] > 1.0 && e[0] < 0.1 && e[2] < 0.35) return null;
  // The twin gun on the front deck: not a construction machine's (its mount plate stays).
  if (c[0] > 0.55 && c[0] < 1.12 && c[1] > 1.6 && c[1] < 1.95 && c[2] > 1.75 && c[2] < 3.1) return null;
  // Hook blocks under the head, either side.
  if (c[2] > 3.6 && c[1] > 2.8 && c[1] < 3.8 && ax > 0.6 && ax < 1.4) return c[0] > 0 ? 'hookL' : 'hookR';
  // The boom: along the line from the drum's axle to the head shaft (the drum is the house's).
  const ob = onBoom(c);
  if (ax < 1.45 && c[1] > 2.0 && ob.d < 0.45 && ob.t > 0.55 && ob.t < BOOM_LEN + 0.4) return 'boom';
  if (c[1] > 5.0 && c[2] > 3.6) return 'boom';
  // The house: everything on the turntable plate (y above 1.58) between the antennas and the gun.
  if (b.lo[1] > 1.575 && c[2] > -2.3 && c[2] < 1.6 && !(ax > 1.1 && c[2] < -3)) return 'house';
  // Running gear and track (the links are dropped below, by triangle).
  if (ax > TRACK_X[0] - 0.02 && ax < TRACK_X[1] + 0.02 && b.hi[1] < TRACK_TOP + 0.02) return 'gear';
  return 'hull';
});

// The track's side profile: its outline (y, z) round all of the running gear, the belt's outer
// surface. Triangles in the band along it are the links, and go.
const prof = [];
{
  const g = parts.get('gear');
  for (let v = 0; v < g.P.length; v += 3) prof.push([g.P[v + 1], g.P[v + 2]]);
}
function hull2(pts) {
  const p = pts.slice().sort((a, b) => a[1] - b[1] || a[0] - b[0]);
  const cross = (o, a, b) => (a[1] - o[1]) * (b[0] - o[0]) - (a[0] - o[0]) * (b[1] - o[1]);
  const lo = [], hi = [];
  for (const q of p) { while (lo.length >= 2 && cross(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (const q of p.reverse()) { while (hi.length >= 2 && cross(hi[hi.length - 2], hi[hi.length - 1], q) <= 0) hi.pop(); hi.push(q); }
  return lo.slice(0, -1).concat(hi.slice(0, -1));
}
const outline = hull2(prof);
/** Distance from a point (y, z) inside the outline to its edge. */
function depth(y, z) {
  let best = Infinity;
  for (let k = 0; k < outline.length; k++) {
    const a = outline[k], b = outline[(k + 1) % outline.length];
    const dy = b[0] - a[0], dz = b[1] - a[1], L2 = dy * dy + dz * dz || 1e-9;
    const t = Math.max(0, Math.min(1, ((y - a[0]) * dy + (z - a[1]) * dz) / L2));
    best = Math.min(best, Math.hypot(a[0] + dy * t - y, a[1] + dz * t - z));
  }
  return best;
}
const BELT_T = 0.17; // the links' thickness
regroup(parts, 'gear', (c) => (depth(c[1], c[2]) < BELT_T ? null : 'gear'));

// The belt's centre line: the outline brought in by half the links' thickness, resampled evenly,
// starting at the back of the bottom run and running forwards along it.
function loop() {
  // Outward normals by vertex, then the offset polygon.
  const n = outline.length, pts = [];
  let area = 0;
  for (let k = 0; k < n; k++) { const a = outline[k], b = outline[(k + 1) % n]; area += a[1] * b[0] - b[1] * a[0]; }
  const s = Math.sign(area);
  for (let k = 0; k < n; k++) {
    const p = outline[(k + n - 1) % n], a = outline[k], q = outline[(k + 1) % n];
    const e1 = [a[0] - p[0], a[1] - p[1]], e2 = [q[0] - a[0], q[1] - a[1]];
    const n1 = [s * e1[1], -s * e1[0]], n2 = [s * e2[1], -s * e2[0]];
    const l1 = Math.hypot(...n1) || 1, l2 = Math.hypot(...n2) || 1;
    const m = [n1[0] / l1 + n2[0] / l2, n1[1] / l1 + n2[1] / l2], lm = Math.hypot(...m) || 1;
    pts.push([a[0] + (m[0] / lm) * BELT_T / 2, a[1] + (m[1] / lm) * BELT_T / 2]);
  }
  // Resample at 5 cm.
  const cum = [0];
  for (let k = 0; k < n; k++) { const a = pts[k], b = pts[(k + 1) % n]; cum.push(cum[k] + Math.hypot(b[0] - a[0], b[1] - a[1])); }
  const len = cum[n], N = Math.round(len / 0.05), res = [];
  for (let i = 0; i < N; i++) {
    const d = (i / N) * len;
    let k = 0;
    while (cum[k + 1] < d) k++;
    const a = pts[k], b = pts[(k + 1) % n], t = (d - cum[k]) / Math.max(1e-9, cum[k + 1] - cum[k]);
    res.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
  }
  // Order: round so that the bottom run goes towards +z.
  const my = res.reduce((a, p) => a + p[0], 0) / res.length, mz = res.reduce((a, p) => a + p[1], 0) / res.length;
  res.sort((a, b) => Math.atan2(a[0] - my, a[1] - mz) - Math.atan2(b[0] - my, b[1] - mz));
  return res.map(([y, z]) => [+y.toFixed(4), +z.toFixed(4)]);
}
const beltLoop = loop();

// ---- paint ---------------------------------------------------------------------------------
// Each triangle's colour by its part and where it is; sRGB, as the fleet's prepared files keep
// them (the game moves the yellow onto the fleet's ochre and adds the grime).
const lin = (c) => c.map((v) => (v <= 0.04045 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4));
const YELLOW = lin([0.86, 0.64, 0.14]), DARK = lin([0.34, 0.33, 0.32]), STEEL = lin([0.52, 0.52, 0.5]), ROPE = lin([0.22, 0.21, 0.2]);
function paintPart(name, colourOf) {
  const p = parts.get(name);
  if (!p) return;
  // Unweld, so a colour edge stays sharp: each triangle its own corners.
  const P = [], C = [], I = [];
  const key = new Map();
  for (let t = 0; t < p.I.length; t += 3) {
    const vs = [p.I[t], p.I[t + 1], p.I[t + 2]];
    const q = vs.map((v) => [p.P[v * 3], p.P[v * 3 + 1], p.P[v * 3 + 2]]);
    const c = [0, 1, 2].map((k) => (q[0][k] + q[1][k] + q[2][k]) / 3);
    const u = [q[1][0] - q[0][0], q[1][1] - q[0][1], q[1][2] - q[0][2]], w = [q[2][0] - q[0][0], q[2][1] - q[0][1], q[2][2] - q[0][2]];
    const nrm = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
    const nl = Math.hypot(...nrm) || 1;
    const col = colourOf(c, nrm.map((v) => v / nl));
    // Vertices are shared between triangles of the same colour (so simplifying keeps surfaces whole).
    const ck = col.join(',');
    for (const x of q) {
      const k = `${ck}|${Math.round(x[0] * 400)},${Math.round(x[1] * 400)},${Math.round(x[2] * 400)}`;
      let i = key.get(k);
      if (i === undefined) { i = P.length / 3; key.set(k, i); P.push(...x); C.push(...col, 1); }
      I.push(i);
    }
  }
  p.P = P; p.C = C; p.I = I; p.key = new Map();
}
paintPart('hull', (c, n) => {
  const ax = Math.abs(c[0]);
  if (c[1] > 3.0 && ax > 1.1) return ROPE; // antennas
  if (c[2] > 1.6 && c[2] < 3.1 && c[1] > 1.45 && ax < 1.0) return DARK; // the gun mount on the front deck
  if (n[1] > 0.75 && c[1] > 1.2 && ax < 1.55) return DARK; // deck plates
  if (c[1] < 1.05) return DARK; // belly, under the skirts
  if (ax > 1.55 && c[1] < 1.3) return DARK; // the skirts' lower panels
  return YELLOW;
});
paintPart('gear', () => DARK);
paintPart('house', (c, n) => {
  const ax = Math.abs(c[0]);
  if (c[1] > 3.05 && c[1] < 3.22 && Math.abs(n[1]) > 0.5) return DARK; // the platform's grating
  if (c[1] > 1.7 && c[1] < 3.12 && c[2] > -0.3 && c[2] < 1.15 && ax < 1.3 && Math.hypot(c[1] - PIVOT[0], c[2] - PIVOT[1]) < 0.62) return ROPE; // rope on the drum
  if (c[2] > 1.3 && c[1] < 3.1 && ax < 0.45) return STEEL; // the ladder
  if (c[1] < 1.72) return DARK; // turntable
  return YELLOW;
});
paintPart('boom', (c) => (c[1] > 5.15 && c[2] > 3.75 ? STEEL : YELLOW));
for (const h of ['hookL', 'hookR']) paintPart(h, (c) => (c[1] < 3.33 ? STEEL : YELLOW));

for (const [n, p] of parts) {
  const b = bounds(p);
  console.log(n.padEnd(8), b.lo.map((v) => v.toFixed(2)).join(','), '..', b.hi.map((v) => v.toFixed(2)).join(','), p.I.length / 3);
}
console.log('belt loop', beltLoop.length, 'points, x', TRACK_X);
await writeParts(parts, out, {
  budget: { hull: [0.004, 0.07], gear: [0.004, 0.06], house: [0.003, 0.12], boom: [0.002, 0.35], hookL: [0.002, 0.5], hookR: [0.002, 0.5] },
  gain: 1,
  sceneName: 'recovery',
  extras: {
    title: 'Crawler recovery crane (from "Military "HDTT" Goliath Transport" by Lwifff, CC BY 4.0)',
    source: 'https://sketchfab.com/3d-models/military-hdtt-goliath-transport-55bda96d4c61471daa10ad78b0e71788',
    license: 'CC-BY-4.0',
    changes: 'turned and scaled to metres, split into hull, running gear, slewing house, boom and two hook blocks, falls, specks, the deck gun and track links dropped (the game runs belts of its own), painted, simplified',
    belt: { loop: beltLoop, x: [-(TRACK_X[0] + TRACK_X[1]) / 2, (TRACK_X[0] + TRACK_X[1]) / 2], width: TRACK_X[1] - TRACK_X[0], thickness: BELT_T },
  },
});
