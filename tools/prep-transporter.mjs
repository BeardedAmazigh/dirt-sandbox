// Prepares the machine transporter (an 8x8 tractor with a loader crane, and a six-axle low trailer
// with folding ramps) for the game.
//
//   node tools/prep-transporter.mjs <source.glb> public/models/transporter.glb
//
// Source: "STL56_ Trailer" by ALI1388 (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt. The
// file is untextured, one plain material over ~1.3 M triangles. For the game we:
//  - turn it to face +z, scale it to metres (a 3.2 m wide rig) and stand it on y = 0,
//  - split it into the parts that move: the tractor (cab, engine bay, winch and the folded loader
//    crane), its eight wheels, the trailer (deck, frame and suspension), its six axles (each with
//    its four tyres) and the two ramps,
//  - move the trailer back a metre, so it has room to swing on its drawbar (the game adds one),
//  - paint it after the colour study it came with: yellow cab, crane, rims, trailer sides and ramp
//    frames; dark grey frame, bumper and boxes; steel exhausts, steps and roller shutter; timber on
//    the deck and the ramps' treads; red and white chevrons front and back; amber beacons,
//  - simplify it (to about a twentieth).
// Output: x across with +x the machine's left, +z forward, Y up, the ground at y = 0, z = 0
// between the tractor's tandem axles. Pivots and measurements are in src/transporterModel.ts.
import { io, gather, splitPieces, writeParts, bounds } from './lib-prep.mjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-transporter.mjs <source.glb> <out.glb>'); process.exit(1); }
const doc = await io().read(src);
if (doc.getRoot().listMeshes().length !== 41) throw new Error(`unexpected source model (${doc.getRoot().listMeshes().length} meshes)`);

// The source: front of the tractor towards -x, the rig's left towards +z, centimetres, the tyres'
// flats at y -11.
const S = 0.012, Y0 = -11, X0 = -223; // X0: midway between the tractor's tandem axles
const SHIFT = 100; // the trailer moves this far back (source units)
const toGame = (q, shift = 0) => [q[2] * S, (q[1] - Y0) * S, (X0 - q[0] - shift) * S];

// Wheels and axles are whole meshes of their own in the source.
const TRUCK_WHEELS = { Object_2: 'w1L', Object_19: 'w2L', Object_20: 'w3L', Object_21: 'w4L', Object_22: 'w1R', Object_23: 'w2R', Object_24: 'w3R', Object_25: 'w4R' };
const AXLES = { Object_16: 'a1', Object_17: 'a1', Object_14: 'a2', Object_15: 'a2', Object_12: 'a3', Object_13: 'a3', Object_10: 'a4', Object_11: 'a4', Object_8: 'a5', Object_9: 'a5', Object_6: 'a6', Object_7: 'a6' };
const parts = gather(doc, ({ node }) => TRUCK_WHEELS[node] ?? AXLES[node] ?? 'all', (name, q) => toGame(q, /^a\d/.test(name) ? SHIFT : 0));

// Everything else: tractor ahead of the coupling gap, trailer behind it, ramps standing at the back.
// (In game z: the tractor's rear frame ends near z -1.75, the trailer's front at z -2.6.)
const GAP = (X0 - (-40)) * S; // source x -40, in the gap
const RAMP_Z = (X0 - 768) * S; // source x 768: everything further back and tall belongs to the ramps
const ext = (b) => [b.hi[0] - b.lo[0], b.hi[1] - b.lo[1], b.hi[2] - b.lo[2]];
const mid = (b) => [(b.lo[0] + b.hi[0]) / 2, (b.lo[1] + b.hi[1]) / 2, (b.lo[2] + b.hi[2]) / 2];
splitPieces(parts, 'all', (b) => {
  const e = ext(b), c = mid(b);
  if (Math.max(...e) < 0.025) return null; // bolt heads and specks
  if (c[2] > GAP) {
    // The door windows: flat panes of their own.
    if (c[2] > 5.4 && c[2] < 6.7 && e[0] < 0.03 && e[1] > 0.4 && e[2] > 0.6) return 'glass';
    // Beacons: small upright lamps on the cab roof and on their posts behind it.
    if (b.lo[1] > 2.45 && e[0] < 0.17 && e[2] < 0.17 && e[1] > 0.06 && e[1] < 0.35) return 'beacon';
    // Exhaust stacks and pipes standing up behind the cab.
    if (c[2] < 5.2 && e[1] > 0.5 && e[0] < 0.3 && e[2] < 0.3 && b.lo[1] > 1.0) return 'tSteel';
    return 'tractor';
  }
  // Lashing chains from the ramps to the deck: they would hang in the air with the ramps down.
  if (c[2] < RAMP_Z + 0.4 && Math.abs(Math.abs(c[0]) - 0.865) < 0.06 && e[0] < 0.1 && b.lo[1] > 1.2) return null;
  if (c[2] < RAMP_Z && b.hi[1] > 2.0 && Math.abs(c[0]) > 0.55) return c[0] > 0 ? 'rampL' : 'rampR';
  return 'trailer';
});
// The trailer and its ramps move back.
for (const n of ['trailer', 'rampL', 'rampR']) { const p = parts.get(n); if (p) for (let v = 2; v < p.P.length; v += 3) p.P[v] -= SHIFT * S; }

// ---- paint ---------------------------------------------------------------------------------
// sRGB, kept linear in the file (the game moves the yellow onto the fleet's ochre and adds grime).
const lin = (c) => c.map((v) => (v <= 0.04045 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4));
const YELLOW = lin([0.86, 0.64, 0.14]), DARK = lin([0.30, 0.29, 0.28]), BLACK = lin([0.12, 0.115, 0.11]);
const STEEL = lin([0.55, 0.55, 0.53]), TYRE = lin([0.1, 0.095, 0.09]), WOOD = lin([0.40, 0.30, 0.21]);
const WOOD_DARK = lin([0.27, 0.2, 0.15]), RED = lin([0.72, 0.13, 0.1]), WHITE = lin([0.86, 0.85, 0.82]), AMBER = lin([0.92, 0.42, 0.06]);
const ROPE = lin([0.2, 0.19, 0.18]);
/** Red and white chevrons, slanting down towards the middle (x across, y up). */
const chevron = (c, w = 0.11) => (Math.floor((Math.abs(c[0]) * 0.75 + c[1]) / w) % 2 ? RED : WHITE);

function paintPart(name, colourOf) {
  const p = parts.get(name);
  if (!p) return;
  // Unweld, so a colour edge stays sharp: each triangle its own corners.
  const P = [], C = [], I = [], key = new Map();
  for (let t = 0; t < p.I.length; t += 3) {
    const vs = [p.I[t], p.I[t + 1], p.I[t + 2]];
    const q = vs.map((v) => [p.P[v * 3], p.P[v * 3 + 1], p.P[v * 3 + 2]]);
    const c = [0, 1, 2].map((k) => (q[0][k] + q[1][k] + q[2][k]) / 3);
    const u = [q[1][0] - q[0][0], q[1][1] - q[0][1], q[1][2] - q[0][2]], w = [q[2][0] - q[0][0], q[2][1] - q[0][1], q[2][2] - q[0][2]];
    const nrm = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
    const nl = Math.hypot(...nrm) || 1;
    const col = colourOf(c, nrm.map((v) => v / nl));
    if (!col) continue;
    // A part's name instead of a colour: the triangle moves there, white (it is painted there).
    if (typeof col === 'string') { (moved[col] ??= []).push(q); continue; }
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
/** Triangles a paint rule sent to another part: add them to it (unpainted, white). */
const moved = {};
function takeMoved() {
  for (const [name, tris] of Object.entries(moved)) {
    let p = parts.get(name);
    if (!p) { p = { P: [], C: [], I: [], key: new Map() }; parts.set(name, p); }
    for (const q of tris) for (const x of q) { p.I.push(p.P.length / 3); p.P.push(...x); p.C.push(1, 1, 1, 1); }
    delete moved[name];
  }
}
/** Merge parts into one (after painting: one draw call each). */
function merge(into, names) {
  const o = { P: [], C: [], I: [], key: new Map() };
  for (const n of names) {
    const p = parts.get(n);
    if (!p) continue;
    const base = o.P.length / 3;
    for (const v of p.P) o.P.push(v); for (const v of p.C) o.C.push(v); for (const i of p.I) o.I.push(i + base);
    parts.delete(n);
  }
  parts.set(into, o);
}

// Wheels: tyre, yellow rim, dark hub.
const wheelPaint = (cy, cz, R, hubR) => (c) => {
  const r = Math.hypot(c[1] - cy, c[2] - cz);
  if (r > R * 0.66) return TYRE;
  if (r < hubR) return DARK;
  return YELLOW;
};
for (const [n, p] of parts) {
  if (!/^w\d/.test(n)) continue;
  const b = bounds(p), cy = (b.lo[1] + b.hi[1]) / 2, cz = (b.lo[2] + b.hi[2]) / 2;
  paintPart(n, wheelPaint(cy, cz, (b.hi[1] - b.lo[1]) / 2, 0.11));
}
for (const [n, p] of parts) {
  if (!/^a\d/.test(n)) continue;
  const b = bounds(p), cy = (b.lo[1] + b.hi[1]) / 2, cz = (b.lo[2] + b.hi[2]) / 2, R = (b.hi[1] - b.lo[1]) / 2;
  const tyre = wheelPaint(cy, cz, R, 0.08);
  paintPart(n, (c) => (Math.abs(c[0]) < 0.9 ? DARK : tyre(c)));
}

const RAMP_BACK = (X0 - 768) * S - SHIFT * S; // the ramps' rear face, stowed (they stand behind it)
paintPart('beacon', (c, n) => (n[1] < -0.5 || c[1] < 2.62 ? BLACK : AMBER));
paintPart('tSteel', () => STEEL);
paintPart('tractor', (c, n) => {
  const ax = Math.abs(c[0]);
  // The cab, from z 5.15 to the front at 6.9.
  if (c[2] > 6.55 && n[2] > 0.8 && c[1] > 1.86 && c[1] < 2.47 && ax < 1.18) return 'glass';
  if (c[2] > 6.4 && c[1] < 1.15) {
    // Bumper, dark, with red and white chevron boards at its ends.
    if (n[2] > 0.6 && ax > 0.85 && c[1] > 0.5 && c[1] < 1.08) return chevron(c);
    return DARK;
  }
  if (c[2] > 5.1) {
    if (ax > 1.45) return DARK; // mirrors and their arms
    if (c[1] > 2.72) return DARK; // roof rack
    if (c[1] < 1.12 && ax > 0.95) return STEEL; // the steps under the doors
    if (c[2] > 6.5 && n[2] > 0.6 && c[1] > 1.15 && c[1] < 1.72 && ax < 0.85) return DARK; // grille
    if (c[1] > 1.78 && c[1] < 2.52 && n[2] > 0.6 && c[2] > 6.5 && ax < 1.25) return BLACK; // the windscreen's surround
    if (c[1] > 1.66 && c[1] < 2.34 && Math.abs(n[0]) > 0.6 && ax > 1.1 && c[2] > 5.55 && c[2] < 6.6) return BLACK; // the door windows' surrounds
    if (c[1] < 1.0) return DARK;
    return YELLOW;
  }
  // Behind the cab: frame, tanks and running gear dark; the bodywork, crane and boxes yellow, the
  // tread-plate deck dark.
  if (c[1] < 1.12) return DARK;
  if (n[1] > 0.8 && c[1] < 1.5) return DARK;
  return YELLOW;
});
takeMoved();

paintPart('trailer', (c, n) => {
  const ax = Math.abs(c[0]);
  if (n[1] > 0.8 && c[1] > 1.1 && c[1] < 1.26 && ax < 1.42) return WOOD; // the deck (the game lays planks over it)
  if (c[2] < RAMP_BACK + 0.12 && n[2] < -0.8 && c[1] > 0.55 && c[1] < 0.98 && ax > 0.3) return chevron(c, 0.1); // rear boards
  if (ax > 1.38 && c[1] > 0.95) return YELLOW; // the deck's side beams
  if (c[2] > -3.9 && c[1] < 1.12) return DARK; // the boxes and jack at the front
  if (c[1] < 1.08) return DARK; // frame and suspension
  return YELLOW;
});
for (const r of ['rampL', 'rampR']) paintPart(r, (c, n) => {
  const ax = Math.abs(c[0]);
  if (n[2] > 0.5 && ax > 0.82 && ax < 1.46) return WOOD_DARK; // the treads (facing forwards while stowed)
  if (Math.abs(n[0]) > 0.8 && ax > 1.48 && c[1] > 1.0 && c[1] < 1.55) return chevron([c[2], c[1]], 0.1); // boards on the outer sides
  return YELLOW;
});

merge('tractor', ['tractor', 'beacon', 'tSteel']);

for (const [n, p] of [...parts].sort()) {
  const b = bounds(p);
  console.log(n.padEnd(8), b.lo.map((v) => v.toFixed(2)).join(','), '..', b.hi.map((v) => v.toFixed(2)).join(','), p.I.length / 3);
}
if (process.env.NOWRITE) process.exit(0);
// ---- measurements for the rig (src/transporterModel.ts) --------------------------------------
const r3 = (v) => +v.toFixed(3);
const centreOf = (n) => { const b = bounds(parts.get(n)); return { x: r3((b.lo[0] + b.hi[0]) / 2), y: r3((b.lo[1] + b.hi[1]) / 2), z: r3((b.lo[2] + b.hi[2]) / 2), r: r3((b.hi[1] - b.lo[1]) / 2), w: r3(b.hi[0] - b.lo[0]) }; };
const wheels = Object.values(TRUCK_WHEELS).sort().map((n) => ({ name: n, ...centreOf(n) }));
const axles = [...new Set(Object.values(AXLES))].sort().map((n) => ({ name: n, ...centreOf(n) }));
// The deck's top: the up-facing timber; the tail sloping down from it to the ramps' hinges.
const deck = (() => {
  const p = parts.get('trailer');
  let y = 0, a = 0, z0 = 1e9, z1 = -1e9, hw = 0;
  for (let t = 0; t < p.I.length; t += 3) {
    const v = p.I[t];
    if (p.C[v * 4] !== WOOD[0] || p.C[v * 4 + 1] !== WOOD[1]) continue;
    const q = [0, 1, 2].map((k) => [p.P[p.I[t + k] * 3], p.P[p.I[t + k] * 3 + 1], p.P[p.I[t + k] * 3 + 2]]);
    for (const x of q) { z0 = Math.min(z0, x[2]); z1 = Math.max(z1, x[2]); hw = Math.max(hw, Math.abs(x[0])); y += x[1]; a++; }
  }
  return { y: r3(y / a), zBack: r3(z0), zFront: r3(z1), halfW: r3(hw) };
})();
const ramp = (() => {
  const b = bounds(parts.get('rampL')), c = bounds(parts.get('rampR'));
  return { hingeY: r3(b.lo[1]), hingeZ: r3(Math.min(b.lo[2], c.lo[2])), length: r3(b.hi[1] - b.lo[1]), thick: r3(b.hi[2] - b.lo[2]), xL: [r3(b.lo[0]), r3(b.hi[0])], xR: [r3(c.lo[0]), r3(c.hi[0])] };
})();
console.log('deck', deck, 'ramp', ramp);
// The instanced copies stay out of the file: one trailer axle, one wheel each side (the game
// draws the rest as copies of them at the centres recorded here).
for (const n of ['a2', 'a3', 'a4', 'a5', 'a6', 'w2L', 'w3L', 'w4L', 'w2R', 'w3R', 'w4R']) parts.delete(n);

const budget = { tractor: [0.016, 0.06], trailer: [0.016, 0.05], glass: [0.004, 0.5], rampL: [0.006, 0.5], rampR: [0.006, 0.5] };
for (const n of parts.keys()) {
  if (/^w\d/.test(n)) budget[n] = [0.022, 0.08];
  if (/^a\d/.test(n)) budget[n] = [0.04, 0.04];
}
await writeParts(parts, out, {
  budget, gain: 1, sceneName: 'transporter',
  extras: {
    title: 'Machine transporter (from "STL56_ Trailer" by ALI1388, CC BY 4.0)',
    source: 'https://sketchfab.com/3d-models/stl56--trailer-5caca764254440ddb5c43ed864528e41',
    license: 'CC-BY-4.0',
    changes: 'turned and scaled to metres, split into tractor, wheels, trailer, axles and ramps, the trailer moved back for a drawbar, the ramps\' lashing chains and specks dropped, painted after a colour study, simplified; one axle and one wheel each side kept, the game draws the others as copies',
    wheels, axles, deck, ramp,
  },
});
