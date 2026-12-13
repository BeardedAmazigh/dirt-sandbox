// Prepares the second crane (a wheeled lattice-boom crane) for the game.
//
//   node tools/prep-crane2.mjs <source.glb> public/models/crane2.glb
//
// Source: "KS-5363 mobile crane" by Randonavt (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// For the game we:
//  - bake its textures into blurred vertex colours (tools/lib-prep.mjs: no lettering remains),
//  - turn it to face +z and put the ground at y = 0,
//  - lower the boom, drawn raised at ~76°, about its foot pin onto its travelling rest,
//  - draw the outrigger beams stowed (the source has them swung out on their jacks), and drop
//    the jack screws, the mats under them, the ropes and the floating luffing block: the game
//    draws its own ropes, jacks and pads,
//  - drop the small cab-interior parts (levers, pedals, switch boxes),
//  - regroup into moving parts: chassis, house (with its glass), boom, hook block, the four
//    outrigger beams, and the four wheel positions (twin tyres merged per side).
// Output: metres, x across with +x the crane's left, +z forward, Y up, the ground at y = 0.
import { io, gather, writeParts, bounds } from './lib-prep.mjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-crane2.mjs <source.glb> <out.glb>'); process.exit(1); }
const doc = await io().read(src);
if (doc.getRoot().listMeshes().length !== 69) throw new Error(`unexpected source model (${doc.getRoot().listMeshes().length} meshes)`);

const GROUND = 1.22;
/** Boom foot pin and head sheaves (output frame, as drawn), and the angle to lower it to. */
const FOOT = [1.873, 1.086]; // y, z
const HEAD = [23.08, 6.55];
const DRAWN = Math.atan2(HEAD[0] - FOOT[0], HEAD[1] - FOOT[1]);
const REST = (+(process.env.REST ?? 4) * Math.PI) / 180;
/** Outrigger beam travel: drawn out, stowed this much further in (m). */
const STROKE = 0.9;

const partOf = ({ parent, material }) => {
  const n = parent;
  if (/^(cables|blocks$|support|slab|handle_|pedal|commutator)/.test(n)) return null;
  if (/^boom_/.test(n)) return 'boom';
  if (n === 'hook') return 'hook';
  const w = n.match(/^(left|right)_(front|rear)_wheel/);
  if (w) return 'wheel' + (w[2] === 'front' ? 'F' : 'R') + (w[1] === 'left' ? 'L' : 'R');
  const o = n.match(/^(left|right)_(front|rear)_outrigger/);
  if (o) return 'out' + (o[2] === 'front' ? 'F' : 'R') + (o[1] === 'left' ? 'L' : 'R');
  if (/^(crane|cab_door|hatch|block\.|block$|windshield_wiper|Plane\.006)/.test(n)) {
    if (material === 'windows' || material === 'Material.003') return 'houseGlass';
    return 'house';
  }
  return 'chassis';
};
const cosR = Math.cos(REST - DRAWN), sinR = Math.sin(REST - DRAWN);
const xf = (name, [x, y, z]) => {
  let p = [-x, y - GROUND, -z];
  if (name === 'boom') {
    const dz = p[2] - FOOT[1], dy = p[1] - FOOT[0];
    p = [p[0], FOOT[0] + dz * sinR + dy * cosR, FOOT[1] + dz * cosR - dy * sinR];
  }
  if (/^out/.test(name)) p[0] -= Math.sign(p[0]) * STROKE;
  return p;
};
const parts = gather(doc, partOf, xf);
// Each outrigger beam's jack is drawn with its ram run out to the ground: end the barrel at
// JACK_Y (the game draws the ram and pad below it).
const JACK_Y = 0.75;
for (const n of ['outFL', 'outFR', 'outRL', 'outRR']) {
  const p = parts.get(n);
  for (let v = 0; v < p.P.length; v += 3) if (Math.abs(p.P[v]) > 1.45 && p.P[v + 1] < JACK_Y) p.P[v + 1] = JACK_Y;
}
const head = [HEAD[0] - FOOT[0], HEAD[1] - FOOT[1]], L = Math.hypot(...head);
console.log('boom', L.toFixed(2), 'm, drawn at', (DRAWN * 180 / Math.PI).toFixed(1), '°, head at rest y',
  (FOOT[0] + L * Math.sin(REST)).toFixed(3), 'z', (FOOT[1] + L * Math.cos(REST)).toFixed(3));
for (const n of [...parts.keys()].sort()) { const { lo, hi } = bounds(parts.get(n)); console.log(n.padEnd(10), lo.map((v) => v.toFixed(2)).join(','), '..', hi.map((v) => v.toFixed(2)).join(',')); }
await writeParts(parts, out, {
  budget: { chassis: [0.006, 0.4], house: [0.006, 0.35], boom: [0.004, 0.6], hook: [0.004, 0.6] },
  glassRe: /Glass$/,
  sceneName: 'crane2',
  extras: {
    title: 'Wheeled lattice-boom crane (from "KS-5363 mobile crane" by Randonavt, CC BY 4.0)',
    source: 'https://sketchfab.com/3d-models/ks-5363-mobile-crane-c19ad1b8c1d2498eaed980a1f7ef5385',
    license: 'CC-BY-4.0',
    changes: 'textures baked to blurred vertex colours, boom lowered onto its rest, outriggers stowed, ropes, jack screws, mats, luffing block and cab clutter removed, simplified, regrouped into moving parts',
  },
});
