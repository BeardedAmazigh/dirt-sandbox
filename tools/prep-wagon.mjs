// Prepares the crew wagon (an old two-tone estate) for the game.
//
//   node tools/prep-wagon.mjs <source.glb> public/models/wagon.glb
//
// Source: "1970 Truck" by Raphael Escamilla (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// For the game we:
//  - bake its textures into blurred vertex colours (tools/lib-prep.mjs), which leaves the number
//    plates blank,
//  - drop the engine card, suspension arms, screws and small cab clutter (air freshener, mirror,
//    dome light), keeping the seats, dash and steering wheel as a low-detail interior,
//  - split the four wheels (two meshes, one per axle, in the source) apart,
//  - scale it to metres (x1.15: a 3.1 m wheelbase on 0.67 m tyres) and turn it to face +z.
// Output: x across with +x the wagon's left, +z forward, Y up, the ground at y = 0, the middle of
// the wheelbase at z = 0.
import { io, gather, regroup, writeParts, bounds } from './lib-prep.mjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-wagon.mjs <source.glb> <out.glb>'); process.exit(1); }
const doc = await io().read(src);
if (doc.getRoot().listMeshes().length !== 60) throw new Error(`unexpected source model (${doc.getRoot().listMeshes().length} meshes)`);

const S = 1.15;
const XM = -0.185; // middle of the wheelbase (source x; the front is at -x)
const base = (n) => n.replace(/_low.*$/, '').replace(/\.\d+$/, '');
const DROP = new Set(['motor', 'light', 'airfresh', 'insidemirror', 'Underscrews', 'SuspensionA', 'underconnectors', 'lock']);
const GLASS = new Set(['windowback', 'Passwindows', 'frontrigthw', 'backdoorwin', 'frontwindow']);
const INSIDE = new Set(['seatcushon', 'seatback', 'passinside', 'frontinside', 'dash', 'dashbottom', 'wheel']);
const parts = gather(doc, ({ parent }) => {
  const n = base(parent);
  if (DROP.has(n)) return null;
  if (GLASS.has(n)) return 'glass';
  if (INSIDE.has(n)) return 'seats';
  if (n === 'fronttire' || n === 'frontring') return 'wheels';
  return 'body';
}, (_, [x, y, z]) => [z * S, y * S, -(x - XM) * S]);
regroup(parts, 'wheels', ([x, , z]) => 'wheel' + (z > 0 ? 'F' : 'R') + (x > 0 ? 'L' : 'R'));
for (const n of ['wheelFL', 'wheelFR', 'wheelRL', 'wheelRR']) {
  const { lo, hi } = bounds(parts.get(n));
  console.log(n, 'centre', lo.map((l, k) => ((l + hi[k]) / 2).toFixed(3)).join(', '), 'size', hi.map((h, k) => (h - lo[k]).toFixed(3)).join(', '));
}
for (const n of ['body', 'seats', 'glass']) {
  const b = bounds(parts.get(n));
  console.log(n, b.lo.map((v) => v.toFixed(2)).join(','), '..', b.hi.map((v) => v.toFixed(2)).join(','));
}
await writeParts(parts, out, {
  budget: { body: [0.004, 0.35], seats: [0.02, 0.1], glass: [0.01, 0.6], wheelFL: [0.003, 0.3], wheelFR: [0.003, 0.3], wheelRL: [0.003, 0.3], wheelRR: [0.003, 0.3] },
  sceneName: 'wagon',
  extras: {
    title: 'Crew wagon (from "1970 Truck" by Raphael Escamilla, CC BY 4.0)',
    source: 'https://sketchfab.com/3d-models/1970-truck-e0953a2cfb7349dab78fa363fe6545e8',
    license: 'CC-BY-4.0',
    changes: 'textures baked to blurred vertex colours (number plates left blank), engine card, suspension arms and small cab parts removed, wheels split apart, simplified, scaled to metres',
  },
});
