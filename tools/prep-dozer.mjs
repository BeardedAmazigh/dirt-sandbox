// Prepares the bulldozer model for the game.
//
//   node tools/prep-dozer.mjs <source.glb> public/models/dozer.glb
//
// Source: "Bulldozer" by semyon.kan (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// For the game we:
//  - bake its textures into blurred vertex colours (tools/lib-prep.mjs), so lettering and badges
//    in them disappear,
//  - split the blade assembly into its moving parts: the moldboard, the push arms with their
//    braces, and each lift cylinder's barrel and rod,
//  - split each track's belt (shoes and links; the tiny bolts on the shoes are dropped) from the
//    running gear, and record the loop it runs round (asset extras.belt), so the game can run it,
//  - simplify, and turn it to face +z.
// Output: x across with +x the dozer's left, +z forward, Y up, the ground (bottom of the tracks)
// at y = 0, the middle of the tracks at z = 0. Pivots are in src/dozerModel.ts.
import { io, gather, splitPieces, writeParts, bounds, beltLoop } from './lib-prep.mjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-dozer.mjs <source.glb> <out.glb>'); process.exit(1); }
const doc = await io().read(src);
if (doc.getRoot().listMeshes().length < 400) throw new Error(`unexpected source model (${doc.getRoot().listMeshes().length} meshes)`);

const ZC = -8.8, Y0 = -1.61;
const groupOf = new Map();
for (const n of doc.getRoot().listNodes()) {
  let g = null;
  for (let q = n; q; q = q.getParentNode()) if (['glass', 'dump', 'chassis3', 'chassis4', 'chassis'].includes(q.getName())) { g = q.getName(); break; }
  groupOf.set(n.getName(), g);
}
const parts = gather(doc, ({ node }) => {
  const g = groupOf.get(node);
  if (g === 'glass') return 'glass';
  if (g === 'dump') return 'dump';
  if (g === 'chassis') return 'tracks';
  if (g === 'chassis3' || g === 'chassis4') return 'gear';
  return 'body';
}, (_, [x, y, z]) => [-(z - ZC), y - Y0, x]);

splitPieces(parts, 'dump', ({ lo, hi }) => {
  const cx = (lo[0] + hi[0]) / 2, ax = Math.abs(cx), side = cx > 0 ? 'L' : 'R';
  if (hi[2] < -1.0) return 'body'; // drawbar at the back
  if (ax < 0.25 && lo[1] > 2) return 'body'; // cross tube of the cylinder mounts
  if (lo[1] > 1.3 && ax < 0.8) return lo[1] > 2.15 && hi[2] < 1.7 ? 'body' : 'cyl' + side;
  if (ax > 0.5 && ax < 0.8 && lo[1] > 0.6 && hi[1] < 1.5 && lo[2] > 2.3) return 'rod' + side;
  if (lo[2] >= 2.85 && !(ax < 0.8 && lo[1] > 0.4)) return 'moldboard';
  return 'arms';
});
// Running gear: the shoes (30-vertex plates) and the links joining them make the belt; the 12-vertex
// bolts on the shoes are too small to keep; the rest (rollers, idlers, sprocket) stays put.
const shoes = { L: [], R: [] };
splitPieces(parts, 'gear', ({ lo, hi, n }) => {
  if (n === 12) return null;
  const side = lo[0] + hi[0] > 0 ? 'L' : 'R';
  if (n === 30) { shoes[side].push(lo.map((l, k) => (l + hi[k]) / 2)); return 'belt' + side; }
  if ([90, 110, 111, 179].includes(n)) return 'belt' + side;
  return 'tracks';
});
const belt = { L: beltLoop(shoes.L), R: beltLoop(shoes.R), x: { L: +(shoes.L.reduce((a, c) => a + c[0], 0) / shoes.L.length).toFixed(4), R: +(shoes.R.reduce((a, c) => a + c[0], 0) / shoes.R.length).toFixed(4) } };
console.log('belt shoes', shoes.L.length, shoes.R.length, 'x', belt.x);
for (const [n, p] of parts) {
  const b = bounds(p);
  console.log(n.padEnd(10), b.lo.map((v) => v.toFixed(2)).join(','), '..', b.hi.map((v) => v.toFixed(2)).join(','));
}
await writeParts(parts, out, {
  budget: { body: [0.005, 0.3], tracks: [0.008, 0.25], beltL: [0.006, 0.4], beltR: [0.006, 0.4], glass: [0.01, 0.8], arms: [0.003, 0.5], moldboard: [0.003, 0.6],
    cylL: [0.003, 0.4], cylR: [0.003, 0.4], rodL: [0.003, 0.6], rodR: [0.003, 0.6] },
  sceneName: 'dozer',
  extras: {
    title: 'Bulldozer (from "Bulldozer" by semyon.kan, CC BY 4.0)',
    source: 'https://sketchfab.com/3d-models/bulldozer-b06a715d23a7450babac383b8bb7fb0a',
    license: 'CC-BY-4.0',
    changes: 'textures baked to blurred vertex colours (lettering and badges removed), blade assembly split into moldboard, push arms and lift cylinders, track belts split from the running gear, simplified, turned to face +z',
    belt,
  },
});
