// Prepares the small crawler dozer for the game.
//
//   node tools/prep-crawler.mjs <source.glb> public/models/crawler.glb
//
// Source: "DT 75" by Stanz (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// For the game we:
//  - bake its textures into blurred vertex colours (tools/lib-prep.mjs), so lettering and badges
//    in them disappear,
//  - split the blade assembly into its moving parts: the moldboard, the push arms, and the lift
//    cylinder's barrel and rod,
//  - simplify (the source is 275k triangles).
// Output (as the source): x across with +x the tractor's left, +z forward, Y up, the ground at
// y = 0. Pivots are in src/dozerModel.ts.
import { io, gather, splitPieces, writeParts, bounds } from './lib-prep.mjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-crawler.mjs <source.glb> <out.glb>'); process.exit(1); }
const doc = await io().read(src);
if (doc.getRoot().listMeshes().length !== 8) throw new Error(`unexpected source model (${doc.getRoot().listMeshes().length} meshes)`);

const parts = gather(doc, ({ node }) => {
  if (node.includes('_dump')) return 'dump';
  if (node.includes('_track')) return 'tracks';
  if (node.includes('_frame')) return 'frame';
  return 'body';
});
splitPieces(parts, 'dump', ({ lo, hi }) => {
  const ax = Math.abs((lo[0] + hi[0]) / 2);
  if (ax < 0.4 && hi[2] < 2.45 && (lo[1] > 0.9 || (lo[1] > 0.6 && hi[1] > 2))) return 'cyl';
  if (ax < 0.04 && lo[1] > 0.43 && hi[1] < 1.0) return 'rod';
  if (lo[2] >= 2.1) return 'moldboard';
  return 'arms';
});
for (const [n, p] of parts) {
  const b = bounds(p);
  console.log(n.padEnd(10), b.lo.map((v) => v.toFixed(2)).join(','), '..', b.hi.map((v) => v.toFixed(2)).join(','));
}
await writeParts(parts, out, {
  budget: { body: [0.006, 0.15], frame: [0.008, 0.06], tracks: [0.01, 0.06], arms: [0.003, 0.5], moldboard: [0.003, 0.6],
    cyl: [0.003, 0.3], rod: [0.003, 0.6] },
  sceneName: 'crawler',
  extras: {
    title: 'Crawler dozer (from "DT 75" by Stanz, CC BY 4.0)',
    source: 'https://sketchfab.com/3d-models/dt-75-e75ef392a2244b169cfc1a9bf6d44bce',
    license: 'CC-BY-4.0',
    changes: 'textures baked to blurred vertex colours (lettering and badges removed), blade assembly split into moldboard, push arms and lift cylinder, simplified',
  },
});
