// Prepares the site car (an SUV) for the game.
//
//   node tools/prep-car.mjs <source.glb> public/models/car.glb
//
// Source: "1989 Chevrolet Suburban" by Randomness (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// For the game we:
//  - bake its textures into blurred vertex colours (tools/lib-prep.mjs), and drop the maker's
//    badges and name plates, the number plates, the engine under the bonnet and most of the
//    interior (gauges, steering wheel, door trim), keeping the seats as a low-detail silhouette,
//  - split the four wheels (one mesh in the source) apart,
//  - scale it to metres (the source is ~3.6 units to the metre) and turn it to face +z.
// Output: x across with +x the car's left, +z forward, Y up, the ground at y = 0.
import { io, gather, regroup, writeParts, bounds } from './lib-prep.mjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-car.mjs <source.glb> <out.glb>'); process.exit(1); }
const doc = await io().read(src);
if (doc.getRoot().listMeshes().length !== 41) throw new Error(`unexpected source model (${doc.getRoot().listMeshes().length} meshes)`);

/** Source units to metres: its tyres are ~2.85 units tall, ~0.8 m on the real thing. */
const S = 0.28;
const X0 = 18.165, Z0 = -40.06;
// Badges and name plates (and the textures carrying the maker's name), number plates, the engine,
// gauges, steering wheel and the inner door trim.
const DROP = new Set(['Object_4', 'Object_5', 'Object_8', 'Object_9', 'Object_12', 'Object_20', 'Object_21', 'Object_22', 'Object_23', 'Object_24', 'Object_25']);
const WHEELS = new Set(['Object_39', 'Object_40', 'Object_41', 'Object_42']);
const parts = gather(doc, ({ node }) => {
  if (DROP.has(node)) return null;
  if (node === 'Object_34') return 'glass';
  if (node === 'Object_26') return 'seats';
  if (WHEELS.has(node)) return 'wheels';
  if (node === 'Object_16' || node === 'Object_32') return 'grille';
  return 'body';
}, (_, [x, y, z]) => [-(x - X0) * S, y * S, -(z - Z0) * S]);
// The maker's emblem on the grille and the name on the tailgate are small triangles inside
// bigger meshes (grille, chrome trim, body): drop the small triangles in those two boxes.
const BADGES = [
  { x: [-0.13, 0.13], y: [0.92, 1.04], z: [2.4, 3.2] }, // grille emblem
  { x: [-0.8, -0.34], y: [0.88, 1.02], z: [-3.2, -2.5] }, // name on the tailgate
];
const small = (p, t) => {
  const v = (k) => [p.P[p.I[t + k] * 3], p.P[p.I[t + k] * 3 + 1], p.P[p.I[t + k] * 3 + 2]];
  const [a, b, c] = [v(0), v(1), v(2)], d = (u, w) => Math.hypot(u[0] - w[0], u[1] - w[1], u[2] - w[2]);
  return Math.max(d(a, b), d(b, c), d(c, a)) < 0.08;
};
for (const name of ['body', 'grille']) {
  const p = parts.get(name);
  const keep = [];
  for (let t = 0; t < p.I.length; t += 3) {
    const c = [0, 1, 2].map((k) => (p.P[p.I[t] * 3 + k] + p.P[p.I[t + 1] * 3 + k] + p.P[p.I[t + 2] * 3 + k]) / 3);
    const inBadge = BADGES.some((b) => c[0] > b.x[0] && c[0] < b.x[1] && c[1] > b.y[0] && c[1] < b.y[1] && c[2] > b.z[0] && c[2] < b.z[1]);
    if (!(inBadge && small(p, t))) keep.push(p.I[t], p.I[t + 1], p.I[t + 2]);
  }
  console.log(name, 'badge triangles dropped:', (p.I.length - keep.length) / 3);
  p.I = keep;
}
// The grille's own bars are cut round the emblem's outline: cover that with a plain plate in
// the colour of the grille bar beside it.
{
  const g = parts.get('grille'), col = [0, 0, 0];
  let n = 0, zf = -1e9;
  for (let v = 0; v < g.P.length / 3; v++) {
    const [x, y, z] = [g.P[v * 3], g.P[v * 3 + 1], g.P[v * 3 + 2]];
    if (Math.abs(x) < 0.2 && y > 0.92 && y < 1.04) zf = Math.max(zf, z);
    if (Math.abs(x) > 0.3 && Math.abs(x) < 0.5 && y > 0.965 && y < 0.995 && z > 2.4) {
      const s = g.C[v * 4 + 3]; for (let k = 0; k < 3; k++) col[k] += g.C[v * 4 + k] / s; n++;
    }
  }
  for (let k = 0; k < 3; k++) col[k] /= Math.max(1, n);
  const [x0, x1, y0, y1, z0, z1] = [-0.16, 0.16, 0.925, 1.035, zf - 0.03, zf + 0.012];
  const base = g.P.length / 3;
  for (const z of [z0, z1]) for (const y of [y0, y1]) for (const x of [x0, x1]) { g.P.push(x, y, z); g.C.push(col[0], col[1], col[2], 1); }
  // corners: index = (z?4:0) + (y?2:0) + (x?1:0)
  const quads = [[4, 5, 7, 6], [0, 2, 3, 1], [2, 6, 7, 3], [0, 1, 5, 4], [1, 3, 7, 5], [0, 4, 6, 2]];
  for (const [a, b, c, d] of quads) g.I.push(base + a, base + b, base + c, base + a, base + c, base + d);
  console.log('badge plate at z', zf.toFixed(3), 'colour', col.map((c) => c.toFixed(2)).join(','));
}
regroup(parts, 'wheels', ([x, , z]) => 'wheel' + (z > 0 ? 'F' : 'R') + (x > 0 ? 'L' : 'R'));
for (const n of ['wheelFL', 'wheelFR', 'wheelRL', 'wheelRR']) {
  const { lo, hi } = bounds(parts.get(n));
  console.log(n, 'centre', lo.map((l, k) => ((l + hi[k]) / 2).toFixed(3)).join(', '), 'size', hi.map((h, k) => (h - lo[k]).toFixed(3)).join(', '));
}
const b = bounds(parts.get('body'));
console.log('body', b.lo.map((v) => v.toFixed(2)).join(','), '..', b.hi.map((v) => v.toFixed(2)).join(','));
await writeParts(parts, out, {
  budget: { body: [0.004, 0.3], grille: [0.004, 0.3], seats: [0.02, 0.06], glass: [0.01, 0.5] },
  sceneName: 'car',
  extras: {
    title: 'Site car (from "1989 Chevrolet Suburban" by Randomness, CC BY 4.0)',
    source: 'https://sketchfab.com/3d-models/1989-chevrolet-suburban-44bdb8317f0840b3bc858e606f86db6b',
    license: 'CC-BY-4.0',
    changes: 'textures baked to blurred vertex colours (maker\'s name and badges removed), badges, number plates, engine and most of the interior removed, wheels split apart, simplified, scaled to metres',
  },
});
