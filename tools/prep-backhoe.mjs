// Prepares the backhoe loader model for the game.
//
//   node tools/prep-backhoe.mjs <source.glb> public/models/backhoe.glb
//   node tools/prep-backhoe.mjs <source.glb> <pieces.glb> --pieces     (every piece on its own, for inspection)
//   node tools/prep-backhoe.mjs <source.glb> <parts.glb> --parts       (the parts, unsimplified, for inspection)
//
// Source: "JCB Backhoe Loader 3CX Tractor" by Kyle Burton (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// The source is one 150k-triangle mesh (split in three for its index size) on a single texture atlas, with
// the maker's lettering painted on the boom, the loader arms and the cab. For the game we:
//  - split it into its connected pieces and sort them into the machine's moving parts by where they are
//    (the frame with cab and engine, the four wheels, the loader arm and bucket and their rams, the swing
//    post, boom, dipper, bucket and linkage of the backhoe and their rams, and the two stabiliser legs),
//  - colour each triangle with the texture averaged over the triangle itself (the atlas is a patchwork of
//    small islands, so a blurred map would run the yellow paint into the black steel next to it); that also
//    averages the lettering away: a panel's colour is its paint, not its decal,
//  - and simplify each part (welding faces of similar colour so panels simplify as one surface).
// Output is in metres (×0.0062 of the file's units) in the source's frame: x across (+x the machine's left),
// Y up with the ground at y = 0, +z forward (the loader end); the game's rig (src/backhoeModel.ts) moves it.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';

const [src, out, mode] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-backhoe.mjs <source.glb> <out.glb> [--pieces|--parts]'); process.exit(1); }
await MeshoptSimplifier.ready;

const S = 0.0062;
const doc = await new NodeIO().read(src);
const root = doc.getRoot();
if (root.listMeshes().length !== 3) throw new Error(`unexpected source model (${root.listMeshes().length} meshes)`);

// ---- texture ------------------------------------------------------------------------------
const srgbToLin = (c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
const mat = root.listMaterials()[0];
const base = PNG.sync.read(Buffer.from(mat.getBaseColorTexture().getImage()));
const occ = PNG.sync.read(Buffer.from(mat.getOcclusionTexture().getImage()));
const TW = base.width, TH = base.height;
// Summed-area tables of the linear colour (with occlusion folded in) and of the alpha, for box averages.
const sat = new Float64Array((TW + 1) * (TH + 1) * 4);
for (let y = 0; y < TH; y++) {
  for (let x = 0; x < TW; x++) {
    const i = (y * TW + x) * 4, o = ((y + 1) * (TW + 1) + (x + 1)) * 4;
    const a = 1 - 0.5 * (1 - occ.data[(y * TW + x) * 4] / 255);
    const v = [srgbToLin(base.data[i] / 255) * a, srgbToLin(base.data[i + 1] / 255) * a, srgbToLin(base.data[i + 2] / 255) * a, base.data[i + 3] / 255];
    for (let c = 0; c < 4; c++) {
      sat[o + c] = v[c] + sat[o - 4 + c] + sat[o - (TW + 1) * 4 + c] - sat[o - (TW + 1) * 4 - 4 + c];
    }
  }
}
const wrap = (u) => u - Math.floor(u);
/** Mean colour and alpha of the texture over a triangle's UVs (its bounding box, shrunk to the triangle's area). */
function faceColour(uv, out) {
  let u0 = Math.min(uv[0], uv[2], uv[4]), u1 = Math.max(uv[0], uv[2], uv[4]);
  let v0 = Math.min(uv[1], uv[3], uv[5]), v1 = Math.max(uv[1], uv[3], uv[5]);
  // Shrink the box about the centroid to the triangle's own area (a box twice its size otherwise).
  const cu = (uv[0] + uv[2] + uv[4]) / 3, cv = (uv[1] + uv[3] + uv[5]) / 3, k = Math.SQRT1_2;
  u0 = cu + (u0 - cu) * k; u1 = cu + (u1 - cu) * k; v0 = cv + (v0 - cv) * k; v1 = cv + (v1 - cv) * k;
  const off = Math.floor(cu); const ov = Math.floor(cv);
  let x0 = Math.floor((u0 - off) * TW), x1 = Math.ceil((u1 - off) * TW), y0 = Math.floor((v0 - ov) * TH), y1 = Math.ceil((v1 - ov) * TH);
  x0 = Math.max(0, Math.min(TW - 1, x0)); y0 = Math.max(0, Math.min(TH - 1, y0));
  x1 = Math.max(x0 + 1, Math.min(TW, x1)); y1 = Math.max(y0 + 1, Math.min(TH, y1));
  const n = (x1 - x0) * (y1 - y0);
  for (let c = 0; c < 4; c++) {
    const at = (x, y) => sat[(y * (TW + 1) + x) * 4 + c];
    out[c] = (at(x1, y1) - at(x0, y1) - at(x1, y0) + at(x0, y0)) / n;
  }
  void wrap;
  return out;
}

// ---- pieces ---------------------------------------------------------------------------------
// Every triangle, in metres, with its colour; then the connected pieces (sharing welded vertices).
const tris = []; // { p: [9], c: [4] }
for (const node of root.listNodes()) {
  const mesh = node.getMesh();
  if (!mesh) continue;
  const M = node.getWorldMatrix();
  for (const prim of mesh.listPrimitives()) {
    const pos = prim.getAttribute('POSITION').getArray(), uv = prim.getAttribute('TEXCOORD_0').getArray();
    const idx = prim.getIndices().getArray();
    const col = [0, 0, 0, 0];
    for (let t = 0; t < idx.length; t += 3) {
      const p = [], u = [];
      for (let k = 0; k < 3; k++) {
        const v = idx[t + k], x = pos[v * 3], y = pos[v * 3 + 1], z = pos[v * 3 + 2];
        p.push((M[0] * x + M[4] * y + M[8] * z + M[12]) * S, (M[1] * x + M[5] * y + M[9] * z + M[13]) * S - 0.0168,
          (M[2] * x + M[6] * y + M[10] * z + M[14]) * S);
        u.push(uv[v * 2], uv[v * 2 + 1]);
      }
      faceColour(u, col);
      tris.push({ p, c: col.slice() });
    }
  }
}
// Weld and union-find.
const key = new Map(), vid = new Int32Array(tris.length * 3);
for (let t = 0; t < tris.length; t++) for (let k = 0; k < 3; k++) {
  const p = tris[t].p, kk = `${Math.round(p[k * 3] * 2000)},${Math.round(p[k * 3 + 1] * 2000)},${Math.round(p[k * 3 + 2] * 2000)}`;
  let id = key.get(kk); if (id === undefined) { id = key.size; key.set(kk, id); } vid[t * 3 + k] = id;
}
const par = Int32Array.from({ length: key.size }, (_, i) => i);
const find = (x) => { while (par[x] !== x) { par[x] = par[par[x]]; x = par[x]; } return x; };
for (let t = 0; t < tris.length; t++) { const a = find(vid[t * 3]); par[find(vid[t * 3 + 1])] = a; par[find(vid[t * 3 + 2])] = a; }
const pieceOf = new Map();
const pieces = [];
for (let t = 0; t < tris.length; t++) {
  const r = find(vid[t * 3]);
  let pc = pieceOf.get(r);
  if (pc === undefined) { pc = pieces.length; pieceOf.set(r, pc); pieces.push({ tris: [], lo: [1e9, 1e9, 1e9], hi: [-1e9, -1e9, -1e9] }); }
  const P = pieces[pc]; P.tris.push(t);
  for (let k = 0; k < 9; k++) { const c = k % 3; P.lo[c] = Math.min(P.lo[c], tris[t].p[k]); P.hi[c] = Math.max(P.hi[c], tris[t].p[k]); }
}
// Stable order: by position, so piece ids don't depend on the file's triangle order.
pieces.sort((a, b) => (a.lo[2] - b.lo[2]) || (a.lo[1] - b.lo[1]) || (a.lo[0] - b.lo[0]) || (a.tris.length - b.tris.length));
console.log(tris.length, 'triangles in', pieces.length, 'pieces');

const COLOUR_BINS = 5;
// ---- output -----------------------------------------------------------------------------------
function writeMesh(outDoc, buffer, scene, paint, name, triList, simplify) {
  const P = [], C = [], I = [];
  const wk = new Map();
  for (const t of triList) {
    const T = tris[t];
    for (let k = 0; k < 3; k++) {
      // Weld per colour too, so each face keeps its own colour where it differs from its neighbour's.
      // Colours are binned coarsely (in sRGB-ish steps) so that a panel welds into one surface the
      // simplifier can work on, while paint and black steel stay apart; each vertex gets its bin's mean.
      const kk = `${Math.round(T.p[k * 3] * 2000)},${Math.round(T.p[k * 3 + 1] * 2000)},${Math.round(T.p[k * 3 + 2] * 2000)},${T.c.slice(0, 3).map((v) => Math.round(Math.sqrt(Math.max(0, v)) * COLOUR_BINS)).join(',')}`;
      let w = wk.get(kk);
      if (w === undefined) { w = P.length / 3; wk.set(kk, w); P.push(T.p[k * 3], T.p[k * 3 + 1], T.p[k * 3 + 2]); C.push(0, 0, 0, 0); }
      C[w * 4] += T.c[0]; C[w * 4 + 1] += T.c[1]; C[w * 4 + 2] += T.c[2]; C[w * 4 + 3]++;
      I.push(w);
    }
  }
  let idx = new Uint32Array(I);
  const pos = new Float32Array(P), col = new Float32Array(P.length);
  for (let w = 0; w < P.length / 3; w++) for (let c = 0; c < 3; c++) col[w * 3 + c] = C[w * 4 + c] / C[w * 4 + 3];
  if (simplify) {
    const [err, keep] = simplify;
    const target = Math.max(36, Math.floor((idx.length / 3) * keep)) * 3;
    [idx] = MeshoptSimplifier.simplifyWithAttributes(idx, pos, 3, col, 3, [0.6, 0.6, 0.6], null, Math.min(idx.length, target), err, ['ErrorAbsolute']);
  }
  const used = new Map(), P2 = [], C2 = [], I2 = new Uint32Array(idx.length);
  for (let k = 0; k < idx.length; k++) {
    let w = used.get(idx[k]);
    if (w === undefined) { w = P2.length / 3; used.set(idx[k], w); P2.push(pos[idx[k] * 3], pos[idx[k] * 3 + 1], pos[idx[k] * 3 + 2]); C2.push(col[idx[k] * 3], col[idx[k] * 3 + 1], col[idx[k] * 3 + 2]); }
    I2[k] = w;
  }
  const prim = outDoc.createPrimitive()
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(P2)).setBuffer(buffer))
    .setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(C2)).setBuffer(buffer))
    .setIndices(outDoc.createAccessor().setType('SCALAR').setArray(P2.length / 3 < 65536 ? new Uint16Array(I2) : I2).setBuffer(buffer))
    .setMaterial(paint);
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
  return idx.length / 3;
}

const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene('backhoe');
const paint = outDoc.createMaterial('paint').setBaseColorFactor([1, 1, 1, 1]).setRoughnessFactor(0.7).setMetallicFactor(0.1);

if (mode === '--pieces') {
  pieces.forEach((pc, i) => writeMesh(outDoc, buffer, scene, paint, `p${i}`, pc.tris, null));
  const meta = pieces.map((pc, i) => ({ i, n: pc.tris.length, lo: pc.lo.map((v) => +v.toFixed(3)), hi: pc.hi.map((v) => +v.toFixed(3)) }));
  outDoc.getRoot().getAsset().extras = { pieces: meta };
  await new NodeIO().write(out, outDoc);
  process.exit(0);
}

// ---- which part each piece belongs to ------------------------------------------------------------
// Seed pieces of each moving part, found by inspecting the pieces (ids are stable: pieces are sorted by
// position). Loader and stabiliser seeds are given for the machine's left (+x) side; their mirror images
// make up the right side. Small pieces (pins, bolts, hose clips) that touch a part and lie within its
// extent go with it; the rest is the frame.
const SEEDS = {
  // Backhoe, on the centre line.
  kingpost: [61, 96, 97, 115, 130, 63, 72, 73],
  boom: [40, 114, 74, 57, 59, 60, 47, 48, 43, 44, 45, 46, 54, 55],
  dipper: [4, 16, 17, 19, 20, 21, 8, 24, 25, 26, 30, 31, 32, 53, 23, 28, 34, 38],
  hoeBucket: [18, 39, 10, 11, 12, 13, 35, 36],
  hoeRocker: [0, 1, 14, 15, 2, 5, 6],
  hoeLink: [7],
  dipperRamA: [62], dipperRamB: [58],
  bucketRamA: [9], bucketRamB: [3],
  // Left side (+x): mirrored for the right.
  stabL: [113, 125, 127, 65, 67, 111, 158, 117, 122, 162, 168, 176, 150, 64, 66, 124, 108, 109, 110],
  stabRamAL: [138], stabRamBL: [144],
  armL: [424, 588, 591, 540, 435, 437],
  ldrBucketL: [622, 626, 631],
  ldrRockerL: [605, 612],
  ldrLinkL: [616],
  tiltRamAL: [558],
  liftRamL: [455],
  levelLinkL: [485],
  tiltRamBL: [594],
  // The loader bucket's shell, cutting edge and teeth span both sides; the arms' cross-tube too.
  ldrBucketC: [627, 632, 633],
  armC: [610],
};
// Frame-side pins and brackets at the loader arm's root that touch the arm (left side; mirrored).
const FRAME = [422, 426, 431, 453, 457, 461, 465, 473, 475, 479, 487, 491, 495, 530];
const box = (p) => ({ lo: p.lo, hi: p.hi });
const mirrorOf = (i) => {
  const p = pieces[i];
  let best = -1, bd = 0.02;
  pieces.forEach((q, j) => {
    if (j === i || q.tris.length !== p.tris.length) return;
    const d = Math.max(Math.abs(q.lo[0] + p.hi[0]), Math.abs(q.hi[0] + p.lo[0]), Math.abs(q.lo[1] - p.lo[1]), Math.abs(q.hi[1] - p.hi[1]), Math.abs(q.lo[2] - p.lo[2]), Math.abs(q.hi[2] - p.hi[2]));
    if (d < bd) { bd = d; best = j; }
  });
  return best;
};
const partOf = new Array(pieces.length).fill(null);
const seeds = {};
for (let [name, ids] of Object.entries(SEEDS)) {
  seeds[name] = ids.slice();
  if (name.endsWith('L')) {
    // Pieces given from the other side stand for their mirror images.
    seeds[name] = ids = [...new Set(ids.map((i) => (pieces[i].lo[0] + pieces[i].hi[0] < 0 ? mirrorOf(i) : i)))];
    const r = name.slice(0, -1) + 'R';
    seeds[r] = ids.map((i) => { const m = mirrorOf(i); if (m < 0) throw new Error(`no mirror for piece ${i} (${name})`); return m; });
  }
}
for (const i of FRAME) for (const j of [i, mirrorOf(i)]) if (j >= 0) partOf[j] = 'frame';
for (const [name, ids] of Object.entries(seeds)) for (const i of ids) {
  if (partOf[i] && partOf[i] !== name) throw new Error(`piece ${i} in both ${partOf[i]} and ${name}`);
  partOf[i] = name;
}
const boxDist = (a, b) => Math.hypot(...[0, 1, 2].map((c) => Math.max(0, a.lo[c] - b.hi[c], b.lo[c] - a.hi[c])));
const within = (a, b, m) => [0, 1, 2].every((c) => a.lo[c] >= b.lo[c] - m && a.hi[c] <= b.hi[c] + m);
const partBox = {};
for (const [name, ids] of Object.entries(seeds)) {
  const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  for (const i of ids) for (let c = 0; c < 3; c++) { lo[c] = Math.min(lo[c], pieces[i].lo[c]); hi[c] = Math.max(hi[c], pieces[i].hi[c]); }
  partBox[name] = { lo, hi };
}
// Wheels: pieces wholly inside a wheel's cylinder (tyre, rim, hub, nuts).
const WHEELS = [
  { name: 'wheelFL', x: [0.70, 1.25], c: [0.514, 1.321], r: 0.53 },
  { name: 'wheelFR', x: [-1.25, -0.70], c: [0.514, 1.321], r: 0.53 },
  { name: 'wheelRL', x: [0.62, 1.25], c: [0.701, -0.811], r: 0.72 },
  { name: 'wheelRR', x: [-1.25, -0.62], c: [0.701, -0.811], r: 0.72 },
];
pieces.forEach((p, i) => {
  if (partOf[i]) return;
  for (const w of WHEELS) {
    if (p.lo[0] < w.x[0] || p.hi[0] > w.x[1]) continue;
    // Its extent about the axle (a whole tyre's box is the circle's own square, so compare per axis).
    const far = Math.max(Math.abs(p.lo[1] - w.c[0]), Math.abs(p.hi[1] - w.c[0]), Math.abs(p.lo[2] - w.c[1]), Math.abs(p.hi[2] - w.c[1]));
    if (far <= w.r) { partOf[i] = w.name; return; }
  }
});
// Small pieces that touch one part and lie within its extent.
pieces.forEach((p, i) => {
  if (partOf[i]) return;
  if (p.tris.length > 400) { partOf[i] = 'frame'; return; }
  let best = null, bd = 0.015;
  for (const [name, ids] of Object.entries(seeds)) {
    if (!within(box(p), partBox[name], 0.03)) continue;
    for (const j of ids) { const d = boxDist(box(p), box(pieces[j])); if (d < bd) { bd = d; best = name; } }
  }
  partOf[i] = best ?? 'frame';
});
// Both sides of the loader and its linkage move as one; only the two stabilisers move on their own.
const finalName = (n) => (n.startsWith('stab') || n.startsWith('wheel') ? n : n.replace(/[LRC]$/, ''));
const parts = new Map();
// The glass: the texture's see-through texels (cab windows, lamps' lenses), taken out of the frame as a part of its own.
const GLASS_ALPHA = 0.85;
const glassTris = [];
pieces.forEach((p, i) => {
  if (partOf[i] !== 'frame') return;
  const keep = p.tris.filter((t) => tris[t].c[3] >= GLASS_ALPHA);
  if (keep.length === p.tris.length) return;
  for (const t of p.tris) if (tris[t].c[3] < GLASS_ALPHA) glassTris.push(t);
  p.tris = keep;
});
console.log(glassTris.length, 'glass triangles');
pieces.forEach((p, i) => { const n = finalName(partOf[i]); if (!parts.has(n)) parts.set(n, []); parts.get(n).push(i); });

const trisOf = (name, ids) => (name === 'glass' ? glassTris : ids.flatMap((i) => pieces[i].tris));
parts.set('glass', []);
if (mode === '--parts') {
  for (const [name, ids] of [...parts.entries()].sort()) writeMesh(outDoc, buffer, scene, paint, name, trisOf(name, ids), null);
  outDoc.getRoot().getAsset().extras = { parts: Object.fromEntries([...parts.entries()].map(([n, ids]) => [n, ids])) };
  await new NodeIO().write(out, outDoc);
  for (const [n, ids] of [...parts.entries()].sort()) console.log(n.padEnd(12), ids.length, 'pieces');
  process.exit(0);
}

// ---- the game's model: one node per part, simplified --------------------------------------------
let total = 0;
for (const [name, ids] of [...parts.entries()].sort()) {
  const n = writeMesh(outDoc, buffer, scene, paint, name, trisOf(name, ids), name === 'frame' ? [0.02, 0.08] : name.startsWith('wheel') ? [0.015, 0.15] : [0.008, 0.25]);
  total += n;
  console.log(name.padEnd(12), ids.length, 'pieces', n, 'tris');
}
outDoc.getRoot().getAsset().extras = {
  credit: '"JCB Backhoe Loader 3CX Tractor" by Kyle Burton (https://sketchfab.com/chimeracreations), CC BY 4.0; split into parts, recoloured, maker\'s markings removed and simplified for this game',
};
await new NodeIO().write(out, outDoc);
console.log('total', total, 'tris ->', out);
