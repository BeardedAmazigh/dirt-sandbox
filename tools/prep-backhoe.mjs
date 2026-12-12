// Prepares the backhoe loader model for the game.
//
//   node tools/prep-backhoe.mjs <source.glb> public/models/backhoe.glb
//   node tools/prep-backhoe.mjs <source.glb> <pieces.glb> --pieces     (every piece on its own, for inspection)
//   node tools/prep-backhoe.mjs <source.glb> <parts.glb> --parts       (the parts, unsimplified, for inspection)
//
// Source: "JCB Backhoe loader" by sarvesh12 (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// The source is ~420 meshes (147k triangles) on 65 materials and 39 textures, with the maker's lettering
// painted on the boom and the bonnet. For the game we:
//  - split it into its connected pieces and sort them into the machine's moving parts (the frame with cab
//    and engine, the four wheels, the loader arms and bucket and their rams, the backhoe's swing post, boom,
//    dipper, bucket and linkage and their rams, and the two telescopic stabiliser legs), by the source's
//    own grouping and by where they are,
//  - colour each triangle with its material's colour times its texture averaged over the triangle itself;
//    that also averages the lettering away (a panel's colour is its paint, not its decal),
//  - take the see-through window panes out as a part of their own (drawn as glass by the game),
//  - and simplify each part (welding faces of similar colour so panels simplify as one surface).
// Output is in metres (×58 of the file's units: rear tyres 1.45 m across) with the ground at y = 0:
// x across (+x the machine's left), y up, +z forward (the loader end); the game's rig (src/backhoeModel.ts)
// moves it.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';

const [src, out, mode] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-backhoe.mjs <source.glb> <out.glb> [--pieces|--parts]'); process.exit(1); }
await MeshoptSimplifier.ready;

const S = 58;
const doc = await new NodeIO().read(src) // (its specular and clearcoat extensions are optional and not needed);
const root = doc.getRoot();
if (root.listMeshes().length !== 420) throw new Error(`unexpected source model (${root.listMeshes().length} meshes)`);

// ---- materials --------------------------------------------------------------------------------
const srgbToLin = (c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
const MAX_TEX = 512;
const texCache = new Map();
/** Summed-area table of a texture's linear colour and alpha, box-filtered down to at most MAX_TEX. */
function texSat(tex) {
  if (texCache.has(tex)) return texCache.get(tex);
  const png = PNG.sync.read(Buffer.from(tex.getImage()));
  const f = Math.max(1, Math.ceil(Math.max(png.width, png.height) / MAX_TEX));
  const TW = Math.floor(png.width / f), TH = Math.floor(png.height / f);
  const sat = new Float64Array((TW + 1) * (TH + 1) * 4);
  const v = [0, 0, 0, 0];
  for (let y = 0; y < TH; y++) {
    for (let x = 0; x < TW; x++) {
      v.fill(0);
      for (let yy = 0; yy < f; yy++) for (let xx = 0; xx < f; xx++) {
        const i = ((y * f + yy) * png.width + (x * f + xx)) * 4;
        v[0] += srgbToLin(png.data[i] / 255); v[1] += srgbToLin(png.data[i + 1] / 255); v[2] += srgbToLin(png.data[i + 2] / 255); v[3] += png.data[i + 3] / 255;
      }
      const o = ((y + 1) * (TW + 1) + (x + 1)) * 4;
      for (let c = 0; c < 4; c++) sat[o + c] = v[c] / (f * f) + sat[o - 4 + c] + sat[o - (TW + 1) * 4 + c] - sat[o - (TW + 1) * 4 - 4 + c];
    }
  }
  const t = { sat, TW, TH };
  texCache.set(tex, t);
  return t;
}
/** Mean colour and alpha of a texture over a triangle's UVs (its bounding box, shrunk to the triangle's area). */
function texMean({ sat, TW, TH }, uv, out) {
  let u0 = Math.min(uv[0], uv[2], uv[4]), u1 = Math.max(uv[0], uv[2], uv[4]);
  let v0 = Math.min(uv[1], uv[3], uv[5]), v1 = Math.max(uv[1], uv[3], uv[5]);
  const cu = (uv[0] + uv[2] + uv[4]) / 3, cv = (uv[1] + uv[3] + uv[5]) / 3, k = Math.SQRT1_2;
  u0 = cu + (u0 - cu) * k; u1 = cu + (u1 - cu) * k; v0 = cv + (v0 - cv) * k; v1 = cv + (v1 - cv) * k;
  const ou = Math.floor(cu), ov = Math.floor(cv);
  let x0 = Math.floor((u0 - ou) * TW), x1 = Math.ceil((u1 - ou) * TW), y0 = Math.floor((v0 - ov) * TH), y1 = Math.ceil((v1 - ov) * TH);
  x0 = Math.max(0, Math.min(TW - 1, x0)); y0 = Math.max(0, Math.min(TH - 1, y0));
  x1 = Math.max(x0 + 1, Math.min(TW, x1)); y1 = Math.max(y0 + 1, Math.min(TH, y1));
  const n = (x1 - x0) * (y1 - y0);
  for (let c = 0; c < 4; c++) {
    const at = (x, y) => sat[(y * (TW + 1) + x) * 4 + c];
    out[c] = (at(x1, y1) - at(x0, y1) - at(x1, y0) + at(x0, y0)) / n;
  }
  return out;
}

// ---- pieces ---------------------------------------------------------------------------------
// Every triangle, in metres, with its colour and the source mesh it came from; then the connected pieces.
const tris = []; // { p: [9], c: [4], m: mesh index, glass }
const meshPaths = [];
let groundY = Infinity;
// The ground: the bottom of the tyres (the backhoe's bucket hangs lower in the source's pose).
const pathOf = (node) => { const path = []; for (let p = node; p; p = p.getParentNode()) path.unshift(p.getName()); return path.slice(4).join('/'); };
const isWheel = (path) => /(^|\/)[fb]_[lr]_t(\/|$)/.test(path);
for (const node of root.listNodes()) {
  if (!node.getMesh() || !isWheel(pathOf(node))) continue;
  const M = node.getWorldMatrix();
  for (const prim of node.getMesh().listPrimitives()) {
    const pos = prim.getAttribute('POSITION').getArray();
    for (let v = 1; v < pos.length; v += 3) groundY = Math.min(groundY, (M[1] * pos[v - 1] + M[5] * pos[v] + M[9] * pos[v + 1] + M[13]) * S);
  }
}
for (const node of root.listNodes()) {
  const mesh = node.getMesh();
  if (!mesh) continue;
  const m = meshPaths.length; meshPaths.push(pathOf(node));
  const M = node.getWorldMatrix();
  // Some meshes are mirror images (a negative scale): their triangles are wound the other way round, so
  // they are flipped back, or their outer faces would face inwards (and be culled).
  const det = M[0] * (M[5] * M[10] - M[6] * M[9]) - M[4] * (M[1] * M[10] - M[2] * M[9]) + M[8] * (M[1] * M[6] - M[2] * M[5]);
  const order = det < 0 ? [0, 2, 1] : [0, 1, 2];
  for (const prim of mesh.listPrimitives()) {
    const mat = prim.getMaterial();
    const f = mat ? mat.getBaseColorFactor() : [1, 1, 1, 1];
    const tex = mat?.getBaseColorTexture();
    const T = tex ? texSat(tex) : null;
    const glass = !!mat && mat.getAlphaMode() === 'BLEND' && f[3] < 0.3;
    const pos = prim.getAttribute('POSITION').getArray(), uv = prim.getAttribute('TEXCOORD_0')?.getArray();
    const idx = prim.getIndices().getArray();
    const col = [1, 1, 1, 1];
    for (let t = 0; t < idx.length; t += 3) {
      const p = [], u = [];
      for (let k = 0; k < 3; k++) {
        const v = idx[t + order[k]], x = pos[v * 3], y = pos[v * 3 + 1], z = pos[v * 3 + 2];
        p.push((M[0] * x + M[4] * y + M[8] * z + M[12]) * S, (M[1] * x + M[5] * y + M[9] * z + M[13]) * S - groundY,
          (M[2] * x + M[6] * y + M[10] * z + M[14]) * S);
        if (uv) u.push(uv[v * 2], uv[v * 2 + 1]);
      }
      if (T && uv) texMean(T, u, col); else col.fill(1);
      tris.push({ p, c: [col[0] * f[0], col[1] * f[1], col[2] * f[2], col[3] * f[3]], m, glass });
    }
  }
}
// Weld and union-find (pieces of different source meshes are never joined).
const key = new Map(), vid = new Int32Array(tris.length * 3);
for (let t = 0; t < tris.length; t++) for (let k = 0; k < 3; k++) {
  const p = tris[t].p, kk = `${tris[t].m},${Math.round(p[k * 3] * 2000)},${Math.round(p[k * 3 + 1] * 2000)},${Math.round(p[k * 3 + 2] * 2000)}`;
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
  if (pc === undefined) { pc = pieces.length; pieceOf.set(r, pc); pieces.push({ tris: [], m: tris[t].m, lo: [1e9, 1e9, 1e9], hi: [-1e9, -1e9, -1e9] }); }
  const P = pieces[pc]; P.tris.push(t);
  for (let k = 0; k < 9; k++) { const c = k % 3; P.lo[c] = Math.min(P.lo[c], tris[t].p[k]); P.hi[c] = Math.max(P.hi[c], tris[t].p[k]); }
}
// Stable order: by position, so piece ids don't depend on the file's triangle order.
const r3 = (v) => Math.round(v * 1000);
pieces.sort((a, b) => (r3(a.lo[2]) - r3(b.lo[2])) || (r3(a.lo[1]) - r3(b.lo[1])) || (r3(a.lo[0]) - r3(b.lo[0])) || (a.tris.length - b.tris.length) || (r3(a.hi[0]) - r3(b.hi[0])));
console.log(tris.length, 'triangles in', pieces.length, 'pieces; ground at', (groundY / S).toFixed(5));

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
  if (simplify && idx.length > 0) {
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
  const meta = pieces.map((pc, i) => ({ i, n: pc.tris.length, m: meshPaths[pc.m], lo: pc.lo.map((v) => +v.toFixed(3)), hi: pc.hi.map((v) => +v.toFixed(3)) }));
  outDoc.getRoot().getAsset().extras = { pieces: meta };
  await new NodeIO().write(out, outDoc);
  process.exit(0);
}

// ---- which part each piece belongs to ------------------------------------------------------------
// Pieces of each moving part, found by inspecting the pieces (ids are stable: pieces are sorted by
// position). Loader pieces are given for the +x side; their mirror images make up the -x side. Everything
// not listed is the frame (cab, bonnet, chassis, mudguards, the stabilisers' housings and cross beams).
const PARTS = {
  // Backhoe, on the centre line. The bucket ram works the bucket directly (on the ear behind its pin).
  kingpost: [40, ...range(41, 58)],
  boomRamA: [59], boomRamB: [38, 39],
  boom: [15, 16, 25, 60, 61],
  dipperRamA: [37], dipperRamB: [24, 27, 28],
  dipper: [0, 1, 8, 9, 12, 13, 14, 17, 18, 19, 20, 22, 23, 26],
  bucketRamA: [11, 21], bucketRamB: [7],
  hoeBucket: [5, 10, ...range(29, 36)],
  // The bucket's ear behind its pin, with the ram's pin: it turns with the bucket but is not its shell.
  hoeEar: [2, 3, 4, 6],
  // Loader (+x side, mirrored). The bell crank on each arm is taken as part of the arm.
  arm: [288, 289, 290, 291, 294, 296, 297, 309, 416, 421, 425, 427, 432, 433, 438, 439, 442, 452, 458, 459, 464, 466, 469, 498, 501, 505, 521, 528, 529],
  ldrRocker: [494, 497, 516, 517],
  ldrLink: [508, 511],
  ldrBucket: [523, 525, 531, 532],
  tiltRamA: [445, 474],
  tiltRamB: [423, 503, 507, 513, 519],
  liftRam: [313],
  levelLink: [301, 311, 312, 356, 357, 428],
};
// Loader pieces that span both sides (the bucket's shell and teeth), and +x pieces whose mirror image is not
// their exact twin (the -x arm is one piece where the +x arm is three; ram rings merged into the tube).
const BOTH = { ldrBucket: [534, ...range(535, 542)] };
const MIRROR = { 288: 273, 289: 273, 290: 273, 291: 272, 312: 310, 428: 358, 508: 509 };
function range(a, b) { return Array.from({ length: b - a + 1 }, (_, i) => a + i); }
const CENTRE = new Set(['kingpost', 'boomRamA', 'boomRamB', 'boom', 'dipperRamA', 'dipperRamB', 'dipper', 'bucketRamA', 'bucketRamB', 'hoeBucket', 'hoeEar']);
const mirrorOf = (i) => {
  const p = pieces[i];
  let best = -1, bd = 0.01;
  pieces.forEach((q, j) => {
    if (j === i) return;
    const d = Math.max(Math.abs(q.lo[0] + p.hi[0]), Math.abs(q.hi[0] + p.lo[0]), Math.abs(q.lo[1] - p.lo[1]), Math.abs(q.hi[1] - p.hi[1]), Math.abs(q.lo[2] - p.lo[2]), Math.abs(q.hi[2] - p.hi[2]));
    if (d < bd) { bd = d; best = j; }
  });
  return best;
};
const partOf = new Array(pieces.length).fill('frame');
for (const [name, ids] of Object.entries(PARTS)) {
  for (const i of [...ids, ...(BOTH[name] ?? [])]) {
    const all = CENTRE.has(name) || BOTH[name]?.includes(i) ? [i] : [i, MIRROR[i] ?? mirrorOf(i)];
    if (all.includes(-1)) throw new Error(`no mirror for piece ${i} (${name})`);
    for (const j of all) {
      if (partOf[j] !== 'frame' && partOf[j] !== name) throw new Error(`piece ${j} in both ${partOf[j]} and ${name}`);
      partOf[j] = name;
    }
  }
}
// Wheels: the source's four wheel groups (tyre, rim, hub, nuts); +x is the machine's left.
pieces.forEach((p, i) => {
  if (!isWheel(meshPaths[p.m])) return;
  partOf[i] = `wheel${p.lo[2] + p.hi[2] > 0 ? 'F' : 'R'}${p.lo[0] + p.hi[0] > 0 ? 'L' : 'R'}`;
});
// Triangle-level splits: the stabilisers' inner legs out of their housings (the leg is the part below
// the housing's collar), the bucket's ear (around the ram's pin) out of the dipper's nose plates, and the
// see-through window panes out of everything.
const STAB_COLLAR = 0.415, EAR_Z = -3.99;
const parts = new Map();
const add = (name, t) => { if (!parts.has(name)) parts.set(name, []); parts.get(name).push(t); };
const centroid = (t, c) => (tris[t].p[c] + tris[t].p[3 + c] + tris[t].p[6 + c]) / 3;
pieces.forEach((p, i) => {
  for (const t of p.tris) {
    let name = partOf[i];
    if (tris[t].glass) name = 'glass';
    else if (name === 'frame' && /polySurface782/.test(meshPaths[p.m]) && centroid(t, 1) < STAB_COLLAR && Math.abs(centroid(t, 0)) > 0.6 && centroid(t, 2) < -1.5) {
      name = centroid(t, 0) > 0 ? 'stabL' : 'stabR';
    } else if (name === 'dipper' && (i === 0 || i === 1) && centroid(t, 2) < EAR_Z) name = 'hoeEar';
    add(name, t);
  }
});
// The inner legs reach up inside their housings, so that drawn out they still meet them.
for (const s of ['stabL', 'stabR']) {
  const seen = new Set();
  for (const t of parts.get(s)) {
    if (seen.has(t)) continue; seen.add(t);
    const p = tris[t].p;
    for (let k = 1; k < 9; k += 3) if (p[k] > 0.2) p[k] = 1.3;
  }
}

if (mode === '--parts') {
  for (const [name, ts] of [...parts.entries()].sort()) writeMesh(outDoc, buffer, scene, paint, name, ts, null);
  await new NodeIO().write(out, outDoc);
  for (const [n, ts] of [...parts.entries()].sort()) console.log(n.padEnd(12), ts.length, 'tris');
  process.exit(0);
}

// ---- the game's model: one node per part, simplified --------------------------------------------
let total = 0;
for (const [name, ts] of [...parts.entries()].sort()) {
  const n = writeMesh(outDoc, buffer, scene, paint, name, ts, name === 'frame' ? [0.01, 0.2] : name.startsWith('wheel') ? [0.012, 0.2] : /Bucket|kingpost|arm/.test(name) ? [0.008, 0.2] : [0.005, 0.4]);
  total += n;
  console.log(name.padEnd(12), ts.length, '->', n, 'tris');
}
outDoc.getRoot().getAsset().extras = {
  credit: '"JCB Backhoe loader" by sarvesh12 (https://sketchfab.com/sarvesh903), CC BY 4.0; split into parts, recoloured, maker\'s markings removed and simplified for this game',
};
await new NodeIO().write(out, outDoc);
console.log('total', total, 'tris ->', out);
