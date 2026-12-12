// Builds public/models/vegetation.glb from "Low Poly Forest" by mikeW
// (https://sketchfab.com/3d-models/low-poly-forest-74e0a8f713bb4998a678bffe0e40a455), CC BY 4.0.
//
//   node tools/prep-vegetation.mjs <low_poly_forest.glb> [public/models/vegetation.glb]
//
// The source is a diorama: ~180 trees of 8 designs, bushes, grass and flowers, all merged into a few
// meshes and coloured from gradient textures. This script
//  - splits the merged meshes into connected pieces (world space);
//  - finds each tree by its trunk (the 8 designs have 8 different trunk triangle counts), gives it the
//    leaf pieces around and above it, and keeps the most isolated, complete example of each design;
//  - takes one bush, two flowers and a few grass blades from the meadow;
//  - scales each to the game's sizes (origin at the foot), and recolours every face from the game's
//    own palette, using the source's gradient position as the light-to-dark shade;
//  - simplifies each tree to a detailed and a distant level of detail.
// Output nodes: pine0..2, broad0..2, birch0..2 (each with a *_far twin), bush, grass, flower0, flower1;
// asset.extras.dims holds each species' measured sizes (for the trunk colliders and felling).

import { Document, NodeIO } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';

const [src, out = 'public/models/vegetation.glb'] = process.argv.slice(2);
if (!src) { console.error('usage: node tools/prep-vegetation.mjs <low_poly_forest.glb> [out.glb]'); process.exit(1); }
await MeshoptSimplifier.ready;

// ---------------------------------------------------------------- read the source

const io = new NodeIO();
const doc = await io.read(src);
const tex = {};
for (const m of doc.getRoot().listMaterials()) {
  const t = m.getBaseColorTexture();
  if (t) tex[m.getName()] = PNG.sync.read(Buffer.from(t.getImage()));
}
/** Brightness of the source colour at gradient coordinate v (the textures are vertical ramps). */
const lumAt = (mat, v) => {
  const png = tex[mat];
  if (!png) return 0.5;
  const y = Math.min(png.height - 1, Math.max(0, Math.round((((v % 1) + 1) % 1) * (png.height - 1))));
  const i = (y * png.width + (png.width >> 1)) * 4;
  return (0.2126 * png.data[i] + 0.7152 * png.data[i + 1] + 0.0722 * png.data[i + 2]) / 255;
};

const mul = (a, b) => { const o = new Array(16).fill(0); for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) for (let k = 0; k < 4; k++) o[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k]; return o; };
const groups = [], groundTris = [];
const walk = (node, M, inAll, inGround = false) => {
  const W = mul(M, node.getMatrix());
  const all = inAll || node.getName() === 'all', grnd = inGround || node.getName() === 'grnd';
  const mesh = node.getMesh();
  if (mesh && grnd) for (const prim of mesh.listPrimitives()) {
    const P = prim.getAttribute('POSITION'), I = prim.getIndices(), t = [0, 0, 0];
    const v = (i) => { P.getElement(i, t); return [0, 1, 2].map((r) => W[r] * t[0] + W[4 + r] * t[1] + W[8 + r] * t[2] + W[12 + r]); };
    const ix = I ? I.getArray() : [...Array(P.getCount()).keys()];
    for (let k = 0; k < ix.length; k += 3) groundTris.push([v(ix[k]), v(ix[k + 1]), v(ix[k + 2])]);
  }
  if (mesh && all) for (const prim of mesh.listPrimitives()) {
    const mat = prim.getMaterial()?.getName();
    const P = prim.getAttribute('POSITION'), UV = prim.getAttribute('TEXCOORD_0'), I = prim.getIndices();
    const n = P.getCount(), pos = new Float32Array(n * 3), lum = new Float32Array(n), t = [0, 0, 0], u = [0, 0];
    for (let i = 0; i < n; i++) {
      P.getElement(i, t);
      for (let r = 0; r < 3; r++) pos[i * 3 + r] = W[r] * t[0] + W[4 + r] * t[1] + W[8 + r] * t[2] + W[12 + r];
      if (UV) UV.getElement(i, u);
      lum[i] = lumAt(mat, UV ? u[1] : 0);
    }
    groups.push({ mat, pos, lum, idx: I ? Array.from(I.getArray()) : [...Array(n).keys()] });
  }
  for (const c of node.listChildren()) walk(c, W, all, grnd);
};
for (const s of doc.getRoot().listScenes()) for (const n of s.listChildren()) walk(n, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], false);

// The diorama's ground, as a height map (1 cm cells), so plants can be told from tree crowns by where they start.
const G = { x0: Infinity, z0: Infinity, cell: 0.01, w: 0, h: 0, y: null };
for (const t of groundTris) for (const v of t) { G.x0 = Math.min(G.x0, v[0]); G.z0 = Math.min(G.z0, v[2]); }
{
  let x1 = -Infinity, z1 = -Infinity;
  for (const t of groundTris) for (const v of t) { x1 = Math.max(x1, v[0]); z1 = Math.max(z1, v[2]); }
  G.w = Math.ceil((x1 - G.x0) / G.cell) + 1; G.h = Math.ceil((z1 - G.z0) / G.cell) + 1;
  G.y = new Float32Array(G.w * G.h).fill(-Infinity);
  for (const [a, b, c] of groundTris) {
    const i0 = Math.floor((Math.min(a[0], b[0], c[0]) - G.x0) / G.cell), i1 = Math.ceil((Math.max(a[0], b[0], c[0]) - G.x0) / G.cell);
    const j0 = Math.floor((Math.min(a[2], b[2], c[2]) - G.z0) / G.cell), j1 = Math.ceil((Math.max(a[2], b[2], c[2]) - G.z0) / G.cell);
    const d = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
    if (Math.abs(d) < 1e-12) continue;
    for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) {
      const x = G.x0 + i * G.cell, z = G.z0 + j * G.cell;
      const l1 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / d, l2 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / d, l3 = 1 - l1 - l2;
      if (l1 < -0.01 || l2 < -0.01 || l3 < -0.01 || i < 0 || j < 0 || i >= G.w || j >= G.h) continue;
      G.y[j * G.w + i] = Math.max(G.y[j * G.w + i], l1 * a[1] + l2 * b[1] + l3 * c[1]);
    }
  }
}
const groundAt = (x, z) => {
  const i = Math.round((x - G.x0) / G.cell), j = Math.round((z - G.z0) / G.cell);
  return i < 0 || j < 0 || i >= G.w || j >= G.h ? -Infinity : G.y[j * G.w + i];
};

// ---------------------------------------------------------------- connected pieces

/** A piece: material, triangles (9 floats each), per-corner brightness, bounds. */
const pieces = [];
for (const g of groups) {
  const n = g.pos.length / 3, key = new Map(), id = new Int32Array(n);
  for (let i = 0; i < n; i++) {
    const k = `${Math.round(g.pos[i * 3] * 2000)},${Math.round(g.pos[i * 3 + 1] * 2000)},${Math.round(g.pos[i * 3 + 2] * 2000)}`;
    if (!key.has(k)) key.set(k, key.size);
    id[i] = key.get(k);
  }
  const par = new Int32Array(key.size).map((_, i) => i);
  const f = (a) => { while (par[a] !== a) { par[a] = par[par[a]]; a = par[a]; } return a; };
  for (let t = 0; t < g.idx.length; t += 3) { const a = f(id[g.idx[t]]); par[f(id[g.idx[t + 1]])] = a; par[f(id[g.idx[t + 2]])] = a; }
  const comp = new Map();
  for (let t = 0; t < g.idx.length; t += 3) { const r = f(id[g.idx[t]]); if (!comp.has(r)) comp.set(r, []); comp.get(r).push(t); }
  for (const tris of comp.values()) {
    const tri = new Float32Array(tris.length * 9), lum = new Float32Array(tris.length * 3);
    const mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9];
    tris.forEach((t, k) => {
      for (let c = 0; c < 3; c++) {
        const vi = g.idx[t + c];
        for (let r = 0; r < 3; r++) { const x = g.pos[vi * 3 + r]; tri[k * 9 + c * 3 + r] = x; mn[r] = Math.min(mn[r], x); mx[r] = Math.max(mx[r], x); }
        lum[k * 3 + c] = g.lum[vi];
      }
    });
    pieces.push({ mat: g.mat, n: tris.length, tri, lum, mn, mx, c: [(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, (mn[2] + mx[2]) / 2] });
  }
}
console.log(`${pieces.length} pieces`);

// ---------------------------------------------------------------- trees

const trunks = pieces.filter((p) => p.mat === 'bark').map((p) => ({ p, x: p.c[0], z: p.c[2], base: p.mn[1], leaves: [] }));
for (const l of pieces) {
  if (l.mat !== 'leafs') continue;
  // Grass blades and flower stems (a few triangles) and the meadow's bushes (low, by the trunk) are not crown.
  if (l.n <= 10) continue;
  // Bushes' blades grow from the ground; crowns start well above it.
  if (l.mn[1] < groundAt(l.c[0], l.c[2]) + 0.03) continue;
  let best = null, bd = 0.16;
  for (const t of trunks) {
    if (l.c[1] < t.base + 0.07 || l.mn[1] < t.base + 0.035) continue;
    const d = Math.hypot(l.c[0] - t.x, l.c[2] - t.z);
    if (d < bd) { bd = d; best = t; }
  }
  if (best) best.leaves.push(l);
}
/** Design (trunk triangle count) → the game's species, in variant order. */
const DESIGNS = { pine: [80, 96, 60], broad: [95, 223, 200], birch: [51, 200, 95] };
const pickTree = (type) => {
  const list = trunks.filter((t) => t.p.n === type);
  for (const t of list) {
    t.lt = t.leaves.reduce((a, l) => a + l.n, 0);
    t.iso = Math.min(...trunks.filter((o) => o !== t).map((o) => Math.hypot(o.x - t.x, o.z - t.z)));
  }
  const med = list.map((t) => t.lt).sort((a, b) => a - b)[list.length >> 1];
  const ok = list.filter((t) => Math.abs(t.lt - med) <= med * 0.15).sort((a, b) => b.iso - a.iso);
  return ok[0] ?? list[0];
};

// ---------------------------------------------------------------- the game's palette

const hex = (h) => [parseInt(h.slice(1, 3), 16) / 255, parseInt(h.slice(3, 5), 16) / 255, parseInt(h.slice(5, 7), 16) / 255].map((c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4));
const PAL = {
  bark: [hex('#5c3519'), hex('#7a4a26')],
  pine: [hex('#1f5634'), hex('#3f9150')],
  broad: [hex('#2f6b2c'), hex('#77b347')],
  birch: [hex('#5f9a3a'), hex('#a6cf5c')],
  birchBark: [hex('#3a3530'), hex('#ece7da')],
  bush: [hex('#2f6a2e'), hex('#6fae45')],
  grass: [hex('#44692b'), hex('#93a852')],
  stalk: [hex('#2c4d1e'), hex('#3a6126')],
  petal: [hex('#d9d4cc'), hex('#ffffff')], // white: each flower is tinted per instance
  eye: [hex('#d9a521'), hex('#f2d544')],
};
const mix = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
const hash = (x, y, z) => { const s = Math.sin(x * 127.1 + y * 311.7 + z * 74.7) * 43758.5453; return s - Math.floor(s); };

// ---------------------------------------------------------------- building the meshes

/**
 * Triangles in model space (origin at the foot) with a shade per corner (0 dark … 1 light), simplified
 * to `target` triangles (if smaller), as flat-coloured faces from `ramp`.
 */
function shaded(tri, shade, ramp, target, sloppy = false) {
  const n = tri.length / 9;
  // Weld for simplification, keeping the shade as an attribute.
  const key = new Map(), pos = [], att = [], idx = [];
  for (let k = 0; k < n * 3; k++) {
    const x = tri[k * 3], y = tri[k * 3 + 1], z = tri[k * 3 + 2];
    const kk = `${Math.round(x * 1000)},${Math.round(y * 1000)},${Math.round(z * 1000)}`;
    let v = key.get(kk);
    if (v === undefined) { v = pos.length / 3; key.set(kk, v); pos.push(x, y, z); att.push(shade[k]); }
    idx.push(v);
  }
  let ix = new Uint32Array(idx);
  const P = new Float32Array(pos), A = new Float32Array(att);
  if (target < n) {
    ix = sloppy
      ? MeshoptSimplifier.simplifySloppy(ix, P, 3, null, target * 3, 1)[0]
      : MeshoptSimplifier.simplifyWithAttributes(ix, P, 3, A, 1, [0.5], null, target * 3, 1, [])[0];
  }
  const outP = [], outT = [];
  for (let t = 0; t < ix.length; t += 3) {
    let s = 0;
    for (let c = 0; c < 3; c++) { const v = ix[t + c]; outP.push(P[v * 3], P[v * 3 + 1], P[v * 3 + 2]); s += A[v]; }
    outT.push(s / 3);
  }
  return { pos: outP, faceShade: outT, ramp };
}

/** Faces → flat colours: the ramp at the face's shade, with a little facet-to-facet variety. */
function colourFaces(part, jitter = 0.08, faceColour = null) {
  const col = [];
  for (let f = 0; f < part.faceShade.length; f++) {
    const p = part.pos, o = f * 9;
    const cx = (p[o] + p[o + 3] + p[o + 6]) / 3, cy = (p[o + 1] + p[o + 4] + p[o + 7]) / 3, cz = (p[o + 2] + p[o + 5] + p[o + 8]) / 3;
    const t = Math.min(1, Math.max(0, part.faceShade[f] + (hash(cx, cy, cz) - 0.5) * jitter));
    const c = faceColour ? faceColour(cx, cy, cz, t) : mix(part.ramp[0], part.ramp[1], t);
    for (let k = 0; k < 3; k++) col.push(...c);
  }
  return col;
}

/** Copies the pieces' triangles into model space: foot at the origin, scaled by s. */
function toModel(list, foot, s) {
  let n = 0;
  for (const p of list) n += p.n;
  const tri = new Float32Array(n * 9), lum = new Float32Array(n * 3);
  let o = 0;
  for (const p of list) {
    for (let k = 0; k < p.n * 3; k++) {
      tri[(o + k) * 3] = (p.tri[k * 3] - foot[0]) * s;
      tri[(o + k) * 3 + 1] = (p.tri[k * 3 + 1] - foot[1]) * s;
      tri[(o + k) * 3 + 2] = (p.tri[k * 3 + 2] - foot[2]) * s;
      lum[o + k] = p.lum[k];
    }
    o += p.n * 3;
  }
  return { tri, lum };
}

/** Source brightness → 0..1 across what the part actually uses. */
function normalise(lum) {
  let lo = Infinity, hi = -Infinity;
  for (const v of lum) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  const r = Math.max(hi - lo, 1e-3);
  return lum.map((v) => (v - lo) / r);
}

const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene();
const material = outDoc.createMaterial('vegetation');
function emit(name, parts) {
  const pos = [], col = [];
  for (const { part, colours } of parts) { pos.push(...part.pos); col.push(...colours); }
  const prim = outDoc.createPrimitive().setMaterial(material)
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(pos)).setBuffer(buffer))
    .setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(col)).setBuffer(buffer));
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
  return pos.length / 9;
}

/** Game sizes: height to the top of the crown (m), and the other dimensions measured from the model. */
const TOP = { pine: 10.2, broad: 8.0, birch: 9.0 };
const dims = {};
for (const [species, designs] of Object.entries(DESIGNS)) {
  const meas = [];
  designs.forEach((type, v) => {
    const t = pickTree(type);
    const leafTop = Math.max(...t.leaves.map((l) => l.mx[1]));
    // Birches: the same shapes, slimmer.
    const s = TOP[species] / (leafTop - t.base);
    const foot = [t.x, t.base, t.z];
    const trunk = toModel([t.p], foot, s), crown = toModel(t.leaves, foot, s);
    if (species === 'birch') for (const m of [trunk, crown]) for (let k = 0; k < m.tri.length; k += 3) { m.tri[k] *= 0.82; m.tri[k + 2] *= 0.82; }
    const bark = species === 'birch' ? PAL.birchBark : PAL.bark;
    const leaves = PAL[species];
    // Birch bark: white with dark bands, in rings up the stem.
    const bands = Array.from({ length: 16 }, (_, k) => hash(k, type, 3));
    const birchFace = (x, y, z, sh) => {
      const k = Math.floor(y / 0.55);
      const dark = bands[k % 16] > 0.6 && Math.atan2(z, x) > (bands[(k + 5) % 16] - 0.5) * 4;
      return dark ? bark[0] : mix(bark[1], bark[0], 0.08 * (1 - sh));
    };
    const tl = normalise(trunk.lum), cl = normalise(crown.lum);
    // Three levels: near, far (out of shadow range) and lo (distant scenery, past ~160 m).
    const BUDGET = { '': [160, 650], _far: [30, species === 'pine' ? 240 : 110], _lo: [12, species === 'pine' ? 90 : 40] }; // pine tiers break apart below ~240
    for (const lod of ['', '_far', '_lo']) {
      const far = lod !== '';
      const trunkPart = shaded(trunk.tri, tl, bark, BUDGET[lod][0]);
      const crownPart = shaded(crown.tri, cl, leaves, BUDGET[lod][1]);
      const parts = [
        { part: trunkPart, colours: colourFaces(trunkPart, 0.1, species === 'birch' ? birchFace : null) },
        { part: crownPart, colours: colourFaces(crownPart, 0.12) },
      ];
      const tris = emit(`${species}${v}${lod}`, parts);
      if (!far) console.log(`${species}${v}: design ${type}, ${t.leaves.length} crown pieces, ${tris} tris (scale ${s.toFixed(1)})`);
      else console.log(`${species}${v}${lod}: ${tris} tris`);
    }
    // Measure: trunk radius at the foot, crown extent.
    let r = 0, cy0 = Infinity, cy1 = -Infinity, cr = 0;
    { // above the roots, around the stem's own centre (a leaning stem is off the origin there)
      let x0 = Infinity, x1 = -Infinity, z0 = Infinity, z1 = -Infinity;
      const ys = (k) => trunk.tri[k + 1] > 1 && trunk.tri[k + 1] < 2;
      for (let k = 0; k < trunk.tri.length; k += 3) if (ys(k)) { x0 = Math.min(x0, trunk.tri[k]); x1 = Math.max(x1, trunk.tri[k]); z0 = Math.min(z0, trunk.tri[k + 2]); z1 = Math.max(z1, trunk.tri[k + 2]); }
      const cx = (x0 + x1) / 2, cz = (z0 + z1) / 2;
      for (let k = 0; k < trunk.tri.length; k += 3) if (ys(k)) r = Math.max(r, Math.hypot(trunk.tri[k] - cx, trunk.tri[k + 2] - cz));
    }
    let trunkTop = 0;
    for (let k = 0; k < trunk.tri.length; k += 3) trunkTop = Math.max(trunkTop, trunk.tri[k + 1]);
    for (let k = 0; k < crown.tri.length; k += 3) { cy0 = Math.min(cy0, crown.tri[k + 1]); cy1 = Math.max(cy1, crown.tri[k + 1]); cr = Math.max(cr, Math.hypot(crown.tri[k], crown.tri[k + 2])); }
    meas.push({ r, trunkTop, cy0, cy1, cr });
  });
  const avg = (f) => meas.reduce((a, m) => a + f(m), 0) / meas.length;
  const crownH = avg((m) => m.cy1 - m.cy0);
  dims[species] = {
    trunkR: +Math.max(0.12, avg((m) => m.r)).toFixed(2), trunkH: +avg((m) => m.trunkTop).toFixed(2),
    crownY: +avg((m) => (m.cy0 + m.cy1) / 2).toFixed(2), crownR: +(avg((m) => m.cr) * 0.85).toFixed(2),
    crownH: +crownH.toFixed(2), top: TOP[species],
  };
}
console.log('dims', JSON.stringify(dims));

// ---------------------------------------------------------------- meadow: bush, grass, flowers

/** Clusters of pieces that touch (bounds within 4 mm), with a signature of their materials and sizes. */
const meadow = pieces.filter((p) => p.mat !== 'bark' && !trunks.some((t) => t.leaves.includes(p)));
function clusterOf(seed) {
  const set = new Set([seed]), queue = [seed], g = 0.004;
  const near = (a, b) => a.mn[0] - g < b.mx[0] && b.mn[0] - g < a.mx[0] && a.mn[1] - g < b.mx[1] && b.mn[1] - g < a.mx[1] && a.mn[2] - g < b.mx[2] && b.mn[2] - g < a.mx[2];
  while (queue.length) {
    const a = queue.pop();
    for (const b of meadow) if (!set.has(b) && Math.abs(b.c[0] - a.c[0]) < 0.2 && Math.abs(b.c[2] - a.c[2]) < 0.2 && near(a, b)) { set.add(b); queue.push(b); }
    if (set.size > 40) break;
  }
  return [...set];
}
/** One plant: a piece of the first kind wanted, and of each other kind the piece nearest its top, from what touches it. */
function findCluster(want) {
  for (const p of meadow) {
    if (`${p.mat}:${p.n}` !== want[0]) continue;
    const c = clusterOf(p), got = [p], top = [p.c[0], p.mx[1], p.c[2]];
    for (const w of want.slice(1)) {
      const cand = c.filter((q) => `${q.mat}:${q.n}` === w && !got.includes(q));
      if (!cand.length) break;
      cand.sort((a, b) => Math.hypot(a.c[0] - top[0], a.c[1] - top[1], a.c[2] - top[2]) - Math.hypot(b.c[0] - top[0], b.c[1] - top[1], b.c[2] - top[2]));
      if (Math.hypot(cand[0].c[0] - top[0], cand[0].c[1] - top[1], cand[0].c[2] - top[2]) > 0.02) break;
      got.push(cand[0]);
    }
    if (got.length === want.length) return got;
  }
  throw new Error(`no plant ${want}`);
}
function footOf(list) {
  let mnY = Infinity, x = 0, z = 0, n = 0;
  for (const p of list) { mnY = Math.min(mnY, p.mn[1]); x += p.c[0] * p.n; z += p.c[2] * p.n; n += p.n; }
  return [x / n, mnY, z / n];
}
function heightOf(list) { const f = footOf(list); return Math.max(...list.map((p) => p.mx[1])) - f[1]; }

// Bush: about 1.3 m tall, shaded like the game's bushes. In the source it is a ring of ~20 broad blades.
{
  let c = null;
  for (const p of meadow) {
    if (p.mat !== 'leafs' || p.n < 12 || p.n > 20) continue;
    const cl = clusterOf(p);
    if (cl.length >= 18 && cl.every((q) => q.mat === 'leafs' && q.n >= 12 && q.n <= 20)) { c = cl; break; }
  }
  if (!c) throw new Error('no bush');
  const m = toModel(c, footOf(c), 1.3 / heightOf(c));
  const part = shaded(m.tri, normalise(m.lum), PAL.bush, 220);
  console.log('bush', emit('bush', [{ part, colours: colourFaces(part, 0.12) }]), 'tris');
}
// Flowers: about 0.45 m; stalk green, petals white (tinted per instance), the star flower's eye yellow.
for (const [k, want] of [['leafs:10', 'petal_b:28'], ['leafs:4', 'petal_a:28', 'petal_b:4']].entries()) {
  const c = findCluster(want);
  const s = 0.45 / heightOf(c), foot = footOf(c);
  const parts = c.map((p) => {
    const m = toModel([p], foot, s);
    const ramp = p.mat === 'leafs' ? PAL.stalk : (p.mat === 'petal_b' && k === 1) ? PAL.eye : PAL.petal;
    const part = shaded(m.tri, p.mat === 'leafs' ? normalise(m.lum) : Array.from(m.lum, () => 0.8), ramp, 1e9);
    return { part, colours: colourFaces(part, p.mat === 'leafs' ? 0.1 : 0.15) };
  });
  console.log(`flower${k}`, emit(`flower${k}`, parts), 'tris');
}
// Grass: a tuft of the meadow's blades (single and bent ones), 0.3-0.4 m, dark at the root.
{
  const blades = [];
  for (const want of ['leafs:2', 'leafs:6', 'leafs:2', 'leafs:4', 'leafs:2', 'leafs:6']) {
    const p = meadow.find((q) => `${q.mat}:${q.n}` === want && !blades.includes(q) && q.mx[1] - q.mn[1] > 0.04);
    blades.push(p);
  }
  const parts = blades.map((p, i) => {
    const s = (0.3 + (i % 3) * 0.05) / (p.mx[1] - p.mn[1]);
    const m = toModel([p], [p.c[0], p.mn[1], p.c[2]], s);
    // Round the tuft: each blade a little way out from the middle, turned to face out.
    const a = (i / blades.length) * Math.PI * 2, ox = Math.cos(a) * 0.05, oz = Math.sin(a) * 0.05, ca = Math.cos(a), sa = Math.sin(a);
    const H = Math.max(...Array.from({ length: m.tri.length / 3 }, (_, k) => m.tri[k * 3 + 1]));
    const sh = [];
    for (let k = 0; k < m.tri.length; k += 3) {
      const x = m.tri[k], z = m.tri[k + 2];
      m.tri[k] = x * ca - z * sa + ox; m.tri[k + 2] = x * sa + z * ca + oz;
      sh.push(m.tri[k + 1] / H);
    }
    // Both windings, so a blade lights the same from either side.
    const both = new Float32Array(m.tri.length * 2), sh2 = new Array(sh.length * 2);
    both.set(m.tri);
    for (let t = 0; t < m.tri.length / 9; t++) for (let c = 0; c < 3; c++) {
      const src = t * 9 + [0, 2, 1][c] * 3;
      both.set(m.tri.subarray(src, src + 3), m.tri.length + t * 9 + c * 3);
      sh2[sh.length + t * 3 + c] = sh[t * 3 + [0, 2, 1][c]];
    }
    for (let k = 0; k < sh.length; k++) sh2[k] = sh[k];
    const part = shaded(both, sh2, PAL.grass, 1e9);
    // Per corner (not per face): grass shades smoothly from root to tip.
    const col = [];
    for (let k = 0; k < part.pos.length / 3; k++) col.push(...mix(PAL.grass[0], PAL.grass[1], Math.min(1, Math.max(0, part.pos[k * 3 + 1] / 0.38))));
    return { part, colours: col };
  });
  console.log('grass', emit('grass', parts), 'tris');
}

outDoc.getRoot().getAsset().extras = {
  dims,
  source: 'Low Poly Forest by mikeW (https://sketchfab.com/mikewee), CC BY 4.0: https://sketchfab.com/3d-models/low-poly-forest-74e0a8f713bb4998a678bffe0e40a455',
};
await new NodeIO().write(out, outDoc);
console.log('wrote', out);
