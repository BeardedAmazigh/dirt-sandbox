// Prepares the second dump truck model for the game.
//
//   node tools/prep-truck2.mjs <source.glb> public/models/truck2.glb
//
// Source: "Magirus 290 dump truck" by Randonavt (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// The source is a 45 MB file of 43 meshes with 2K textures. For the game we:
//  - bake each texture into vertex colours (from a heavily blurred copy, so the maker's name on the
//    grille, the badges and the lettering disappear), and drop the brand-named trim, the licence
//    plate and the small cab-interior clutter, then simplify,
//  - split the tipping box from the subframe it rests on (they are one mesh in the source),
//  - regroup into the moving parts: the chassis with its cab, the tipping body, and the six wheel
//    positions (the tandem's twin tyres merged per side), and the hoist ram standing behind
//    the cab split into its four telescoping stages (ram1, the widest, to ram4).
// Output is in metres in the source's frame (x across, +x the truck's left, +z forward, Y up,
// the ground at about y = -0.05); the game's rig (src/truckModel.ts) moves it into place.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-truck2.mjs <source.glb> <out.glb>'); process.exit(1); }
await MeshoptSimplifier.ready;

const doc = await new NodeIO().read(src);
const root = doc.getRoot();
if (root.listMeshes().length !== 43) throw new Error(`unexpected source model (${root.listMeshes().length} meshes)`);

// ---- paint from textures -------------------------------------------------------------
const MAP = 48; // texels per side of the blurred colour map
const PAINT_GAIN = 1.25;
const srgbToLin = (c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
const maps = new Map();
function colourMap(tex) {
  if (maps.has(tex)) return maps.get(tex);
  const { width: W, height: H, data } = PNG.sync.read(Buffer.from(tex.getImage()));
  const acc = new Float64Array(MAP * MAP * 4);
  for (let y = 0; y < H; y++) {
    const my = Math.min(MAP - 1, Math.floor((y / H) * MAP));
    for (let x = 0; x < W; x++) {
      const mx = Math.min(MAP - 1, Math.floor((x / W) * MAP)), i = (y * W + x) * 4, o = (my * MAP + mx) * 4;
      acc[o] += srgbToLin(data[i] / 255); acc[o + 1] += srgbToLin(data[i + 1] / 255); acc[o + 2] += srgbToLin(data[i + 2] / 255); acc[o + 3]++;
    }
  }
  const m = new Float32Array(MAP * MAP * 3);
  for (let k = 0; k < MAP * MAP; k++) for (let c = 0; c < 3; c++) m[k * 3 + c] = acc[k * 4 + c] / Math.max(1, acc[k * 4 + 3]);
  maps.set(tex, m);
  return m;
}
function sample(m, u, v, o) {
  const fx = (((u % 1) + 1) % 1) * MAP - 0.5, fy = (((v % 1) + 1) % 1) * MAP - 0.5;
  const x0 = Math.floor(fx), y0 = Math.floor(fy), tx = fx - x0, ty = fy - y0;
  const w = (a) => ((a % MAP) + MAP) % MAP;
  for (let c = 0; c < 3; c++) {
    const at = (x, y) => m[(w(y) * MAP + w(x)) * 3 + c];
    o[c] = (at(x0, y0) * (1 - tx) + at(x0 + 1, y0) * tx) * (1 - ty) + (at(x0, y0 + 1) * (1 - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
  }
}

// ---- which part each source node belongs to -----------------------------------------------
// Wheels: ten meshes, one per tyre (twin tyres on the tandem). Pick each by its centre.
const WHEEL = /^ID_M(\d*|00\d)_\d+$/;
// Brand-named parts that are only badges or trim, the licence plate, and small cab-interior clutter.
const DROP = /^(licence_plate|arrows|handles|pedals|gear_shifter|steering_wheel|MagirusDeutz\.00[12])_/;
function wheelOf(c) {
  // c = centre in source coordinates. Front axle at z ≈ 3.1, tandem at z ≈ −2.05 and −3.89.
  const side = c[0] > 0 ? 'L' : 'R';
  if (c[1] > 1.8) return null; // the spare behind the cab
  return 'wheel' + (c[2] > 0 ? 'F' : c[2] > -3 ? 'M' : 'R') + side;
}
const bodyPrims = []; // the tipping body and its subframe share one mesh: split below
function partOf(nodeName, matName, centre) {
  if (DROP.test(nodeName)) return null;
  if (/window|windows/.test(nodeName)) return 'glass';
  if (WHEEL.test(nodeName)) return wheelOf(centre) ?? 'chassis';
  if (/^BodyOne/.test(nodeName)) return 'BODY?';
  return 'chassis';
}
const parts = new Map(); // name -> { P, C, I, key }
const app = (m, x, y, z) => [m[0] * x + m[4] * y + m[8] * z + m[12], m[1] * x + m[5] * y + m[9] * z + m[13], m[2] * x + m[6] * y + m[10] * z + m[14]];
const col = [1, 1, 1];
for (const node of root.listNodes()) {
  const mesh = node.getMesh();
  if (!mesh) continue;
  const parentName = node.getParentNode()?.getName() ?? '';
  const M = node.getWorldMatrix();
  for (const prim of mesh.listPrimitives()) {
    const mat = prim.getMaterial();
    const pos = prim.getAttribute('POSITION').getArray();
    const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
    for (let v = 0; v < pos.length; v += 3) { const q = app(M, pos[v], pos[v + 1], pos[v + 2]); for (let c = 0; c < 3; c++) { lo[c] = Math.min(lo[c], q[c]); hi[c] = Math.max(hi[c], q[c]); } }
    let name = partOf(parentName, mat?.getName() ?? '', lo.map((l, c) => (l + hi[c]) / 2));
    if (!name) continue;
    if (name === 'BODY?') name = 'bodyAll';
    let p = parts.get(name);
    if (!p) { p = { P: [], C: [], I: [], key: new Map() }; parts.set(name, p); }
    const uv = prim.getAttribute('TEXCOORD_0')?.getArray();
    const idx = prim.getIndices()?.getArray() ?? Uint32Array.from({ length: pos.length / 3 }, (_, i) => i);
    const tex = mat?.getBaseColorTexture();
    const fac = mat?.getBaseColorFactor() ?? [1, 1, 1, 1];
    const m = tex ? colourMap(tex) : null;
    const remap = new Uint32Array(pos.length / 3);
    for (let v = 0; v < pos.length / 3; v++) {
      const q = app(M, pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]);
      // weld per part at 2.5 mm, averaging the paint of the vertices merged together
      const k = `${Math.round(q[0] * 400)},${Math.round(q[1] * 400)},${Math.round(q[2] * 400)}`;
      if (m && uv) sample(m, uv[v * 2], uv[v * 2 + 1], col); else col.fill(1);
      let w = p.key.get(k);
      if (w === undefined) { w = p.P.length / 3; p.key.set(k, w); p.P.push(...q); p.C.push(0, 0, 0, 0); }
      p.C[w * 4] += col[0] * fac[0]; p.C[w * 4 + 1] += col[1] * fac[1]; p.C[w * 4 + 2] += col[2] * fac[2]; p.C[w * 4 + 3]++;
      remap[v] = w;
    }
    for (let t = 0; t + 2 < idx.length; t += 3) {
      const a = remap[idx[t]], b = remap[idx[t + 1]], c = remap[idx[t + 2]];
      if (a !== b && b !== c && a !== c) p.I.push(a, b, c);
    }
  }
}

// The body mesh holds the tipping box and the subframe it rests on (rails, hinge brackets,
// rollers). Split it into connected pieces: a piece that reaches above the subframe belongs to
// the box; pieces that stay down on the frame belong to the chassis.
{
  const p = parts.get('bodyAll');
  parts.delete('bodyAll');
  const n = p.P.length / 3, par = Int32Array.from({ length: n }, (_, i) => i);
  const find = (a) => { while (par[a] !== a) a = par[a] = par[par[a]]; return a; };
  for (let t = 0; t < p.I.length; t += 3) { const a = find(p.I[t]), b = find(p.I[t + 1]), c = find(p.I[t + 2]); par[b] = a; par[find(c)] = a; }
  // Each piece's bounds.
  const box = new Map();
  for (let v = 0; v < n; v++) {
    const r = find(v); let b = box.get(r);
    if (!b) { b = { lo: [1e9, 1e9, 1e9], hi: [-1e9, -1e9, -1e9], n: 0 }; box.set(r, b); }
    b.n++; for (let k = 0; k < 3; k++) { b.lo[k] = Math.min(b.lo[k], p.P[v * 3 + k]); b.hi[k] = Math.max(b.hi[k], p.P[v * 3 + k]); }
  }
  // The front hoist ram is two long thin pieces standing behind the cab: the wide one is the
  // barrel (it hangs from the body's headboard), the thin one the rod (on the subframe).
  // ram1 is the widest stage (top, on the body), ram4 the thinnest (bottom, on the frame).
  const pieceOf = ({ lo, hi }) => {
    const wide = hi[0] - lo[0], tall = hi[1] - lo[1];
    if (lo[2] > 0.3 && tall > 1.5 && wide < 0.3) return wide > 0.22 ? 'ram1' : wide > 0.16 ? 'ram2' : wide > 0.12 ? 'ram3' : 'ram4';
    if (hi[1] < 1.9) return 'chassis'; // rails, cross members, hinge brackets
    if (lo[2] > 0.05 && hi[1] < 2.2) return 'chassis'; // the ram's cradle on the subframe
    if (hi[0] < -1.0 && lo[2] > 0 && hi[2] < 1.1) return 'chassis'; // the spare wheel's carrier
    return 'body';
  };
  const into = (name) => { let q = parts.get(name); if (!q) { q = { P: [], C: [], I: [], key: new Map() }; parts.set(name, q); } return q; };
  const maps = new Map(), counts = new Map();
  for (let t = 0; t < p.I.length; t += 3) {
    const r = find(p.I[t]);
    const name = pieceOf(box.get(r));
    counts.set(name, (counts.get(name) ?? 0) + 1);
    const q = into(name);
    let m = maps.get(name); if (!m) { m = new Map(); maps.set(name, m); }
    for (let k = 0; k < 3; k++) {
      const v = p.I[t + k];
      let w = m.get(v);
      if (w === undefined) { w = q.P.length / 3; m.set(v, w); q.P.push(p.P[v * 3], p.P[v * 3 + 1], p.P[v * 3 + 2]); q.C.push(p.C[v * 4], p.C[v * 4 + 1], p.C[v * 4 + 2], p.C[v * 4 + 3]); }
      q.I.push(w);
    }
  }
  console.log('body split:', Object.fromEntries(counts));
  // The ram's axis (for src/truckModel.ts): ends of each stage along its long direction.
  if (process.env.PIECES) for (const [r, b] of box) {
    const name = pieceOf(b);
    if (!name.startsWith('ram')) continue;
    const vs = []; for (let v = 0; v < n; v++) if (find(v) === r) vs.push([p.P[v * 3], p.P[v * 3 + 1], p.P[v * 3 + 2]]);
    const c = [0, 1, 2].map((k) => vs.reduce((a, q) => a + q[k], 0) / vs.length);
    // principal direction by power iteration on the covariance
    let d = [0, 1, 0];
    for (let it = 0; it < 30; it++) { const nd = [0, 0, 0]; for (const q of vs) { const e = [q[0] - c[0], q[1] - c[1], q[2] - c[2]], t = e[0] * d[0] + e[1] * d[1] + e[2] * d[2]; for (let k = 0; k < 3; k++) nd[k] += e[k] * t; } const L = Math.hypot(...nd); d = nd.map((x) => x / L); }
    let tmin = 1e9, tmax = -1e9; for (const q of vs) { const t = (q[0] - c[0]) * d[0] + (q[1] - c[1]) * d[1] + (q[2] - c[2]) * d[2]; tmin = Math.min(tmin, t); tmax = Math.max(tmax, t); }
    const at = (t) => c.map((x, k) => (x + d[k] * t).toFixed(3)).join(', ');
    console.log(name, 'from', at(tmin), 'to', at(tmax), 'radius', ((b.hi[0] - b.lo[0]) / 2).toFixed(3));
  }
}

// How hard to simplify each part: absolute error (m) and the share of triangles kept at most.
const BUDGET = { chassis: [0.008, 0.3], body: [0.008, 0.4], glass: [0.01, 0.5], ram1: [0.004, 0.5], ram2: [0.004, 0.5] };
const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene('truck2');
const paint = outDoc.createMaterial('paint').setBaseColorFactor([1, 1, 1, 1]).setRoughnessFactor(0.7).setMetallicFactor(0.1);
const glass = outDoc.createMaterial('glass').setBaseColorFactor([0.16, 0.24, 0.32, 0.55]).setAlphaMode('BLEND').setRoughnessFactor(0.15);
let total = 0;
for (const [name, p] of [...parts.entries()].sort()) {
  const n = p.P.length / 3, P = new Float32Array(p.P), C = new Float32Array(n * 3), I = new Uint32Array(p.I);
  for (let v = 0; v < n; v++) for (let c = 0; c < 3; c++) C[v * 3 + c] = Math.min(1, (p.C[v * 4 + c] / p.C[v * 4 + 3]) * PAINT_GAIN);
  const [err, keep] = BUDGET[name] ?? [0.006, 0.25];
  const target = Math.min(I.length, Math.max(120, Math.floor((I.length / 3) * keep)) * 3);
  const [S] = MeshoptSimplifier.simplifyWithAttributes(I, P, 3, C, 3, [0.5, 0.5, 0.5], null, target, err, ['ErrorAbsolute']);
  const used = new Map(), P2 = [], C2 = [], I2 = new Uint32Array(S.length);
  for (let k = 0; k < S.length; k++) {
    let w = used.get(S[k]);
    if (w === undefined) { w = P2.length / 3; used.set(S[k], w); P2.push(P[S[k] * 3], P[S[k] * 3 + 1], P[S[k] * 3 + 2]); C2.push(C[S[k] * 3], C[S[k] * 3 + 1], C[S[k] * 3 + 2]); }
    I2[k] = w;
  }
  total += S.length / 3;
  console.log(name.padEnd(8), String(I.length / 3).padStart(7), '->', String(S.length / 3).padStart(6), 'tris');
  const prim = outDoc.createPrimitive()
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(P2)).setBuffer(buffer))
    .setIndices(outDoc.createAccessor().setType('SCALAR').setArray(P2.length / 3 < 65536 ? new Uint16Array(I2) : I2).setBuffer(buffer))
    .setMaterial(name === 'glass' ? glass : paint);
  if (name !== 'glass') prim.setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(C2)).setBuffer(buffer));
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
}
console.log('total', total, 'tris');
outDoc.getRoot().getAsset().extras = {
  title: 'Dump truck (from "Magirus 290 dump truck" by Randonavt, CC BY 4.0)',
  source: 'https://sketchfab.com/3d-models/magirus-290-dump-truck-6cba526e6b98422db22f2a788628182b',
  license: 'CC-BY-4.0', changes: 'textures baked to blurred vertex colours (maker\'s name, badges and lettering removed), brand trim, licence plate and cab clutter removed, body split from its subframe, simplified, regrouped into moving parts',
};
await new NodeIO().write(out, outDoc);
