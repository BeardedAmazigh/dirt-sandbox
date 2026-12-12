// Prepares the walking excavator model for the game.
//
//   node tools/prep-walker.mjs <source.glb> public/models/walker.glb
//
// Source: "Interplanetary Excavator" by Nordban (Sketchfab), CC BY-NC 4.0. See public/models/CREDITS.txt.
// The source is an 18 MB file of 225 meshes with 1K textures. As for the other machines, we bake
// the textures into blurred vertex colours (no lettering or markings), simplify, and regroup the
// meshes into the machine's moving parts: the frame the legs hang from, the slewing house, the
// boom, stick, bucket and its linkage, the six cylinders, and each leg's hip, thigh, shin and foot.
// Output is in the source's frame (Y up, the arm pointing -Z, the feet's soles at y ≈ -15.4, the
// file's units); src/walkerModel.ts scales it to the game's size and moves the parts into place.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';
import jpeg from 'jpeg-js';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-walker.mjs <source.glb> <out.glb>'); process.exit(1); }
await MeshoptSimplifier.ready;

const doc = await new NodeIO().read(src);
const root = doc.getRoot();
if (root.listMeshes().length !== 225) throw new Error(`unexpected source model (${root.listMeshes().length} meshes)`);

// ---- paint from textures -------------------------------------------------------------
const MAP = 32; // texels per side of the blurred colour map: coarse, so a panel reads as one coat of paint
const PAINT_GAIN = 1.15;
const srgbToLin = (c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
const maps = new Map();
function decode(tex) {
  const buf = Buffer.from(tex.getImage());
  if (tex.getMimeType() === 'image/jpeg') return jpeg.decode(buf, { useTArray: true, formatAsRGBA: true });
  return PNG.sync.read(buf);
}
function colourMap(tex, ao = false) {
  if (maps.has(tex)) return maps.get(tex);
  const { width: W, height: H, data } = decode(tex);
  const acc = new Float64Array(MAP * MAP * 4);
  for (let y = 0; y < H; y++) {
    const my = Math.min(MAP - 1, Math.floor((y / H) * MAP));
    for (let x = 0; x < W; x++) {
      const mx = Math.min(MAP - 1, Math.floor((x / W) * MAP)), i = (y * W + x) * 4, o = (my * MAP + mx) * 4;
      // An occlusion map is linear data in its red channel; a colour map is sRGB.
      if (ao) { const a = data[i] / 255; acc[o] += a; acc[o + 1] += a; acc[o + 2] += a; }
      else { acc[o] += srgbToLin(data[i] / 255); acc[o + 1] += srgbToLin(data[i + 1] / 255); acc[o + 2] += srgbToLin(data[i + 2] / 255); }
      acc[o + 3]++;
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

// ---- which part each source mesh belongs to -----------------------------------------------
const Z0 = -0.75; // the legs are laid out symmetrically about this z
const BY_NODE = {
  arm: 'house', // the boom cylinders' base pin
  480: 'cylBoomA', 481: 'cylBoomA', 478: 'cylBoomB', 477: 'cylBoomB',
  479: 'boom', 546: 'boom', 547: 'boom', 359: 'boom',
  560: 'cylStickA', 353: 'cylStickA', 352: 'cylStickB', 588: 'cylStickB',
  371: 'stick', 377: 'stick', 580: 'stick', 561: 'stick', 372: 'stick',
  348: 'cylBucketA', 350: 'cylBucketA', 351: 'cylBucketB', 349: 'cylBucketB',
  551: 'hlink', 581: 'hlink', 587: 'hlink', 474: 'hlink',
  558: 'rocker', 376: 'rocker', 562: 'rocker',
  475: 'bucket', 379: 'bucket', 444: 'bucket', 476: 'bucket', 378: 'bucket', 810: 'bucket',
};
const app = (m, x, y, z) => [m[0] * x + m[4] * y + m[8] * z + m[12], m[1] * x + m[5] * y + m[9] * z + m[13], m[2] * x + m[6] * y + m[10] * z + m[14]];
function bounds(node) {
  const M = node.getWorldMatrix(), lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  for (const p of node.getMesh().listPrimitives()) {
    const a = p.getAttribute('POSITION').getArray();
    for (let i = 0; i < a.length; i += 3) { const q = app(M, a[i], a[i + 1], a[i + 2]); for (let c = 0; c < 3; c++) { lo[c] = Math.min(lo[c], q[c]); hi[c] = Math.max(hi[c], q[c]); } }
  }
  return { c: lo.map((v, c) => (v + hi[c]) / 2), s: lo.map((v, c) => hi[c] - v) };
}
function under(node, name) { for (let n = node.getParentNode(); n; n = n.getParentNode()) if (n.getName() === name) return true; return false; }
function partOf(node) {
  const parent = node.getParentNode()?.getName() ?? '';
  const key = parent.replace(/^polySurface/, '');
  if (BY_NODE[key]) return BY_NODE[key];
  if (under(node, 'Body1')) return 'house';
  if (parent === 'Base') return 'base'; // the slewing ring's post
  if (!under(node, 'Feet')) throw new Error(`unclassified mesh ${node.getName()}`);
  const { c, s } = bounds(node);
  if (Math.abs(c[0]) < 1.5) return 'base';
  // Legs: front (the arm's side, -z) or back, and right (+x in the file, the arm pointing away) or left.
  const leg = (c[2] < Z0 ? 'F' : 'B') + (c[0] > 0 ? 'R' : 'L');
  let seg;
  if (c[1] < -11 || (Math.max(...s) < 1.3 && c[1] < -10)) seg = 'foot';
  else if (c[1] < -5.8) seg = 'shin';
  else if (Math.abs(c[0]) < 6.3 && c[1] > -4) seg = 'hip';
  else seg = 'thigh';
  return seg + leg;
}

const parts = new Map(); // name -> { P, C, I, key }
const col = [1, 1, 1], occ = [1, 1, 1];
// The source keeps its shading (dark recesses, grime in the corners) in separate occlusion maps, where the other
// machines' textures had it painted in. Bake it into the colours too, so the walker reads like the rest of the fleet.
const AO_STRENGTH = 0.85;
let srcTris = 0;
for (const node of root.listNodes()) {
  const mesh = node.getMesh();
  if (!mesh) continue;
  const name = partOf(node);
  const M = node.getWorldMatrix();
  for (const prim of mesh.listPrimitives()) {
    const mat = prim.getMaterial();
    let p = parts.get(name);
    if (!p) { p = { P: [], C: [], I: [], key: new Map() }; parts.set(name, p); }
    const pos = prim.getAttribute('POSITION').getArray();
    const uv = prim.getAttribute('TEXCOORD_0')?.getArray();
    const idx = prim.getIndices()?.getArray() ?? Uint32Array.from({ length: pos.length / 3 }, (_, i) => i);
    srcTris += idx.length / 3;
    const tex = mat?.getBaseColorTexture();
    const fac = mat?.getBaseColorFactor() ?? [1, 1, 1, 1];
    const m = tex ? colourMap(tex) : null;
    const aoTex = mat?.getOcclusionTexture();
    const am = aoTex ? colourMap(aoTex, true) : null;
    const remap = new Uint32Array(pos.length / 3);
    for (let v = 0; v < pos.length / 3; v++) {
      const q = app(M, pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]);
      // weld per part at 1/80 of a unit, averaging the paint of the vertices merged together
      const k = `${Math.round(q[0] * 80)},${Math.round(q[1] * 80)},${Math.round(q[2] * 80)}`;
      if (m && uv) sample(m, uv[v * 2], uv[v * 2 + 1], col); else col.fill(1);
      if (am && uv) { sample(am, uv[v * 2], uv[v * 2 + 1], occ); const k = 1 - AO_STRENGTH * (1 - occ[0]); for (let c = 0; c < 3; c++) col[c] *= k; }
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

// How hard to simplify each part: absolute error (file units, ~0.2 m each in the game) and the share kept at most.
const budget = (name) => (/^(house|base)$/.test(name) ? [0.04, 0.45] : /^(boom|stick|bucket)$/.test(name) ? [0.03, 0.5]
  : /^cyl|rocker|hlink/.test(name) ? [0.03, 0.5] : [0.04, 0.4]);
const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene('walker');
const paint = outDoc.createMaterial('paint').setBaseColorFactor([1, 1, 1, 1]).setRoughnessFactor(0.7).setMetallicFactor(0.1);
let total = 0;
for (const [name, p] of [...parts.entries()].sort()) {
  const n = p.P.length / 3, P = new Float32Array(p.P), C = new Float32Array(n * 3), I = new Uint32Array(p.I);
  for (let v = 0; v < n; v++) for (let c = 0; c < 3; c++) C[v * 3 + c] = Math.min(1, (p.C[v * 4 + c] / p.C[v * 4 + 3]) * PAINT_GAIN);
  const [err, keep] = budget(name);
  const target = Math.min(I.length, Math.max(120, Math.floor((I.length / 3) * keep)) * 3);
  const [S] = MeshoptSimplifier.simplifyWithAttributes(I, P, 3, C, 3, [0.5, 0.5, 0.5], null, target, err, ['ErrorAbsolute']);
  const used = new Map(), P2 = [], C2 = [], I2 = new Uint32Array(S.length);
  for (let k = 0; k < S.length; k++) {
    let w = used.get(S[k]);
    if (w === undefined) { w = P2.length / 3; used.set(S[k], w); P2.push(P[S[k] * 3], P[S[k] * 3 + 1], P[S[k] * 3 + 2]); C2.push(C[S[k] * 3], C[S[k] * 3 + 1], C[S[k] * 3 + 2]); }
    I2[k] = w;
  }
  total += S.length / 3;
  const bb = [0, 1, 2].map((c) => { let lo = 1e9, hi = -1e9; for (let k = c; k < P2.length; k += 3) { lo = Math.min(lo, P2[k]); hi = Math.max(hi, P2[k]); } return lo.toFixed(2) + '..' + hi.toFixed(2); });
  console.log(name.padEnd(11), String(I.length / 3).padStart(6), '->', String(S.length / 3).padStart(6), 'tris', bb.join(' '));
  const prim = outDoc.createPrimitive()
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(P2)).setBuffer(buffer))
    .setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(C2)).setBuffer(buffer))
    .setIndices(outDoc.createAccessor().setType('SCALAR').setArray(P2.length / 3 < 65536 ? new Uint16Array(I2) : I2).setBuffer(buffer))
    .setMaterial(paint);
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
}
console.log('source', srcTris, 'tris; out', total, 'tris in', parts.size, 'parts');
outDoc.getRoot().getAsset().extras = {
  title: 'Walking excavator (from "Interplanetary Excavator" by Nordban, CC BY-NC 4.0)',
  source: 'https://sketchfab.com/3d-models/interplanetary-excavator-75fc66665f20415cbf04c033cbb5beee',
  license: 'CC-BY-NC-4.0', changes: 'textures baked to blurred vertex colours (markings removed), simplified, regrouped into moving parts',
};
await new NodeIO().write(out, outDoc);
