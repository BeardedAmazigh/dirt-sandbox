// Shared steps for the tools/prep-*.mjs model scripts:
//  - bake each base-colour texture into vertex colours from a heavily blurred copy (so badges,
//    makers' names and lettering in the textures disappear),
//  - gather a source file's meshes into named parts (in world space, through an optional
//    transform per part), welding vertices at 2.5 mm,
//  - regroup a part's triangles, or split it into connected pieces,
//  - simplify each part and write them out as named nodes with vertex colours.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';
import jpeg from 'jpeg-js';

export const io = () => new NodeIO();
await MeshoptSimplifier.ready;

const MAP = 48; // texels per side of the blurred colour map
const srgbToLin = (c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
const maps = new Map();
function colourMap(tex) {
  if (maps.has(tex)) return maps.get(tex);
  let m = null;
  try {
    const img = Buffer.from(tex.getImage());
    const { width: W, height: H, data } = tex.getMimeType() === 'image/jpeg'
      ? jpeg.decode(img, { useTArray: true, maxMemoryUsageInMB: 1024 }) : PNG.sync.read(img);
    const acc = new Float64Array(MAP * MAP * 4);
    for (let y = 0; y < H; y++) {
      const my = Math.min(MAP - 1, Math.floor((y / H) * MAP));
      for (let x = 0; x < W; x++) {
        const mx = Math.min(MAP - 1, Math.floor((x / W) * MAP)), i = (y * W + x) * 4, o = (my * MAP + mx) * 4;
        acc[o] += srgbToLin(data[i] / 255); acc[o + 1] += srgbToLin(data[i + 1] / 255); acc[o + 2] += srgbToLin(data[i + 2] / 255); acc[o + 3]++;
      }
    }
    m = new Float32Array(MAP * MAP * 3);
    for (let k = 0; k < MAP * MAP; k++) for (let c = 0; c < 3; c++) m[k * 3 + c] = acc[k * 4 + c] / Math.max(1, acc[k * 4 + 3]);
  } catch { m = null; } // not a PNG or JPEG: the material's colour alone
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

const app = (m, x, y, z) => [m[0] * x + m[4] * y + m[8] * z + m[12], m[1] * x + m[5] * y + m[9] * z + m[13], m[2] * x + m[6] * y + m[10] * z + m[14]];
const newPart = () => ({ P: [], C: [], I: [], key: new Map() });
function addVertex(p, q, col) {
  const k = `${Math.round(q[0] * 400)},${Math.round(q[1] * 400)},${Math.round(q[2] * 400)}`;
  let w = p.key.get(k);
  if (w === undefined) { w = p.P.length / 3; p.key.set(k, w); p.P.push(q[0], q[1], q[2]); p.C.push(0, 0, 0, 0); }
  p.C[w * 4] += col[0]; p.C[w * 4 + 1] += col[1]; p.C[w * 4 + 2] += col[2]; p.C[w * 4 + 3] += col[3] ?? 1;
  return w;
}

/**
 * Gather a document's meshes into parts. `partOf({ node, parent, material, centre })` names the
 * part a primitive belongs to (null drops it); `xf(name, [x, y, z])` moves a world-space point
 * into the output frame (default: as it is). Returns Map name -> part.
 */
export function gather(doc, partOf, xf = (_, q) => q) {
  const parts = new Map(), col = [1, 1, 1];
  for (const node of doc.getRoot().listNodes()) {
    const mesh = node.getMesh();
    if (!mesh) continue;
    const M = node.getWorldMatrix();
    for (const prim of mesh.listPrimitives()) {
      const mat = prim.getMaterial();
      const pos = prim.getAttribute('POSITION').getArray();
      const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
      for (let v = 0; v < pos.length; v += 3) { const q = app(M, pos[v], pos[v + 1], pos[v + 2]); for (let c = 0; c < 3; c++) { lo[c] = Math.min(lo[c], q[c]); hi[c] = Math.max(hi[c], q[c]); } }
      const name = partOf({ node: node.getName(), parent: node.getParentNode()?.getName() ?? '', material: mat?.getName() ?? '', centre: lo.map((l, c) => (l + hi[c]) / 2), lo, hi });
      if (!name) continue;
      let p = parts.get(name);
      if (!p) { p = newPart(); parts.set(name, p); }
      const uv = prim.getAttribute('TEXCOORD_0')?.getArray();
      const idx = prim.getIndices()?.getArray() ?? Uint32Array.from({ length: pos.length / 3 }, (_, i) => i);
      const tex = mat?.getBaseColorTexture();
      const fac = mat?.getBaseColorFactor() ?? [1, 1, 1, 1];
      const m = tex ? colourMap(tex) : null;
      const remap = new Uint32Array(pos.length / 3);
      for (let v = 0; v < pos.length / 3; v++) {
        const q = xf(name, app(M, pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]));
        if (m && uv) sample(m, uv[v * 2], uv[v * 2 + 1], col); else col.fill(1);
        remap[v] = addVertex(p, q, [col[0] * fac[0], col[1] * fac[1], col[2] * fac[2]]);
      }
      for (let t = 0; t + 2 < idx.length; t += 3) {
        const a = remap[idx[t]], b = remap[idx[t + 1]], c = remap[idx[t + 2]];
        if (a !== b && b !== c && a !== c) p.I.push(a, b, c);
      }
    }
  }
  return parts;
}

/** Move each triangle of part `from` to the part `fn(centroid)` names (null drops it). */
export function regroup(parts, from, fn) {
  const p = parts.get(from);
  if (!p) return;
  parts.delete(from);
  for (let t = 0; t < p.I.length; t += 3) {
    const vs = [p.I[t], p.I[t + 1], p.I[t + 2]];
    const c = [0, 1, 2].map((k) => vs.reduce((a, v) => a + p.P[v * 3 + k], 0) / 3);
    const name = fn(c);
    if (!name) continue;
    let q = parts.get(name);
    if (!q) { q = newPart(); parts.set(name, q); }
    const w = vs.map((v) => { const s = p.C[v * 4 + 3]; return addVertex(q, [p.P[v * 3], p.P[v * 3 + 1], p.P[v * 3 + 2]], [p.C[v * 4] / s, p.C[v * 4 + 1] / s, p.C[v * 4 + 2] / s, 1]); });
    if (w[0] !== w[1] && w[1] !== w[2] && w[0] !== w[2]) q.I.push(...w);
  }
}

/**
 * Split part `from` into its connected pieces and send each to the part `fn(box)` names (null
 * drops it); box = { lo, hi, n } of the piece.
 */
export function splitPieces(parts, from, fn) {
  const p = parts.get(from);
  if (!p) return;
  const n = p.P.length / 3, par = Int32Array.from({ length: n }, (_, i) => i);
  const find = (a) => { while (par[a] !== a) a = par[a] = par[par[a]]; return a; };
  for (let t = 0; t < p.I.length; t += 3) { const a = find(p.I[t]), b = find(p.I[t + 1]); par[b] = a; par[find(p.I[t + 2])] = a; }
  const box = new Map();
  for (let v = 0; v < n; v++) {
    const r = find(v); let b = box.get(r);
    if (!b) { b = { lo: [1e9, 1e9, 1e9], hi: [-1e9, -1e9, -1e9], n: 0 }; box.set(r, b); }
    b.n++; for (let k = 0; k < 3; k++) { b.lo[k] = Math.min(b.lo[k], p.P[v * 3 + k]); b.hi[k] = Math.max(b.hi[k], p.P[v * 3 + k]); }
  }
  const dest = new Map();
  for (const [r, b] of box) dest.set(r, fn(b));
  regroupBy(parts, from, (vs) => dest.get(find(vs[0])));
}
function regroupBy(parts, from, fn) {
  const p = parts.get(from);
  parts.delete(from);
  for (let t = 0; t < p.I.length; t += 3) {
    const vs = [p.I[t], p.I[t + 1], p.I[t + 2]];
    const name = fn(vs);
    if (!name) continue;
    let q = parts.get(name);
    if (!q) { q = newPart(); parts.set(name, q); }
    const w = vs.map((v) => { const s = p.C[v * 4 + 3]; return addVertex(q, [p.P[v * 3], p.P[v * 3 + 1], p.P[v * 3 + 2]], [p.C[v * 4] / s, p.C[v * 4 + 1] / s, p.C[v * 4 + 2] / s, 1]); });
    if (w[0] !== w[1] && w[1] !== w[2] && w[0] !== w[2]) q.I.push(...w);
  }
}

/** Bounds of a part: { lo, hi }. */
export function bounds(p) {
  const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  for (let v = 0; v < p.P.length; v += 3) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], p.P[v + k]); hi[k] = Math.max(hi[k], p.P[v + k]); }
  return { lo, hi };
}

/**
 * Simplify and write the parts. budget: name -> [absolute error (m), share of triangles kept at
 * most]; parts whose name matches `glassRe` get a tinted see-through material and no colours.
 */
export async function writeParts(parts, out, { budget = {}, glassRe = /glass/i, gain = 1.25, sceneName = 'model', extras = {} } = {}) {
  const outDoc = new Document();
  const buffer = outDoc.createBuffer();
  const scene = outDoc.createScene(sceneName);
  const paint = outDoc.createMaterial('paint').setBaseColorFactor([1, 1, 1, 1]).setRoughnessFactor(0.7).setMetallicFactor(0.1);
  const glass = outDoc.createMaterial('glass').setBaseColorFactor([0.16, 0.24, 0.32, 0.55]).setAlphaMode('BLEND').setRoughnessFactor(0.15);
  let total = 0;
  for (const [name, p] of [...parts.entries()].sort()) {
    if (!p.I.length) continue;
    const n = p.P.length / 3, P = new Float32Array(p.P), C = new Float32Array(n * 3), I = new Uint32Array(p.I);
    for (let v = 0; v < n; v++) for (let c = 0; c < 3; c++) C[v * 3 + c] = Math.min(1, (p.C[v * 4 + c] / p.C[v * 4 + 3]) * gain);
    const [err, keep] = budget[name] ?? [0.006, 0.25];
    const target = Math.min(I.length, Math.max(120, Math.floor((I.length / 3) * keep)) * 3);
    const [S] = MeshoptSimplifier.simplifyWithAttributes(I, P, 3, C, 3, [0.5, 0.5, 0.5], null, target, err, ['ErrorAbsolute']);
    const used = new Map(), P2 = [], C2 = [], I2 = new Uint32Array(S.length);
    for (let k = 0; k < S.length; k++) {
      let w = used.get(S[k]);
      if (w === undefined) { w = P2.length / 3; used.set(S[k], w); P2.push(P[S[k] * 3], P[S[k] * 3 + 1], P[S[k] * 3 + 2]); C2.push(C[S[k] * 3], C[S[k] * 3 + 1], C[S[k] * 3 + 2]); }
      I2[k] = w;
    }
    total += S.length / 3;
    console.log(name.padEnd(10), String(I.length / 3).padStart(7), '->', String(S.length / 3).padStart(6), 'tris');
    const isGlass = glassRe.test(name);
    const prim = outDoc.createPrimitive()
      .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(P2)).setBuffer(buffer))
      .setIndices(outDoc.createAccessor().setType('SCALAR').setArray(P2.length / 3 < 65536 ? new Uint16Array(I2) : I2).setBuffer(buffer))
      .setMaterial(isGlass ? glass : paint);
    if (!isGlass) prim.setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(C2)).setBuffer(buffer));
    scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
  }
  console.log('total', total, 'tris');
  outDoc.getRoot().getAsset().extras = extras;
  await new NodeIO().write(out, outDoc);
}

/**
 * A track belt's loop, from the centres of its shoes ([x, y, z] each): ordered round the loop as
 * seen from the side, running forwards (+z) along the bottom. Returns [[y, z], ...] (not closed).
 */
export function beltLoop(centres) {
  const n = centres.length;
  const my = centres.reduce((a, c) => a + c[1], 0) / n, mz = centres.reduce((a, c) => a + c[2], 0) / n;
  // Angle round the middle, so that the bottom run (below it) goes towards +z: anticlockwise in (z, y).
  const pts = centres.map((c) => [c[1], c[2]]).sort((a, b) => Math.atan2(a[0] - my, a[1] - mz) - Math.atan2(b[0] - my, b[1] - mz));
  // atan2(y, z) increasing runs bottom (y < my) from -z to +z: forwards along the bottom.
  return pts.map(([y, z]) => [+y.toFixed(4), +z.toFixed(4)]);
}
