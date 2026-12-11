// Prepares the motor grader model for the game.
//
//   node tools/prep-grader.mjs <source.glb> public/models/grader.glb
//
// Source: "Caterpillar 140H Motor Grader" by Stanz (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// The source is a 64 MB, 420k-triangle file with 1K PBR textures. For the game we:
//  - bake each texture into vertex colours (from a heavily blurred copy, so decals, model
//    numbers and logos disappear and the paint reads as the game's flat painted style),
//  - drop small details (bolts, rivets), the hoses that run to the moving tools, and simplify,
//  - regroup the triangles into the moving parts of the machine (frame, six wheels, front
//    steering knuckles, drawbar, circle, moldboard, lift cylinders and rods, front push blade
//    and its arms, ripper beam and its arms).
// Coordinates stay those of the source (x across, the front towards -z, Y up); the game's rig
// (src/graderModel.ts) scales and turns them.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-grader.mjs <source.glb> <out.glb>'); process.exit(1); }
await MeshoptSimplifier.ready;

const doc = await new NodeIO().read(src);
const root = doc.getRoot();
const meshes = root.listMeshes();
if (meshes.length !== 14) throw new Error(`unexpected source model (${meshes.length} meshes)`);

// ---- paint from textures -------------------------------------------------------------
const MAP = 48; // texels per side of the blurred colour map
const PAINT_GAIN = 1.45;
const srgbToLin = (c) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
const maps = new Map();
function colourMap(tex) {
  if (maps.has(tex)) return maps.get(tex);
  const png = PNG.sync.read(Buffer.from(tex.getImage()));
  const { width: W, height: H, data } = png;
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
function sample(m, u, v, out) {
  const fx = (((u % 1) + 1) % 1) * MAP - 0.5, fy = (((v % 1) + 1) % 1) * MAP - 0.5;
  const x0 = Math.floor(fx), y0 = Math.floor(fy), tx = fx - x0, ty = fy - y0;
  const w = (a) => ((a % MAP) + MAP) % MAP;
  for (let c = 0; c < 3; c++) {
    const at = (x, y) => m[(w(y) * MAP + w(x)) * 3 + c];
    out[c] = (at(x0, y0) * (1 - tx) + at(x0 + 1, y0) * tx) * (1 - ty) + (at(x0, y0 + 1) * (1 - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
  }
}

// ---- part classification (source units: 1 = 1/100 of the raw coordinates) ------------------
const U = 0.01;
const WHEEL = { x: 3.31, y: 1.8, z: [-15.93, -0.07, 4.27] };
const WHEEL_NAMES = [['wheelFL', 'wheelFR'], ['wheelML', 'wheelMR'], ['wheelRL', 'wheelRR']];
/** Which wheel (tyre, rim or hub) a part centred here belongs to, if any. Source +x is the machine's right. */
function wheelAt(xc, yc, zc, minX = 2.6) {
  if (Math.abs(xc) < minX) return null;
  for (let k = 0; k < 3; k++) if (Math.hypot(yc - WHEEL.y, zc - WHEEL.z[k]) < 1.3) return WHEEL_NAMES[k][xc < 0 ? 0 : 1];
  return null;
}
function classify(mi, c) {
  const [x0, y0, z0] = c.min.map((v) => v * U), [x1, y1, z1] = c.max.map((v) => v * U);
  const xc = (x0 + x1) / 2, yc = (y0 + y1) / 2, zc = (z0 + z1) / 2, ax = Math.abs(xc), xext = x1 - x0;
  if (Math.hypot(x1 - x0, y1 - y0, z1 - z0) < 0.06) return null; // bolts, rivets, tiny knobs
  const side = xc < 0 ? 'L' : 'R';
  switch (mi) {
    case 11: return wheelAt(xc, yc, zc, 2);
    case 12: return wheelAt(xc, yc, zc) ?? 'frame';
    case 9: return 'glass';
    case 2: // hoses: keep those on the frame; drop the ones running down to the moving tools
      return (y0 > 3.5 && z0 > -14) || (z0 > -5.5 && z1 < 7.2) ? 'frame' : null;
    case 3: // cylinder rods
      if (ax > 1.85 && ax < 3 && y1 > 5 && z0 > -9.7 && z1 < -8.7) return 'liftRod' + side;
      if (ax > 1.6 && ax < 2.4 && y1 < 3.2 && z0 > -9.2 && z1 < -8.6) return 'drawbar';
      if (y1 < 1.2 && z0 > -7.9 && z1 < -7.4 && xext > 3) return 'moldboard';
      if (z0 > -8.1 && z1 < -6 && ax < 0.3 && y1 < 2.3) return 'circle';
      if (z0 > -8.4 && z1 < -8 && y0 > 2.9 && y1 < 4.2) return 'drawbar';
      if (z1 < -17.3) return 'pushArms';
      if (z0 > 8.5) return 'ripperArms';
      return 'frame';
    case 1: // front push blade and rear ripper
      if (zc < -15) {
        if (z1 > -17.12) return 'frame';
        return zc < -18.85 ? 'pushBlade' : 'pushArms';
      }
      if (zc > 6) {
        if (z1 < 8.0) return 'frame';
        return z0 >= 9.2 ? 'ripperBeam' : 'ripperArms';
      }
      return 'frame';
    case 10: { // front axle, drawbar, circle, moldboard, lift cylinders
      if (Math.hypot(yc - WHEEL.y, zc - WHEEL.z[0]) < 1.2) {
        if (ax > 2.9) return wheelAt(xc, yc, zc) ?? 'frame';
        if (ax > 1.95) return 'knuckle' + side;
        return 'frame';
      }
      if (z1 < -5.8 && z0 > -15.4) {
        if (ax > 1.9 && y1 > 7) return 'liftCyl' + side;
        if (y0 >= 3.6) return 'frame';
        if ((xext > 4.5 || ax > 3.0) && y1 < 2.1) return 'moldboard';
        if (y1 <= 2.6 && z0 > -11.3) return 'circle';
        if (y0 >= 2.4 && y1 < 3.9) return 'drawbar';
      }
      return 'frame';
    }
    default: return 'frame';
  }
}

// ---- gather welded geometry per source mesh ------------------------------------------
const meshData = meshes.map((mesh) => {
  const P = [], C = [], I = [];
  const key = new Map();
  for (const prim of mesh.listPrimitives()) {
    const pos = prim.getAttribute('POSITION').getArray();
    const uv = prim.getAttribute('TEXCOORD_0')?.getArray();
    const idx = prim.getIndices().getArray();
    const mat = prim.getMaterial();
    const tex = mat?.getBaseColorTexture();
    const fac = mat?.getBaseColorFactor() ?? [1, 1, 1, 1];
    const m = tex ? colourMap(tex) : null;
    const remap = new Uint32Array(pos.length / 3);
    const col = [1, 1, 1];
    for (let v = 0; v < pos.length / 3; v++) {
      const k = `${Math.round(pos[v * 3] * 20)},${Math.round(pos[v * 3 + 1] * 20)},${Math.round(pos[v * 3 + 2] * 20)}`;
      let w = key.get(k);
      if (m && uv) sample(m, uv[v * 2], uv[v * 2 + 1], col); else col.fill(1);
      if (w === undefined) {
        w = P.length / 3; key.set(k, w);
        P.push(pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]); C.push(0, 0, 0, 0);
      }
      C[w * 4] += col[0] * fac[0]; C[w * 4 + 1] += col[1] * fac[1]; C[w * 4 + 2] += col[2] * fac[2]; C[w * 4 + 3]++;
      remap[v] = w;
    }
    for (let t = 0; t < idx.length; t++) I.push(remap[idx[t]]);
  }
  const n = P.length / 3, col = new Float32Array(n * 3);
  // The source paint is weathered and dusty: brighten it to the game's clean painted look.
  for (let v = 0; v < n; v++) for (let c = 0; c < 3; c++) col[v * 3 + c] = Math.min(1, (C[v * 4 + c] / C[v * 4 + 3]) * PAINT_GAIN);
  // connected components
  const par = new Int32Array(n).map((_, i) => i);
  const f = (x) => { while (par[x] !== x) { par[x] = par[par[x]]; x = par[x]; } return x; };
  for (let t = 0; t < I.length; t += 3) {
    const a = f(I[t]), b = f(I[t + 1]); if (a !== b) par[a] = b;
    const b2 = f(I[t + 1]), c2 = f(I[t + 2]); if (b2 !== c2) par[b2] = c2;
  }
  const comps = new Map();
  for (let t = 0; t < I.length; t += 3) {
    const r = f(I[t]);
    let c = comps.get(r);
    if (!c) { c = { tris: [], min: [1e9, 1e9, 1e9], max: [-1e9, -1e9, -1e9] }; comps.set(r, c); }
    c.tris.push(t);
    for (let k = 0; k < 3; k++) {
      const v = I[t + k];
      for (let a = 0; a < 3; a++) { c.min[a] = Math.min(c.min[a], P[v * 3 + a]); c.max[a] = Math.max(c.max[a], P[v * 3 + a]); }
    }
  }
  return { name: mesh.getName(), P: new Float32Array(P), col, I, comps: [...comps.values()] };
});

// ---- build parts ------------------------------------------------------------------------
const parts = new Map(); // name -> { P: [], C: [], I: [], map: Map(meshIndex:vertex -> part vertex) }
meshData.forEach((md, mi) => {
  for (const c of md.comps) {
    const name = classify(mi, c);
    if (!name) continue;
    let p = parts.get(name);
    if (!p) { p = { P: [], C: [], I: [], map: new Map() }; parts.set(name, p); }
    for (const t of c.tris) for (let k = 0; k < 3; k++) {
      const v = md.I[t + k], key = mi * 1e7 + v;
      let w = p.map.get(key);
      if (w === undefined) {
        w = p.P.length / 3; p.map.set(key, w);
        p.P.push(md.P[v * 3], md.P[v * 3 + 1], md.P[v * 3 + 2]);
        p.C.push(md.col[v * 3], md.col[v * 3 + 1], md.col[v * 3 + 2]);
      }
      p.I.push(w);
    }
  }
});

// How hard to simplify each part: absolute error (cm) and the share of triangles kept at most.
const BUDGET = { // raw units: 1 = 3.4 mm
  frame: [3.5, 0.12], glass: [3, 0.3], moldboard: [2, 0.3], circle: [2.5, 0.25], drawbar: [2.5, 0.25],
  pushBlade: [2, 0.3], pushArms: [2, 0.3], ripperBeam: [2, 0.25], ripperArms: [2, 0.3],
  liftCylL: [2, 0.25], liftCylR: [2, 0.25], liftRodL: [2, 0.5], liftRodR: [2, 0.5], knuckleL: [2, 0.25], knuckleR: [2, 0.25],
};

const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene('grader');
const paint = outDoc.createMaterial('paint').setBaseColorFactor([1, 1, 1, 1]).setRoughnessFactor(0.7).setMetallicFactor(0.1);
const glass = outDoc.createMaterial('glass').setBaseColorFactor([0.16, 0.24, 0.32, 0.55]).setAlphaMode('BLEND').setRoughnessFactor(0.15);
let total = 0;
for (const [name, p] of [...parts.entries()].sort()) {
  const P = new Float32Array(p.P), C = new Float32Array(p.C), I = new Uint32Array(p.I);
  const [err, keep] = BUDGET[name] ?? (name.startsWith('wheel') ? [3, 0.12] : [2.5, 0.25]);
  const target = Math.min(I.length, Math.max(120, Math.floor((I.length / 3) * keep)) * 3);
  const [S] = MeshoptSimplifier.simplifyWithAttributes(I, P, 3, C, 3, [2, 2, 2], null, target, err, ['ErrorAbsolute']);
  // compact
  const used = new Map(), P2 = [], C2 = [], I2 = new Uint32Array(S.length);
  for (let k = 0; k < S.length; k++) {
    let w = used.get(S[k]);
    if (w === undefined) { w = P2.length / 3; used.set(S[k], w); P2.push(P[S[k] * 3], P[S[k] * 3 + 1], P[S[k] * 3 + 2]); C2.push(C[S[k] * 3], C[S[k] * 3 + 1], C[S[k] * 3 + 2]); }
    I2[k] = w;
  }
  total += S.length / 3;
  console.log(name.padEnd(11), String(I.length / 3).padStart(7), '->', String(S.length / 3).padStart(6), 'tris');
  const prim = outDoc.createPrimitive()
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(P2)).setBuffer(buffer))
    .setIndices(outDoc.createAccessor().setType('SCALAR').setArray(P2.length / 3 < 65536 ? new Uint16Array(I2) : I2).setBuffer(buffer))
    .setMaterial(name === 'glass' ? glass : paint);
  if (name !== 'glass') prim.setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(C2)).setBuffer(buffer));
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
}
console.log('total', total, 'tris');
outDoc.getRoot().getAsset().extras = {
  title: 'Motor grader (from "Caterpillar 140H Motor Grader" by Stanz, CC BY 4.0)',
  source: 'https://sketchfab.com/3d-models/caterpillar-140h-motor-grader-9ae93444540648c981dc4bc500c691e5',
  license: 'CC-BY-4.0', changes: 'textures baked to blurred vertex colours (markings removed), simplified, regrouped into moving parts',
};
await new NodeIO().write(out, outDoc);
