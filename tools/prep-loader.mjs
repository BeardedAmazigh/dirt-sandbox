// Prepares the wheel loader model for the game.
//
//   node tools/prep-loader.mjs <source.glb> public/models/loader.glb
//
// Source: "bulldozers" by wzah520 (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// The source is a 91 MB, 845k-triangle file with 2K PBR textures. For the game we:
//  - bake each texture into vertex colours (from a heavily blurred copy, so decals and logos
//    disappear and the paint reads as the game's flat painted style),
//  - drop small details (bolts, rivets) and simplify the rest,
//  - regroup the triangles into the moving parts of the machine (rear and front frame,
//    lift arm, bucket, bellcrank, tilt link, cylinders, four wheels).
// Coordinates stay those of the source (centimetres, Y up, the bucket towards -X); the game's
// rig (src/loaderModel.ts) scales and turns them.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-loader.mjs <source.glb> <out.glb>'); process.exit(1); }
await MeshoptSimplifier.ready;

const doc = await new NodeIO().read(src);
const root = doc.getRoot();
const meshes = root.listMeshes();
if (meshes.length !== 19) throw new Error(`unexpected source model (${meshes.length} meshes)`);

// ---- paint from textures -------------------------------------------------------------
const MAP = 48; // texels per side of the blurred colour map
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

// ---- part classification (source coordinates, cm) ------------------------------------
const HINGE_X = 34;
const LIFT_A = [-35, 168.5], LIFT_B = [-186, 135];
const distSeg = (x, y, a, b) => {
  const dx = b[0] - a[0], dy = b[1] - a[1];
  const t = Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy)));
  return Math.hypot(x - a[0] - t * dx, y - a[1] - t * dy);
};
const wheel = (xc, zc) => (xc < HINGE_X ? 'wheelF' : 'wheelR') + (zc > 0 ? 'L' : 'R');
let armCells = null; // 3 cm cells holding lift-arm geometry
function nearArm(c) {
  for (const k of c.cells) if (armCells.has(k)) return true;
  return false;
}
function classify(mi, c) {
  const [x0, y0, z0] = c.min, [x1, y1, z1] = c.max;
  const xc = (x0 + x1) / 2, yc = (y0 + y1) / 2, zc = (z0 + z1) / 2, az = Math.abs(zc);
  if (Math.hypot(x1 - x0, y1 - y0, z1 - z0) < 5) return null; // bolts, rivets, tiny knobs
  switch (mi) {
    case 13: return wheel(xc, zc); // tyres
    case 2: case 3: case 4: case 5: case 6: case 7: // rims, hubs, axles
      return az > 75 ? wheel(xc, zc) : xc < HINGE_X ? 'front' : 'rear';
    case 17: return 'arm';
    case 18: return 'bucket';
    case 16: return 'glass';
    case 15: return 'front';
    case 11: return xc < 20 ? 'front' : 'rear';
    case 8: case 9: // front hydraulics: linkage, cylinders, hoses, lamps
      if (x0 > -255 && x1 < -200 && y0 < 100 && y1 > 200 && az < 15) return 'bellcrank';
      if (x0 < -300 && y0 > 80 && y1 < 115 && az < 15) return 'link';
      if (y0 >= 200 && x0 >= -225 && x1 <= -55 && az < 30) return 'tiltCyl';
      if (az > 25 && az < 80 && xc > -180 && distSeg(xc, yc, LIFT_A, LIFT_B) < 14) return zc > 0 ? 'liftCylL' : 'liftCylR';
      if (nearArm(c)) return 'arm';
      return 'front';
    default: return 'rear'; // cab, interior, railings, rear body, cooling package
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
  for (let v = 0; v < n; v++) for (let c = 0; c < 3; c++) col[v * 3 + c] = C[v * 4 + c] / C[v * 4 + 3];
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
    if (!c) { c = { tris: [], min: [1e9, 1e9, 1e9], max: [-1e9, -1e9, -1e9], cells: new Set() }; comps.set(r, c); }
    c.tris.push(t);
    for (let k = 0; k < 3; k++) {
      const v = I[t + k];
      for (let a = 0; a < 3; a++) { c.min[a] = Math.min(c.min[a], P[v * 3 + a]); c.max[a] = Math.max(c.max[a], P[v * 3 + a]); }
      c.cells.add(`${Math.floor(P[v * 3] / 3)},${Math.floor(P[v * 3 + 1] / 3)},${Math.floor(P[v * 3 + 2] / 3)}`);
    }
  }
  return { name: mesh.getName(), P: new Float32Array(P), col, I, comps: [...comps.values()] };
});

armCells = new Set();
for (const c of meshData[17].comps) for (const k of c.cells) {
  const [x, y, z] = k.split(',').map(Number);
  for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let d = -1; d <= 1; d++) armCells.add(`${x + a},${y + b},${z + d}`);
}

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
const BUDGET = {
  rear: [1.2, 0.08], front: [1.2, 0.1], arm: [0.8, 0.3], bucket: [0.8, 0.25], glass: [1, 0.3],
  bellcrank: [0.6, 0.25], link: [0.6, 0.25], tiltCyl: [0.6, 0.2], liftCylL: [0.6, 0.2], liftCylR: [0.6, 0.2],
  wheelFL: [1.0, 0.1], wheelFR: [1.0, 0.1], wheelRL: [1.0, 0.1], wheelRR: [1.0, 0.1],
};

const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene('loader');
const paint = outDoc.createMaterial('paint').setBaseColorFactor([1, 1, 1, 1]).setRoughnessFactor(0.7).setMetallicFactor(0.1);
const glass = outDoc.createMaterial('glass').setBaseColorFactor([0.16, 0.24, 0.32, 0.55]).setAlphaMode('BLEND').setRoughnessFactor(0.15);
let total = 0;
for (const [name, p] of [...parts.entries()].sort()) {
  const P = new Float32Array(p.P), C = new Float32Array(p.C), I = new Uint32Array(p.I);
  const [err, keep] = BUDGET[name] ?? [1, 0.2];
  const target = Math.max(120, Math.floor((I.length / 3) * keep)) * 3;
  const [S] = MeshoptSimplifier.simplifyWithAttributes(I, P, 3, C, 3, [2, 2, 2], null, target, err, ['ErrorAbsolute']);
  // compact
  const used = new Map(), P2 = [], C2 = [], I2 = new Uint32Array(S.length);
  for (let k = 0; k < S.length; k++) {
    let w = used.get(S[k]);
    if (w === undefined) { w = P2.length / 3; used.set(S[k], w); P2.push(P[S[k] * 3], P[S[k] * 3 + 1], P[S[k] * 3 + 2]); C2.push(C[S[k] * 3], C[S[k] * 3 + 1], C[S[k] * 3 + 2]); }
    I2[k] = w;
  }
  total += S.length / 3;
  console.log(name.padEnd(10), String(I.length / 3).padStart(7), '->', String(S.length / 3).padStart(6), 'tris');
  const prim = outDoc.createPrimitive()
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(P2)).setBuffer(buffer))
    .setIndices(outDoc.createAccessor().setType('SCALAR').setArray(P2.length / 3 < 65536 ? new Uint16Array(I2) : I2).setBuffer(buffer))
    .setMaterial(name === 'glass' ? glass : paint);
  if (name !== 'glass') prim.setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(C2)).setBuffer(buffer));
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
}
console.log('total', total, 'tris');
outDoc.getRoot().getAsset().extras = {
  title: 'Wheel loader (from "bulldozers" by wzah520, CC BY 4.0)',
  source: 'https://sketchfab.com/3d-models/bulldozers-3ecef2b424674831bae97a48c03a5306',
  license: 'CC-BY-4.0', changes: 'textures baked to blurred vertex colours, simplified, regrouped into moving parts',
};
await new NodeIO().write(out, outDoc);
