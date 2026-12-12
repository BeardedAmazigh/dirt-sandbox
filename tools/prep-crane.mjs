// Prepares the truck crane model for the game.
//
//   node tools/prep-crane.mjs <source.glb> public/models/crane.glb
//
// Source: "Kraz 250 KS-4562" by Randonavt (Sketchfab), CC BY 4.0. See public/models/CREDITS.txt.
// The source is a 16 MB file of 126 named meshes with 1K textures. As for the dump truck
// (tools/prep-truck.mjs), we bake the textures into blurred vertex colours (no badges, plates or
// lettering), drop the small cab clutter and the ropes (the game draws its own, which follow the
// boom and hook), simplify, and regroup the meshes into the crane's moving parts: the chassis,
// the slewing house, the boom with its sheaves, the hook block, the four outrigger beams and the
// six wheels. Output is in the source's frame (x across with +x the left, +z forward, Y up, the
// ground at y = 0.585); the hook alone is upright about its own origin. The rig (src/craneModel.ts)
// scales it to the game's size and moves it into place.
import { NodeIO, Document } from '@gltf-transform/core';
import { MeshoptSimplifier } from 'meshoptimizer';
import { PNG } from 'pngjs';

const [src, out] = process.argv.slice(2);
if (!src || !out) { console.error('usage: node tools/prep-crane.mjs <source.glb> <out.glb>'); process.exit(1); }
await MeshoptSimplifier.ready;

const doc = await new NodeIO().read(src);
const root = doc.getRoot();
if (root.listMeshes().length !== 126) throw new Error(`unexpected source model (${root.listMeshes().length} meshes)`);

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
const DROP = /license_plate|flags|sticker|button|arrow|phone|navigator|radio|timer|starter_key|lamps_|pedal|parking_brake|gear_shifter|vent_cap|window_opener|controller|outrigger_control|^cables_[124]_/;
function partOf(nodeName, matName) {
  if (DROP.test(nodeName)) return null;
  if (/^crane_(door_window|windows)_/.test(nodeName)) return 'houseGlass';
  if (/^glass/.test(matName) || matName === 'Material.016') return 'glass';
  const w = /^(left|right)_(front|middle|rear)_(rim|tire)/.exec(nodeName);
  if (w) return 'wheel' + { front: 'F', middle: 'M', rear: 'R' }[w[2]] + (w[1] === 'left' ? 'L' : 'R');
  const o = /^(left|right)_(front|rear)_arm_extension/.exec(nodeName);
  if (o) return 'out' + (o[2] === 'front' ? 'F' : 'R') + (o[1] === 'left' ? 'L' : 'R');
  if (/^(crane_\d|crane_door_\d|hatch_|hacth_|crane windshield|block\.00[23]_)/.test(nodeName)) return 'house';
  if (/^(boom_|block_109|block\.004_|block\.001_|pin_|cables_3_)/.test(nodeName)) return 'boom';
  if (/^hook_/.test(nodeName)) return 'hook';
  if (/^slab_/.test(nodeName)) return 'pads';
  return 'chassis';
}
// The hook is stowed tied down at an angle; take it as it hangs (its own frame, upright).
for (const node of root.listNodes()) if (/^hook_/.test(node.getName())) node.setRotation([0, 0, 0, 1]);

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
    const name = partOf(parentName, mat?.getName() ?? '');
    if (!name) continue;
    let p = parts.get(name);
    if (!p) { p = { P: [], C: [], I: [], key: new Map() }; parts.set(name, p); }
    const pos = prim.getAttribute('POSITION').getArray();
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

// How hard to simplify each part: absolute error (m) and the share of triangles kept at most.
const BUDGET = { chassis: [0.008, 0.3], house: [0.008, 0.35], boom: [0.006, 0.4], hook: [0.004, 0.4], glass: [0.01, 0.5], houseGlass: [0.01, 0.5] };
const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene('crane');
const paint = outDoc.createMaterial('paint').setBaseColorFactor([1, 1, 1, 1]).setRoughnessFactor(0.7).setMetallicFactor(0.1);
const glass = outDoc.createMaterial('glass').setBaseColorFactor([0.16, 0.24, 0.32, 0.55]).setAlphaMode('BLEND').setRoughnessFactor(0.15);
let total = 0;
for (const [name, p] of [...parts.entries()].sort()) {
  const n = p.P.length / 3, P = new Float32Array(p.P), C = new Float32Array(n * 3), I = new Uint32Array(p.I);
  for (let v = 0; v < n; v++) for (let c = 0; c < 3; c++) C[v * 3 + c] = Math.min(1, (p.C[v * 4 + c] / p.C[v * 4 + 3]) * PAINT_GAIN);
  const [err, keep] = BUDGET[name] ?? (/^wheel/.test(name) ? [0.012, 0.2] : [0.006, 0.25]);
  const target = Math.min(I.length, Math.max(120, Math.floor((I.length / 3) * keep)) * 3);
  const [S] = MeshoptSimplifier.simplifyWithAttributes(I, P, 3, C, 3, [0.5, 0.5, 0.5], null, target, err, ['ErrorAbsolute']);
  const used = new Map(), P2 = [], C2 = [], I2 = new Uint32Array(S.length);
  for (let k = 0; k < S.length; k++) {
    let w = used.get(S[k]);
    if (w === undefined) { w = P2.length / 3; used.set(S[k], w); P2.push(P[S[k] * 3], P[S[k] * 3 + 1], P[S[k] * 3 + 2]); C2.push(C[S[k] * 3], C[S[k] * 3 + 1], C[S[k] * 3 + 2]); }
    I2[k] = w;
  }
  total += S.length / 3;
  const bb = [0, 1, 2].map((c) => { let lo = 1e9, hi = -1e9; for (let k = c; k < P2.length; k += 3) { lo = Math.min(lo, P2[k]); hi = Math.max(hi, P2[k]); } return lo.toFixed(3) + '..' + hi.toFixed(3); });
  console.log(name.padEnd(10), String(I.length / 3).padStart(7), '->', String(S.length / 3).padStart(6), 'tris', bb.join(' '));
  const prim = outDoc.createPrimitive()
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(P2)).setBuffer(buffer))
    .setIndices(outDoc.createAccessor().setType('SCALAR').setArray(P2.length / 3 < 65536 ? new Uint16Array(I2) : I2).setBuffer(buffer))
    .setMaterial(/glass/i.test(name) ? glass : paint);
  if (!/glass/i.test(name)) prim.setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(new Float32Array(C2)).setBuffer(buffer));
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
}
console.log('total', total, 'tris');
outDoc.getRoot().getAsset().extras = {
  title: 'Truck crane (from "Kraz 250 KS-4562" by Randonavt, CC BY 4.0)',
  source: 'https://sketchfab.com/3d-models/kraz-250-ks-4562-2d21be86e41c45d6ab999026bf573a15',
  license: 'CC-BY-4.0', changes: 'textures baked to blurred vertex colours (markings removed), number plates, stickers, cab clutter and ropes removed, simplified, regrouped into moving parts',
};
await new NodeIO().write(out, outDoc);
