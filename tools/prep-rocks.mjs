// Builds public/models/rocks.glb from "Free Pack - Rocks Stylized" by PolyOne Studio
// (https://sketchfab.com/3d-models/free-pack-rocks-stylized-7c60b4d1b8ab4187965f30c5e0212fc0), CC BY 4.0.
//
//   node tools/prep-rocks.mjs <free_pack_-_rocks_stylized.glb> [public/models/rocks.glb]
//
// The source has eleven rocks sharing one hand-painted 4K texture (grey stone, light bevels on the
// edges, cracks). This script
//  - takes each rock in world space, centres it on its bounding box and scales it to the game's unit
//    rock size (geometric mean of the half-extents 0.92, like the old procedural rocks);
//  - samples the painted texture over each face and keeps only its brightness;
//  - recolours every face from the game's rock palette with that brightness (warm greys, lighter on
//    top), adds moss on some upward faces, and drops the texture, so the rocks shade flat and faceted
//    like the rest of the world.
// Output nodes: rock0..rock10 (POSITION + COLOR_0, non-indexed); asset.extras.source credits the author.

import { Document, NodeIO } from '@gltf-transform/core';
import { PNG } from 'pngjs';

const [src, out = 'public/models/rocks.glb'] = process.argv.slice(2);
if (!src) { console.error('usage: node tools/prep-rocks.mjs <rocks.glb> [out.glb]'); process.exit(1); }

const doc = await new NodeIO().read(src);
const img = doc.getRoot().listTextures()[0].getImage();
const png = PNG.sync.read(Buffer.from(img));
/** Texture brightness (0..1) at uv, averaged over a 3x3 texel patch. */
const lumAt = (u, v) => {
  const x0 = Math.round((((u % 1) + 1) % 1) * (png.width - 1)), y0 = Math.round((((v % 1) + 1) % 1) * (png.height - 1));
  let s = 0, n = 0;
  for (let dy = -2; dy <= 2; dy += 2) for (let dx = -2; dx <= 2; dx += 2) {
    const x = Math.min(png.width - 1, Math.max(0, x0 + dx)), y = Math.min(png.height - 1, Math.max(0, y0 + dy));
    const i = (y * png.width + x) * 4;
    s += (0.2126 * png.data[i] + 0.7152 * png.data[i + 1] + 0.0722 * png.data[i + 2]) / 255; n++;
  }
  return s / n;
};

// ---------------------------------------------------------------- collect the rocks

const rocks = [];
const visit = (node) => {
  const mesh = node.getMesh();
  if (mesh) {
    const W = node.getWorldMatrix();
    const tri = [], uv = [];
    for (const prim of mesh.listPrimitives()) {
      const P = prim.getAttribute('POSITION'), T = prim.getAttribute('TEXCOORD_0'), I = prim.getIndices();
      const ix = I ? I.getArray() : [...Array(P.getCount()).keys()];
      const t = [0, 0, 0], u = [0, 0];
      for (const i of ix) {
        P.getElement(i, t);
        for (let r = 0; r < 3; r++) tri.push(W[r] * t[0] + W[4 + r] * t[1] + W[8 + r] * t[2] + W[12 + r]);
        T.getElement(i, u); uv.push(u[0], u[1]);
      }
    }
    rocks.push({ name: node.getName(), tri, uv });
  }
  for (const c of node.listChildren()) visit(c);
};
for (const s of doc.getRoot().listScenes()) for (const n of s.listChildren()) visit(n);
rocks.sort((a, b) => a.name.localeCompare(b.name));

// ---------------------------------------------------------------- recolour and write

const lin = (hex) => [0, 2, 4].map((k) => { const c = parseInt(hex.slice(1 + k, 3 + k), 16) / 255; return c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4; });
const mix = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);
// The game's rock colours (scenery.ts): shadowed side, sunlit top, moss.
const DARK = lin('#8a857c'), LIGHT = lin('#dcd8ce'), MOSS = lin('#7f8f5a');
const hash = (a, b) => { const s = Math.sin(a * 127.1 + b * 311.7) * 43758.5453; return s - Math.floor(s); };

const outDoc = new Document();
const buffer = outDoc.createBuffer();
const scene = outDoc.createScene();
const material = outDoc.createMaterial('rock');
const BARY = [[1 / 3, 1 / 3], [0.6, 0.2], [0.2, 0.6], [0.2, 0.2], [0.45, 0.45], [0.1, 0.45], [0.45, 0.1]];

rocks.forEach((rock, ri) => {
  const { tri, uv } = rock;
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (let k = 0; k < tri.length; k += 3) for (let a = 0; a < 3; a++) { lo[a] = Math.min(lo[a], tri[k + a]); hi[a] = Math.max(hi[a], tri[k + a]); }
  const c = lo.map((v, a) => (v + hi[a]) / 2);
  const half = lo.map((v, a) => (hi[a] - v) / 2);
  const s = 0.92 / Math.cbrt(half[0] * half[1] * half[2]);
  const pos = new Float32Array(tri.length);
  for (let k = 0; k < tri.length; k += 3) for (let a = 0; a < 3; a++) pos[k + a] = (tri[k + a] - c[a]) * s;

  // Per face: painted brightness (median of a few samples), and its facing.
  const nf = tri.length / 9, shade = new Float32Array(nf), ny = new Float32Array(nf);
  for (let f = 0; f < nf; f++) {
    const p = (v, a) => pos[f * 9 + v * 3 + a], q = (v, a) => uv[f * 6 + v * 2 + a];
    const samples = BARY.map(([b1, b2]) => { const b0 = 1 - b1 - b2; return lumAt(b0 * q(0, 0) + b1 * q(1, 0) + b2 * q(2, 0), b0 * q(0, 1) + b1 * q(1, 1) + b2 * q(2, 1)); }).sort((x, y) => x - y);
    shade[f] = samples[samples.length >> 1];
    const e1 = [0, 1, 2].map((a) => p(1, a) - p(0, a)), e2 = [0, 1, 2].map((a) => p(2, a) - p(0, a));
    const n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
    ny[f] = n[1] / (Math.hypot(...n) || 1);
  }
  // Brightness → 0..1 over what this rock uses (5th to 95th percentile), so every rock spans the palette.
  const sorted = [...shade].sort((x, y) => x - y);
  const p5 = sorted[Math.floor(nf * 0.05)], p95 = sorted[Math.floor(nf * 0.95)];
  const col = new Float32Array(tri.length);
  for (let f = 0; f < nf; f++) {
    const t = Math.min(1, Math.max(0, (shade[f] - p5) / Math.max(p95 - p5, 1e-3)));
    let rgb = mix(DARK, LIGHT, Math.min(1, t * 0.75 + Math.max(0, ny[f]) * 0.2 + (hash(ri, f) - 0.5) * 0.06));
    if (ny[f] > 0.7 && hash(f, ri * 7 + 3) > 0.7) rgb = mix(rgb, MOSS, 0.5);
    for (let v = 0; v < 3; v++) col.set(rgb, f * 9 + v * 3);
  }
  const name = `rock${ri}`;
  const prim = outDoc.createPrimitive().setMaterial(material)
    .setAttribute('POSITION', outDoc.createAccessor().setType('VEC3').setArray(pos).setBuffer(buffer))
    .setAttribute('COLOR_0', outDoc.createAccessor().setType('VEC3').setArray(col).setBuffer(buffer));
  scene.addChild(outDoc.createNode(name).setMesh(outDoc.createMesh(name).addPrimitive(prim)));
  console.log(`${name} (${rock.name}): ${nf} tris, half-extents ${half.map((h) => (h * s).toFixed(2)).join(' ')}`);
});

outDoc.getRoot().getAsset().extras = {
  source: 'Free Pack - Rocks Stylized by PolyOne Studio (https://sketchfab.com/polyone), CC BY 4.0: https://sketchfab.com/3d-models/free-pack-rocks-stylized-7c60b4d1b8ab4187965f30c5e0212fc0',
};
await new NodeIO().write(out, outDoc);
console.log('wrote', out);
