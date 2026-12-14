import * as THREE from 'three';

/**
 * The fleet's paint. The loader and grader models came out of their texture bake as a worn,
 * slightly dirty ochre on dark grey metal, flat-faceted and matte. `repaint` gives any other
 * vertex-coloured machine model the same finish: its paint is moved onto that ochre (keeping
 * the model's own light and shade), its metal greys are brought down to the same dark tones,
 * and a soft grime and a dusting of soil towards the ground are baked into the colours.
 */

/** Average paint of the loader and grader, sRGB 0..1 as hue (deg), saturation, value. */
const PAINT_H = 35, PAINT_S = 0.63, PAINT_V = 0.64;
/** Soil brown that collects on the lower parts (sRGB). */
const DIRT = [0.37, 0.3, 0.22];

export function paintMaterial() {
  return new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.72, metalness: 0.08, flatShading: true });
}

export interface RepaintOptions {
  /** Which hues (deg, sRGB) count as the model's paint, and its saturation floor. */
  paintHue: [number, number];
  paintSat?: number;
  /** The model's own average paint value (HSV), so its lighter and darker panels keep their ratio. */
  paintV: number;
  /** Scale on the model's grey (unpainted) parts. */
  greyScale?: number;
  /** Height of the ground in the geometry's frame; soil collects up to `dirtHeight` above it. */
  groundY: number;
  dirtHeight?: number;
  /** Extra per-vertex colour factor (a material's base colour), linear. */
  tint?: THREE.Color;
  /**
   * The paint to move the model's paint onto (sRGB HSV), for a machine outside the fleet's
   * ochre (the cars). Defaults to the fleet's paint.
   */
  target?: { h: number; s: number; v: number };
  /** Factor on the unpainted parts (sRGB), e.g. to warm a white body into the scene's light. */
  greyTint?: [number, number, number];
}

/**
 * The fleet's look, applied to every machine: no unpainted part brighter than this (sRGB value)
 * so whites read as weathered paint in the same light as the ochre, nor more saturated than
 * GREY_SAT (lamps, decals and chrome keep a hint of colour without shouting).
 */
const GREY_MAX = 0.8, GREY_SAT = 0.45;

const toS = (c: number) => (c <= 0.0031308 ? c * 12.92 : 1.055 * Math.pow(c, 1 / 2.4) - 0.055);
const toL = (c: number) => (c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4));
const clamp01 = (x: number) => Math.min(1, Math.max(0, x));

/** Smooth 3D value noise in about -1..1. */
function hash(x: number, y: number, z: number) {
  let h = (x * 374761393 + y * 668265263 + z * 2147483647) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) & 0xffff) / 0x7fff - 1;
}
function noise3(x: number, y: number, z: number) {
  const xi = Math.floor(x), yi = Math.floor(y), zi = Math.floor(z);
  const s = (t: number) => t * t * (3 - 2 * t);
  const fx = s(x - xi), fy = s(y - yi), fz = s(z - zi);
  const l = (a: number, b: number, t: number) => a + (b - a) * t;
  const c = (dx: number, dy: number, dz: number) => hash(xi + dx, yi + dy, zi + dz);
  return l(l(l(c(0, 0, 0), c(1, 0, 0), fx), l(c(0, 1, 0), c(1, 1, 0), fx), fy),
           l(l(c(0, 0, 1), c(1, 0, 1), fx), l(c(0, 1, 1), c(1, 1, 1), fx), fy), fz);
}

function hsv2rgb(h: number, s: number, v: number, o: number[]) {
  const f = (n: number) => { const k = (n + h / 60) % 6; return v - v * s * Math.max(0, Math.min(k, 4 - k, 1)); };
  o[0] = f(5); o[1] = f(3); o[2] = f(1);
}

/** Repaint a geometry's vertex colours (linear, as three.js keeps them) in place. */
export function repaint(g: THREE.BufferGeometry, o: RepaintOptions) {
  const pos = g.attributes.position as THREE.BufferAttribute;
  let col = g.attributes.color as THREE.BufferAttribute | undefined;
  const n = pos.count;
  if (!col || col.itemSize !== 3) {
    const rgb = new Float32Array(n * 3);
    for (let i = 0; i < n; i++) for (let c = 0; c < 3; c++) rgb[i * 3 + c] = col ? col.getComponent(i, c) : 1;
    col = new THREE.BufferAttribute(rgb, 3);
    g.setAttribute('color', col);
  }
  const tint = o.tint ?? new THREE.Color(1, 1, 1);
  const [h0, h1] = o.paintHue, sMin = o.paintSat ?? 0.35, greyK = o.greyScale ?? 1, dirtH = o.dirtHeight ?? 1.0;
  const T = o.target ?? { h: PAINT_H, s: PAINT_S, v: PAINT_V }, gt = o.greyTint ?? [1, 1, 1];
  const rgb = [0, 0, 0];
  // Colour per face, from its average, so the facets read as flat painted panels like the baked models.
  for (let i = 0; i + 2 < n; i += 3) {
    let r = 0, gg = 0, b = 0, x = 0, y = 0, z = 0;
    for (let k = 0; k < 3; k++) {
      r += col.getX(i + k) * tint.r; gg += col.getY(i + k) * tint.g; b += col.getZ(i + k) * tint.b;
      x += pos.getX(i + k); y += pos.getY(i + k); z += pos.getZ(i + k);
    }
    r = toS(r / 3); gg = toS(gg / 3); b = toS(b / 3); x /= 3; y /= 3; z /= 3;
    const mx = Math.max(r, gg, b), mn = Math.min(r, gg, b), s = mx > 0 ? (mx - mn) / mx : 0;
    let h = 0;
    if (mx - mn > 1e-6) {
      if (mx === r) h = ((gg - b) / (mx - mn)) % 6; else if (mx === gg) h = (b - r) / (mx - mn) + 2; else h = (r - gg) / (mx - mn) + 4;
      h = (h * 60 + 360) % 360;
    }
    // Grime: broad patches of wear and a finer mottle, as the blurred texture bake left on the loader.
    const grime = 1 + 0.09 * noise3(x * 1.3, y * 1.3, z * 1.3) + 0.04 * noise3(x * 5 + 17, y * 5, z * 5);
    if (s >= sMin && h >= h0 && h <= h1) {
      const v = clamp01(T.v * Math.pow(mx / o.paintV, 0.8) * grime);
      const ps = clamp01(T.s + 0.06 * noise3(x * 2 + 5, y * 2, z * 2) - 0.1 * Math.max(0, v - T.v));
      hsv2rgb(T.h + 3 * noise3(x * 0.8, y * 0.8 + 9, z * 0.8), ps, v, rgb);
    } else {
      // Metal, rubber and glass: darker, with a little of the paint's warmth worked into it.
      const k = greyK * grime;
      rgb[0] = r * k; rgb[1] = gg * k; rgb[2] = b * k;
      const l = (rgb[0] + rgb[1] + rgb[2]) / 3;
      rgb[0] += (l * 1.08 - rgb[0]) * 0.15; rgb[1] += (l * 1.0 - rgb[1]) * 0.15; rgb[2] += (l * 0.86 - rgb[2]) * 0.15;
      for (let c = 0; c < 3; c++) rgb[c] *= gt[c];
      // The fleet's limits: no bright white, no loud colour.
      const gm = Math.max(rgb[0], rgb[1], rgb[2]), gn = Math.min(rgb[0], rgb[1], rgb[2]);
      if (gm > 0) {
        const gs = (gm - gn) / gm, sk = gs > GREY_SAT ? GREY_SAT / gs : 1, vk = gm > GREY_MAX ? GREY_MAX / gm : 1;
        for (let c = 0; c < 3; c++) rgb[c] = (gm - (gm - rgb[c]) * sk) * vk;
      }
    }
    // Soil thrown up onto the lower parts, patchy.
    const low = clamp01((o.groundY + dirtH - y) / dirtH);
    const dirt = clamp01(low * low * (0.55 + 0.35 * noise3(x * 2.2 + 3, y * 2.2, z * 2.2)));
    for (let c = 0; c < 3; c++) rgb[c] = clamp01(rgb[c] + (DIRT[c] * (0.8 + 0.2 * grime) - rgb[c]) * dirt);
    for (let k = 0; k < 3; k++) col.setXYZ(i + k, toL(rgb[0]), toL(rgb[1]), toL(rgb[2]));
  }
  col.needsUpdate = true;
}
