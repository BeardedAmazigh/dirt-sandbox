// Reference data for the native GPU water: the browser's own WaterGpu (src/gpu/waterGpu.ts, WebGL2
// fragment shaders) run in headless Chromium on five scenes, with snapshots of its textures.
// Bundled for the browser and driven by run_water_reference.mjs (see make.sh).
//
// The scenes (fine cells, 0.25 m; each in its own walled 128 x 128 region of a 10 m high map) are
// built the same way by native/tests/water_scenes.hpp.
import * as THREE from 'three';
import { WaterGpu, FS } from '../../../src/gpu/waterGpu';

const V = FS + 1, CS = FS / 2, HALF = (FS * 0.25) / 2, NONE = -1e9;
const R = 128;  // region size, fine cells
export const SCENES = [
  { name: 'dambreak', x0: 200, z0: 200 },
  { name: 'lake', x0: 500, z0: 200 },
  { name: 'river', x0: 800, z0: 200 },
  { name: 'push', x0: 200, z0: 500 },
  { name: 'dig', x0: 500, z0: 500 },
];
const SNAPS = [1, 10, 60, 120, 240];
const DIG_TICK = 60;

// Vertex heights of the whole map (before the dig).
function vertexHeight(x: number, z: number, dug: boolean): number {
  for (const s of SCENES) {
    const u = x - s.x0, w = z - s.z0;
    if (u < 4 || w < 4 || u > R - 4 || w > R - 4) continue;
    switch (s.name) {
      case 'dambreak': case 'push': return 0;
      case 'lake': return 0.6 + 0.5 * Math.sin(u * 0.2) * Math.cos(w * 0.15);
      case 'river': return w >= 44 && w <= 84 ? 3 - 0.005 * u : 10;
      case 'dig':
        if (u >= 60 && u <= 68 && !(dug && w >= 50 && w <= 78)) return 3;
        return 0;
    }
  }
  return 10;
}

// The coarse (0.5 m) starting water, river and outflow, as the CPU water would hand them over.
function coarse() {
  const n = CS * CS, z = () => new Float32Array(n);
  const c = { bed: z(), depth: z(), river: z().fill(NONE), outLevel: z().fill(NONE), rough: z(), fxp: z(), fxn: z(), fzp: z(), fzn: z() };
  for (const s of SCENES) {
    for (let B = (s.z0 >> 1); B < (s.z0 + R) >> 1; B++) for (let A = (s.x0 >> 1); A < (s.x0 + R) >> 1; A++) {
      const j = B * CS + A, u = 2 * A - s.x0, w = 2 * B - s.z0;  // u, w: the coarse cell's first fine cell
      const inside = u >= 4 && w >= 4 && u + 1 < R - 4 && w + 1 < R - 4;
      if (!inside) continue;
      switch (s.name) {
        case 'dambreak': if (u + 1 < 64) { c.bed[j] = 0; c.depth[j] = 1; } break;
        case 'lake': c.bed[j] = 0; c.depth[j] = 2; break;
        case 'push': c.bed[j] = 0; c.depth[j] = 1; break;
        case 'dig': if (u + 1 < 60) { c.bed[j] = 0; c.depth[j] = 1.5; } break;
        case 'river':
          if (w >= 44 && w + 1 < 84) {
            const bed = 3 - 0.005 * (u + 1);  // the bed at the coarse cell's centre
            c.rough[j] = 0.0088;
            if (u < 8) c.river[j] = bed + 0.5;
            if (u + 1 >= 116) c.outLevel[j] = bed + 0.05;
          }
          break;
      }
    }
  }
  return c;
}

export async function run(): Promise<string> {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 4;
  const gl = new THREE.WebGLRenderer({ canvas, antialias: false });
  let dug = false;
  const terrain = { height: (i: number) => vertexHeight(i % V, Math.floor(i / V), dug) };
  const water = new WaterGpu(gl, terrain as never, coarse());
  const out: number[] = [];
  const w = water as unknown as { state: THREE.WebGLRenderTarget[]; flux: THREE.WebGLRenderTarget[]; summary: THREE.WebGLRenderTarget; cur: number };
  const fine = new Float32Array(R * R * 4), sum = new Float32Array((R / 2) * (R / 2) * 4);
  const snap = () => {
    for (const s of SCENES) {
      gl.readRenderTargetPixels(w.state[w.cur], s.x0, s.z0, R, R, fine);
      for (let k = 0; k < R * R; k++) out.push(fine[k * 4], fine[k * 4 + 1]);
      gl.readRenderTargetPixels(w.flux[w.cur], s.x0, s.z0, R, R, fine);
      for (let k = 0; k < R * R * 4; k++) out.push(fine[k]);
      gl.readRenderTargetPixels(w.summary, s.x0 / 2, s.z0 / 2, R / 2, R / 2, sum);
      for (let k = 0; k < sum.length; k++) out.push(sum[k]);
    }
  };
  const push = SCENES[3];
  for (let t = 1; t <= SNAPS[SNAPS.length - 1]; t++) {
    if (t === DIG_TICK + 1) {
      dug = true;
      const s = SCENES[4];
      water.onSurfaceChanged(s.x0 + 60, s.z0 + 50, s.x0 + 68, s.z0 + 78);
    }
    // Two "wheels" crossing the push lake at 2 m/s for the first 120 ticks.
    if (t <= 120) for (const dz of [-6, 6]) {
      const a = push.x0 + 20 + t * 0.6, b = push.z0 + 64 + dz;
      water.push((a + 0.5) * 0.25 - HALF, (b + 0.5) * 0.25 - HALF, 2, 0, 0.5);
    }
    water.tick();
    if (SNAPS.includes(t)) snap();
  }
  const f = new Float32Array(out);
  const bytes = new Uint8Array(f.buffer);
  let bin = '';
  for (let i = 0; i < bytes.length; i += 0x8000) bin += String.fromCharCode(...bytes.subarray(i, i + 0x8000));
  return btoa(bin);
}
(window as unknown as { makeWaterReference: typeof run }).makeWaterReference = run;
