// Runs in headless Chromium (bundled by make.sh, driven by run_grains_gpu_reference.mjs): the browser's
// own GPU grain solver (src/gpu/grainsGpu.ts, unchanged) fed the solver stream that
// make_grains_reference.ts writes with GRAINS_STREAM set: the same shapes, ground and step data the
// CPU solver got in that scene. Open loop: the steps do not depend on what the GPU returns.
//
// Each step is followed by idle(), so every step's own read-back is taken. Returned per step: the
// measures below; and at the KEEP steps every grain's position (w: age) and velocity in full.
import { GpuGrains } from '../../../src/gpu/grainsGpu';
import { N } from '../../../src/terrain';
import type { GpuParams, StepInput } from '../../../src/sim/grainLayout';

// Pairs (s, s + 1) let a solver start from the browser's state at s and be compared one step later.
export const KEEP = [1, 2, 3, 4, 6, 8, 12, 16, 17, 24, 32, 33, 48, 64, 65, 96, 128, 129, 192, 256, 257, 320, 321, 384, 385, 448, 449, 512, 513, 576, 577, 639];
export const MEASURES = 12;

declare global { interface Window { runGrainsGpu: (stream: Float32Array, heights: Float32Array) => Promise<Float32Array[]> } }

window.runGrainsGpu = async (F: Float32Array, H0: Float32Array) => {
  const adapter = await navigator.gpu.requestAdapter();
  if (!adapter) throw new Error('no WebGPU adapter');
  const device = await adapter.requestDevice({ requiredLimits: { maxStorageBufferBindingSize: adapter.limits.maxStorageBufferBindingSize, maxBufferSize: adapter.limits.maxBufferSize } });
  const V = N + 1, CELL = 0.25, HALF = (N * CELL) / 2;
  const H = H0.slice();
  let rect: number[] | null = null;
  const terrain = { height: (i: number) => H[i], takeGpuRect: () => { const r = rect; rect = null; return r; }, cellSize: CELL, half: HALF };
  let p = 0;
  const next = () => F[p++];
  if (next() !== 0x4753) throw new Error('bad stream');
  const steps = next();
  const cfg: GpuParams = {
    max: next(), R: next(), cellS: next(), gy: next(), muS: next(), muK: next(), muG: next(), omega: next(),
    vMax: next(), vFresh: next(), dvMax: next(), damp: next(), plate: next(), underFloor: next(), iters: next(),
  };
  const gpu = new GpuGrains(device, terrain as never, cfg);
  const heightAt = (x: number, z: number) => {
    const gx = Math.min(Math.max((x + HALF) / CELL, 0), N - 1e-3), gz = Math.min(Math.max((z + HALF) / CELL, 0), N - 1e-3);
    const ix = Math.floor(gx), iz = Math.floor(gz), fx = gx - ix, fz = gz - iz, i = iz * V + ix;
    return (H[i] * (1 - fx) + H[i + 1] * fx) * (1 - fz) + (H[i + V] * (1 - fx) + H[i + V + 1] * fx) * fz;
  };
  const out: Float32Array[] = [];
  for (let s = 0; s < steps; s++) {
    const ns = next();
    if (ns >= 0) { gpu.setShapes(F.slice(p, p + ns)); p += ns; }
    const x0 = next();
    if (x0 >= 0) {
      const z0 = next(), x1 = next(), z1 = next();
      for (let z = z0; z <= z1; z++) for (let x = x0; x <= x1; x++) H[z * V + x] = next();
      rect = [x0, z0, x1, z1];
    }
    const o: StepInput = { n: next(), h: next(), substeps: next(), nB: next(), nBed: next(), nOps: next(), bkOff: next(), bedOff: next(), bedHOff: next(), opsOff: next(), len: next(), data: F };
    o.data = F.slice(p, p + o.len); p += o.len;
    if (gpu.step(o) < 0) throw new Error(`step ${s}: busy`);
    await gpu.idle();
    const snap = gpu.takeSnapshot();
    if (!snap || snap.n !== o.n) throw new Error(`step ${s}: no read-back`);
    const n = snap.n, X = snap.x, Vv = snap.v;
    // Measures: mean x, y, z; rms and max speed; mean age; the 5th percentile and the highest y; mean
    // height above the ground; grains more than 1 cm into the ground; mean |v.y|; grains moving faster
    // than 1 m/s. Not the lowest y: for the last third of the run it is one grain's fate (whether a grain
    // stays caught 0.17 m below the others), which differs from run to run; the 5th percentile is the
    // ((n - 1) / 20)-th lowest grain (counted from 0), five or more grains in.
    const m = new Float64Array(MEASURES);
    m[7] = -Infinity;
    const ys = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      const x = X[i * 4], y = X[i * 4 + 1], z = X[i * 4 + 2];
      const vx = Vv[i * 4], vy = Vv[i * 4 + 1], vz = Vv[i * 4 + 2], sp = Math.hypot(vx, vy, vz);
      m[0] += x; m[1] += y; m[2] += z; m[3] += sp * sp; m[4] = Math.max(m[4], sp); m[5] += X[i * 4 + 3];
      ys[i] = y; m[7] = Math.max(m[7], y);
      const above = y - cfg.R - heightAt(x, z);
      m[8] += above; if (above < -0.01) m[9]++;
      m[10] += Math.abs(vy); if (sp > 1) m[11]++;
    }
    if (n) { for (const k of [0, 1, 2, 3, 5, 8, 10]) m[k] /= n; m[3] = Math.sqrt(m[3]); m[6] = ys.sort()[Math.floor((n - 1) / 20)]; } else { m[6] = m[7] = 0; }
    const rec = [n, ...m];
    if (KEEP.includes(s)) { for (let i = 0; i < n * 4; i++) rec.push(X[i]); for (let i = 0; i < n * 4; i++) rec.push(Vv[i]); }
    out.push(Float32Array.from(rec));
  }
  gpu.destroy();
  device.destroy();
  return out;
};
