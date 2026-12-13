/// <reference lib="webworker" />
import { WaterCore, S, NT, TS, NONE } from './waterCore';

/**
 * The free water on its own thread (see WaterSim.attachThread in water.ts). The game sends the
 * steps to take (its fixed 30 Hz clock), machines' drag and the bed where the ground changed; this
 * thread steps the water and sends back every tile it computed: depths and flows, and whether the
 * tile is awake, holds water and changed since it was drawn.
 */

const ctx = self as unknown as DedicatedWorkerGlobalScope;
let core: WaterCore;
const seen = new Uint8Array(NT * NT);
const touched: number[] = [];

ctx.onmessage = (e: MessageEvent) => {
  const m = e.data;
  if (m.t === 'init') {
    core = new WaterCore();
    core.bed.set(m.bed); core.depth.set(m.depth);
    core.fxp.set(m.fxp); core.fxn.set(m.fxn); core.fzp.set(m.fzp); core.fzn.set(m.fzn);
    core.river.set(m.river); core.outLevel.set(m.outLevel); core.rough.set(m.rough); core.awake.set(m.awake);
  } else if (m.t === 'bed') {
    // The ground changed: new bed heights in the rectangle, and the water there wakes up.
    const { a0, a1, b0, b1, bed } = m as { a0: number; a1: number; b0: number; b1: number; bed: Float32Array };
    let k = 0;
    for (let b = b0; b <= b1; b++) for (let a = a0; a <= a1; a++) {
      const i = b * S + a;
      core.bed[i] = bed[k++];
      if (core.river[i] > NONE) core.depth[i] = Math.max(0, core.river[i] - core.bed[i]);
    }
    for (let tb = Math.floor(b0 / TS); tb <= Math.floor(b1 / TS); tb++) for (let ta = Math.floor(a0 / TS); ta <= Math.floor(a1 / TS); ta++) core.wake(ta * TS, tb * TS);
  } else if (m.t === 'step') {
    const t0 = performance.now();
    for (let k = 0; k < m.pushes.length; k++) core.pushes.push(m.pushes[k]);
    for (let s = 0; s < m.k; s++) {
      core.step();
      for (const t of core.active) if (!seen[t]) { seen[t] = 1; touched.push(t); }
    }
    // Every tile computed: its cells' depth and four flows, and its flags.
    const n = touched.length, C = TS * TS;
    const data = new Float32Array(n * C * 5), flags = new Uint8Array(n * 3), tiles = Int32Array.from(touched);
    const { depth, fxp, fxn, fzp, fzn } = core;
    touched.forEach((t, q) => {
      seen[t] = 0;
      const a0 = (t % NT) * TS, b0 = ((t / NT) | 0) * TS;
      let w = q * C * 5;
      for (let b = b0; b < b0 + TS; b++) for (let a = a0; a < a0 + TS; a++) {
        const i = b * S + a;
        data[w++] = depth[i]; data[w++] = fxp[i]; data[w++] = fxn[i]; data[w++] = fzp[i]; data[w++] = fzn[i];
      }
      flags[q * 3] = core.awake[t]; flags[q * 3 + 1] = core.tileWater[t]; flags[q * 3 + 2] = core.drawDirty[t];
      core.drawDirty[t] = 0;
    });
    touched.length = 0;
    ctx.postMessage({ t: 'tiles', steps: core.steps, computed: core.computed, tiles, data, flags, ms: performance.now() - t0 }, [data.buffer, flags.buffer, tiles.buffer]);
  }
};
