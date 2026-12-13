import { N, CELL } from './grid';

/**
 * The free water's simulation proper (see water.ts for what it is and how it is drawn): the grid's
 * state and its fixed 30 Hz step. No imports beyond the grid, so it runs on a worker thread
 * (waterWorker.ts) as well as on the game's thread (WaterSim extends it).
 */

/** Water cell size (m) and cells per side. */
export const WC = CELL * 2;
export const S = N / 2;
export const TS = 16, NT = S / TS;
export const G = 9.81;
export const DT = 1 / 30;
export const AREA = WC * WC;
/** Flow gained per step per metre of head difference: dt·g·(pipe area)/(pipe length), pipe area = WC². */
const PIPE = DT * G * WC;
export const NONE = -1e9;
/** Depth below which a cell counts as dry (drawn, wetting the ground, sending splashes). */
export const MIN_DEPTH = 0.004;
/** Thin films soak into the ground / evaporate at this rate (m/s). */
const SOAK = 0.0004, FILM = 0.015;
/** Bed roughness (Manning's n, s/m^⅓): friction grows with the square of speed, as in real channels. */
export const MANNING = 0.035;
/** Speed the river runs at (m/s). */
export const RIVER_SPEED = 0.9;


export class WaterCore {
  readonly bed = new Float32Array(S * S);
  readonly depth = new Float32Array(S * S);
  /** Outflow per cell towards +x, -x, +z, -z (m³/s). */
  readonly fxp = new Float32Array(S * S);
  readonly fxn = new Float32Array(S * S);
  readonly fzp = new Float32Array(S * S);
  readonly fzn = new Float32Array(S * S);
  /** River (reservoir) level per cell, NONE elsewhere. */
  readonly river = new Float32Array(S * S).fill(NONE);
  /** Cells under the river's own surface mesh (not drawn by the free-water mesh). */
  readonly underRiver = new Uint8Array(S * S);
  /** River cells at the east edge, where the river leaves the map. */
  readonly outLevel = new Float32Array(S * S).fill(NONE);
  /** g·n² per cell (bed friction; see MANNING). */
  readonly rough = new Float32Array(S * S).fill(G * MANNING * MANNING);
  /** How recently each cell was wet (255 = wet now), for darkening the ground. */
  readonly wet = new Uint8Array(S * S);
  /** Tiles computed this step; how long each has been still; which hold wet ground; which changed since drawn. */
  awake = new Uint8Array(NT * NT);
  quiet = new Uint16Array(NT * NT);
  wetTile = new Uint8Array(NT * NT);
  readonly drawDirty = new Uint8Array(NT * NT);
  readonly tileWater = new Uint8Array(NT * NT);
  /** Tiles computed by the last step. */
  readonly active: number[] = [];
  wetDirty = true;
  /** Cells computed last step: for tests and the HUD. */
  computed = 0;
  /** Push queue from machines (cell, vx, vz, ease). */
  pushes: number[] = [];
  /** Steps taken so far. */
  steps = 0;

  wake(a: number, b: number) {
    const t = Math.floor(b / TS) * NT + Math.floor(a / TS);
    this.awake[t] = 1; this.quiet[t] = 0; this.drawDirty[t] = 1;
  }

  step() {
    // Tiles to compute: the awake ones and their neighbours (water they send must be received).
    const act = this.active;
    act.length = 0;
    const mark = this.quiet; // reuse: high bit marks "in the list" this step
    for (let t = 0; t < NT * NT; t++) {
      if (!this.awake[t]) continue;
      const ta = t % NT, tb = (t / NT) | 0;
      for (let k = 0; k < 5; k++) {
        const na = ta + (k === 1 ? 1 : k === 2 ? -1 : 0), nb = tb + (k === 3 ? 1 : k === 4 ? -1 : 0);
        if (na < 0 || nb < 0 || na >= NT || nb >= NT) continue;
        const n = nb * NT + na;
        if (mark[n] & 0x8000) continue;
        mark[n] |= 0x8000;
        act.push(n);
      }
    }
    for (const t of act) mark[t] &= 0x7fff;
    const { bed, depth, fxp, fxn, fzp, fzn, river } = this;
    // Machine drag: ease the net flow out of the cell towards 45% of the part's velocity.
    const P = this.pushes;
    for (let k = 0; k < P.length; k += 4) {
      const i = P[k], q = depth[i] * WC * 0.45, ease = P[k + 3];
      const nx = fxp[i] - fxn[i] + (q * P[k + 1] - (fxp[i] - fxn[i])) * ease;
      const nz = fzp[i] - fzn[i] + (q * P[k + 2] - (fzp[i] - fzn[i])) * ease;
      fxp[i] = Math.max(0, nx); fxn[i] = Math.max(0, -nx);
      fzp[i] = Math.max(0, nz); fzn[i] = Math.max(0, -nz);
    }
    P.length = 0;

    // 1. Pipe flows.
    for (const t of act) {
      const a0 = (t % NT) * TS, b0 = ((t / NT) | 0) * TS;
      for (let b = b0; b < b0 + TS; b++) {
        for (let a = a0; a < a0 + TS; a++) {
          const i = b * S + a;
          const d = depth[i];
          if (d <= 0 || a === 0 || b === 0 || a === S - 1 || b === S - 1) { fxp[i] = fxn[i] = fzp[i] = fzn[i] = 0; continue; }
          const h = bed[i] + d;
          // Friction: bed drag growing with the square of the speed (Manning), extra damping of slow
          // sloshing so ponds settle (none on a running current), and strong drag in thin films.
          const sp = (fxp[i] + fxn[i] + fzp[i] + fzn[i]) / (WC * Math.max(d, 0.02));
          const damp = 1 / (1 + DT * (0.004 + 0.06 * Math.max(0, 1 - sp * 5) + this.rough[i] * sp / Math.pow(Math.max(d, 0.02), 4 / 3) + 0.0015 / (d * d + 2e-4)));
          const rr0 = Math.max(0, fxp[i] * damp + PIPE * (h - bed[i + 1] - depth[i + 1]));
          const ll0 = Math.max(0, fxn[i] * damp + PIPE * (h - bed[i - 1] - depth[i - 1]));
          let u = Math.max(0, fzp[i] * damp + PIPE * (h - bed[i + S] - depth[i + S]));
          let w = Math.max(0, fzn[i] * damp + PIPE * (h - bed[i - S] - depth[i - S]));
          let rr = rr0, ll = ll0;
          const sum = rr + ll + u + w;
          if (sum > 0) {
            const k = Math.min(1, (d * AREA) / (sum * DT));
            rr *= k; ll *= k; u *= k; w *= k;
          }
          fxp[i] = rr; fxn[i] = ll; fzp[i] = u; fzn[i] = w;
        }
      }
    }
    // 2. Depths.
    let computed = 0;
    for (const t of act) {
      const a0 = (t % NT) * TS, b0 = ((t / NT) | 0) * TS;
      let change = 0, flow = 0, any = 0;
      for (let b = b0; b < b0 + TS; b++) {
        for (let a = a0; a < a0 + TS; a++) {
          const i = b * S + a;
          const d = depth[i];
          const out = fxp[i] + fxn[i] + fzp[i] + fzn[i];
          const inn = (a > 0 ? fxp[i - 1] : 0) + (a < S - 1 ? fxn[i + 1] : 0) + (b > 0 ? fzp[i - S] : 0) + (b < S - 1 ? fzn[i + S] : 0);
          if (d <= 0 && inn <= 0) continue;
          let nd = d + (DT * (inn - out)) / AREA;
          if (river[i] > NONE) nd = Math.max(0, river[i] - bed[i]);
          else if (this.outLevel[i] > NONE) nd = Math.min(nd, Math.max(0, this.outLevel[i] - bed[i]));
          else if (a === 0 || b === 0 || a === S - 1 || b === S - 1) nd = 0; // runs off the map
          else if (nd < FILM) nd = Math.max(0, nd - SOAK * DT);
          if (nd < 1e-6) nd = 0;
          const c = Math.abs(nd - d);
          if (c > change) change = c;
          flow += out;
          depth[i] = nd;
          if (nd > MIN_DEPTH) {
            any = 1;
            if (this.wet[i] !== 255) { this.wet[i] = 255; this.wetDirty = true; }
          }
        }
      }
      computed += TS * TS;
      if (any) { this.wetTile[t] = 1; this.tileWater[t] = 1; } else this.tileWater[t] = 0;
      // Awake while levels move faster than ~2 mm/s; ripples smaller than that die out asleep.
      if (change > 6e-5) {
        this.awake[t] = 1; this.quiet[t] = 0; this.drawDirty[t] = 1;
      } else if (this.awake[t] && ++this.quiet[t] > 45) {
        // Unchanging for 1.5 s: sleep. Still water lets go of what little flow is left; a steady
        // current (the river) keeps its flow, frozen until something nearby changes.
        this.awake[t] = 0;
        for (let b = b0; b < b0 + TS; b++) for (let a = a0; a < a0 + TS; a++) {
          const i = b * S + a;
          if (fxp[i] + fxn[i] + fzp[i] + fzn[i] < 2e-3 * WC * Math.max(depth[i], 0.01)) fxp[i] = fxn[i] = fzp[i] = fzn[i] = 0;
        }
        this.drawDirty[t] = 1;
      }
    }
    this.computed = computed;
    this.steps++;
  }

  /** Wet ground dries over about a minute. */
  dryOut() {
    for (let t = 0; t < NT * NT; t++) {
      if (!this.wetTile[t]) continue;
      const a0 = (t % NT) * TS, b0 = ((t / NT) | 0) * TS;
      let any = 0;
      for (let b = b0; b < b0 + TS; b++) for (let a = a0; a < a0 + TS; a++) {
        const i = b * S + a;
        const w = this.wet[i];
        if (!w || this.depth[i] > MIN_DEPTH) { any |= w; continue; }
        this.wet[i] = w > 4 ? w - 4 : 0;
        any = 1;
      }
      if (!any) this.wetTile[t] = 0;
      this.wetDirty = true;
    }
  }

}
