import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain, N, CELL, HALF, wetUniform } from './terrain';
import { riverAt } from './mapgen';
import { waterShader } from './watershade';
import { WaterGpu, GpuWaterSurface } from './gpu/waterGpu';

/**
 * Free water: a shallow-water simulation on a 0.5 m grid over the whole map ("virtual pipes":
 * each cell exchanges water with its four neighbours through pipes whose flow is accelerated by
 * the difference in water surface height, and limited so no cell gives more than it holds).
 *
 * The river is a reservoir: its cells keep their design level, so a trench cut through the bank
 * fills from it, and water that runs back into it is taken up. Everywhere else water is conserved:
 * it runs downhill, fills pits to their brim and spills over, and soaks away only as thin films.
 * Only 16×16-cell tiles where something is changing are computed; still water goes to sleep.
 */

const V = N + 1;
/** Water cell size (m) and cells per side. */
export const WC = CELL * 2;
export const S = N / 2;
const TS = 16, NT = S / TS;
const G = 9.81;
const DT = 1 / 30;
const AREA = WC * WC;
/** Flow gained per step per metre of head difference: dt·g·(pipe area)/(pipe length), pipe area = WC². */
const PIPE = DT * G * WC;
const NONE = -1e9;
/** Depth below which a cell counts as dry (drawn, wetting the ground, sending splashes). */
export const MIN_DEPTH = 0.004;
/** Thin films soak into the ground / evaporate at this rate (m/s). */
const SOAK = 0.0004, FILM = 0.015;
/** Bed roughness (Manning's n, s/m^⅓): friction grows with the square of speed, as in real channels. */
const MANNING = 0.035;
/** Speed the river runs at (m/s). */
const RIVER_SPEED = 0.9;

export class WaterSim {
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
  private awake = new Uint8Array(NT * NT);
  private quiet = new Uint16Array(NT * NT);
  private wetTile = new Uint8Array(NT * NT);
  readonly drawDirty = new Uint8Array(NT * NT);
  readonly tileWater = new Uint8Array(NT * NT);
  private active: number[] = [];
  private acc = 0;
  private wetTimer = 0;
  private wetUpload = 0;
  wetDirty = true;
  readonly wetTex: THREE.DataTexture;
  /** Free (non-river) water volume (m³) and cells computed last step: for tests and the HUD. */
  volume = 0;
  computed = 0;
  /** Push queue from machines (cell, direction 0..3, flow). */
  private pushes: number[] = [];
  /** Steps taken so far. */
  steps = 0;
  /** The GPU simulation, when running there: these arrays are then its read-back summary at this grid. */
  gpu: WaterGpu | null = null;
  readonly gvx = new Float32Array(S * S);
  readonly gvz = new Float32Array(S * S);
  /** Water falling into or pouring out of each cell (GPU only; see WaterView's foam). */
  readonly gfall = new Float32Array(S * S);

  constructor(private terrain: Terrain) {
    for (let b = 0; b < S; b++) for (let a = 0; a < S; a++) this.bed[b * S + a] = this.bedOf(a, b);
    // The river is real water: its channel starts full at the design level, with the current already
    // running (a Manning estimate from the design slope), fed at the west edge of the map and
    // spilling off the east edge. Dam it and it backs up; cut its bank and it runs out.
    const lvl = new Float32Array(S * S).fill(NONE);
    for (let b = 0; b < S; b++) for (let a = 0; a < S; a++) {
      const i = b * S + a;
      const x = (a + 0.5) * WC - HALF, z = (b + 0.5) * WC - HALF;
      const r = riverAt(x, z), d = Math.abs(r.sd);
      if (d < r.halfW + 1.8) this.underRiver[i] = 1;
      if (d < r.halfW + 3.5 && r.level > this.bed[i] + 0.005) lvl[i] = r.level;
    }
    // Ground beside the channel lying below the river (hollows of the shore) fills with it.
    const queue: number[] = [];
    for (let i = 0; i < S * S; i++) if (lvl[i] > NONE) queue.push(i);
    for (let q = 0; q < queue.length; q++) {
      const i = queue[q], a = i % S, b = (i / S) | 0, lv = lvl[i];
      for (const j of [a > 0 ? i - 1 : -1, a < S - 1 ? i + 1 : -1, b > 0 ? i - S : -1, b < S - 1 ? i + S : -1]) {
        if (j < 0 || lvl[j] > NONE || this.bed[j] >= lv) continue;
        const x = (j % S + 0.5) * WC - HALF, z = (((j / S) | 0) + 0.5) * WC - HALF;
        if (Math.abs(riverAt(x, z).sd) > riverAt(x, z).halfW + 8) continue;
        lvl[j] = lv;
        queue.push(j);
      }
    }
    for (let i = 0; i < S * S; i++) {
      if (lvl[i] === NONE) continue;
      const a = i % S, b = (i / S) | 0, d = lvl[i] - this.bed[i];
      this.depth[i] = d;
      if (a <= 1) this.river[i] = lvl[i]; // inflow: held at the design level
      else if (a >= S - 2) this.outLevel[i] = lvl[i]; // outflow: spills away above the design level
      // Current along the falling design level.
      const x = (a + 0.5) * WC - HALF, z = (b + 0.5) * WC - HALF;
      const gx = (riverAt(x + 2, z).level - riverAt(x - 2, z).level) / 4, gz = (riverAt(x, z + 2).level - riverAt(x, z - 2).level) / 4;
      const sl = Math.hypot(gx, gz);
      // Rapids are rough and pools smooth: the bed's roughness is set so the river runs at about
      // RIVER_SPEED everywhere at its design depth, which keeps it at its design level.
      const n = Math.min(0.25, Math.max(0.012, Math.pow(Math.max(d, 0.3), 2 / 3) * Math.sqrt(sl) / RIVER_SPEED));
      this.rough[i] = G * n * n;
      if (d > 0.05) {
        // Along the channel (across the gradient of distance from the centre line), downstream = +x.
        const sx = riverAt(x + 1, z).sd - riverAt(x - 1, z).sd, sz = riverAt(x, z + 1).sd - riverAt(x, z - 1).sd;
        let tx = sz, tz = -sx;
        if (tx < 0) { tx = -tx; tz = -tz; }
        const tl = Math.hypot(tx, tz) || 1;
        const v = 0.55 * Math.min(1, d / 0.6);
        const vx = tx / tl * v, vz = tz / tl * v, q = d * WC;
        this.fxp[i] = Math.max(0, vx) * q; this.fxn[i] = Math.max(0, -vx) * q;
        this.fzp[i] = Math.max(0, vz) * q; this.fzn[i] = Math.max(0, -vz) * q;
      }
      this.wake(a, b);
    }
    this.wetTex = new THREE.DataTexture(this.wet, S, S, THREE.RedFormat, THREE.UnsignedByteType);
    this.wetTex.magFilter = THREE.LinearFilter;
    this.wetTex.minFilter = THREE.LinearFilter;
    this.wetTex.needsUpdate = true;
    wetUniform.value = this.wetTex;
  }

  /** Run on the GPU from now on (WebGL2 float render targets), starting from the water as it is. */
  attachGpu(gl: THREE.WebGLRenderer) {
    this.gpu = new WaterGpu(gl, this.terrain, this);
    wetUniform.value = this.gpu.wet.texture;
    // Tiles holding water at the start (the read-back takes a moment to cover the map).
    for (let i = 0; i < S * S; i++) if (this.depth[i] > MIN_DEPTH) this.tileWater[Math.floor(((i / S) | 0) / TS) * NT + Math.floor((i % S) / TS)] = 1;
  }

  /**
   * Run on the CPU from now on, starting from the GPU's last read-back (depths and currents at this
   * grid): the flows between cells are set from the currents, and all the water wakes up.
   */
  detachGpu() {
    const gpu = this.gpu;
    if (!gpu) return;
    for (const r of gpu.takeRows()) {
      const D = r.data;
      for (let k = 0; k < r.n * S; k++) { const i = r.b0 * S + k; this.depth[i] = D[k * 4]; this.gvx[i] = D[k * 4 + 1]; this.gvz[i] = D[k * 4 + 2]; }
    }
    gpu.dispose();
    this.gpu = null;
    for (let b = 0; b < S; b++) for (let a = 0; a < S; a++) {
      const i = b * S + a, d = this.depth[i];
      if (d <= MIN_DEPTH) { this.fxp[i] = this.fxn[i] = this.fzp[i] = this.fzn[i] = 0; continue; }
      const q = d * WC, vx = this.gvx[i], vz = this.gvz[i];
      this.fxp[i] = Math.max(0, vx) * q; this.fxn[i] = Math.max(0, -vx) * q;
      this.fzp[i] = Math.max(0, vz) * q; this.fzn[i] = Math.max(0, -vz) * q;
      this.wake(a, b);
    }
    this.drawDirty.fill(1);
    wetUniform.value = this.wetTex;
    this.wetDirty = true;
  }

  /** Bed height of a cell: the terrain under it, weighted towards its centre. */
  private bedOf(a: number, b: number) {
    const T = this.terrain, cx = 2 * a + 1, cz = 2 * b + 1;
    let s = 0;
    for (let dz = -1; dz <= 1; dz++) for (let dx = -1; dx <= 1; dx++) {
      const w = (dx ? 1 : 2) * (dz ? 1 : 2);
      const ix = Math.min(N, Math.max(0, cx + dx)), iz = Math.min(N, Math.max(0, cz + dz));
      s += w * T.height(iz * V + ix);
    }
    return s / 16;
  }

  private wake(a: number, b: number) {
    const t = Math.floor(b / TS) * NT + Math.floor(a / TS);
    this.awake[t] = 1; this.quiet[t] = 0; this.drawDirty[t] = 1;
  }

  /** Terrain changed in the vertex rect: new bed heights there, and the water there wakes up. */
  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    this.gpu?.onSurfaceChanged(x0, z0, x1, z1);
    const a0 = Math.max(0, Math.floor((x0 - 1) / 2)), a1 = Math.min(S - 1, Math.ceil(x1 / 2));
    const b0 = Math.max(0, Math.floor((z0 - 1) / 2)), b1 = Math.min(S - 1, Math.ceil(z1 / 2));
    for (let b = b0; b <= b1; b++) for (let a = a0; a <= a1; a++) {
      const i = b * S + a;
      this.bed[i] = this.bedOf(a, b);
      // Earth dumped into water lifts it (the water keeps its depth and spills away); the river refills.
      if (this.river[i] > NONE) this.depth[i] = Math.max(0, this.river[i] - this.bed[i]);
    }
    for (let tb = Math.floor(b0 / TS); tb <= Math.floor(b1 / TS); tb++) for (let ta = Math.floor(a0 / TS); ta <= Math.floor(a1 / TS); ta++) {
      const t = tb * NT + ta;
      this.awake[t] = 1; this.quiet[t] = 0; this.drawDirty[t] = 1;
    }
  }

  cellOf(x: number, z: number) {
    const a = Math.floor((x + HALF) / WC), b = Math.floor((z + HALF) / WC);
    return a < 0 || b < 0 || a >= S || b >= S ? -1 : b * S + a;
  }
  /** Water depth at (x, z) (m, 0 where dry). */
  depthAt(x: number, z: number) { const i = this.cellOf(x, z); return i < 0 ? 0 : this.depth[i]; }
  /** Water surface at (x, z), or -Infinity where dry. */
  surfaceAt(x: number, z: number) {
    const i = this.cellOf(x, z);
    return i < 0 || this.depth[i] < MIN_DEPTH ? -Infinity : this.bed[i] + this.depth[i];
  }
  /** Flow velocity at a cell (m/s). */
  velocity(i: number, out: { x: number; z: number }) {
    if (this.gpu) { out.x = this.gvx[i]; out.z = this.gvz[i]; return out; }
    const d = Math.max(this.depth[i], 0.02) * WC;
    const a = i % S, b = (i / S) | 0;
    const inL = a > 0 ? this.fxp[i - 1] - this.fxn[i] : 0, inR = a < S - 1 ? this.fxp[i] - this.fxn[i + 1] : 0;
    const inD = b > 0 ? this.fzp[i - S] - this.fzn[i] : 0, inU = b < S - 1 ? this.fzp[i] - this.fzn[i + S] : 0;
    out.x = (inL + inR) * 0.5 / d; out.z = (inD + inU) * 0.5 / d;
    return out;
  }

  /**
   * A machine part moving through the water drags it along: the flow through the cell is eased
   * towards a share of the part's own velocity (it can never make water outrun the machine), so a
   * machine leaves a gentle wake rather than shoving the pond aside.
   */
  push(x: number, z: number, vx: number, vz: number, strength: number) {
    const i = this.cellOf(x, z);
    if (i < 0 || this.depth[i] < 0.03 || this.river[i] > NONE) return;
    if (this.gpu) { this.gpu.push(x, z, vx, vz, strength); return; }
    this.pushes.push(i, vx, vz, strength);
    this.wake(i % S, (i / S) | 0);
  }

  /** Advance by dt (fixed 30 Hz steps, at most `maxSteps` per call). */
  update(dt: number, maxSteps = 2) {
    if (this.gpu) { this.updateGpu(dt, maxSteps); return; }
    this.acc = Math.min(this.acc + dt, DT * maxSteps);
    while (this.acc >= DT) { this.step(); this.acc -= DT; }
    this.wetTimer += dt;
    if (this.wetTimer > 0.5) { this.dryOut(); this.wetTimer = 0; }
    // The wet-ground texture (S² bytes) goes up at most four times a second.
    this.wetUpload -= dt;
    if (this.wetDirty && this.wetUpload <= 0) { this.wetTex.needsUpdate = true; this.wetDirty = false; this.wetUpload = 0.25; }
  }

  /** GPU: the 30 Hz ticks, then whatever summary rows have come back into this grid's arrays. */
  private updateGpu(dt: number, maxSteps: number) {
    const gpu = this.gpu!;
    this.acc = Math.min(this.acc + dt, DT * maxSteps);
    while (this.acc >= DT) { gpu.tick(); this.steps++; this.acc -= DT; }
    gpu.updateWet(dt);
    for (const r of gpu.takeRows()) {
      const D = r.data;
      for (let k = 0; k < r.n * S; k++) {
        const i = r.b0 * S + k;
        this.depth[i] = D[k * 4]; this.gvx[i] = D[k * 4 + 1]; this.gvz[i] = D[k * 4 + 2]; this.gfall[i] = D[k * 4 + 3];
      }
      // Which tiles in these rows hold water.
      for (let tb = Math.floor(r.b0 / TS); tb <= Math.floor((r.b0 + r.n - 1) / TS); tb++) for (let ta = 0; ta < NT; ta++) {
        let any = 0;
        for (let b = tb * TS; b < tb * TS + TS && !any; b++) for (let a = ta * TS; a < ta * TS + TS; a++) if (this.depth[b * S + a] > MIN_DEPTH) { any = 1; break; }
        this.tileWater[tb * NT + ta] = any;
      }
    }
  }

  private step() {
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
  private dryOut() {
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

  /** Free water volume (m³): for tests. */
  freeVolume() {
    let v = 0;
    for (let i = 0; i < S * S; i++) if (this.river[i] === NONE) v += this.depth[i];
    return v * AREA;
  }
  isAwake(t: number) { return this.gpu ? this.tileWater[t] === 1 : this.awake[t] === 1; }
  get tilesPerSide() { return NT; }
  get tileSize() { return TS; }
}

// ---------------------------------------------------------------- drawing

const VS = TS + 1;
let tileIndex: THREE.BufferAttribute | null = null;
function sharedIndex() {
  if (tileIndex) return tileIndex;
  const idx: number[] = [];
  for (let z = 0; z < TS; z++) for (let x = 0; x < TS; x++) {
    const a = z * VS + x, b = a + 1, c = a + VS, d = c + 1;
    idx.push(a, c, b, b, c, d);
  }
  tileIndex = new THREE.BufferAttribute(new Uint16Array(idx), 1);
  return tileIndex;
}

/** Splash droplets and ripple rings: faceted, white, in the game's flat style. */
export class Splashes {
  private drops: THREE.InstancedMesh;
  private rings: THREE.InstancedMesh;
  private p = new Float32Array(MAXD * 3); private v = new Float32Array(MAXD * 3);
  private life = new Float32Array(MAXD); private max = new Float32Array(MAXD); private size = new Float32Array(MAXD);
  private nd = 0;
  private rp = new Float32Array(MAXR * 3); private rl = new Float32Array(MAXR); private rs = new Float32Array(MAXR); private rb = new Float32Array(MAXR);
  private nr = 0;
  private foam: THREE.InstancedMesh;
  private fp = new Float32Array(MAXF * 3); private fl = new Float32Array(MAXF); private fs = new Float32Array(MAXF); private fa = new Float32Array(MAXF);
  private nf = 0;
  private m = new THREE.Matrix4(); private q = new THREE.Quaternion(); private sc = new THREE.Vector3(); private pos = new THREE.Vector3();
  private col = new THREE.Color();
  constructor(scene: THREE.Scene, private ground: (x: number, z: number) => number) {
    this.drops = new THREE.InstancedMesh(new THREE.OctahedronGeometry(1, 0),
      new THREE.MeshStandardMaterial({ color: '#eef8fb', roughness: 0.3, flatShading: true }), MAXD);
    this.drops.count = 0; this.drops.frustumCulled = false;
    scene.add(this.drops);
    const ring = new THREE.RingGeometry(0.88, 1, 20, 1);
    ring.rotateX(-Math.PI / 2);
    this.rings = new THREE.InstancedMesh(ring, new THREE.MeshBasicMaterial({
      color: '#ffffff', transparent: true, blending: THREE.AdditiveBlending, depthWrite: false,
    }), MAXR);
    this.rings.count = 0; this.rings.frustumCulled = false; this.rings.renderOrder = 2;
    this.rings.setColorAt(0, this.col.setRGB(1, 1, 1));
    scene.add(this.rings);
    // Foam: flat faceted patches lying on the water, churned up where something ploughs through it.
    const hex = new THREE.CircleGeometry(1, 6);
    hex.rotateX(-Math.PI / 2);
    this.foam = new THREE.InstancedMesh(hex, new THREE.MeshBasicMaterial({
      color: '#ffffff', transparent: true, blending: THREE.AdditiveBlending, depthWrite: false,
    }), MAXF);
    this.foam.count = 0; this.foam.frustumCulled = false; this.foam.renderOrder = 2;
    this.foam.setColorAt(0, this.col.setRGB(1, 1, 1));
    scene.add(this.foam);
  }
  /** A patch of foam on the water at (x, y, z). */
  churn(x: number, y: number, z: number, size: number) {
    const i = this.nf < MAXF ? this.nf++ : Math.floor(Math.random() * MAXF);
    this.fp[i * 3] = x + (Math.random() - 0.5) * 0.3; this.fp[i * 3 + 1] = y + 0.03; this.fp[i * 3 + 2] = z + (Math.random() - 0.5) * 0.3;
    this.fl[i] = 1; this.fs[i] = size * (0.7 + Math.random() * 0.6); this.fa[i] = Math.random() * Math.PI;
  }
  /** n droplets from (x, y, z) with base velocity (vx, vy, vz) and random spread. */
  emit(x: number, y: number, z: number, vx: number, vy: number, vz: number, n: number, spread: number, size = 0.05) {
    for (let k = 0; k < n; k++) {
      const i = this.nd < MAXD ? this.nd++ : Math.floor(Math.random() * MAXD);
      this.p[i * 3] = x + (Math.random() - 0.5) * 0.2; this.p[i * 3 + 1] = y; this.p[i * 3 + 2] = z + (Math.random() - 0.5) * 0.2;
      this.v[i * 3] = vx + (Math.random() - 0.5) * 2 * spread;
      this.v[i * 3 + 1] = vy + Math.random() * spread;
      this.v[i * 3 + 2] = vz + (Math.random() - 0.5) * 2 * spread;
      this.max[i] = this.life[i] = 0.5 + Math.random() * 0.6;
      this.size[i] = size * (0.6 + Math.random() * 0.8);
    }
  }
  ring(x: number, y: number, z: number, size: number, bright = 1) {
    const i = this.nr < MAXR ? this.nr++ : Math.floor(Math.random() * MAXR);
    this.rp[i * 3] = x; this.rp[i * 3 + 1] = y + 0.02; this.rp[i * 3 + 2] = z;
    this.rl[i] = 1; this.rs[i] = size; this.rb[i] = bright;
  }
  update(dt: number, surface: (x: number, z: number) => number) {
    let n = 0;
    for (let i = 0; i < this.nd; i++) {
      this.life[i] -= dt;
      const j = i * 3;
      this.v[j + 1] -= 9.81 * dt;
      this.p[j] += this.v[j] * dt; this.p[j + 1] += this.v[j + 1] * dt; this.p[j + 2] += this.v[j + 2] * dt;
      const x = this.p[j], y = this.p[j + 1], z = this.p[j + 2];
      const ws = surface(x, z);
      if (this.v[j + 1] < 0 && y < Math.max(ws, this.ground(x, z))) {
        if (ws > -Infinity && this.size[i] > 0.07 && Math.random() < 0.04) this.ring(x, ws, z, 0.2 + this.size[i] * 2);
        this.life[i] = 0;
      }
      if (this.life[i] <= 0) continue;
      // Keep live droplets packed at the front.
      if (n !== i) {
        this.p[n * 3] = x; this.p[n * 3 + 1] = y; this.p[n * 3 + 2] = z;
        this.v[n * 3] = this.v[j]; this.v[n * 3 + 1] = this.v[j + 1]; this.v[n * 3 + 2] = this.v[j + 2];
        this.life[n] = this.life[i]; this.max[n] = this.max[i]; this.size[n] = this.size[i];
      }
      const s = this.size[n] * Math.sqrt(this.life[n] / this.max[n]);
      this.m.compose(this.pos.set(x, y, z), this.q, this.sc.set(s, s * 1.4, s));
      this.drops.setMatrixAt(n, this.m);
      n++;
    }
    this.nd = n;
    this.drops.count = n;
    this.drops.instanceMatrix.needsUpdate = true;
    let r = 0;
    for (let i = 0; i < this.nr; i++) {
      this.rl[i] -= dt * 1.1;
      if (this.rl[i] <= 0) continue;
      if (r !== i) { this.rp[r * 3] = this.rp[i * 3]; this.rp[r * 3 + 1] = this.rp[i * 3 + 1]; this.rp[r * 3 + 2] = this.rp[i * 3 + 2]; this.rl[r] = this.rl[i]; this.rs[r] = this.rs[i]; this.rb[r] = this.rb[i]; }
      const k = 1 - this.rl[r], s = this.rs[r] * (0.3 + k * 0.9);
      this.m.compose(this.pos.set(this.rp[r * 3], this.rp[r * 3 + 1], this.rp[r * 3 + 2]), this.q, this.sc.set(s, 1, s));
      this.rings.setMatrixAt(r, this.m);
      this.rings.setColorAt(r, this.col.setScalar(this.rl[r] * 0.7 * this.rb[r]));
      r++;
    }
    let f = 0;
    for (let i = 0; i < this.nf; i++) {
      this.fl[i] -= dt * 0.6;
      if (this.fl[i] <= 0) continue;
      if (f !== i) { this.fp[f * 3] = this.fp[i * 3]; this.fp[f * 3 + 1] = this.fp[i * 3 + 1]; this.fp[f * 3 + 2] = this.fp[i * 3 + 2]; this.fl[f] = this.fl[i]; this.fs[f] = this.fs[i]; this.fa[f] = this.fa[i]; }
      const k = this.fl[f], s = this.fs[f] * (1.3 - k * 0.5);
      this.q.setFromAxisAngle(UP, this.fa[f]);
      this.m.compose(this.pos.set(this.fp[f * 3], this.fp[f * 3 + 1], this.fp[f * 3 + 2]), this.q, this.sc.set(s, 1, s));
      this.foam.setMatrixAt(f, this.m);
      this.foam.setColorAt(f, this.col.setScalar(Math.min(1, k * 1.6) * 0.38));
      f++;
    }
    this.q.identity();
    this.nf = f;
    this.foam.count = f;
    this.foam.instanceMatrix.needsUpdate = true;
    if (this.foam.instanceColor) this.foam.instanceColor.needsUpdate = true;
    this.nr = r;
    this.rings.count = r;
    this.rings.instanceMatrix.needsUpdate = true;
    if (this.rings.instanceColor) this.rings.instanceColor.needsUpdate = true;
  }
  get count() { return this.nd; }
}
const MAXD = 900, MAXR = 60, MAXF = 400;
const UP = new THREE.Vector3(0, 1, 0);

/**
 * Flow lines: crisp white slashes lying on the water and carried by the simulated current, the
 * game's way of showing running water. Fast water gets long, dense slashes; slow water a few short
 * ones; still water only sparse little ticks drifting with the breeze. They live in a window round the
 * camera, so their cost does not grow with the amount of water on the map.
 */
export class Dashes {
  private mesh: THREE.InstancedMesh;
  private x = new Float32Array(MAXK); private z = new Float32Array(MAXK);
  private life = new Float32Array(MAXK); private max = new Float32Array(MAXK);
  private w = new Float32Array(MAXK); private len = new Float32Array(MAXK);
  private n = 0;
  private m = new THREE.Matrix4(); private q = new THREE.Quaternion(); private sc = new THREE.Vector3(); private pos = new THREE.Vector3();
  private col = new THREE.Color();
  /** Flow and surface at the last sampled point. */
  private fv = { x: 0, z: 0, y: 0, d: 0 }; private vs = { x: 0, z: 0 };
  constructor(scene: THREE.Scene, private sim: WaterSim) {
    // A slash: a long thin lens, pointed at both ends.
    const pts: number[] = [], idx: number[] = [], K = 8;
    for (let k = 0; k <= K; k++) {
      const u = k / K, hw = 0.5 * Math.pow(Math.sin(Math.PI * u), 0.7);
      pts.push(u - 0.5, 0, -hw, u - 0.5, 0, hw);
      if (k) { const a = (k - 1) * 2; idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2); }
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    g.setIndex(idx);
    this.mesh = new THREE.InstancedMesh(g, new THREE.MeshBasicMaterial({
      color: '#ffffff', transparent: true, blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.DoubleSide, fog: true,
    }), MAXK);
    this.mesh.count = 0; this.mesh.frustumCulled = false; this.mesh.renderOrder = 2;
    this.mesh.setColorAt(0, this.col.setRGB(1, 1, 1));
    scene.add(this.mesh);
  }

  /** A slash at (x, z) (`big` for churned water below a fall or behind a machine). */
  add(x: number, z: number, big = false) {
    const i = this.n < MAXK ? this.n++ : Math.floor(Math.random() * MAXK);
    this.x[i] = x + (Math.random() - 0.5) * WC; this.z[i] = z + (Math.random() - 0.5) * WC;
    this.max[i] = this.life[i] = big ? 0.6 + Math.random() * 0.6 : 1.1 + Math.random() * 1.4;
    this.w[i] = (big ? 0.15 : 0.1) * (0.7 + Math.random() * 0.6);
    this.len[i] = 0.7 + Math.random() * 0.6;
  }

  /** Flow (capped at 3 m/s) and water surface at (x, z), blended between the four nearest cells. */
  private sample(x: number, z: number) {
    const sim = this.sim, f = this.fv;
    const fx = (x + HALF) / WC - 0.5, fz = (z + HALF) / WC - 0.5;
    const a = Math.floor(fx), b = Math.floor(fz), tx = fx - a, tz = fz - b;
    f.x = 0; f.z = 0; f.y = 0; f.d = 0;
    if (a < 1 || b < 1 || a >= S - 2 || b >= S - 2) return f;
    let wy = 0;
    for (let k = 0; k < 4; k++) {
      const i = (b + (k >> 1)) * S + a + (k & 1);
      const w = (k & 1 ? tx : 1 - tx) * (k >> 1 ? tz : 1 - tz);
      const d = sim.depth[i];
      f.d += d * w;
      if (d <= MIN_DEPTH) continue;
      sim.velocity(i, this.vs);
      let vx = this.vs.x, vz = this.vs.z;
      const sp = Math.hypot(vx, vz);
      if (sp > 3) { vx *= 3 / sp; vz *= 3 / sp; }
      f.x += vx * w; f.z += vz * w; f.y += (sim.bed[i] + d) * w; wy += w;
    }
    if (wy > 0) { f.x /= wy; f.z /= wy; f.y /= wy; }
    return f;
  }

  update(dt: number, focus: THREE.Vector3) {
    const sim = this.sim, NTs = sim.tilesPerSide, tsz = sim.tileSize * WC;
    // New slashes on water tiles round the camera, more where the water runs fast.
    const R = 70, tc = (v: number) => Math.floor((v + HALF) / tsz);
    const ta0 = Math.max(0, tc(focus.x - R)), ta1 = Math.min(NTs - 1, tc(focus.x + R));
    const tb0 = Math.max(0, tc(focus.z - R)), tb1 = Math.min(NTs - 1, tc(focus.z + R));
    for (let tb = tb0; tb <= tb1; tb++) for (let ta = ta0; ta <= ta1; ta++) {
      if (!sim.tileWater[tb * NTs + ta]) continue;
      for (let tries = Math.floor(SPAWN * dt + Math.random()); tries > 0; tries--) {
        const x = (ta + Math.random()) * tsz - HALF, z = (tb + Math.random()) * tsz - HALF;
        if (sim.depthAt(x, z) < 0.04) continue;
        const f = this.sample(x, z);
        if (f.d < 0.04) continue;
        const sp = Math.hypot(f.x, f.z);
        if (Math.random() < (sp > 0.08 ? Math.min(1, 0.2 + sp * 0.55) : 0.08)) this.add(x, z);
      }
    }
    let n = 0;
    for (let i = 0; i < this.n; i++) {
      let x = this.x[i], z = this.z[i];
      const f = this.sample(x, z);
      const life = this.life[i] - dt;
      if (life <= 0 || f.d < 0.012 || f.y === 0) continue;
      let vx = f.x, vz = f.z, sp = Math.hypot(vx, vz);
      // On still water they drift with the breeze.
      if (sp < 0.08) { vx = WIND_X; vz = WIND_Z; sp = Math.hypot(vx, vz); }
      x += vx * dt; z += vz * dt;
      const dx = x - focus.x, dz = z - focus.z, dist = Math.hypot(dx, dz);
      if (dist > R + 10) continue;
      if (n !== i) { this.max[n] = this.max[i]; this.w[n] = this.w[i]; this.len[n] = this.len[i]; }
      this.x[n] = x; this.z[n] = z; this.life[n] = life;
      const k = life / this.max[n];
      const fade = Math.min(1, (1 - k) * 6) * Math.min(1, k * 3) * Math.min(1, (R + 10 - dist) / 25);
      const L = this.len[n] * (0.35 + Math.min(2.5, sp) * 1.1);
      this.q.setFromAxisAngle(UP, Math.atan2(-vz, vx));
      this.m.compose(this.pos.set(x, f.y + 0.02, z), this.q, this.sc.set(L, 1, this.w[n]));
      this.mesh.setMatrixAt(n, this.m);
      this.mesh.setColorAt(n, this.col.setScalar(fade * 0.8));
      n++;
    }
    this.n = n;
    this.mesh.count = n;
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
  }
  get count() { return this.n; }
}
const MAXK = 4000;
/** The breeze that drifts the slashes on still water (m/s). */
const WIND_X = 0.12, WIND_Z = 0.05;
/** Places tried for a new slash per water tile (8 m square) per second. */
const SPAWN = 70;

interface DrawTile { mesh: THREE.Mesh; pos: Float32Array; wa: Float32Array; foam: Float32Array }

/** The free water's surface: a mesh per tile, following the simulation, in the river's look. */
export class WaterView {
  private tiles = new Map<number, DrawTile>();
  private mat: THREE.MeshStandardMaterial;
  private vel = { x: 0, z: 0 };
  private emitAcc = 0;
  private calmAcc = 0;
  flecksAt(x: number, z: number) { this.flecks.add(x, z, true); }
  constructor(private scene: THREE.Scene, private sim: WaterSim, private splash: Splashes, private flecks: Dashes) {
    const mat = new THREE.MeshStandardMaterial({ color: '#2f7f84', roughness: 0.3, metalness: 0, transparent: true, opacity: 1 });
    mat.onBeforeCompile = (sh) => waterShader(sh,
      'attribute vec4 wa; attribute float foam; varying vec4 vWa; varying float vFoam;',
      'vWa = wa; vFoam = foam;',
      'varying vec4 vWa; varying float vFoam;',
      `if (vWa.x < 0.5) discard;
       float depth = vWa.y; vec2 vel = vWa.zw;
       wVel = vel;
       // Clear teal: shallow water shows its bed through a light green tint, deeper water turns a
       // denser blue-green.
       vec3 shallow = vec3(0.2, 0.42, 0.36);
       diffuseColor.rgb = mix(shallow, diffuseColor.rgb, smoothstep(0.05, 0.9, depth));
       diffuseColor.rgb *= mix(1.0, 0.75, smoothstep(0.9, 3.0, depth));
       // A soft pale rim along the shore, and white water where it is churned.
       float br = vn(vWp.xz * 2.4 + vec2(uTime * 0.7, -uTime * 0.4));
       float edge = smoothstep(0.06, 0.0, depth - (br - 0.5) * 0.05);
       float fm = smoothstep(0.42, 0.68, clamp(vFoam + edge * 0.6, 0.0, 1.0) + (br - 0.5) * 0.35);
       wFoam = fm;
       diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.9, 0.96, 0.96), fm * 0.85);
       diffuseColor.a = mix(mix(0.42, 0.86, smoothstep(0.0, 1.0, depth)), 0.95, fm);`);
    this.mat = mat;
  }

  private tile(t: number) {
    let d = this.tiles.get(t);
    if (d) return d;
    const geo = new THREE.BufferGeometry();
    const pos = new Float32Array(VS * VS * 3), wa = new Float32Array(VS * VS * 4), foam = new Float32Array(VS * VS);
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.setAttribute('wa', new THREE.BufferAttribute(wa, 4));
    geo.setAttribute('foam', new THREE.BufferAttribute(foam, 1));
    const nrm = new Float32Array(VS * VS * 3);
    for (let k = 0; k < VS * VS; k++) nrm[k * 3 + 1] = 1;
    geo.setAttribute('normal', new THREE.BufferAttribute(nrm, 3));
    geo.setIndex(sharedIndex());
    const mesh = new THREE.Mesh(geo, this.mat);
    mesh.renderOrder = 1;
    mesh.receiveShadow = true;
    mesh.frustumCulled = false;
    this.scene.add(mesh);
    d = { mesh, pos, wa, foam };
    this.tiles.set(t, d);
    return d;
  }

  private surface: GpuWaterSurface | null = null;
  private drawList: number[] = [];

  /** GPU water: the surface is drawn from its textures; splashes and foam come from the read-back summary. */
  private updateGpu(dt: number, focus: THREE.Vector3) {
    const sim = this.sim, NTs = sim.tilesPerSide;
    if (!this.surface) this.surface = new GpuWaterSurface(this.scene, sim.gpu!);
    // Tiles with water, and their neighbours (water spreading in shows before the summary says so).
    const L = this.drawList;
    L.length = 0;
    for (let t = 0; t < NTs * NTs; t++) {
      const ta = t % NTs, tb = (t / NTs) | 0;
      if (sim.tileWater[t] || (ta > 0 && sim.tileWater[t - 1]) || (ta < NTs - 1 && sim.tileWater[t + 1]) ||
        (tb > 0 && sim.tileWater[t - NTs]) || (tb < NTs - 1 && sim.tileWater[t + NTs])) L.push(t);
    }
    this.surface.update(L);
    this.emitAcc += dt;
    if (this.emitAcc > 0.05) {
      this.emitAcc = 0;
      const { bed, depth } = sim, R = 45, tsz = TS * WC;
      for (let t = 0; t < NTs * NTs; t++) {
        if (!sim.tileWater[t]) continue;
        const ta = t % NTs, tb = (t / NTs) | 0;
        const cx = (ta + 0.5) * tsz - HALF, cz = (tb + 0.5) * tsz - HALF;
        if (Math.abs(cx - focus.x) > R || Math.abs(cz - focus.z) > R) continue;
        for (let b = tb * TS; b < tb * TS + TS; b++) for (let a = ta * TS; a < ta * TS + TS; a++) {
          const i = b * S + a, d = depth[i];
          if (d <= MIN_DEPTH) continue;
          const fall = sim.gfall[i], hs = bed[i] + d;
          const x = (a + 0.5) * WC - HALF, z = (b + 0.5) * WC - HALF;
          const vx = sim.gvx[i], vz = sim.gvz[i], sp = Math.min(3, Math.hypot(vx, vz));
          if (fall > 0.003 && Math.random() < Math.min(0.9, fall * 60)) {
            const up = 1.4 + Math.min(2.5, fall * 70);
            this.splash.emit(x, hs + 0.05, z, vx * 0.35, up, vz * 0.35, 3 + Math.floor(Math.min(4, fall * 80)), 1.0, 0.06);
            if (Math.random() < 0.03) this.splash.ring(x, hs, z, 0.3 + Math.min(0.4, fall * 8));
          }
          if (sp > 2.5 && Math.random() < 0.04) this.splash.emit(x, hs + 0.03, z, vx * 0.5, 0.8, vz * 0.5, 1, 0.5, 0.035);
          if (d > 0.03 && fall > 0.002 && Math.random() < Math.min(0.6, fall * 40)) this.flecks.add(x, z, true);
        }
      }
    }
    // Still water: now and then a faint ring.
    this.calmAcc += dt;
    if (this.calmAcc > 0.15 && L.length) {
      this.calmAcc = 0;
      const t = L[Math.floor(Math.random() * L.length)];
      const a = (t % NTs) * TS + Math.floor(Math.random() * TS), b = Math.floor(t / NTs) * TS + Math.floor(Math.random() * TS), i = b * S + a;
      if (sim.depth[i] > 0.08 && Math.hypot(sim.gvx[i], sim.gvz[i]) < 0.1) {
        this.splash.ring((a + 0.5) * WC - HALF, sim.bed[i] + sim.depth[i] + 0.01, (b + 0.5) * WC - HALF, 0.25 + Math.random() * 0.35, 0.35);
      }
    }
  }

  private lastSteps = -1;
  update(dt: number, focus: THREE.Vector3) {
    if (this.sim.gpu) {
      // Just moved to the GPU: the CPU's tiles give way to the textures' surface.
      if (this.surface && this.surface.gpu !== this.sim.gpu) { this.surface.dispose(); this.surface = null; }
      if (!this.surface) for (const d of this.tiles.values()) d.mesh.visible = false;
      this.updateGpu(dt, focus);
      return;
    }
    if (this.surface) { this.surface.dispose(); this.surface = null; }
    const sim = this.sim, NTs = sim.tilesPerSide;
    const stepped = sim.steps !== this.lastSteps;
    this.lastSteps = sim.steps;
    const { bed, depth } = sim;
    this.emitAcc += dt;
    const emitting = this.emitAcc > 0.05;
    for (let t = 0; t < NTs * NTs; t++) {
      if (!sim.drawDirty[t]) continue;
      // Moving water is redrawn once per simulation step, and far from the camera every 4th step.
      if (sim.isAwake(t)) {
        if (!stepped) continue;
        const cx = ((t % NTs) + 0.5) * TS * WC - HALF, cz = (((t / NTs) | 0) + 0.5) * TS * WC - HALF;
        if ((sim.steps + t) % 4 && Math.hypot(cx - focus.x, cz - focus.z) > 100) continue;
      }
      sim.drawDirty[t] = 0;
      const a0 = (t % NTs) * TS, b0 = ((t / NTs) | 0) * TS;
      // Any water to draw (in this tile or along its far edges, which its last row/column reach)?
      let show = false;
      for (let b = b0; b <= Math.min(S - 1, b0 + TS) && !show; b++) for (let a = a0; a <= Math.min(S - 1, a0 + TS); a++) {
        const i = b * S + a;
        if (depth[i] > MIN_DEPTH) { show = true; break; }
      }
      if (!show) { const d = this.tiles.get(t); if (d) d.mesh.visible = false; continue; }
      const d = this.tile(t);
      d.mesh.visible = true;
      for (let z = 0; z < VS; z++) for (let x = 0; x < VS; x++) {
        const a = Math.min(S - 1, a0 + x), b = Math.min(S - 1, b0 + z), i = b * S + a, k = z * VS + x;
        const wetHere = depth[i] > MIN_DEPTH;
        let y: number;
        if (depth[i] > MIN_DEPTH) y = bed[i] + depth[i];
        else {
          // Dry corner: the level of the water beside it, so the surface runs flat into the bank and the ground cuts it off.
          y = -Infinity;
          if (a > 0 && depth[i - 1] > MIN_DEPTH) y = Math.max(y, bed[i - 1] + depth[i - 1]);
          if (a < S - 1 && depth[i + 1] > MIN_DEPTH) y = Math.max(y, bed[i + 1] + depth[i + 1]);
          if (b > 0 && depth[i - S] > MIN_DEPTH) y = Math.max(y, bed[i - S] + depth[i - S]);
          if (b < S - 1 && depth[i + S] > MIN_DEPTH) y = Math.max(y, bed[i + S] + depth[i + S]);
          if (y === -Infinity) y = bed[i] - 0.05;
          else y = Math.min(y, bed[i] + 0.3) - 0.01;
        }
        d.pos[k * 3] = (a + 0.5) * WC - HALF; d.pos[k * 3 + 1] = y - 0.015; d.pos[k * 3 + 2] = (b + 0.5) * WC - HALF;
        sim.velocity(i, this.vel);
        // Water thins out at a brink, where flow over depth gives silly speeds: draw at most 3 m/s.
        let sp = Math.hypot(this.vel.x, this.vel.z);
        if (sp > 3) { this.vel.x *= 3 / sp; this.vel.z *= 3 / sp; sp = 3; }
        d.wa[k * 4] = wetHere ? 1 : 0; d.wa[k * 4 + 1] = depth[i]; d.wa[k * 4 + 2] = this.vel.x; d.wa[k * 4 + 3] = this.vel.z;
        // Foam: fast water, and water tumbling down from a higher cell.
        let fall = 0;
        if (wetHere && x < TS && z < TS) {
          const hs = bed[i] + depth[i];
          if (a > 0 && sim.fxp[i - 1] > 0) fall = Math.max(fall, (bed[i - 1] - hs) * sim.fxp[i - 1]);
          if (a < S - 1 && sim.fxn[i + 1] > 0) fall = Math.max(fall, (bed[i + 1] - hs) * sim.fxn[i + 1]);
          if (b > 0 && sim.fzp[i - S] > 0) fall = Math.max(fall, (bed[i - S] - hs) * sim.fzp[i - S]);
          if (b < S - 1 && sim.fzn[i + S] > 0) fall = Math.max(fall, (bed[i + S] - hs) * sim.fzn[i + S]);
          // The lip: water pouring over the edge into a lower cell.
          let lip = 0;
          if (a < S - 1 && sim.fxp[i] > 0) lip = Math.max(lip, (hs - bed[i + 1] - depth[i + 1] - 0.2) * sim.fxp[i]);
          if (a > 0 && sim.fxn[i] > 0) lip = Math.max(lip, (hs - bed[i - 1] - depth[i - 1] - 0.2) * sim.fxn[i]);
          if (b < S - 1 && sim.fzp[i] > 0) lip = Math.max(lip, (hs - bed[i + S] - depth[i + S] - 0.2) * sim.fzp[i]);
          if (b > 0 && sim.fzn[i] > 0) lip = Math.max(lip, (hs - bed[i - S] - depth[i - S] - 0.2) * sim.fzn[i]);
          fall = Math.max(fall, lip * 0.6);
          if (emitting && fall > 0.003 && Math.random() < Math.min(0.9, fall * 60)) {
            const up = 1.4 + Math.min(2.5, fall * 70);
            this.splash.emit(d.pos[k * 3], hs + 0.05, d.pos[k * 3 + 2], this.vel.x * 0.35, up, this.vel.z * 0.35, 3 + Math.floor(Math.min(4, fall * 80)), 1.0, 0.06);
            if (Math.random() < 0.03) this.splash.ring(d.pos[k * 3], hs, d.pos[k * 3 + 2], 0.3 + Math.min(0.4, fall * 8));
          }
          if (emitting && sp > 2.5 && Math.random() < 0.04) this.splash.emit(d.pos[k * 3], hs + 0.03, d.pos[k * 3 + 2], this.vel.x * 0.5, 0.8, this.vel.z * 0.5, 1, 0.5, 0.035);
        }
        d.foam[k] = Math.min(1, Math.max(0, (sp - 2.5) * 0.8) + fall * 25);
        // Churned water below a fall: a burst of slashes.
        if (emitting && wetHere && x < TS && z < TS && depth[i] > 0.03 && fall > 0.002 && Math.random() < Math.min(0.6, fall * 40)) {
          this.flecks.add(d.pos[k * 3], d.pos[k * 3 + 2], true);
        }
      }
      const g = d.mesh.geometry;
      g.attributes.position.needsUpdate = true;
      g.attributes.wa.needsUpdate = true;
      g.attributes.foam.needsUpdate = true;
      // Awake water keeps redrawing; foam and splashes keep coming while it runs.
      if (sim.isAwake(t)) sim.drawDirty[t] = 1;
    }
    if (emitting) this.emitAcc = 0;
    // Still water: now and then a faint ring spreads where an insect or a drop touches it, so a pond reads as water at rest.
    this.calmAcc += dt;
    if (this.calmAcc > 0.15 && this.tiles.size) {
      this.calmAcc = 0;
      let pick = Math.floor(Math.random() * this.tiles.size);
      for (const d of this.tiles.values()) {
        if (pick-- > 0) continue;
        if (!d.mesh.visible) break;
        const k = Math.floor(Math.random() * VS * VS);
        const sp = Math.hypot(d.wa[k * 4 + 2], d.wa[k * 4 + 3]);
        if (d.wa[k * 4] > 0.5 && d.wa[k * 4 + 1] > 0.08 && sp < 0.1) this.splash.ring(d.pos[k * 3], d.pos[k * 3 + 1] + 0.01, d.pos[k * 3 + 2], 0.25 + Math.random() * 0.35, 0.35);
        break;
      }
    }
  }
}

/** Free water: simulation, surface, splashes, and machines wading through it. */
export class Water {
  readonly sim: WaterSim;
  readonly view: WaterView;
  readonly splash: Splashes;
  readonly flecks: Dashes;
  /** Where the camera looks: flow lines are drawn round it. */
  readonly focus = new THREE.Vector3();
  private probes = new Map<object, { pts: THREE.Vector3[]; prev: THREE.Vector3[]; bucketPrev: THREE.Vector3[] }>();
  private tmp = new THREE.Vector3();
  private vel = new THREE.Vector3();
  private sprayAcc = 0;
  private bq = new THREE.Quaternion();
  constructor(scene: THREE.Scene, private terrain: Terrain, private gl?: THREE.WebGLRenderer, useGpu = true) {
    this.sim = new WaterSim(terrain);
    // On the GPU when it can render into float textures (WebGL2 with EXT_color_buffer_float).
    if (useGpu && this.gpuAvailable) this.sim.attachGpu(gl!);
    this.splash = new Splashes(scene, (x, z) => terrain.inBounds(x, z, 0) ? terrain.heightAt(x, z) : -1e9);
    this.flecks = new Dashes(scene, this.sim);
    this.view = new WaterView(scene, this.sim, this.splash, this.flecks);
  }

  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) { this.sim.onSurfaceChanged(x0, z0, x1, z1); }

  /** Can the water run on the GPU here (WebGL2 rendering into float textures)? */
  get gpuAvailable() { return !!this.gl?.extensions.has('EXT_color_buffer_float'); }
  /** Simulate on the GPU or the CPU from now on, carrying on from the water as it is. */
  setBackend(gpu: boolean) {
    if (gpu === !!this.sim.gpu) return;
    if (gpu) { if (this.gpuAvailable) this.sim.attachGpu(this.gl!); } else this.sim.detachGpu();
  }

  /** Water surface at (x, z) including the river, or -Infinity where dry. */
  surfaceAt(x: number, z: number) {
    return this.sim.surfaceAt(x, z);
  }

  update(dt: number, machines: { body: RAPIER.RigidBody; tools: { pos(out: THREE.Vector3): THREE.Vector3 }[]; feet?: { foot: THREE.Vector3 }[] }[],
    grains?: { count: number; positions: Readonly<Float32Array>; velocities: Readonly<Float32Array> }) {
    this.sim.update(dt);
    this.wade(dt, machines);
    if (grains) this.plop(grains);
    this.view.update(dt, this.focus);
    this.flecks.update(dt, this.focus);
    this.splash.update(dt, (x, z) => this.sim.surfaceAt(x, z));
  }

  /** Things breaking the surface since the sound last looked (position and size 0..1): read and cleared by the audio. */
  readonly events: { x: number; y: number; z: number; size: number }[] = [];
  private event(x: number, y: number, z: number, size: number) { if (this.events.length < 24) this.events.push({ x, y, z, size }); }

  /** Earth falling into water: a splash where each clod breaks the surface. */
  private plop(grains: { count: number; positions: Readonly<Float32Array>; velocities: Readonly<Float32Array> }) {
    const P = grains.positions, Vv = grains.velocities;
    for (let i = 0; i < grains.count; i++) {
      const vy = Vv[i * 3 + 1];
      if (vy > -1.2) continue;
      const x = P[i * 3], y = P[i * 3 + 1], z = P[i * 3 + 2];
      const ws = this.sim.surfaceAt(x, z);
      if (ws === -Infinity || y > ws + 0.02 || y < ws - 0.12 || Math.random() > 0.5) continue;
      this.splash.emit(x, ws + 0.03, z, Vv[i * 3] * 0.2, 0.8 + Math.min(1.8, -vy * 0.4), Vv[i * 3 + 2] * 0.2, 2, 0.6, 0.045);
      if (Math.random() < 0.25) this.splash.ring(x, ws, z, 0.35);
      if (Math.random() < 0.15) this.event(x, ws, z, Math.min(0.5, -vy * 0.08));
    }
  }

  /** Machines in water: spray from tracks and wheels, a wake pushed ahead, and the bucket splashing in and out. */
  private wade(dt: number, machines: Parameters<Water['update']>[1]) {
    this.sprayAcc += dt;
    const spray = this.sprayAcc > 0.04;
    if (spray) this.sprayAcc = 0;
    for (const m of machines) {
      let pr = this.probes.get(m);
      if (!pr) {
        // Probe points round the bottom of the machine: the footprint of its body's colliders (tracks,
        // hull, frame) in the body's frame; for a walking machine, its feet.
        const box = new THREE.Box3(), c = new THREE.Vector3(), q = new THREE.Quaternion(), e = new THREE.Vector3();
        for (let ci = 0; ci < m.body.numColliders(); ci++) {
          const col = m.body.collider(ci);
          const t = col.translationWrtParent(), r = col.rotationWrtParent();
          if (!t || !r) continue;
          const st = col.shapeType();
          if (st === RAPIER.ShapeType.Cuboid || st === RAPIER.ShapeType.RoundCuboid) { const h = col.halfExtents(); if (!h) continue; e.set(h.x, h.y, h.z); }
          else if (st === RAPIER.ShapeType.Ball) e.setScalar(col.radius());
          else if (st === RAPIER.ShapeType.Capsule || st === RAPIER.ShapeType.Cylinder || st === RAPIER.ShapeType.RoundCylinder) {
            const rr = col.radius(), hh = col.halfHeight(); e.set(rr, hh + (st === RAPIER.ShapeType.Capsule ? rr : 0), rr);
          } else continue;
          q.set(r.x, r.y, r.z, r.w);
          for (let k = 0; k < 8; k++) box.expandByPoint(c.set(k & 1 ? e.x : -e.x, k & 2 ? e.y : -e.y, k & 4 ? e.z : -e.z).applyQuaternion(q).add(t as THREE.Vector3Like));
        }
        const pts: THREE.Vector3[] = [];
        if (!box.isEmpty()) {
          const y = box.min.y + 0.1;
          for (const fx of [-1, 1]) for (const fz of [-1, -0.33, 0.33, 1]) {
            pts.push(new THREE.Vector3(fx < 0 ? box.min.x + 0.15 : box.max.x - 0.15, y, THREE.MathUtils.lerp(box.min.z + 0.2, box.max.z - 0.2, (fz + 1) / 2)));
          }
          pts.push(new THREE.Vector3((box.min.x + box.max.x) / 2, y, box.max.z - 0.1), new THREE.Vector3((box.min.x + box.max.x) / 2, y, box.min.z + 0.1));
        }
        pr = { pts, prev: pts.map(() => new THREE.Vector3(NaN, 0, 0)), bucketPrev: m.tools.map(() => new THREE.Vector3(NaN, 0, 0)) };
        this.probes.set(m, pr);
      }
      const v = m.body.linvel();
      const bt = m.body.translation(), br = m.body.rotation();
      this.bq.set(br.x, br.y, br.z, br.w);
      const feet = m.feet ?? [];
      const nP = pr.pts.length + feet.length;
      while (pr.prev.length < nP) pr.prev.push(new THREE.Vector3(NaN, 0, 0));
      for (let k = 0; k < nP; k++) {
        const w = k < pr.pts.length
          ? this.tmp.copy(pr.pts[k]).applyQuaternion(this.bq).add(bt as THREE.Vector3Like)
          : this.tmp.copy(feet[k - pr.pts.length].foot);
        const prev = pr.prev[k];
        const ok = !Number.isNaN(prev.x);
        this.vel.set(ok ? (w.x - prev.x) / Math.max(dt, 1e-3) : v.x, 0, ok ? (w.z - prev.z) / Math.max(dt, 1e-3) : v.z);
        const vy = ok ? (w.y - prev.y) / Math.max(dt, 1e-3) : 0, wasAbove = ok && prev.y > this.sim.surfaceAt(prev.x, prev.z);
        prev.copy(w);
        const ws = this.sim.surfaceAt(w.x, w.z);
        if (ws === -Infinity) continue;
        // A foot (or a wheel dropping off a step) coming down into the water.
        if (wasAbove && w.y <= ws && vy < -0.3) {
          this.splash.emit(w.x, ws + 0.05, w.z, this.vel.x * 0.3, 1.2 + Math.min(2, -vy), this.vel.z * 0.3, 8 + Math.floor(Math.min(10, -vy * 4)), 1.1, 0.065);
          this.splash.ring(w.x, ws, w.z, 0.8);
          this.event(w.x, ws, w.z, Math.min(1, 0.4 - vy * 0.2));
        }
        if (w.y - 0.3 > ws) continue;
        const sp = Math.hypot(this.vel.x, this.vel.z);
        if (sp < 0.25) continue;
        this.sim.push(w.x, w.z, this.vel.x, this.vel.z, 0.08);
        if (spray) {
          // Spray only where a track or wheel actually churns the surface, more with speed; a ripple and foam behind.
          const sub = Math.min(1, (ws - (w.y - 0.3)) / 0.4);
          if (Math.random() < Math.min(0.8, sp * 0.3) * sub) {
            this.splash.emit(w.x, ws + 0.04, w.z, this.vel.x * 0.5, 0.8 + sp * 0.5, this.vel.z * 0.5, 1 + Math.floor(sp), 0.4 + sp * 0.2, 0.055);
          }
          if (Math.random() < 0.35 * sub) this.splash.churn(w.x, ws, w.z, 0.25 + sp * 0.12);
          if (Math.random() < 0.3 * sub) this.view.flecksAt(w.x, w.z);
          if (Math.random() < 0.06 * sub) this.splash.ring(w.x, ws, w.z, 0.7 + sp * 0.4, 0.6);
        }
      }
      // Buckets: a splash where one breaks the surface, and spray while it moves through the water.
      m.tools.forEach((tool, ti) => {
        const p = tool.pos(this.tmp);
        const prev = pr!.bucketPrev[ti];
        const ws = this.sim.surfaceAt(p.x, p.z);
        if (!Number.isNaN(prev.x) && ws > -Infinity) {
          const vy = (p.y - prev.y) / Math.max(dt, 1e-3);
          const vx = (p.x - prev.x) / Math.max(dt, 1e-3), vz = (p.z - prev.z) / Math.max(dt, 1e-3);
          const crossed = (prev.y - ws) * (p.y - ws) < 0;
          if (crossed && Math.abs(vy) > 0.3) {
            this.splash.emit(p.x, ws + 0.05, p.z, vx * 0.3, 1.5 + Math.abs(vy) * 0.8, vz * 0.3, 10 + Math.floor(Math.abs(vy) * 6), 1.3, 0.07);
            this.splash.ring(p.x, ws, p.z, 1.2);
            this.event(p.x, ws, p.z, Math.min(1, 0.5 + Math.abs(vy) * 0.2));
          } else if (p.y < ws && p.y > ws - 1.2 && Math.hypot(vx, vz) > 0.5) {
            this.sim.push(p.x, p.z, vx, vz, 0.2);
            if (spray && Math.random() < 0.3) this.splash.emit(p.x, ws + 0.05, p.z, vx * 0.4, 1.0, vz * 0.4, 2, 0.7, 0.05);
          }
        }
        prev.copy(p);
      });
    }
  }
}

