import { REC } from './grainLayout';

/**
 * The grain solver's passes on the CPU, for one worker thread: the game-thread solver's
 * (granular.ts: pairs gathered once a substep, contacts pair by pair) with the GPU solver's
 * buckets, beds and ground (gpu/grainsGpu.ts, the same step records), over one slab of the grains.
 *
 * A slab holds its own grains (local 0..m-1) and, after them, ghosts (m..m+g-1): copies of the
 * neighbouring slabs' grains near its edges, which its own grains can touch during the step. Only
 * own grains are moved here; after every iteration the owners send their ghosts' new positions
 * (see grainWorker.ts). Inside a slab contacts are solved in turn (Gauss-Seidel); across a slab's
 * edge each side moves its own grain by its half, from the other's position at the iteration's start.
 */

export interface SlabParams {
  R: number; cellS: number; gy: number;
  muS: number; muK: number; muG: number; omega: number;
  vMax: number; vFresh: number; dvMax: number; damp: number;
  plate: number; underFloor: number; iters: number;
  /** Ground: cells a side, vertices a side, cell size, half the map size. */
  tN: number; tV: number; tCell: number; tHalf: number;
}

const HS = 1 << 15;
/** The own cell, then the 13 neighbour cells whose offset is lexicographically positive: each pair of cells once. */
const HALF = (() => {
  const o = [0, 0, 0];
  for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
    if (a > 0 || (a === 0 && (b > 0 || (b === 0 && c > 0)))) o.push(a, b, c);
  }
  return new Int8Array(o);
})();

function hashc(x: number, y: number, z: number) {
  return (Math.imul(x, 73856093) ^ Math.imul(y, 19349663) ^ Math.imul(z, 83492791)) & (HS - 1);
}

export class Slab {
  cap = 0;
  /** Positions (w: age) | positions at the substep's start (w: speed before the solve) | velocities. */
  X = new Float32Array(0); P = new Float32Array(0); V = new Float32Array(0);
  private cell = new Int32Array(0);
  private hh = new Uint32Array(0);
  private sorted = new Int32Array(0);
  private cnt = new Uint32Array(HS);
  private start = new Uint32Array(HS);
  private fillp = new Uint32Array(HS);
  /** Own grains, then ghosts. */
  m = 0; g = 0;
  /** Bucket shapes (as GranularSim.packShapes), this step's records (as gpuStep), ground heights. */
  F: Float32Array = new Float32Array(16);
  D: Float32Array = new Float32Array(16);
  nB = 0; nBed = 0; bkOff = 0; bedOff = 0; bedHOff = 0;

  constructor(public prm: SlabParams, public H: Float32Array) {}

  ensure(n: number) {
    if (n <= this.cap) return;
    const cap = Math.max(n, Math.ceil(this.cap * 1.5), 1024);
    const grow = (a: Float32Array) => { const b = new Float32Array(cap * 4); b.set(a); return b; };
    this.X = grow(this.X); this.P = grow(this.P); this.V = grow(this.V);
    this.cell = new Int32Array(cap * 3); this.hh = new Uint32Array(cap); this.sorted = new Int32Array(cap);
    this.cap = cap;
  }

  /** Gravity and damping, then each grain moves on at its velocity (own grains and ghosts alike). */
  predict(h: number) {
    const { X, P, V } = this, { gy, damp } = this.prm, L = this.m + this.g;
    for (let i = 0; i < L; i++) {
      const o = i * 4;
      const vx = V[o] * damp, vy = (V[o + 1] + gy * h) * damp, vz = V[o + 2] * damp;
      const x0 = X[o], y0 = X[o + 1], z0 = X[o + 2];
      P[o] = x0; P[o + 1] = y0; P[o + 2] = z0; P[o + 3] = Math.sqrt(vx * vx + vy * vy + vz * vz);
      X[o] = x0 + vx * h; X[o + 1] = y0 + vy * h; X[o + 2] = z0 + vz * h;
      V[o] = vx; V[o + 1] = vy; V[o + 2] = vz; V[o + 3] = 0;
    }
  }

  /** Spatial hash of every grain here (a counting sort by cell). */
  buildHash() {
    const { X, cell, hh, cnt, start, fillp, sorted } = this, cs = this.prm.cellS, L = this.m + this.g;
    cnt.fill(0);
    for (let i = 0; i < L; i++) {
      const cx = Math.floor(X[i * 4] / cs), cy = Math.floor(X[i * 4 + 1] / cs), cz = Math.floor(X[i * 4 + 2] / cs);
      cell[i * 3] = cx; cell[i * 3 + 1] = cy; cell[i * 3 + 2] = cz;
      const k = hashc(cx, cy, cz);
      hh[i] = k; cnt[k]++;
    }
    let run = 0;
    for (let k = 0; k < HS; k++) { start[k] = run; fillp[k] = run; run += cnt[k]; }
    for (let i = 0; i < L; i++) sorted[fillp[hh[i]]++] = i;
  }


  /**
   * Every pair within touching distance plus `margin` with at least one own grain (after predict and
   * buildHash), each pair once: the iterations go through these, not the hash (as the game-thread
   * solver's findPairs, PAIR_MARGIN in granular.ts).
   */
  gatherNeighbours(margin: number) {
    const { X, cell, cnt, start, sorted } = this, L = this.m + this.g, m = this.m;
    const reach = 2 * this.prm.R + margin, r2 = reach * reach;
    // Each pair once (the own cell, then the 13 cells on one side), walked in cell order.
    let pa = this.pa, pb = this.pb, np = 0;
    for (let q0 = 0; q0 < L; q0++) {
      const i = sorted[q0];
      const o = i * 4;
      const xi = X[o], yi = X[o + 1], zi = X[o + 2];
      const cxi = cell[i * 3], cyi = cell[i * 3 + 1], czi = cell[i * 3 + 2];
      for (let t = 0; t < 14; t++) {
        const ccx = cxi + HALF[t * 3], ccy = cyi + HALF[t * 3 + 1], ccz = czi + HALF[t * 3 + 2];
        const k = hashc(ccx, ccy, ccz);
        const st = t === 0 ? q0 + 1 : start[k], en = start[k] + cnt[k];
        for (let q = st; q < en; q++) {
          const j = sorted[q];
          if (i >= m && j >= m) continue;
          if (cell[j * 3] !== ccx || cell[j * 3 + 1] !== ccy || cell[j * 3 + 2] !== ccz) continue;
          const J = j * 4;
          const dx = X[J] - xi, dy = X[J + 1] - yi, dz = X[J + 2] - zi;
          if (dx * dx + dy * dy + dz * dz >= r2) continue;
          if (np >= pa.length) {
            const a2 = new Int32Array(pa.length * 2), b2 = new Int32Array(pa.length * 2);
            a2.set(pa); b2.set(pb); pa = this.pa = a2; pb = this.pb = b2;
          }
          pa[np] = i; pb[np] = j; np++;
        }
      }
    }
    this.np = np;
  }
  /** Pairs gathered (pa[k], pb[k], k < np): at least one of each pair is our own grain. */
  np = 0;
  private pa = new Int32Array(4096);
  private pb = new Int32Array(4096);

  /**
   * Grain on grain: non-penetration plus static / kinetic friction, pair by pair, each correcting the
   * positions at once (Gauss-Seidel, as the game-thread solver does). A pair across two slabs is met
   * by both: each side moves only its own grain, by its half.
   */
  contacts() {
    const { X, P, pa, pb } = this, m = this.m, { R, muS, muK } = this.prm;
    const d0 = 2 * R, d02 = d0 * d0;
    for (let q = 0; q < this.np; q++) {
      const i = pa[q], j = pb[q], I = i * 4, J = j * 4;
      let dx = X[J] - X[I], dy = X[J + 1] - X[I + 1], dz = X[J + 2] - X[I + 2];
      const d2 = dx * dx + dy * dy + dz * dz;
      if (d2 >= d02 || d2 < 1e-12) continue;
      const d = Math.sqrt(d2);
      dx /= d; dy /= d; dz /= d;
      const pen = d0 - d, hp = pen * 0.5;
      const ownI = i < m, ownJ = j < m;
      if (ownI) { X[I] -= dx * hp; X[I + 1] -= dy * hp; X[I + 2] -= dz * hp; }
      if (ownJ) { X[J] += dx * hp; X[J + 1] += dy * hp; X[J + 2] += dz * hp; }
      let rx = (X[J] - P[J]) - (X[I] - P[I]), ry = (X[J + 1] - P[J + 1]) - (X[I + 1] - P[I + 1]), rz = (X[J + 2] - P[J + 2]) - (X[I + 2] - P[I + 2]);
      const rn = rx * dx + ry * dy + rz * dz;
      rx -= rn * dx; ry -= rn * dy; rz -= rn * dz;
      const rt = Math.sqrt(rx * rx + ry * ry + rz * rz);
      if (rt < 1e-9) continue;
      const k = rt < muS * pen ? 1 : Math.min(1, (muK * pen) / rt);
      const hx = rx * k * 0.5, hy = ry * k * 0.5, hz = rz * k * 0.5;
      if (ownI) { X[I] += hx; X[I + 1] += hy; X[I + 2] += hz; }
      if (ownJ) { X[J] -= hx; X[J + 1] -= hy; X[J + 2] -= hz; }
    }
  }

  // ---- solids (records as gpuStep writes them; matrices column-major)

  /** Bucket record: a = (cx, halfW, gy0, gz0), b = (res, gw, gh, open), c = (y0, y1, z0, z1), d = (field, outline, points, mouth edge). */
  private distAt(o: number, y: number, z: number) {
    const D = this.D, F = this.F;
    const res = D[o + 56];
    const fy = (y - D[o + 54]) / res, fz = (z - D[o + 55]) / res;
    const iy = Math.floor(fy), iz = Math.floor(fz);
    const gw = D[o + 57] | 0, gh = D[o + 58] | 0;
    if (iy < 0 || iz < 0 || iy >= gw - 1 || iz >= gh - 1) return 1;
    const ty = fy - iy, tz = fz - iz;
    const c = (D[o + 64] | 0) + iz * gw + iy;
    return (F[c] * (1 - ty) + F[c + 1] * ty) * (1 - tz) + (F[c + gw] * (1 - ty) + F[c + gw + 1] * ty) * tz;
  }
  /** bit 1: inside the cavity; bit 2: inside the outline. */
  private maskAt(o: number, y: number, z: number) {
    const D = this.D;
    const res = D[o + 56];
    const iy = Math.floor((y - D[o + 54]) / res + 0.5), iz = Math.floor((z - D[o + 55]) / res + 0.5);
    const gw = D[o + 57] | 0, gh = D[o + 58] | 0;
    if (iy < 0 || iz < 0 || iy >= gw || iz >= gh) return 0;
    return this.F[(D[o + 64] | 0) + gw * gh + iz * gw + iy] | 0;
  }
  private po = new Float64Array(3);
  private pushOut(o: number, y: number, z: number) {
    const D = this.D, F = this.F;
    let best = 1e9, oy = 0, oz = 0;
    const hn = D[o + 66] | 0, ho = D[o + 65] | 0, me = D[o + 67] | 0;
    for (let e = 0; e < hn; e++) {
      if (e === me) continue;
      const e2 = (e + 1) % hn;
      const px = F[ho + 2 * e], py = F[ho + 2 * e + 1];
      const ey = F[ho + 2 * e2] - px, ez = F[ho + 2 * e2 + 1] - py;
      const l = Math.sqrt(ey * ey + ez * ez);
      if (l < 1e-6) continue;
      const ny = ez / l, nz = -ey / l;
      const d = -((y - px) * ny + (z - py) * nz);
      if (d < best) { best = d; oy = ny; oz = nz; }
    }
    this.po[0] = best; this.po[1] = oy; this.po[2] = oz;
  }
  /** Bed record: a = (halfW, zTail, zRamp, zFront), b = (floorY, lipY, bottomY, wallTop), c = (frontTop, wall, cell x, cell z), d = (heap, nx, nz, 0). */
  private floorAt(o: number, z: number) {
    const D = this.D;
    if (z >= D[o + 54]) return D[o + 56];
    return D[o + 56] + (D[o + 57] - D[o + 56]) * (D[o + 54] - Math.max(z, D[o + 53])) / (D[o + 54] - D[o + 53]);
  }
  private heapAt(o: number, x: number, z: number) {
    const D = this.D;
    const nx = D[o + 65], nz = D[o + 66];
    const fx = Math.min(Math.max((x + D[o + 52]) / D[o + 62] - 0.5, 0), nx - 1);
    const fz = Math.min(Math.max((z - D[o + 53]) / D[o + 63] - 0.5, 0), nz - 1);
    const x0 = Math.min(nx - 2, Math.floor(fx)), z0 = Math.min(nz - 2, Math.floor(fz));
    const tx = fx - x0, tz = fz - z0;
    const n = nx | 0;
    const q = this.bedHOff + (D[o + 64] | 0) + (z0 | 0) * n + (x0 | 0);
    return (D[q] * (1 - tx) + D[q + 1] * tx) * (1 - tz) + (D[q + n] * (1 - tx) + D[q + n + 1] * tx) * tz;
  }
  heightAt(x: number, z: number) {
    const { tN, tV, tCell, tHalf } = this.prm, H = this.H;
    const gx = Math.min(Math.max((x + tHalf) / tCell, 0), tN - 1e-3);
    const gz = Math.min(Math.max((z + tHalf) / tCell, 0), tN - 1e-3);
    const ix = Math.floor(gx), iz = Math.floor(gz);
    const fx = gx - ix, fz = gz - iz;
    const i = iz * tV + ix;
    return (H[i] * (1 - fx) + H[i + 1] * fx) * (1 - fz) + (H[i + tV] * (1 - fx) + H[i + tV + 1] * fx) * fz;
  }

  // The grain being solved by boundary() (x, p) and a solid's contact (local point, normal, depth).
  private x = new Float64Array(3); private p = new Float64Array(3);
  private loc = new Float64Array(3); private nrm = new Float64Array(3);

  /** After a solid pushed the grain to loc (its point on the solid, in the frame of the record at o): rub. */
  private rub(o: number, pen: number) {
    const D = this.D, x = this.x, p = this.p, L = this.loc, N = this.nrm, { muS, muK } = this.prm;
    const lx = L[0], ly = L[1], lz = L[2];
    const wx = D[o] * lx + D[o + 4] * ly + D[o + 8] * lz + D[o + 12];
    const wy = D[o + 1] * lx + D[o + 5] * ly + D[o + 9] * lz + D[o + 13];
    const wz = D[o + 2] * lx + D[o + 6] * ly + D[o + 10] * lz + D[o + 14];
    const q = o + 16;
    const vx = D[q] * lx + D[q + 4] * ly + D[q + 8] * lz + D[q + 12];
    const vy = D[q + 1] * lx + D[q + 5] * ly + D[q + 9] * lz + D[q + 13];
    const vz = D[q + 2] * lx + D[q + 6] * ly + D[q + 10] * lz + D[q + 14];
    let nx = D[o] * N[0] + D[o + 4] * N[1] + D[o + 8] * N[2];
    let ny = D[o + 1] * N[0] + D[o + 5] * N[1] + D[o + 9] * N[2];
    let nz = D[o + 2] * N[0] + D[o + 6] * N[1] + D[o + 10] * N[2];
    const nl = Math.sqrt(nx * nx + ny * ny + nz * nz) || 1;
    nx /= nl; ny /= nl; nz /= nl;
    x[0] = wx; x[1] = wy; x[2] = wz;
    let rx = (wx - p[0]) - (wx - vx), ry = (wy - p[1]) - (wy - vy), rz = (wz - p[2]) - (wz - vz);
    const rn = rx * nx + ry * ny + rz * nz;
    if (rn > 0) { p[0] += nx * rn; p[1] += ny * rn; p[2] += nz * rn; }
    rx -= rn * nx; ry -= rn * ny; rz -= rn * nz;
    const rt = Math.sqrt(rx * rx + ry * ry + rz * rz);
    if (rt < 1e-9) return;
    const kk = rt < muS * pen ? 1 : Math.min(1, (muK * pen) / rt);
    x[0] -= rx * kk; x[1] -= ry * kk; x[2] -= rz * kk;
  }

  /** Into the frame of the record at o (its inverse matrix at o + 32). */
  private toLocal(o: number) {
    const D = this.D, x = this.x, L = this.loc, q = o + 32;
    L[0] = D[q] * x[0] + D[q + 4] * x[1] + D[q + 8] * x[2] + D[q + 12];
    L[1] = D[q + 1] * x[0] + D[q + 5] * x[1] + D[q + 9] * x[2] + D[q + 13];
    L[2] = D[q + 2] * x[0] + D[q + 6] * x[1] + D[q + 10] * x[2] + D[q + 14];
  }

  /** Buckets, beds and the ground, for each own grain in turn (substep `sub`'s records). */
  boundary(sub: number) {
    const { X, P, D } = this, x = this.x, p = this.p, L = this.loc, N = this.nrm;
    const { R, plate: PLATE, underFloor, muK, muG, tCell } = this.prm;
    for (let i = 0; i < this.m; i++) {
      const o4 = i * 4;
      x[0] = X[o4]; x[1] = X[o4 + 1]; x[2] = X[o4 + 2];
      p[0] = P[o4]; p[1] = P[o4 + 1]; p[2] = P[o4 + 2];
      let shield = false;
      for (let b = 0; b < this.nB; b++) {
        const o = this.bkOff + (sub * this.nB + b) * REC;
        const ex = x[0] - D[o + 48], ey = x[1] - D[o + 49], ez = x[2] - D[o + 50];
        if (ex * ex + ey * ey + ez * ez > D[o + 51] * D[o + 51]) continue;
        this.toLocal(o);
        const cx = D[o + 52], halfW = D[o + 53], w = halfW + PLATE;
        const ax = Math.abs(L[0] - cx);
        if (ax < halfW && (this.maskAt(o, L[1], L[2]) & 2) !== 0) shield = true;
        if (ax > w + R || L[1] < D[o + 60] - R || L[1] > D[o + 61] + R || L[2] < D[o + 62] - R || L[2] > D[o + 63] + R) continue;
        N[0] = 0; N[1] = 0; N[2] = 0;
        let pen = 0;
        if (ax < w) {
          const d = this.distAt(o, L[1], L[2]);
          if (d < R) {
            const s = D[o + 56];
            let gy = this.distAt(o, L[1] + s, L[2]) - this.distAt(o, L[1] - s, L[2]);
            let gz = this.distAt(o, L[1], L[2] + s) - this.distAt(o, L[1], L[2] - s);
            const gl = Math.sqrt(gy * gy + gz * gz);
            if (gl > 1e-6) {
              gy /= gl; gz /= gl;
              const push = R - d;
              L[1] += gy * push; L[2] += gz * push;
              pen = push; N[0] = 0; N[1] = gy; N[2] = gz;
            }
          }
        }
        const m = this.maskAt(o, L[1], L[2]);
        const inProf = (m & 1) !== 0, inHull = (m & 2) !== 0;
        if (D[o + 59] < 0.5 && inHull && ax > halfW - R && ax < w + R) {
          let sgn = Math.sign(L[0] - cx);
          if (sgn === 0) sgn = 1;
          const insideSide = ax < halfW + PLATE * 0.5;
          const tgt = insideSide ? halfW - R : w + R;
          const push = Math.abs(ax - tgt);
          L[0] = cx + sgn * tgt;
          if (push > pen) { pen = push; N[0] = insideSide ? -sgn : sgn; N[1] = 0; N[2] = 0; }
        } else if (inHull && !inProf && ax < halfW && this.distAt(o, L[1], L[2]) >= R) {
          this.pushOut(o, L[1], L[2]);
          const d = this.po[0];
          if (d > 0 && d < 0.5) {
            L[1] += this.po[1] * (d + R); L[2] += this.po[2] * (d + R);
            if (d + R > pen) { pen = d + R; N[0] = 0; N[1] = this.po[1]; N[2] = this.po[2]; }
          }
        }
        if (pen <= 0) continue;
        this.rub(o, pen);
      }
      if (!shield) {
        for (let b = 0; b < this.nBed; b++) {
          const o = this.bedOff + (sub * this.nBed + b) * REC;
          const ex = x[0] - D[o + 48], ey = x[1] - D[o + 49], ez = x[2] - D[o + 50];
          if (ex * ex + ey * ey + ez * ez > D[o + 51] * D[o + 51]) continue;
          this.toLocal(o);
          const halfW = D[o + 52], zTail = D[o + 53], zFront = D[o + 55];
          const bottomY = D[o + 58], wallTop = D[o + 59], frontTop = D[o + 60], wall = D[o + 61];
          const ax = Math.abs(L[0]);
          const outW = halfW + wall;
          if (ax > outW + R || L[2] < zTail - R || L[2] > zFront + wall + R || L[1] < bottomY - underFloor) continue;
          N[0] = 0; N[1] = 0; N[2] = 0;
          let pen = 0;
          let sgn = Math.sign(L[0]);
          if (sgn === 0) sgn = 1;
          if (ax < halfW && L[2] > zTail && L[2] < zFront) {
            shield = true;
            const surf = this.floorAt(o, L[2]) + this.heapAt(o, L[0], L[2]) + R;
            if (L[1] < surf) { pen = surf - L[1]; L[1] = surf; N[0] = 0; N[1] = 1; N[2] = 0; }
            if (L[1] < wallTop && ax > halfW - R) {
              const d = ax - (halfW - R);
              L[0] = sgn * (halfW - R);
              if (d > pen) { pen = d; N[0] = -sgn; N[1] = 0; N[2] = 0; }
            }
            if (L[1] < frontTop && L[2] > zFront - R) {
              const d = L[2] - (zFront - R);
              L[2] = zFront - R;
              if (d > pen) { pen = d; N[0] = 0; N[1] = 0; N[2] = -1; }
            }
          } else if (L[1] < wallTop && L[1] > bottomY - R && L[2] > zTail - R) {
            if (ax >= halfW && ax < outW + R) {
              pen = outW + R - ax; L[0] = sgn * (outW + R); N[0] = sgn; N[1] = 0; N[2] = 0;
            } else if (L[2] >= zFront && L[1] < frontTop) {
              pen = zFront + wall + R - L[2]; L[2] = zFront + wall + R; N[0] = 0; N[1] = 0; N[2] = 1;
            }
          }
          if (pen <= 0) continue;
          this.rub(o, pen);
        }
      }
      if (!shield) {
        const hgt = this.heightAt(x[0], x[2]);
        if (x[1] - R < hgt) {
          const e = tCell;
          let nx = this.heightAt(x[0] - e, x[2]) - this.heightAt(x[0] + e, x[2]), ny = 2 * e;
          let nz = this.heightAt(x[0], x[2] - e) - this.heightAt(x[0], x[2] + e);
          const nl = Math.sqrt(nx * nx + ny * ny + nz * nz);
          nx /= nl; ny /= nl; nz /= nl;
          const pen = (hgt + R - x[1]) * ny;
          x[0] += nx * pen; x[1] += ny * pen; x[2] += nz * pen;
          let rx = x[0] - p[0], ry = x[1] - p[1], rz = x[2] - p[2];
          const rn = rx * nx + ry * ny + rz * nz;
          if (rn > 0) { p[0] += nx * rn; p[1] += ny * rn; p[2] += nz * rn; }
          rx -= rn * nx; ry -= rn * ny; rz -= rn * nz;
          const rt = Math.sqrt(rx * rx + ry * ry + rz * rz);
          if (rt > 1e-9) {
            const kk = rt < muG * pen ? 1 : Math.min(1, (muK * pen) / rt);
            x[0] -= rx * kk; x[1] -= ry * kk; x[2] -= rz * kk;
          }
        }
      }
      X[o4] = x[0]; X[o4 + 1] = x[1]; X[o4 + 2] = x[2];
      P[o4] = p[0]; P[o4 + 1] = p[1]; P[o4 + 2] = p[2];
    }
  }

  /** Velocities from the substep's motion (capped), and every grain ages (own grains and ghosts alike). */
  finish(h: number) {
    const { X, P, V } = this, { vMax, vFresh, dvMax } = this.prm, L = this.m + this.g;
    for (let i = 0; i < L; i++) {
      const o = i * 4;
      let vx = (X[o] - P[o]) / h, vy = (X[o + 1] - P[o + 1]) / h, vz = (X[o + 2] - P[o + 2]) / h;
      const cap = Math.min(X[o + 3] < 0.2 ? vFresh + 2 : vMax, P[o + 3] + dvMax);
      const sp = Math.sqrt(vx * vx + vy * vy + vz * vz);
      if (sp > cap) { const f = cap / sp; vx *= f; vy *= f; vz *= f; }
      V[o] = vx; V[o + 1] = vy; V[o + 2] = vz; V[o + 3] = 0;
      X[o + 3] += h;
    }
  }
}
