import { Terrain, N } from '../terrain';

/**
 * The soil grains' solver on the GPU (WebGPU compute).
 *
 * Each physics step the CPU sends: the edits it made to the grain list since the last step
 * (grains added, removed, velocities set), the buckets' and truck beds' poses per substep, the
 * heaps in the beds and any ground that changed. The GPU then runs the whole position-based
 * solver: it sorts the grains into a spatial hash (a counting sort), and per substep resolves
 * grain-on-grain contacts with Coulomb friction (Jacobi iterations, all grains at once), the
 * buckets' shells and cavities, the beds and the ground, and derives the new velocities.
 *
 * Positions and velocities come back asynchronously (a step or two late) into the CPU's copy,
 * which keeps the game logic: which grains are in which bucket, which merge back into the ground.
 * The CPU replays its edits since the step the copy shows, so both sides agree on every index.
 */

/** Per-bucket and per-bed record in the step data (floats): mk, mkPrev, inv, centre, a, b, c, d. */
export const REC = 68;
/** Edit ops: 12 floats each (type, i, j, 0 | x, y, z, 0 | vx, vy, vz, 0). */
export const OP = 12;
export const OP_ADD = 1, OP_MOVE = 2, OP_SETV = 3;
/** A grain spilling over a lip: its current velocity (on the GPU, not a stale copy) is held to
 * at most (vx) across the ground and no upward speed. */
export const OP_SPILL = 4;

const HASH = 1 << 16;
/** Most substeps in one step (a step can carry the time of steps the GPU was too busy to take). */
export const MAX_SUB = 8;
const STAGING = 6;
/** Steps queued on the GPU before the game holds back (the next step then carries their time). */
const MAX_BEHIND = 4;

export interface GpuParams {
  max: number; R: number; cellS: number; gy: number;
  muS: number; muK: number; muG: number; omega: number;
  vMax: number; vFresh: number; dvMax: number; damp: number;
  plate: number; underFloor: number; iters: number;
}

export interface Snapshot { seq: number; n: number; x: Float32Array; v: Float32Array }

function shader(c: GpuParams) {
  const MAX = c.max;
  return /* wgsl */ `
const MAX: u32 = ${MAX}u;
const HASH: u32 = ${HASH}u;
const RANK: u32 = ${4 * MAX}u;
const SORTED: u32 = ${5 * MAX}u;
const STARTS: u32 = ${6 * MAX}u;
const PLATE: f32 = ${c.plate};
const UNDER_FLOOR: f32 = ${c.underFloor};

struct Params {
  n: u32, sub: u32, nB: u32, nBed: u32,
  h: f32, R: f32, cellS: f32, gy: f32,
  muS: f32, muK: f32, muG: f32, omega: f32,
  vMax: f32, vFresh: f32, dvMax: f32, nOps: u32,
  tN: f32, tV: u32, tCell: f32, tHalf: f32,
  bkOff: u32, bedOff: u32, bedHOff: u32, opsOff: u32,
  damp: f32, p0: f32, p1: f32, p2: f32,
};
@group(0) @binding(0) var<uniform> P: Params;
// Grain state: positions (w: age) | previous positions (w: speed before the solve) | velocities | scratch.
@group(0) @binding(1) var<storage, read_write> S: array<vec4f>;
// Cell of each grain (xyz, hash) | rank in its cell | grains sorted by cell | first sorted index per cell.
@group(0) @binding(2) var<storage, read_write> I: array<u32>;
@group(0) @binding(3) var<storage, read_write> C: array<atomic<u32>>;
// Bucket shapes: distance fields, cavity/outline masks, outlines.
@group(0) @binding(4) var<storage, read> F: array<f32>;
// This step: bucket and bed records per substep, bed heaps, edit ops.
@group(0) @binding(5) var<storage, read> D: array<f32>;
// Ground heights per terrain vertex.
@group(0) @binding(6) var<storage, read> H: array<f32>;

fn hashc(c: vec3i) -> u32 {
  let u = bitcast<vec3u>(c);
  return ((u.x * 73856093u) ^ (u.y * 19349663u) ^ (u.z * 83492791u)) & (HASH - 1u);
}
fn cellOf(i: u32) -> vec3i { return vec3i(bitcast<i32>(I[4u * i]), bitcast<i32>(I[4u * i + 1u]), bitcast<i32>(I[4u * i + 2u])); }

@compute @workgroup_size(1) fn edits() {
  for (var k = 0u; k < P.nOps; k++) {
    let o = P.opsOff + k * ${OP}u;
    let t = u32(D[o]); let i = u32(D[o + 1u]); let j = u32(D[o + 2u]);
    if (t == ${OP_ADD}u) {
      let x = vec4f(D[o + 4u], D[o + 5u], D[o + 6u], 0.0);
      S[i] = x; S[MAX + i] = x; S[2u * MAX + i] = vec4f(D[o + 8u], D[o + 9u], D[o + 10u], 0.0);
    } else if (t == ${OP_MOVE}u) {
      S[i] = S[j]; S[MAX + i] = S[MAX + j]; S[2u * MAX + i] = S[2u * MAX + j];
    } else if (t == ${OP_SETV}u) {
      S[2u * MAX + i] = vec4f(D[o + 8u], D[o + 9u], D[o + 10u], 0.0);
    } else if (t == ${OP_SPILL}u) {
      var v = S[2u * MAX + i].xyz;
      let hs = length(v.xz);
      if (hs > D[o + 8u]) { v = vec3f(v.x * D[o + 8u] / hs, v.y, v.z * D[o + 8u] / hs); }
      v.y = min(v.y, 0.0);
      S[2u * MAX + i] = vec4f(v, 0.0);
    }
  }
}

@compute @workgroup_size(256) fn clearCounts(@builtin(global_invocation_id) g: vec3u) {
  if (g.x < HASH) { atomicStore(&C[g.x], 0u); }
}

@compute @workgroup_size(64) fn predict(@builtin(global_invocation_id) g: vec3u) {
  let i = g.x;
  if (i >= P.n) { return; }
  var v = S[2u * MAX + i].xyz;
  v.y += P.gy * P.h;
  v *= P.damp;
  let x0 = S[i];
  S[MAX + i] = vec4f(x0.xyz, length(v));
  let x = x0.xyz + v * P.h;
  S[i] = vec4f(x, x0.w);
  S[2u * MAX + i] = vec4f(v, 0.0);
  let c = vec3i(floor(x / P.cellS));
  let hh = hashc(c);
  I[4u * i] = bitcast<u32>(c.x); I[4u * i + 1u] = bitcast<u32>(c.y); I[4u * i + 2u] = bitcast<u32>(c.z); I[4u * i + 3u] = hh;
  I[RANK + i] = atomicAdd(&C[hh], 1u);
}

var<workgroup> part: array<u32, 256>;
@compute @workgroup_size(256) fn scan(@builtin(local_invocation_id) l: vec3u) {
  let per = HASH / 256u;
  let b = l.x * per;
  var s = 0u;
  for (var k = 0u; k < per; k++) { s += atomicLoad(&C[b + k]); }
  part[l.x] = s;
  workgroupBarrier();
  for (var off = 1u; off < 256u; off = off << 1u) {
    var t = 0u;
    if (l.x >= off) { t = part[l.x - off]; }
    workgroupBarrier();
    part[l.x] += t;
    workgroupBarrier();
  }
  var run = part[l.x] - s;
  for (var k = 0u; k < per; k++) { I[STARTS + b + k] = run; run += atomicLoad(&C[b + k]); }
}

@compute @workgroup_size(64) fn scatter(@builtin(global_invocation_id) g: vec3u) {
  let i = g.x;
  if (i >= P.n) { return; }
  let hh = I[4u * i + 3u];
  I[SORTED + I[STARTS + hh] + I[RANK + i]] = i;
}

// Grain on grain: non-penetration and static / kinetic friction, every contact of a grain at once,
// averaged (Jacobi with over-relaxation).
@compute @workgroup_size(64) fn contacts(@builtin(global_invocation_id) g: vec3u) {
  let i = g.x;
  if (i >= P.n) { return; }
  let xi4 = S[i];
  let xi = xi4.xyz;
  let pi = S[MAX + i].xyz;
  let ci = cellOf(i);
  let d0 = 2.0 * P.R;
  var dx = vec3f(0.0);
  var cnt = 0.0;
  for (var a = -1; a <= 1; a++) {
    for (var b = -1; b <= 1; b++) {
      for (var c = -1; c <= 1; c++) {
        let cc = ci + vec3i(a, b, c);
        let hh = hashc(cc);
        let st = I[STARTS + hh];
        let en = st + atomicLoad(&C[hh]);
        for (var k = st; k < en; k++) {
          let j = I[SORTED + k];
          if (j == i) { continue; }
          if (any(cellOf(j) != cc)) { continue; }
          let xj = S[j].xyz;
          var nrm = xj - xi;
          let d2 = dot(nrm, nrm);
          if (d2 >= d0 * d0 || d2 < 1e-12) { continue; }
          let d = sqrt(d2);
          nrm = nrm / d;
          let pen = d0 - d;
          var corr = -nrm * (pen * 0.5);
          var r = (xj - S[MAX + j].xyz) - (xi - pi);
          r = r - dot(r, nrm) * nrm;
          let rt = length(r);
          if (rt > 1e-9) {
            let kk = select(min(1.0, P.muK * pen / rt), 1.0, rt < P.muS * pen);
            corr += r * (kk * 0.5);
          }
          dx += corr;
          cnt += 1.0;
        }
      }
    }
  }
  var o = xi;
  if (cnt > 0.0) { o = xi + dx * min(1.0, P.omega / cnt); }
  S[3u * MAX + i] = vec4f(o, xi4.w);
}

fn m4(o: u32) -> mat4x4f {
  return mat4x4f(D[o], D[o + 1u], D[o + 2u], D[o + 3u], D[o + 4u], D[o + 5u], D[o + 6u], D[o + 7u],
    D[o + 8u], D[o + 9u], D[o + 10u], D[o + 11u], D[o + 12u], D[o + 13u], D[o + 14u], D[o + 15u]);
}
fn v4(o: u32) -> vec4f { return vec4f(D[o], D[o + 1u], D[o + 2u], D[o + 3u]); }

struct Rec { mk: mat4x4f, mp: mat4x4f, inv: mat4x4f, ce: vec4f, a: vec4f, b: vec4f, c: vec4f, d: vec4f };
fn rec(o: u32) -> Rec {
  return Rec(m4(o), m4(o + 16u), m4(o + 32u), v4(o + 48u), v4(o + 52u), v4(o + 56u), v4(o + 60u), v4(o + 64u));
}

// Bucket record: a = (cx, halfW, gy0, gz0), b = (res, gw, gh, open), c = (y0, y1, z0, z1),
// d = (field offset, outline offset, outline points, mouth edge).
fn distAt(k: Rec, y: f32, z: f32) -> f32 {
  let fy = (y - k.a.z) / k.b.x;
  let fz = (z - k.a.w) / k.b.x;
  let iy = i32(floor(fy)); let iz = i32(floor(fz));
  let gw = i32(k.b.y); let gh = i32(k.b.z);
  if (iy < 0 || iz < 0 || iy >= gw - 1 || iz >= gh - 1) { return 1.0; }
  let ty = fy - f32(iy); let tz = fz - f32(iz);
  let c = u32(k.d.x) + u32(iz * gw + iy);
  let W = u32(gw);
  return (F[c] * (1.0 - ty) + F[c + 1u] * ty) * (1.0 - tz) + (F[c + W] * (1.0 - ty) + F[c + W + 1u] * ty) * tz;
}
// bit 1: inside the cavity; bit 2: inside the outline.
fn maskAt(k: Rec, y: f32, z: f32) -> u32 {
  let iy = i32(floor((y - k.a.z) / k.b.x + 0.5));
  let iz = i32(floor((z - k.a.w) / k.b.x + 0.5));
  let gw = i32(k.b.y); let gh = i32(k.b.z);
  if (iy < 0 || iz < 0 || iy >= gw || iz >= gh) { return 0u; }
  return u32(F[u32(k.d.x) + u32(gw * gh) + u32(iz * gw + iy)]);
}
fn pushOut(k: Rec, y: f32, z: f32) -> vec3f {
  var best = 1e9;
  var o = vec2f(0.0);
  let hn = u32(k.d.z); let ho = u32(k.d.y); let me = u32(k.d.w);
  for (var e = 0u; e < hn; e++) {
    if (e == me) { continue; }
    let e2 = (e + 1u) % hn;
    let p = vec2f(F[ho + 2u * e], F[ho + 2u * e + 1u]);
    let q = vec2f(F[ho + 2u * e2], F[ho + 2u * e2 + 1u]);
    let ed = q - p;
    let l = length(ed);
    if (l < 1e-6) { continue; }
    let nrm = vec2f(ed.y / l, -ed.x / l);
    let d = -((y - p.x) * nrm.x + (z - p.y) * nrm.y);
    if (d < best) { best = d; o = nrm; }
  }
  return vec3f(best, o);
}

// Bed record: a = (halfW, zTail, zRamp, zFront), b = (floorY, lipY, bottomY, wallTop),
// c = (frontTop, wall, cell x, cell z), d = (heap offset, nx, nz, 0).
fn floorAt(k: Rec, z: f32) -> f32 {
  if (z >= k.a.z) { return k.b.x; }
  return k.b.x + (k.b.y - k.b.x) * (k.a.z - max(z, k.a.y)) / (k.a.z - k.a.y);
}
fn heapAt(k: Rec, x: f32, z: f32) -> f32 {
  let nx = k.d.y; let nz = k.d.z;
  let fx = clamp((x + k.a.x) / k.c.z - 0.5, 0.0, nx - 1.0);
  let fz = clamp((z - k.a.y) / k.c.w - 0.5, 0.0, nz - 1.0);
  let x0 = min(nx - 2.0, floor(fx)); let z0 = min(nz - 2.0, floor(fz));
  let tx = fx - x0; let tz = fz - z0;
  let n = u32(nx);
  let o = P.bedHOff + u32(k.d.x) + u32(z0) * n + u32(x0);
  return (D[o] * (1.0 - tx) + D[o + 1u] * tx) * (1.0 - tz) + (D[o + n] * (1.0 - tx) + D[o + n + 1u] * tx) * tz;
}

fn heightAt(x: f32, z: f32) -> f32 {
  let gx = clamp((x + P.tHalf) / P.tCell, 0.0, P.tN - 1e-3);
  let gz = clamp((z + P.tHalf) / P.tCell, 0.0, P.tN - 1e-3);
  let ix = floor(gx); let iz = floor(gz);
  let fx = gx - ix; let fz = gz - iz;
  let i = u32(iz) * P.tV + u32(ix);
  return (H[i] * (1.0 - fx) + H[i + 1u] * fx) * (1.0 - fz) + (H[i + P.tV] * (1.0 - fx) + H[i + P.tV + 1u] * fx) * fz;
}

// After a solid pushed the grain to wNow (its point on the solid moved from wPrev): earth does not
// bounce off the solid, and rubs on it with Coulomb friction.
fn rub(x: ptr<function, vec3f>, p: ptr<function, vec3f>, wNow: vec3f, wPrev: vec3f, nn: vec3f, pen: f32) {
  *x = wNow;
  var r = (*x - *p) - (wNow - wPrev);
  let rn = dot(r, nn);
  if (rn > 0.0) { *p = *p + nn * rn; }
  r = r - rn * nn;
  let rt = length(r);
  if (rt < 1e-9) { return; }
  let kk = select(min(1.0, P.muK * pen / rt), 1.0, rt < P.muS * pen);
  *x = *x - r * kk;
}

// Buckets, beds and the ground, for each grain in turn.
@compute @workgroup_size(64) fn boundary(@builtin(global_invocation_id) g: vec3u) {
  let i = g.x;
  if (i >= P.n) { return; }
  let x4 = S[3u * MAX + i];
  var x = x4.xyz;
  var p = S[MAX + i].xyz;
  let R = P.R;
  var shield = false;
  for (var b = 0u; b < P.nB; b++) {
    let k = rec(P.bkOff + (P.sub * P.nB + b) * ${REC}u);
    let e = x - k.ce.xyz;
    if (dot(e, e) > k.ce.w * k.ce.w) { continue; }
    var loc = (k.inv * vec4f(x, 1.0)).xyz;
    let cx = k.a.x; let halfW = k.a.y; let w = halfW + PLATE;
    let ax = abs(loc.x - cx);
    if (ax < halfW && (maskAt(k, loc.y, loc.z) & 2u) != 0u) { shield = true; }
    if (ax > w + R || loc.y < k.c.x - R || loc.y > k.c.y + R || loc.z < k.c.z - R || loc.z > k.c.w + R) { continue; }
    var nrm = vec3f(0.0);
    var pen = 0.0;
    if (ax < w) {
      let d = distAt(k, loc.y, loc.z);
      if (d < R) {
        let s = k.b.x;
        var gr = vec2f(distAt(k, loc.y + s, loc.z) - distAt(k, loc.y - s, loc.z), distAt(k, loc.y, loc.z + s) - distAt(k, loc.y, loc.z - s));
        let gl = length(gr);
        if (gl > 1e-6) {
          gr = gr / gl;
          let push = R - d;
          loc = vec3f(loc.x, loc.y + gr.x * push, loc.z + gr.y * push);
          pen = push; nrm = vec3f(0.0, gr.x, gr.y);
        }
      }
    }
    let m = maskAt(k, loc.y, loc.z);
    let inProf = (m & 1u) != 0u;
    let inHull = (m & 2u) != 0u;
    if (k.b.w < 0.5 && inHull && ax > halfW - R && ax < w + R) {
      var sgn = sign(loc.x - cx);
      if (sgn == 0.0) { sgn = 1.0; }
      let insideSide = ax < halfW + PLATE * 0.5;
      let tgt = select(w + R, halfW - R, insideSide);
      let push = abs(ax - tgt);
      loc.x = cx + sgn * tgt;
      if (push > pen) { pen = push; nrm = vec3f(select(sgn, -sgn, insideSide), 0.0, 0.0); }
    } else if (inHull && !inProf && ax < halfW && distAt(k, loc.y, loc.z) >= R) {
      let po = pushOut(k, loc.y, loc.z);
      let d = po.x;
      if (d > 0.0 && d < 0.5) {
        loc = vec3f(loc.x, loc.y + po.y * (d + R), loc.z + po.z * (d + R));
        if (d + R > pen) { pen = d + R; nrm = vec3f(0.0, po.y, po.z); }
      }
    }
    if (pen <= 0.0) { continue; }
    let wNow = (k.mk * vec4f(loc, 1.0)).xyz;
    let wPrev = (k.mp * vec4f(loc, 1.0)).xyz;
    let nn = normalize((k.mk * vec4f(nrm, 0.0)).xyz);
    rub(&x, &p, wNow, wPrev, nn, pen);
  }
  if (!shield) {
    for (var b = 0u; b < P.nBed; b++) {
      let k = rec(P.bedOff + (P.sub * P.nBed + b) * ${REC}u);
      let e = x - k.ce.xyz;
      if (dot(e, e) > k.ce.w * k.ce.w) { continue; }
      var loc = (k.inv * vec4f(x, 1.0)).xyz;
      let halfW = k.a.x; let zTail = k.a.y; let zFront = k.a.w;
      let bottomY = k.b.z; let wallTop = k.b.w; let frontTop = k.c.x; let wall = k.c.y;
      let ax = abs(loc.x);
      let outW = halfW + wall;
      if (ax > outW + R || loc.z < zTail - R || loc.z > zFront + wall + R || loc.y < bottomY - UNDER_FLOOR) { continue; }
      var nrm = vec3f(0.0);
      var pen = 0.0;
      var sgn = sign(loc.x);
      if (sgn == 0.0) { sgn = 1.0; }
      if (ax < halfW && loc.z > zTail && loc.z < zFront) {
        shield = true;
        let surf = floorAt(k, loc.z) + heapAt(k, loc.x, loc.z) + R;
        if (loc.y < surf) { pen = surf - loc.y; loc.y = surf; nrm = vec3f(0.0, 1.0, 0.0); }
        if (loc.y < wallTop && ax > halfW - R) {
          let d = ax - (halfW - R);
          loc.x = sgn * (halfW - R);
          if (d > pen) { pen = d; nrm = vec3f(-sgn, 0.0, 0.0); }
        }
        if (loc.y < frontTop && loc.z > zFront - R) {
          let d = loc.z - (zFront - R);
          loc.z = zFront - R;
          if (d > pen) { pen = d; nrm = vec3f(0.0, 0.0, -1.0); }
        }
      } else if (loc.y < wallTop && loc.y > bottomY - R && loc.z > zTail - R) {
        if (ax >= halfW && ax < outW + R) {
          pen = outW + R - ax; loc.x = sgn * (outW + R); nrm = vec3f(sgn, 0.0, 0.0);
        } else if (loc.z >= zFront && loc.y < frontTop) {
          pen = zFront + wall + R - loc.z; loc.z = zFront + wall + R; nrm = vec3f(0.0, 0.0, 1.0);
        }
      }
      if (pen <= 0.0) { continue; }
      let wNow = (k.mk * vec4f(loc, 1.0)).xyz;
      let wPrev = (k.mp * vec4f(loc, 1.0)).xyz;
      let nn = normalize((k.mk * vec4f(nrm, 0.0)).xyz);
      rub(&x, &p, wNow, wPrev, nn, pen);
    }
  }
  if (!shield) {
    let hgt = heightAt(x.x, x.z);
    if (x.y - R < hgt) {
      let e = P.tCell;
      var n = vec3f(heightAt(x.x - e, x.z) - heightAt(x.x + e, x.z), 2.0 * e, heightAt(x.x, x.z - e) - heightAt(x.x, x.z + e));
      n = normalize(n);
      let pen = (hgt + R - x.y) * n.y;
      x = x + n * pen;
      var r = x - p;
      let rn = dot(r, n);
      if (rn > 0.0) { p = p + n * rn; }
      r = r - rn * n;
      let rt = length(r);
      if (rt > 1e-9) {
        let kk = select(min(1.0, P.muK * pen / rt), 1.0, rt < P.muG * pen);
        x = x - r * kk;
      }
    }
  }
  S[i] = vec4f(x, x4.w);
  S[MAX + i] = vec4f(p, S[MAX + i].w);
}

@compute @workgroup_size(64) fn finish(@builtin(global_invocation_id) g: vec3u) {
  let i = g.x;
  if (i >= P.n) { return; }
  let x = S[i];
  let p = S[MAX + i];
  var v = (x.xyz - p.xyz) / P.h;
  let cap = min(select(P.vMax, P.vFresh + 2.0, x.w < 0.2), p.w + P.dvMax);
  let sp = length(v);
  if (sp > cap) { v = v * (cap / sp); }
  S[2u * MAX + i] = vec4f(v, 0.0);
  S[i] = vec4f(x.xyz, x.w + P.h);
}
`;
}

export class GpuGrains {
  readonly max: number;
  private S: GPUBuffer; private I: GPUBuffer; private C: GPUBuffer;
  private F: GPUBuffer; private D: GPUBuffer; private H: GPUBuffer;
  private params: GPUBuffer[] = [];
  private groups: GPUBindGroup[] = [];
  private layout: GPUBindGroupLayout;
  private pipes: Record<string, GPUComputePipeline> = {};
  private paramData = new ArrayBuffer(112);
  private pf = new Float32Array(this.paramData);
  private pu = new Uint32Array(this.paramData);
  private dCap = 0;
  private heights: Float32Array;
  private staging: { buf: GPUBuffer; busy: boolean }[] = [];
  private behind = 0;
  private seq = 0;
  /** The newest positions and velocities read back, for the CPU's copy (taken by takeSnapshot). */
  private snap: Snapshot | null = null;
  /** Sequence number of the newest read-back kept: older ones arriving late are dropped. */
  private newest = 0;
  /** Steps dropped because the GPU fell behind (for the HUD / tests). */
  dropped = 0;
  /** The device was lost (driver reset, GPU removed): the CPU solver takes over. */
  lost = false;
  readonly V = N + 1;

  constructor(readonly device: GPUDevice, private terrain: Terrain, readonly cfg: GpuParams) {
    const d = device, MAX = cfg.max;
    device.lost.then(() => { if (!this.retired) this.lost = true; });
    this.max = MAX;
    const st = GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST | GPUBufferUsage.COPY_SRC;
    this.S = d.createBuffer({ size: 4 * MAX * 16, usage: st });
    this.I = d.createBuffer({ size: (6 * MAX + HASH) * 4, usage: st });
    this.C = d.createBuffer({ size: HASH * 4, usage: st });
    this.F = d.createBuffer({ size: 16, usage: st });
    this.D = this.makeD(1 << 16);
    this.heights = new Float32Array(this.V * this.V);
    for (let i = 0; i < this.heights.length; i++) this.heights[i] = terrain.height(i);
    this.H = d.createBuffer({ size: this.heights.byteLength, usage: st });
    d.queue.writeBuffer(this.H, 0, this.heights);
    for (let s = 0; s < MAX_SUB; s++) this.params.push(d.createBuffer({ size: 112, usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST }));
    for (let k = 0; k < STAGING; k++) {
      this.staging.push({ buf: d.createBuffer({ size: 2 * MAX * 16, usage: GPUBufferUsage.MAP_READ | GPUBufferUsage.COPY_DST }), busy: false });
    }
    const ent = (b: number, type: GPUBufferBindingType): GPUBindGroupLayoutEntry => ({ binding: b, visibility: GPUShaderStage.COMPUTE, buffer: { type } });
    this.layout = d.createBindGroupLayout({
      entries: [ent(0, 'uniform'), ent(1, 'storage'), ent(2, 'storage'), ent(3, 'storage'),
        ent(4, 'read-only-storage'), ent(5, 'read-only-storage'), ent(6, 'read-only-storage')],
    });
    const module = d.createShaderModule({ code: shader(cfg) });
    module.getCompilationInfo().then((info) => {
      for (const m of info.messages) if (m.type === 'error') console.error(`grains shader ${m.lineNum}:${m.linePos} ${m.message}`);
    });
    const pl = d.createPipelineLayout({ bindGroupLayouts: [this.layout] });
    for (const e of ['edits', 'clearCounts', 'predict', 'scan', 'scatter', 'contacts', 'boundary', 'finish']) {
      this.pipes[e] = d.createComputePipeline({ layout: pl, compute: { module, entryPoint: e } });
    }
    this.rebind();
  }

  private makeD(floats: number) {
    this.dCap = floats;
    return this.device.createBuffer({ size: floats * 4, usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST });
  }

  private rebind() {
    this.groups = this.params.map((pb) => this.device.createBindGroup({
      layout: this.layout,
      entries: [pb, this.S, this.I, this.C, this.F, this.D, this.H].map((buffer, binding) => ({ binding, resource: { buffer } })),
    }));
  }

  /** The buckets' measured shapes (distance fields, masks, outlines), packed. */
  setShapes(data: Float32Array) {
    this.F.destroy();
    this.F = this.device.createBuffer({ size: Math.max(16, data.byteLength), usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST });
    this.device.queue.writeBuffer(this.F, 0, data);
    this.rebind();
  }

  /** Ground that changed since the last step goes up to the GPU (whole rows of the rectangle). */
  private syncGround() {
    const r = this.terrain.takeGpuRect();
    if (!r) return;
    const V = this.V, T = this.terrain, h = this.heights;
    const z0 = Math.max(0, r[1]), z1 = Math.min(V - 1, r[3]);
    const x0 = Math.max(0, r[0]), x1 = Math.min(V - 1, r[2]);
    for (let z = z0; z <= z1; z++) for (let x = x0; x <= x1; x++) { const i = z * V + x; h[i] = T.height(i); }
    this.device.queue.writeBuffer(this.H, z0 * V * 4, h, z0 * V, (z1 - z0 + 1) * V);
  }

  /** Is the GPU too far behind to take another step? */
  get busy() { return this.behind >= MAX_BEHIND; }

  /**
   * One physics step on the GPU. `data` holds the step data laid out as the offsets say: bucket
   * records per substep, bed records per substep, bed heaps, then `nOps` edit ops. Returns the
   * sequence number of the step (its read-back carries it), or -1 if the GPU was too far behind
   * (nothing was done).
   */
  step(o: { n: number; h: number; substeps: number; nB: number; nBed: number; nOps: number;
    data: Float32Array; len: number; bkOff: number; bedOff: number; bedHOff: number; opsOff: number }): number {
    if (this.busy) { this.dropped++; return -1; }
    const d = this.device, c = this.cfg;
    this.syncGround();
    if (o.len > this.dCap) { this.D.destroy(); this.D = this.makeD(Math.max(o.len, this.dCap * 2)); this.rebind(); }
    if (o.len > 0) d.queue.writeBuffer(this.D, 0, o.data, 0, o.len);
    const pf = this.pf, pu = this.pu;
    pu[0] = o.n; pu[2] = o.nB; pu[3] = o.nBed;
    pf[4] = o.h; pf[5] = c.R; pf[6] = c.cellS; pf[7] = c.gy;
    pf[8] = c.muS; pf[9] = c.muK; pf[10] = c.muG; pf[11] = c.omega;
    pf[12] = c.vMax; pf[13] = c.vFresh; pf[14] = c.dvMax; pu[15] = o.nOps;
    pf[16] = N; pu[17] = this.V; pf[18] = this.terrain.cellSize; pf[19] = this.terrain.half;
    pu[20] = o.bkOff; pu[21] = o.bedOff; pu[22] = o.bedHOff; pu[23] = o.opsOff;
    pf[24] = c.damp;
    const subs = Math.min(MAX_SUB, o.substeps);
    for (let s = 0; s < subs; s++) { pu[1] = s; d.queue.writeBuffer(this.params[s], 0, this.paramData); }
    const enc = d.createCommandEncoder();
    const pass = enc.beginComputePass();
    const P = this.pipes;
    const groups = Math.ceil(o.n / 64);
    if (o.nOps > 0) { pass.setBindGroup(0, this.groups[0]); pass.setPipeline(P.edits); pass.dispatchWorkgroups(1); }
    if (o.n > 0) {
      for (let s = 0; s < subs; s++) {
        pass.setBindGroup(0, this.groups[s]);
        pass.setPipeline(P.clearCounts); pass.dispatchWorkgroups(HASH / 256);
        pass.setPipeline(P.predict); pass.dispatchWorkgroups(groups);
        pass.setPipeline(P.scan); pass.dispatchWorkgroups(1);
        pass.setPipeline(P.scatter); pass.dispatchWorkgroups(groups);
        for (let it = 0; it < c.iters; it++) {
          pass.setPipeline(P.contacts); pass.dispatchWorkgroups(groups);
          pass.setPipeline(P.boundary); pass.dispatchWorkgroups(groups);
        }
        pass.setPipeline(P.finish); pass.dispatchWorkgroups(groups);
      }
    }
    pass.end();
    const seq = ++this.seq;
    const stg = this.staging.find((s) => !s.busy);
    const n = o.n;
    if (stg && n > 0) {
      enc.copyBufferToBuffer(this.S, 0, stg.buf, 0, n * 16);
      enc.copyBufferToBuffer(this.S, 2 * this.max * 16, stg.buf, this.max * 16, n * 16);
    }
    d.queue.submit([enc.finish()]);
    this.behind++;
    d.queue.onSubmittedWorkDone().then(() => { this.behind--; });
    if (stg && n > 0) {
      stg.busy = true;
      stg.buf.mapAsync(GPUMapMode.READ).then(() => {
        const all = new Float32Array(stg.buf.getMappedRange());
        if (seq > this.newest) {
          this.newest = seq;
          this.snap = { seq, n, x: all.slice(0, n * 4), v: all.slice(this.max * 4, this.max * 4 + n * 4) };
        }
        stg.buf.unmap();
        stg.busy = false;
      }).catch(() => { stg.busy = false; });
    } else if (n === 0) {
      this.newest = seq;
      this.snap = { seq, n: 0, x: new Float32Array(0), v: new Float32Array(0) };
    }
    return seq;
  }

  /** Free the GPU memory (the solver moves to the CPU). The device itself stays for a switch back. */
  destroy() {
    this.retired = true;
    for (const b of [this.S, this.I, this.C, this.F, this.D, this.H, ...this.params, ...this.staging.map((s) => s.buf)]) b.destroy();
  }
  private retired = false;

  /** Sequence number of the last step sent. */
  get lastSeq() { return this.seq; }

  /** The newest read-back since the last call, or null. */
  takeSnapshot(): Snapshot | null {
    const s = this.snap;
    this.snap = null;
    return s;
  }

  /** Resolves once the GPU has finished every step sent so far and its read-backs are in. */
  async idle() {
    await this.device.queue.onSubmittedWorkDone();
    while (this.staging.some((s) => s.busy)) await new Promise((r) => setTimeout(r, 0));
  }
}
