import * as THREE from 'three';
import { rockGeometry } from './scenery';
import { rng } from './noise';

/**
 * Granular soil inside the bucket: a position-based dynamics (PBD) particle simulation.
 *
 * Each particle is a ~14 cm lump of soil. Particles fall under gravity, collide with each
 * other and with the bucket's real cavity (its cross-section profile, measured from the
 * bucket mesh, plus the two side plates), and carry Coulomb friction with separate static
 * and kinetic coefficients. That gives soil its character: it heaps at its angle of repose,
 * rides along with the bucket by wall friction, slides out when the bucket tips past it,
 * and only falls over the lip or off the sides of a heap when the physics puts it there.
 * Particles that leave the bucket are handed to the world (rigid-body clods).
 */

export const SOIL_R = 0.07; // particle radius (m)
/** Bulk soil volume one particle stands for: its share of a packed bed. */
export const SOIL_VOL = (2 * SOIL_R) ** 3;

const MAX = 480;
const MU_S = 0.85; // static friction (soil on soil / steel), ~40°
const MU_K = 0.55; // kinetic friction
const SUBSTEPS = 3;
const V_MAX = 7;
const ITERS = 3;
const G = new THREE.Vector3(0, -9.81, 0);
const TINTS = ['#9a4f2a', '#8a4426', '#ad5d32', '#7a3c21', '#b56a3e'].map((c) => new THREE.Color(c));

export class BucketSim {
  readonly mesh: THREE.InstancedMesh;
  private n = 0;
  private x = new Float32Array(MAX * 3); // world positions
  private p = new Float32Array(MAX * 3); // positions at the start of the substep
  private v = new Float32Array(MAX * 3);
  private look: { q: THREE.Quaternion; s: number; tint: number }[] = [];
  private r = rng(29);

  // Cavity in bucket-local space: x across the bucket; a 2D distance field of the shell's
  // cross-section in (y, z), the convex outline of that cross-section, and its open side.
  private cx = 0; private halfW = 0.5;
  private gy0 = 0; private gz0 = 0; private gw = 0; private gh = 0; private res = 0.025;
  private dist = new Float32Array(0); // distance to the nearest steel (m)
  private hull: THREE.Vector2[] = [];
  private cavity = new Uint8Array(0); // 1 where a grain can be inside the bucket
  private chordN = new THREE.Vector2(); // outward normal of the opening
  private chordD = 0; // opening line: dot(p, chordN) = chordD
  private lipEntry = new THREE.Vector3(); // where cut soil enters (inside the teeth)
  private ok = false;
  private spots: THREE.Vector3[] = [];
  /** Cut soil not yet making up a whole particle (m³). */
  private pending = 0;

  // Bucket transform at the start and end of the current step.
  private m0 = new THREE.Matrix4(); private m1 = new THREE.Matrix4();
  private pos0 = new THREE.Vector3(); private pos1 = new THREE.Vector3();
  private q0 = new THREE.Quaternion(); private q1 = new THREE.Quaternion();
  private started = false;

  // scratch
  private mk = new THREE.Matrix4(); private mkPrev = new THREE.Matrix4(); private inv = new THREE.Matrix4();
  private qk = new THREE.Quaternion(); private pk = new THREE.Vector3(); private one = new THREE.Vector3(1, 1, 1);
  private t1 = new THREE.Vector3(); private t2 = new THREE.Vector3(); private t3 = new THREE.Vector3();
  private grid = new Map<number, number[]>();

  constructor(scene: THREE.Scene, private bucket: THREE.Object3D, tip: THREE.Vector3, opening: THREE.Vector3) {
    this.measure(tip);
    void opening;
    this.mesh = new THREE.InstancedMesh(rockGeometry(41, 1, 0),
      new THREE.MeshStandardMaterial({ color: '#ffffff', roughness: 1, flatShading: true }), MAX);
    this.mesh.count = 0;
    this.mesh.castShadow = true; this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
    this.mesh.setColorAt(0, TINTS[0]);
    scene.add(this.mesh);
    for (let k = 0; k < MAX; k++) {
      this.look.push({
        q: new THREE.Quaternion().setFromEuler(new THREE.Euler(this.r() * 6, this.r() * 6, this.r() * 6)),
        s: SOIL_R * (1.25 + this.r() * 0.45), tint: Math.floor(this.r() * TINTS.length),
      });
    }
  }

  get count() { return this.n; }
  get volume() { return this.n * SOIL_VOL + this.pending; }

  /** Measure the cavity from the bucket's own geometry (bucket-local). */
  private measure(tip: THREE.Vector3) {
    this.bucket.updateWorldMatrix(true, true);
    const inv = this.bucket.matrixWorld.clone().invert();
    const tris: THREE.Vector3[] = [];
    let x0 = Infinity, x1 = -Infinity;
    const m = new THREE.Matrix4();
    this.bucket.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (!mesh.isMesh || (o as THREE.InstancedMesh).isInstancedMesh) return;
      m.multiplyMatrices(inv, mesh.matrixWorld);
      const g = mesh.geometry, pos = g.attributes.position as THREE.BufferAttribute;
      const idx = g.index;
      const cnt = idx ? idx.count : pos.count;
      for (let i = 0; i < cnt; i++) {
        const v = new THREE.Vector3().fromBufferAttribute(pos, idx ? idx.getX(i) : i).applyMatrix4(m);
        tris.push(v);
        x0 = Math.min(x0, v.x); x1 = Math.max(x1, v.x);
      }
    });
    this.cx = (x0 + x1) / 2;
    this.halfW = (x1 - x0) / 2 - 0.07; // inside the side plates
    // Cross-sections of the shell at a few stations across the bucket (not at the side plates).
    const segs: number[] = []; // y0, z0, y1, z1
    for (const f of [-0.3, -0.1, 0.1, 0.3]) {
      const xs = this.cx + f * (x1 - x0);
      for (let t = 0; t + 2 < tris.length; t += 3) {
        const P = [tris[t], tris[t + 1], tris[t + 2]];
        const hits: number[] = [];
        for (let e = 0; e < 3; e++) {
          const A = P[e], B = P[(e + 1) % 3];
          const da = A.x - xs, db = B.x - xs;
          if ((da < 0) !== (db < 0)) {
            const u = da / (da - db);
            hits.push(A.y + (B.y - A.y) * u, A.z + (B.z - A.z) * u);
          }
        }
        if (hits.length === 4) segs.push(...hits);
      }
    }
    if (segs.length < 40) return;
    let y0 = Infinity, y1 = -Infinity, z0 = Infinity, z1 = -Infinity;
    for (let k = 0; k < segs.length; k += 2) {
      y0 = Math.min(y0, segs[k]); y1 = Math.max(y1, segs[k]); z0 = Math.min(z0, segs[k + 1]); z1 = Math.max(z1, segs[k + 1]);
    }
    const pad = 0.6, res = this.res;
    this.gy0 = y0 - pad; this.gz0 = z0 - pad;
    this.gw = Math.ceil((y1 - y0 + 2 * pad) / res) + 1; this.gh = Math.ceil((z1 - z0 + 2 * pad) / res) + 1;
    const W = this.gw, H = this.gh;
    // Rasterise the steel, then a Euclidean distance transform (nearest-seed propagation).
    const ny = new Float32Array(W * H).fill(NaN), nz = new Float32Array(W * H).fill(NaN);
    const pts: THREE.Vector2[] = [];
    for (let k = 0; k < segs.length; k += 4) {
      const ay = segs[k], az = segs[k + 1], by = segs[k + 2], bz = segs[k + 3];
      const steps = Math.max(1, Math.ceil(Math.hypot(by - ay, bz - az) / (res * 0.5)));
      for (let q = 0; q <= steps; q++) {
        const y = ay + ((by - ay) * q) / steps, z = az + ((bz - az) * q) / steps;
        const iy = Math.round((y - this.gy0) / res), iz = Math.round((z - this.gz0) / res);
        const c = iz * W + iy;
        ny[c] = y; nz[c] = z;
        if (q === 0) pts.push(new THREE.Vector2(y, z));
      }
    }
    const pass = (iy: number, iz: number, dy: number, dz: number) => {
      const c = iz * W + iy, o = (iz + dz) * W + (iy + dy);
      if (Number.isNaN(ny[o])) return;
      const y = this.gy0 + iy * res, z = this.gz0 + iz * res;
      const dn = (ny[o] - y) ** 2 + (nz[o] - z) ** 2;
      if (Number.isNaN(ny[c]) || dn < (ny[c] - y) ** 2 + (nz[c] - z) ** 2) { ny[c] = ny[o]; nz[c] = nz[o]; }
    };
    for (let rep = 0; rep < 2; rep++) {
      for (let iz = 1; iz < H - 1; iz++) for (let iy = 1; iy < W - 1; iy++) { pass(iy, iz, -1, 0); pass(iy, iz, 0, -1); pass(iy, iz, -1, -1); pass(iy, iz, 1, -1); }
      for (let iz = H - 2; iz > 0; iz--) for (let iy = W - 2; iy > 0; iy--) { pass(iy, iz, 1, 0); pass(iy, iz, 0, 1); pass(iy, iz, 1, 1); pass(iy, iz, -1, 1); }
    }
    this.dist = new Float32Array(W * H);
    for (let iz = 0; iz < H; iz++) for (let iy = 0; iy < W; iy++) {
      const c = iz * W + iy;
      this.dist[c] = Number.isNaN(ny[c]) ? 1 : Math.hypot(ny[c] - (this.gy0 + iy * res), nz[c] - (this.gz0 + iz * res));
    }
    // Convex outline of the cross-section; its longest edge spans the open mouth.
    this.hull = convexHull(pts);
    let best = -1, bestLen = 0;
    for (let k = 0; k < this.hull.length; k++) {
      const l = this.hull[k].distanceTo(this.hull[(k + 1) % this.hull.length]);
      if (l > bestLen) { bestLen = l; best = k; }
    }
    const e0 = this.hull[best], e1 = this.hull[(best + 1) % this.hull.length];
    const c = new THREE.Vector2();
    for (const h of this.hull) c.add(h);
    c.divideScalar(this.hull.length);
    const d = e1.clone().sub(e0).normalize();
    this.chordN.set(-d.y, d.x);
    if (this.chordN.dot(e0.clone().sub(c)) < 0) this.chordN.negate();
    this.chordD = this.chordN.dot(e0);
    // Soil enters inside the teeth: from the mouth end nearest the tip, step in until clear of steel.
    const tipYZ = new THREE.Vector2(tip.y, tip.z);
    const lip = e0.distanceTo(tipYZ) < e1.distanceTo(tipYZ) ? e0 : e1;
    const other = lip === e0 ? e1 : e0;
    const e = lip.clone();
    for (let k = 0; k < 60; k++) {
      const q = lip.clone().lerp(other, 0.05 + k * 0.01).addScaledVector(this.chordN, -SOIL_R * 1.5);
      if (this.distAt(q.x, q.y) > SOIL_R * 1.3) { e.copy(q); break; }
    }
    this.lipEntry.set(this.cx, e.x, e.y);
    this.buildCavity(e0, e1);
    this.ok = true;
    this.buildSpots();
  }

  /** Distance from (y, z) to the shell's steel, bilinear; large outside the measured area. */
  private distAt(y: number, z: number) {
    const fy = (y - this.gy0) / this.res, fz = (z - this.gz0) / this.res;
    const iy = Math.floor(fy), iz = Math.floor(fz);
    if (iy < 0 || iz < 0 || iy >= this.gw - 1 || iz >= this.gh - 1) return 1;
    const W = this.gw, ty = fy - iy, tz = fz - iz, D = this.dist;
    const c = iz * W + iy;
    return (D[c] * (1 - ty) + D[c + 1] * ty) * (1 - tz) + (D[c + W] * (1 - ty) + D[c + W + 1] * ty) * tz;
  }

  /**
   * The cavity: flood the outside from the grid border, with the steel and the mouth
   * (the line across the opening) as walls. What the flood can't reach is inside the bucket.
   */
  private buildCavity(e0: THREE.Vector2, e1: THREE.Vector2) {
    const W = this.gw, H = this.gh, res = this.res;
    const wall = new Uint8Array(W * H);
    for (let c = 0; c < W * H; c++) if (this.dist[c] < res * 0.75) wall[c] = 1;
    const steps = Math.ceil(e0.distanceTo(e1) / (res * 0.3));
    for (let q = 0; q <= steps; q++) {
      const y = e0.x + ((e1.x - e0.x) * q) / steps, z = e0.y + ((e1.y - e0.y) * q) / steps;
      const iy = Math.round((y - this.gy0) / res), iz = Math.round((z - this.gz0) / res);
      for (const [dy, dz] of [[0, 0], [1, 0], [0, 1], [1, 1]]) {
        const c = (iz + dz) * W + iy + dy;
        if (c >= 0 && c < W * H && wall[c] === 0) wall[c] = 2; // mouth: a wall for the flood only
      }
    }
    // Outside the outline counts as wall too (the model's back plate need not reach the hinge).
    for (let iz = 0; iz < H; iz++) for (let iy = 0; iy < W; iy++) {
      const c = iz * W + iy;
      if (wall[c] === 0 && !this.inHull(this.gy0 + iy * res, this.gz0 + iz * res)) wall[c] = 3;
    }
    // Seed just inside the middle of the mouth; flood inward.
    const mid = e0.clone().add(e1).multiplyScalar(0.5);
    let seed = -1;
    for (let k = 1; k < 80 && seed < 0; k++) {
      const q = mid.clone().addScaledVector(this.chordN, -k * res);
      const iy = Math.round((q.x - this.gy0) / res), iz = Math.round((q.y - this.gz0) / res);
      const c = iz * W + iy;
      if (iy > 0 && iz > 0 && iy < W && iz < H && wall[c] === 0 && this.dist[c] > SOIL_R) seed = c;
    }
    this.cavity = new Uint8Array(W * H);
    if (seed < 0) return;
    const queue = [seed];
    this.cavity[seed] = 1;
    for (let qi = 0; qi < queue.length; qi++) {
      const c = queue[qi], iy = c % W, iz = (c / W) | 0;
      for (const [dy, dz] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        const jy = iy + dy, jz = iz + dz;
        if (jy < 0 || jz < 0 || jy >= W || jz >= H) continue;
        const j = jz * W + jy;
        if (this.cavity[j] || wall[j] === 1 || wall[j] === 3) continue;
        this.cavity[j] = 1;
        if (wall[j] === 0) queue.push(j); // the mouth band is cavity but the flood stops there
      }
    }
    // Keep only what can see out of the mouth (straight out along the opening's normal):
    // that drops pockets round the hinge ears, behind the back plate.
    for (let c = 0; c < W * H; c++) {
      if (!this.cavity[c]) continue;
      let y = this.gy0 + (c % W) * res, z = this.gz0 + ((c / W) | 0) * res;
      for (let k = 0; k < 200; k++) {
        if (y * this.chordN.x + z * this.chordN.y - this.chordD >= 0) break;
        y += this.chordN.x * res; z += this.chordN.y * res;
        const iy = Math.round((y - this.gy0) / res), iz = Math.round((z - this.gz0) / res);
        if (iy < 0 || iz < 0 || iy >= W || iz >= H) break;
        if (wall[iz * W + iy] === 1) { this.cavity[c] = 0; break; }
      }
    }
  }

  private inHull(y: number, z: number) {
    const H = this.hull;
    for (let k = 0; k < H.length; k++) {
      const a = H[k], b = H[(k + 1) % H.length];
      if ((b.x - a.x) * (z - a.y) - (b.y - a.y) * (y - a.x) < -1e-9) return false;
    }
    return H.length > 2;
  }

  /** Inside the bucket's cavity (bucket space y, z)? */
  private inside(y: number, z: number) {
    const iy = Math.round((y - this.gy0) / this.res), iz = Math.round((z - this.gz0) / this.res);
    if (iy < 0 || iz < 0 || iy >= this.gw || iz >= this.gh) return false;
    return this.cavity[iz * this.gw + iy] === 1;
  }

  /**
   * Soil cut by the teeth goes into the bucket: as whole particles, each placed in the
   * deepest free spot of the cavity (never on top of another, which would launch it).
   * Returns the volume accepted; when no spot is free the bucket is full.
   */
  add(volume: number, dt: number): number {
    if (!this.ok || volume <= 0) return 0;
    this.pending += volume;
    this.bucket.updateWorldMatrix(true, false);
    const M = this.bucket.matrixWorld;
    // Velocity of the bucket at the lip (new soil moves with the bucket).
    const now = this.t2.copy(this.lipEntry).applyMatrix4(M);
    const vel = this.t3.copy(this.lipEntry).applyMatrix4(this.started ? this.m0 : M).sub(now).multiplyScalar(-1 / Math.max(dt, 1e-4));
    // Occupied spots, in bucket space.
    let local: Float32Array | null = null;
    while (this.pending >= SOIL_VOL && this.n < MAX) {
      if (!local) {
        local = new Float32Array(this.n * 3 + MAX * 3);
        this.inv.copy(M).invert();
        for (let i = 0; i < this.n; i++) {
          this.t1.set(this.x[i * 3], this.x[i * 3 + 1], this.x[i * 3 + 2]).applyMatrix4(this.inv);
          local[i * 3] = this.t1.x; local[i * 3 + 1] = this.t1.y; local[i * 3 + 2] = this.t1.z;
        }
      }
      const spot = this.freeSpot(local);
      if (!spot) break;
      this.pending -= SOIL_VOL;
      const i = this.n++;
      local[i * 3] = spot.x; local[i * 3 + 1] = spot.y; local[i * 3 + 2] = spot.z;
      this.t1.copy(spot).applyMatrix4(M);
      this.x[i * 3] = this.t1.x; this.x[i * 3 + 1] = this.t1.y; this.x[i * 3 + 2] = this.t1.z;
      this.v[i * 3] = vel.x; this.v[i * 3 + 1] = vel.y; this.v[i * 3 + 2] = vel.z;
    }
    // Keep at most one particle's worth waiting; the rest did not fit.
    const rejected = Math.max(0, this.pending - SOIL_VOL);
    this.pending -= rejected;
    return volume - rejected;
  }

  /** Deepest free spot in the cavity (bucket space), or null if the bucket is full. */
  private freeSpot(local: Float32Array): THREE.Vector3 | null {
    const need = (2 * SOIL_R * 0.95) ** 2;
    for (const c of this.spots) {
      let free = true;
      for (let j = 0; j < this.n; j++) {
        const dx = local[j * 3] - c.x, dy = local[j * 3 + 1] - c.y, dz = local[j * 3 + 2] - c.z;
        if (dx * dx + dy * dy + dz * dz < need) { free = false; break; }
      }
      if (free) return c;
    }
    return null;
  }

  /** Build the list of spots soil can occupy, deepest (farthest from the opening) first. */
  private buildSpots() {
    const sp = 2 * SOIL_R;
    this.spots = [];
    for (let z = this.gz0; z < this.gz0 + this.gh * this.res; z += sp * 0.87) {
      for (let y = this.gy0; y < this.gy0 + this.gw * this.res; y += sp * 0.87) {
        const beyond = y * this.chordN.x + z * this.chordN.y - this.chordD;
        if (beyond > 0.18) continue; // a modest heap above the rim
        if (!(this.inside(y, z) || beyond > 0) || this.distAt(y, z) < SOIL_R * 1.05) continue;
        if (beyond > 0 && !this.nearShell(y, z)) continue;
        for (let x = this.cx - this.halfW + SOIL_R; x <= this.cx + this.halfW - SOIL_R + 1e-6; x += sp * 0.87) {
          this.spots.push(Object.assign(new THREE.Vector3(x, y, z), { depth: beyond }));
        }
      }
    }
    this.spots.sort((a, b) => (a as unknown as { depth: number }).depth - (b as unknown as { depth: number }).depth);
  }

  /** Is (y, z), just above the opening, over the cavity (not off the back or the teeth)? */
  private nearShell(y: number, z: number) {
    const k = this.chordD + 0.01;
    const py = y - this.chordN.x * (y * this.chordN.x + z * this.chordN.y - k);
    const pz = z - this.chordN.y * (y * this.chordN.x + z * this.chordN.y - k);
    return this.inside(py - this.chordN.x * 0.02, pz - this.chordN.y * 0.02);
  }

  /** Fill the cavity with a settled, packed bed of `volume` m³ (lowest first). Tests and resets. */
  prefill(volume: number) {
    if (!this.ok) return;
    this.bucket.updateWorldMatrix(true, false);
    const sp = 2 * SOIL_R * 1.02;
    const cand: { y: number; z: number; h: number }[] = [];
    for (let iz = 0; iz < this.gh; iz += 1) for (let iy = 0; iy < this.gw; iy += 1) {
      const y = this.gy0 + iy * this.res, z = this.gz0 + iz * this.res;
      if (!this.inside(y, z) || this.distAt(y, z) < SOIL_R * 1.05) continue;
      cand.push({ y, z, h: this.worldHeight(y, z) });
    }
    cand.sort((a, b) => a.h - b.h); // lowest in the world first, like settled soil
    const taken: THREE.Vector2[] = [];
    const p = new THREE.Vector3();
    for (const c of cand) {
      if (taken.some((t) => Math.abs(t.x - c.y) < sp && Math.abs(t.y - c.z) < sp)) continue;
      taken.push(new THREE.Vector2(c.y, c.z));
      for (let x = this.cx - this.halfW + SOIL_R; x <= this.cx + this.halfW - SOIL_R + 1e-6; x += sp) {
        if (this.n >= MAX || this.n * SOIL_VOL + SOIL_VOL > volume + 1e-9) return;
        const i = this.n++;
        p.set(x, c.y, c.z).applyMatrix4(this.bucket.matrixWorld);
        this.x[i * 3] = p.x; this.x[i * 3 + 1] = p.y; this.x[i * 3 + 2] = p.z;
        this.v[i * 3] = 0; this.v[i * 3 + 1] = 0; this.v[i * 3 + 2] = 0;
      }
    }
  }

  private worldHeight(y: number, z: number) {
    return this.t3.set(this.cx, y, z).applyMatrix4(this.bucket.matrixWorld).y;
  }

  /** Is there room for another particle? */
  get full() { return this.n >= MAX; }

  /** Empty the bucket instantly (reset). Returns the removed volume. */
  clear() { const v = this.volume; this.n = 0; this.pending = 0; this.mesh.count = 0; return v; }

  /**
   * Advance one physics step. The bucket has already moved to its new pose.
   * `release(pos, vel)` receives each particle that leaves the bucket.
   */
  step(dt: number, release: (pos: THREE.Vector3, vel: THREE.Vector3) => void) {
    this.bucket.updateWorldMatrix(true, false);
    this.m1.copy(this.bucket.matrixWorld);
    this.m1.decompose(this.pos1, this.q1, this.t1);
    if (!this.started) { this.m0.copy(this.m1); this.pos0.copy(this.pos1); this.q0.copy(this.q1); this.started = true; }
    if (this.n > 0 && this.ok) {
      const h = dt / SUBSTEPS;
      this.mkPrev.copy(this.m0);
      for (let s = 1; s <= SUBSTEPS; s++) {
        const f = s / SUBSTEPS;
        this.pk.lerpVectors(this.pos0, this.pos1, f);
        this.qk.slerpQuaternions(this.q0, this.q1, f);
        this.mk.compose(this.pk, this.qk, this.one);
        this.substep(h);
        this.mkPrev.copy(this.mk);
      }
      this.releaseEscaped(release);
    }
    this.m0.copy(this.m1); this.pos0.copy(this.pos1); this.q0.copy(this.q1);
  }

  private substep(h: number) {
    const { x, p, v } = this;
    const n = this.n;
    for (let i = 0; i < n; i++) {
      const k = i * 3;
      v[k + 1] += G.y * h;
      // A little air/inter-grain damping.
      v[k] *= 0.998; v[k + 1] *= 0.998; v[k + 2] *= 0.998;
      p[k] = x[k]; p[k + 1] = x[k + 1]; p[k + 2] = x[k + 2];
      x[k] += v[k] * h; x[k + 1] += v[k + 1] * h; x[k + 2] += v[k + 2] * h;
    }
    this.buildGrid();
    this.inv.copy(this.mk).invert();
    for (let it = 0; it < ITERS; it++) {
      this.solveContacts();
      this.solveWalls();
    }
    const ih = 1 / h;
    for (let i = 0; i < n; i++) {
      const k = i * 3;
      let vx = (x[k] - p[k]) * ih, vy = (x[k + 1] - p[k + 1]) * ih, vz = (x[k + 2] - p[k + 2]) * ih;
      // Position corrections must not turn into launches: cap the speed (the bucket itself
      // never moves soil faster than a few m/s; free fall from it stays well under this).
      const sp = Math.hypot(vx, vy, vz);
      if (sp > V_MAX) { const f = V_MAX / sp; vx *= f; vy *= f; vz *= f; }
      v[k] = vx; v[k + 1] = vy; v[k + 2] = vz;
    }
  }

  private key(ix: number, iy: number, iz: number) { return ((ix * 73856093) ^ (iy * 19349663) ^ (iz * 83492791)) | 0; }

  private buildGrid() {
    this.grid.clear();
    const cs = 2 * SOIL_R;
    for (let i = 0; i < this.n; i++) {
      const k = this.key(Math.floor(this.x[i * 3] / cs), Math.floor(this.x[i * 3 + 1] / cs), Math.floor(this.x[i * 3 + 2] / cs));
      const cell = this.grid.get(k);
      if (cell) cell.push(i); else this.grid.set(k, [i]);
    }
  }

  /** Particle-particle: non-penetration plus static/kinetic friction (PBD). */
  private solveContacts() {
    const { x, p } = this;
    const cs = 2 * SOIL_R, d0 = 2 * SOIL_R;
    for (let i = 0; i < this.n; i++) {
      const ix = Math.floor(x[i * 3] / cs), iy = Math.floor(x[i * 3 + 1] / cs), iz = Math.floor(x[i * 3 + 2] / cs);
      for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
        const cell = this.grid.get(this.key(ix + a, iy + b, iz + c));
        if (!cell) continue;
        for (const j of cell) {
          if (j <= i) continue;
          const I = i * 3, J = j * 3;
          let dx = x[J] - x[I], dy = x[J + 1] - x[I + 1], dz = x[J + 2] - x[I + 2];
          const d2 = dx * dx + dy * dy + dz * dz;
          if (d2 >= d0 * d0 || d2 < 1e-12) continue;
          const d = Math.sqrt(d2);
          dx /= d; dy /= d; dz /= d;
          const pen = d0 - d, hp = pen * 0.5;
          x[I] -= dx * hp; x[I + 1] -= dy * hp; x[I + 2] -= dz * hp;
          x[J] += dx * hp; x[J + 1] += dy * hp; x[J + 2] += dz * hp;
          // Friction on the relative tangential motion this substep.
          let rx = (x[J] - p[J]) - (x[I] - p[I]), ry = (x[J + 1] - p[J + 1]) - (x[I + 1] - p[I + 1]), rz = (x[J + 2] - p[J + 2]) - (x[I + 2] - p[I + 2]);
          const rn = rx * dx + ry * dy + rz * dz;
          rx -= rn * dx; ry -= rn * dy; rz -= rn * dz;
          const rt = Math.hypot(rx, ry, rz);
          if (rt < 1e-9) continue;
          const k = rt < MU_S * pen ? 1 : Math.min(1, (MU_K * pen) / rt);
          const hx = rx * k * 0.5, hy = ry * k * 0.5, hz = rz * k * 0.5;
          x[I] += hx; x[I + 1] += hy; x[I + 2] += hz;
          x[J] -= hx; x[J + 1] -= hy; x[J + 2] -= hz;
        }
      }
    }
  }

  /** Bucket walls (profile + side plates), in bucket space, with friction against the moving steel. */
  private solveWalls() {
    const { x, p } = this;
    const R = SOIL_R;
    const loc = this.t1, wPrev = this.t2, wNow = this.t3;
    for (let i = 0; i < this.n; i++) {
      const I = i * 3;
      loc.set(x[I], x[I + 1], x[I + 2]).applyMatrix4(this.inv);
      const inProfile = this.inside(loc.y, loc.z);
      const beyond = loc.y * this.chordN.x + loc.z * this.chordN.y - this.chordD; // >0: out past the opening
      let ny = 0, nz = 0, nx = 0, pen = 0;
      // Shell (thin steel plate): keep particles a radius away, pushing down the distance gradient.
      const d = this.distAt(loc.y, loc.z);
      if (d < R) {
        const e = this.res;
        let gy = this.distAt(loc.y + e, loc.z) - this.distAt(loc.y - e, loc.z);
        let gz = this.distAt(loc.y, loc.z + e) - this.distAt(loc.y, loc.z - e);
        const gl = Math.hypot(gy, gz);
        if (gl > 1e-6) {
          gy /= gl; gz /= gl;
          const push = R - d;
          loc.y += gy * push; loc.z += gz * push;
          pen = push; ny = gy; nz = gz; nx = 0;
        }
      }
      // Side plates exist inside the profile only (above the rim a heap can fall off the sides).
      if (inProfile || beyond < R) {
        const dxl = loc.x - this.cx;
        if (Math.abs(dxl) > this.halfW - R && Math.abs(dxl) < this.halfW + 2 * R) {
          const target = Math.sign(dxl) * (this.halfW - R);
          const push = Math.abs(dxl - target);
          loc.x = this.cx + target;
          if (push > pen) { pen = push; nx = -Math.sign(dxl); ny = 0; nz = 0; }
        }
      }
      if (pen <= 0) continue;
      // Write back, then apply friction relative to how the steel moved under the particle.
      wNow.copy(loc).applyMatrix4(this.mk);
      wPrev.copy(loc).applyMatrix4(this.mkPrev);
      x[I] = wNow.x; x[I + 1] = wNow.y; x[I + 2] = wNow.z;
      const n = this.t1.set(nx, ny, nz).transformDirection(this.mk);
      let rx = (x[I] - p[I]) - (wNow.x - wPrev.x), ry = (x[I + 1] - p[I + 1]) - (wNow.y - wPrev.y), rz = (x[I + 2] - p[I + 2]) - (wNow.z - wPrev.z);
      const rn = rx * n.x + ry * n.y + rz * n.z;
      rx -= rn * n.x; ry -= rn * n.y; rz -= rn * n.z;
      const rt = Math.hypot(rx, ry, rz);
      if (rt < 1e-9) continue;
      const k = rt < MU_S * pen ? 1 : Math.min(1, (MU_K * pen) / rt);
      x[I] -= rx * k; x[I + 1] -= ry * k; x[I + 2] -= rz * k;
    }
  }

  /** Particles that have left the bucket become free world clods. */
  private releaseEscaped(release: (pos: THREE.Vector3, vel: THREE.Vector3) => void) {
    const loc = this.t1;
    this.inv.copy(this.m1).invert();
    for (let i = this.n - 1; i >= 0; i--) {
      const I = i * 3;
      loc.set(this.x[I], this.x[I + 1], this.x[I + 2]).applyMatrix4(this.inv);
      const inProfile = this.inside(loc.y, loc.z);
      const beyond = loc.y * this.chordN.x + loc.z * this.chordN.y - this.chordD;
      const side = Math.abs(loc.x - this.cx) - this.halfW;
      const gone = (!inProfile && beyond < 0) // slipped round the outside of the shell
        || beyond > 0.9 // well clear of the opening
        || (!inProfile && side > 0.12); // fell off the side of a heap
      if (!gone) continue;
      release(new THREE.Vector3(this.x[I], this.x[I + 1], this.x[I + 2]),
        new THREE.Vector3(this.v[I], this.v[I + 1], this.v[I + 2]));
      this.removeAt(i);
    }
  }

  private removeAt(i: number) {
    const last = --this.n;
    if (i !== last) {
      for (let c = 0; c < 3; c++) {
        this.x[i * 3 + c] = this.x[last * 3 + c]; this.p[i * 3 + c] = this.p[last * 3 + c]; this.v[i * 3 + c] = this.v[last * 3 + c];
      }
      const tmp = this.look[i]; this.look[i] = this.look[last]; this.look[last] = tmp;
    }
  }

  /** Draw the particles: lumps of soil that turn with the bucket. */
  sync() {
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), pos = new THREE.Vector3(), sc = new THREE.Vector3();
    for (let i = 0; i < this.n; i++) {
      const l = this.look[i];
      pos.set(this.x[i * 3], this.x[i * 3 + 1], this.x[i * 3 + 2]);
      q.copy(this.q1).multiply(l.q);
      this.mesh.setMatrixAt(i, m.compose(pos, q, sc.set(l.s, l.s * 0.8, l.s)));
      this.mesh.setColorAt(i, TINTS[l.tint]);
    }
    this.mesh.count = this.n;
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
  }
}

function convexHull(points: THREE.Vector2[]): THREE.Vector2[] {
  const p = points.slice().sort((a, b) => a.x - b.x || a.y - b.y);
  const cross = (o: THREE.Vector2, a: THREE.Vector2, b: THREE.Vector2) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  const lower: THREE.Vector2[] = [], upper: THREE.Vector2[] = [];
  for (const q of p) { while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], q) <= 0) lower.pop(); lower.push(q); }
  for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], q) <= 0) upper.pop(); upper.push(q); }
  upper.pop(); lower.pop();
  return lower.concat(upper); // counter-clockwise
}
