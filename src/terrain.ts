import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { fbm, hash2 } from './noise';
import { GROUPS_EXTRA } from './groups';

/**
 * Layered heightfield ("column voxels").
 * Each vertex stores three material layers, bottom to top:
 *   rock  – not diggable
 *   soil  – compact, cohesive native soil: holds steep (~70°) walls
 *   loose – disturbed / dumped material: slumps at its angle of repose (~36°)
 */

export const N = 512; // cells per side
export const CELL = 0.25; // metres per cell: fine enough to show each bucket bite
export const SIZE = N * CELL; // 128 m
export const HALF = SIZE / 2;
const V = N + 1; // vertices per side
const TILE = 64; // collider tile, in cells
const TILES = N / TILE;

// Loose soil: starts to slide above its static angle of repose and stops at the
// (lower) dynamic angle, so slopes fail in quick slumps and then hold.
const TAN_LOOSE = Math.tan((38 * Math.PI) / 180);
const TAN_LOOSE_STOP = Math.tan((34 * Math.PI) / 180);
const TAN_COMPACT = Math.tan((72 * Math.PI) / 180);

/** Global height function shared by the play area and the far scenery. */
export function baseGround(x: number, z: number): number {
  const hills = fbm(x * 0.012 + 3.1, z * 0.012 - 7.3, 4) * 3.0;
  const detail = fbm(x * 0.06, z * 0.06, 3) * 0.35;
  // Bigger hills far away for a vista.
  const r = Math.hypot(x, z);
  const far = Math.max(0, r - 90) * 0.12 * (0.6 + 0.4 * fbm(x * 0.004, z * 0.004, 2));
  return hills + detail + far;
}

/** A rock bench to the north of the plot: the "quarry face". */
export function rockTop(x: number, z: number): number {
  const ground = baseGround(x, z);
  const edge = -34 + fbm(x * 0.05, 11.0, 3) * 5; // wavy cliff line
  const t = THREE.MathUtils.clamp((edge - z) / 2.0, 0, 1); // ~2 m wide steep face
  const cliffH = 7.5 + fbm(x * 0.03, z * 0.03, 2) * 1.5;
  const bench = ground + t * cliffH;
  const soilDepth = 2.6 + fbm(x * 0.05 + 40, z * 0.05, 3) * 0.8;
  if (t <= 0) return ground - soilDepth; // meadow: deep diggable soil
  if (t >= 1) return bench - 0.35; // bench top: thin soil cap
  return bench; // the cliff face itself is bare rock
}

export function surfaceAt(x: number, z: number): number {
  const ground = baseGround(x, z);
  const edge = -34 + fbm(x * 0.05, 11.0, 3) * 5;
  const t = THREE.MathUtils.clamp((edge - z) / 2.0, 0, 1);
  const cliffH = 7.5 + fbm(x * 0.03, z * 0.03, 2) * 1.5;
  return ground + t * cliffH;
}

const COL_GRASS_A = new THREE.Color('#4c8733');
const COL_GRASS_B = new THREE.Color('#72a245');
const COL_DIRT_A = new THREE.Color('#a85f37');
const COL_DIRT_B = new THREE.Color('#8a4a2a');
const COL_CUT = new THREE.Color('#6a3920');
const COL_PILE = new THREE.Color('#99522e');
const COL_ROCK = new THREE.Color('#b9b5ab');
const COL_ROCK_DARK = new THREE.Color('#8f8b83');
const COL_TOPSOIL = new THREE.Color('#c97a3e');

export class Terrain {
  rock = new Float32Array(V * V);
  soil = new Float32Array(V * V);
  loose = new Float32Array(V * V);
  /** 0 = pristine meadow … 255 = fully disturbed (grass gone). */
  disturbed = new Uint8Array(V * V);
  /** Freshly cut native soil (darker), decays slowly. */
  fresh = new Float32Array(V * V);

  mesh: THREE.Mesh;
  private geo: THREE.BufferGeometry;
  private body: RAPIER.RigidBody;
  // The physics collider is split into tiles so a dig only rebuilds the tiles it touched.
  private tiles: (RAPIER.Collider | null)[] = new Array(TILES * TILES).fill(null);
  private tileDirty = new Uint8Array(TILES * TILES);

  // Dirty rectangle for relaxation (vertex coords, inclusive).
  private rx0 = V; private rz0 = V; private rx1 = -1; private rz1 = -1;
  private meshDirty = false;
  private colliderDirty = false;
  private colliderTimer = 0;
  /** Called after the visual surface changes (grass/clods reseat). */
  onSurfaceChanged: ((x0: number, z0: number, x1: number, z1: number) => void) | null = null;
  private sx0 = V; private sz0 = V; private sx1 = -1; private sz1 = -1;

  constructor(private world: RAPIER.World) {
    for (let iz = 0; iz < V; iz++) {
      for (let ix = 0; ix < V; ix++) {
        const x = ix * CELL - HALF, z = iz * CELL - HALF;
        const surf = surfaceAt(x, z);
        const rk = Math.min(rockTop(x, z), surf);
        const i = iz * V + ix;
        this.rock[i] = rk;
        this.soil[i] = surf - rk;
      }
    }

    this.geo = new THREE.BufferGeometry();
    const pos = new Float32Array(V * V * 3);
    const col = new Float32Array(V * V * 3);
    const idx = new Uint32Array(N * N * 6);
    let k = 0;
    for (let iz = 0; iz < N; iz++) {
      for (let ix = 0; ix < N; ix++) {
        const a = iz * V + ix, b = a + 1, c = a + V, d = c + 1;
        idx[k++] = a; idx[k++] = c; idx[k++] = b;
        idx[k++] = b; idx[k++] = c; idx[k++] = d;
      }
    }
    this.geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    this.geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
    this.geo.setIndex(new THREE.BufferAttribute(idx, 1));
    this.writeVertices(0, 0, N, N);
    this.geo.computeVertexNormals();
    this.geo.computeBoundingSphere();

    const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.95, metalness: 0 });
    // Fine-scale procedural detail so the 0.5 m colour grid never reads as squares.
    mat.onBeforeCompile = (sh) => {
      sh.vertexShader = sh.vertexShader
        .replace('#include <common>', '#include <common>\nvarying vec3 vWPos;')
        .replace('#include <worldpos_vertex>', '#include <worldpos_vertex>\nvWPos = (modelMatrix * vec4(transformed, 1.0)).xyz;');
      sh.fragmentShader = sh.fragmentShader
        .replace('#include <common>', `#include <common>
          varying vec3 vWPos;
          float h21(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
          float vn(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
            return mix(mix(h21(i), h21(i + vec2(1, 0)), f.x), mix(h21(i + vec2(0, 1)), h21(i + vec2(1, 1)), f.x), f.y); }`)
        .replace('#include <color_fragment>', `#include <color_fragment>
          float dn = vn(vWPos.xz * 2.7) * 0.6 + vn(vWPos.xz * 9.0) * 0.4;
          float isDirt = smoothstep(0.05, 0.2, diffuseColor.r - diffuseColor.g);
          // Dirt: clumpy light/dark speckle. Grass: soft mottling.
          diffuseColor.rgb *= mix(0.9 + dn * 0.2, 0.78 + step(0.62, vn(vWPos.xz * 6.0)) * 0.18 + dn * 0.12, isDirt);`);
    };
    this.mesh = new THREE.Mesh(this.geo, mat);
    this.mesh.receiveShadow = true;
    this.mesh.castShadow = true;
    this.mesh.layers.enable(2); // terrain layer for the outline pass

    this.body = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
    this.tileDirty.fill(1);
    this.rebuildCollider();
  }

  index(ix: number, iz: number) { return iz * V + ix; }
  height(i: number) { return this.rock[i] + this.soil[i] + this.loose[i]; }

  toGrid(x: number) { return (x + HALF) / CELL; }
  /** World coordinate of grid line i. */
  gridX(i: number) { return i * CELL - HALF; }
  get cellSize() { return CELL; }
  get cellArea() { return CELL * CELL; }
  get half() { return HALF; }

  /**
   * Remove up to `depth` metres of earth from the top of vertex (ix, iz): loose first, then
   * native soil, never rock. Returns the volume removed (m³).
   */
  /** Native (compact) soil volume removed by the last take(). */
  lastNative = 0;
  take(ix: number, iz: number, depth: number): number {
    this.lastNative = 0;
    if (ix < 1 || iz < 1 || ix > N - 1 || iz > N - 1 || depth <= 0) return 0;
    const i = iz * V + ix;
    const fromLoose = Math.min(this.loose[i], depth);
    this.loose[i] -= fromLoose;
    const fromSoil = Math.min(this.soil[i], depth - fromLoose);
    this.soil[i] -= fromSoil;
    const took = fromLoose + fromSoil;
    this.lastNative = fromSoil * CELL * CELL;
    if (took <= 0) return 0;
    if (fromSoil > 0) this.fresh[i] = 1;
    this.disturb(ix, iz, 255, 140);
    this.markDirty(ix, iz);
    return took * CELL * CELL;
  }

  /** Bilinear surface height at world (x, z). */
  heightAt(x: number, z: number): number {
    const gx = THREE.MathUtils.clamp(this.toGrid(x), 0, N - 1e-4);
    const gz = THREE.MathUtils.clamp(this.toGrid(z), 0, N - 1e-4);
    const ix = Math.floor(gx), iz = Math.floor(gz);
    const fx = gx - ix, fz = gz - iz;
    const i = iz * V + ix;
    const h00 = this.height(i), h10 = this.height(i + 1);
    const h01 = this.height(i + V), h11 = this.height(i + V + 1);
    return (h00 * (1 - fx) + h10 * fx) * (1 - fz) + (h01 * (1 - fx) + h11 * fx) * fz;
  }

  rockAt(x: number, z: number): number {
    const ix = Math.round(THREE.MathUtils.clamp(this.toGrid(x), 0, N));
    const iz = Math.round(THREE.MathUtils.clamp(this.toGrid(z), 0, N));
    return this.rock[iz * V + ix];
  }

  inBounds(x: number, z: number, margin = 1) {
    return Math.abs(x) < HALF - margin && Math.abs(z) < HALF - margin;
  }

  private markDirty(ix: number, iz: number) {
    if (ix < this.rx0) this.rx0 = ix; if (ix > this.rx1) this.rx1 = ix;
    if (iz < this.rz0) this.rz0 = iz; if (iz > this.rz1) this.rz1 = iz;
    if (ix < this.sx0) this.sx0 = ix; if (ix > this.sx1) this.sx1 = ix;
    if (iz < this.sz0) this.sz0 = iz; if (iz > this.sz1) this.sz1 = iz;
    this.meshDirty = true;
    this.colliderDirty = true;
    // A vertex on a tile edge belongs to both tiles.
    const tx0 = Math.max(0, Math.floor((ix - 1) / TILE)), tx1 = Math.min(TILES - 1, Math.floor(ix / TILE));
    const tz0 = Math.max(0, Math.floor((iz - 1) / TILE)), tz1 = Math.min(TILES - 1, Math.floor(iz / TILE));
    for (let tz = tz0; tz <= tz1; tz++) for (let tx = tx0; tx <= tx1; tx++) this.tileDirty[tz * TILES + tx] = 1;
  }

  /** Raise disturbance at a vertex, with a softer ring so edges blend into the meadow. */
  private disturb(ix: number, iz: number, centre: number, ring: number) {
    for (let dz = -1; dz <= 1; dz++) {
      for (let dx = -1; dx <= 1; dx++) {
        const jx = ix + dx, jz = iz + dz;
        if (jx < 0 || jz < 0 || jx > N || jz > N) continue;
        const j = jz * V + jx;
        const v = dx === 0 && dz === 0 ? centre : ring;
        if (this.disturbed[j] < v) { this.disturbed[j] = v; this.markDirty(jx, jz); }
      }
    }
  }

  /**
   * Cut the surface down to `floorY` inside a rotated rectangle (the bucket lip).
   * Removes loose first, then native soil. Never cuts rock.
   * Returns removed volume in m³ (capped by maxVolume).
   */
  cut(cx: number, cz: number, dirX: number, dirZ: number, halfWidth: number, halfLen: number,
      floorY: number, maxVolume: number): number {
    if (maxVolume <= 0) return 0;
    const r = Math.hypot(halfWidth, halfLen);
    const ix0 = Math.max(1, Math.floor(this.toGrid(cx - r))), ix1 = Math.min(N - 1, Math.ceil(this.toGrid(cx + r)));
    const iz0 = Math.max(1, Math.floor(this.toGrid(cz - r))), iz1 = Math.min(N - 1, Math.ceil(this.toGrid(cz + r)));
    const area = CELL * CELL;
    let removed = 0;
    for (let iz = iz0; iz <= iz1; iz++) {
      for (let ix = ix0; ix <= ix1; ix++) {
        const x = ix * CELL - HALF - cx, z = iz * CELL - HALF - cz;
        const along = x * dirX + z * dirZ;
        const side = -x * dirZ + z * dirX;
        if (Math.abs(along) > halfLen || Math.abs(side) > halfWidth) continue;
        const i = iz * V + ix;
        const h = this.height(i);
        if (h <= floorY) continue;
        let depth = Math.min(h - floorY, 0.12); // cut rate limit per step
        const room = (maxVolume - removed) / area;
        if (room <= 0) return removed;
        depth = Math.min(depth, room);
        const fromLoose = Math.min(this.loose[i], depth);
        this.loose[i] -= fromLoose;
        const fromSoil = Math.min(this.soil[i], depth - fromLoose);
        this.soil[i] -= fromSoil;
        const took = fromLoose + fromSoil;
        if (took <= 0) continue;
        removed += took * area;
        if (fromSoil > 0) this.fresh[i] = 1;
        this.disturb(ix, iz, 255, 140);
        this.markDirty(ix, iz);
      }
    }
    return removed;
  }

  /** Deposit loose material (m³) centred at (x, z) with a small 3x3 splat. */
  deposit(x: number, z: number, volume: number) {
    const gx = Math.round(this.toGrid(x)), gz = Math.round(this.toGrid(z));
    if (gx < 1 || gz < 1 || gx > N - 1 || gz > N - 1) return;
    const w = [0.25, 0.5, 0.25];
    const h = volume / (CELL * CELL);
    for (let dz = -1; dz <= 1; dz++) {
      for (let dx = -1; dx <= 1; dx++) {
        const ix = gx + dx, iz = gz + dz;
        const i = iz * V + ix;
        this.loose[i] += h * w[dx + 1] * w[dz + 1];
        this.disturb(ix, iz, 255, 110);
      }
    }
  }

  /** Deposit loose material exactly where it lands (bilinear over the 4 nearest vertices). */
  depositAt(x: number, z: number, volume: number) {
    const gx = THREE.MathUtils.clamp(this.toGrid(x), 1, N - 1.001), gz = THREE.MathUtils.clamp(this.toGrid(z), 1, N - 1.001);
    const ix = Math.floor(gx), iz = Math.floor(gz), fx = gx - ix, fz = gz - iz;
    const h = volume / (CELL * CELL);
    const ws = [(1 - fx) * (1 - fz), fx * (1 - fz), (1 - fx) * fz, fx * fz];
    const ofs = [[0, 0], [1, 0], [0, 1], [1, 1]];
    // A grain or two only browns the grass where it lands; a real dump buries it.
    const small = volume < 0.02;
    for (let k = 0; k < 4; k++) {
      const jx = ix + ofs[k][0], jz = iz + ofs[k][1];
      this.loose[jz * V + jx] += h * ws[k];
      if (small) {
        if (ws[k] > 0.25) { const j = jz * V + jx; this.disturbed[j] = Math.min(255, this.disturbed[j] + 90); this.markDirty(jx, jz); }
        else this.markDirty(jx, jz);
      } else this.disturb(jx, jz, 255, 110);
    }
  }

  /** Mark ground under a track/tyre as driven on (grass torn up, slight rut). */
  trample(x: number, z: number) {
    const ix = Math.round(this.toGrid(x)), iz = Math.round(this.toGrid(z));
    if (ix < 1 || iz < 1 || ix > N - 1 || iz > N - 1) return;
    const i = iz * V + ix;
    if (this.disturbed[i] < 255) this.disturb(ix, iz, 255, 90);
  }

  /** Granular relaxation over the dirty region. Call every physics step. */
  relax(iterations = 3) {
    if (this.rx1 < 0) return;
    for (let it = 0; it < iterations; it++) {
      const x0 = Math.max(1, this.rx0 - 1), x1 = Math.min(N - 1, this.rx1 + 1);
      const z0 = Math.max(1, this.rz0 - 1), z1 = Math.min(N - 1, this.rz1 + 1);
      this.rx0 = V; this.rz0 = V; this.rx1 = -1; this.rz1 = -1;
      let moved = false;
      for (let iz = z0; iz <= z1; iz++) {
        for (let ix = x0; ix <= x1; ix++) {
          const i = iz * V + ix;
          for (let n = 0; n < 8; n++) {
            const dx = NX[n], dz = NZ[n];
            const jx = ix + dx, jz = iz + dz;
            if (jx < 0 || jz < 0 || jx > N || jz > N) continue;
            const j = jz * V + jx;
            const dist = ND[n] * CELL;
            const diff = this.height(i) - this.height(j);
            if (diff <= 0) continue;
            if (diff - TAN_LOOSE * dist > 0.002 && this.loose[i] > 0) {
              // Move enough to bring this pair down to the stopping angle (shared
              // between the up-to-8 neighbours that may also be taking material).
              const m = Math.min(this.loose[i], (diff - TAN_LOOSE_STOP * dist) * 0.2);
              this.loose[i] -= m; this.loose[j] += m;
              if (this.disturbed[j] < 255) this.disturbed[j] = 255;
              this.markDirty(ix, iz); this.markDirty(jx, jz);
              moved = true;
              continue;
            }
            const excessCompact = diff - TAN_COMPACT * dist;
            if (excessCompact > 0.002 && this.soil[i] > 0) {
              // Wall failure: native soil collapses into loose material.
              const m = Math.min(this.soil[i], excessCompact * 0.4);
              this.soil[i] -= m; this.loose[j] += m;
              this.fresh[i] = 1; this.disturbed[i] = 255; this.disturbed[j] = 255;
              this.markDirty(ix, iz); this.markDirty(jx, jz);
              moved = true;
            }
          }
        }
      }
      if (!moved) break;
    }
  }

  /** Push pending changes to GPU and physics. */
  update(dt: number) {
    if (this.meshDirty) {
      const x0 = Math.max(0, this.sx0 - 3), x1 = Math.min(N, this.sx1 + 3);
      const z0 = Math.max(0, this.sz0 - 3), z1 = Math.min(N, this.sz1 + 3);
      this.writeVertices(x0, z0, x1, z1);
      this.recomputeNormals(x0, z0, x1, z1);
      this.onSurfaceChanged?.(x0, z0, x1, z1);
      this.sx0 = V; this.sz0 = V; this.sx1 = -1; this.sz1 = -1;
      this.meshDirty = false;
    }
    this.colliderTimer -= dt;
    if (this.colliderDirty && this.colliderTimer <= 0) {
      this.rebuildCollider();
      this.colliderDirty = false;
      this.colliderTimer = 0.1;
    }
  }

  private writeVertices(x0: number, z0: number, x1: number, z1: number) {
    const pos = this.geo.getAttribute('position') as THREE.BufferAttribute;
    const col = this.geo.getAttribute('color') as THREE.BufferAttribute;
    const p = pos.array as Float32Array, c = col.array as Float32Array;
    const tmp = new THREE.Color();
    for (let iz = z0; iz <= z1; iz++) {
      for (let ix = x0; ix <= x1; ix++) {
        const i = iz * V + ix;
        const x = ix * CELL - HALF, z = iz * CELL - HALF;
        p[i * 3] = x; p[i * 3 + 1] = this.height(i); p[i * 3 + 2] = z;
        this.colorFor(i, ix, iz, tmp);
        c[i * 3] = tmp.r; c[i * 3 + 1] = tmp.g; c[i * 3 + 2] = tmp.b;
      }
    }
    pos.needsUpdate = true;
    col.needsUpdate = true;
  }

  private colorFor(i: number, ix: number, iz: number, out: THREE.Color) {
    const n = hash2(ix * 7, iz * 13);
    const cover = this.soil[i] + this.loose[i];
    if (cover < 0.06) {
      // Exposed rock: streaky grey.
      const streak = hash2(ix * 3, Math.floor(iz / 12)) * 0.6 + n * 0.4;
      out.copy(COL_ROCK).lerp(COL_ROCK_DARK, streak * 0.7);
      return;
    }
    const h = this.height(i);
    const hx = this.height(Math.min(i + 1, V * V - 1)), hz = this.height(Math.min(i + V, V * V - 1));
    const slope = Math.hypot(hx - h, hz - h) / CELL;

    // Dirt colour: cut walls darker, fresh cuts dark, dumped piles warm.
    const dirt = TMP.copy(COL_DIRT_A).lerp(COL_DIRT_B, n);
    if (this.loose[i] > 0.05) dirt.lerp(COL_PILE, 0.5);
    else if (this.fresh[i] > 0) dirt.lerp(COL_CUT, 0.5 * this.fresh[i]);
    if (slope > 1.0) dirt.lerp(COL_CUT, 0.45);

    // Cheap ambient occlusion from local concavity: pits darken, ridges catch light.
    let sum = 0, cnt = 0;
    for (let dz = -6; dz <= 6; dz += 6) for (let dx = -6; dx <= 6; dx += 6) {
      const jx = Math.min(N, Math.max(0, ix + dx)), jz = Math.min(N, Math.max(0, iz + dz));
      sum += this.height(jz * V + jx); cnt++;
    }
    const ao = THREE.MathUtils.clamp(1 + (h - sum / cnt) * 0.55, 0.55, 1.15);

    const d = THREE.MathUtils.smoothstep(this.disturbed[i], 40, 230) + (this.loose[i] > 0.03 ? 1 : 0);
    if (d >= 1) { out.copy(dirt).multiplyScalar(ao); return; }

    // Meadow, with an orange topsoil band where the slope is steep (cut edges, cliff tops).
    if (slope > 1.4) {
      out.copy(COL_TOPSOIL).lerp(COL_DIRT_B, n * 0.5);
    } else {
      const patch = fbmCache(ix, iz);
      out.copy(COL_GRASS_A).lerp(COL_GRASS_B, THREE.MathUtils.clamp(patch * 0.8 + n * 0.3, 0, 1));
    }
    out.lerp(dirt, d).multiplyScalar(ao);
  }

  private recomputeNormals(x0: number, z0: number, x1: number, z1: number) {
    const nrm = this.geo.getAttribute('normal') as THREE.BufferAttribute;
    const a = nrm.array as Float32Array;
    for (let iz = z0; iz <= z1; iz++) {
      for (let ix = x0; ix <= x1; ix++) {
        const i = iz * V + ix;
        const hl = this.height(iz * V + Math.max(0, ix - 1));
        const hr = this.height(iz * V + Math.min(N, ix + 1));
        const hd = this.height(Math.max(0, iz - 1) * V + ix);
        const hu = this.height(Math.min(N, iz + 1) * V + ix);
        const nx = hl - hr, ny = 2 * CELL, nz = hd - hu;
        const l = Math.hypot(nx, ny, nz);
        a[i * 3] = nx / l; a[i * 3 + 1] = ny / l; a[i * 3 + 2] = nz / l;
      }
    }
    nrm.needsUpdate = true;
  }

  private rebuildCollider() {
    // Rapier heightfield layout: rows along Z, columns along X, column-major storage.
    const R = TILE + 1;
    const h = new Float32Array(R * R);
    for (let t = 0; t < TILES * TILES; t++) {
      if (!this.tileDirty[t]) continue;
      this.tileDirty[t] = 0;
      const tx = t % TILES, tz = (t / TILES) | 0;
      for (let ix = 0; ix < R; ix++) {
        for (let iz = 0; iz < R; iz++) {
          h[iz + ix * R] = this.height((tz * TILE + iz) * V + tx * TILE + ix);
        }
      }
      const old = this.tiles[t];
      if (old) this.world.removeCollider(old, false);
      const span = TILE * CELL;
      const desc = RAPIER.ColliderDesc.heightfield(TILE, TILE, h, { x: span, y: 1, z: span }).setFriction(0.9)
        .setTranslation(-HALF + (tx + 0.5) * span, 0, -HALF + (tz + 0.5) * span)
        .setCollisionGroups(GROUPS_EXTRA.terrain);
      this.tiles[t] = this.world.createCollider(desc, this.body);
    }
  }

  /** Total material above rock, for conservation checks. */
  totalMaterial(): number {
    let s = 0;
    for (let i = 0; i < V * V; i++) s += this.soil[i] + this.loose[i];
    return s * CELL * CELL;
  }
}

const TMP = new THREE.Color();
const NX = [1, -1, 0, 0, 1, 1, -1, -1];
const NZ = [0, 0, 1, -1, 1, -1, 1, -1];
const ND = [1, 1, 1, 1, Math.SQRT2, Math.SQRT2, Math.SQRT2, Math.SQRT2];

const patchCache = new Float32Array(V * V).fill(NaN);
function fbmCache(ix: number, iz: number) {
  const i = iz * V + ix;
  let v = patchCache[i];
  if (Number.isNaN(v)) {
    v = fbm(ix * 0.02, iz * 0.02, 3) * 0.5 + 0.5;
    patchCache[i] = v;
  }
  return v;
}
