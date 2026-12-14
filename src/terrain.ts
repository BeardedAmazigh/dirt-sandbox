import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { fbm, hash2 } from './noise';
import { surfaceAt, landAt, finishSurface, outcrop, soilNoise, soilDepthAt, waterAt, roadAt, padAt, fieldAt, ROAD_HALF, riverAt, heathAt, lakeAt } from './mapgen';
import { GROUPS_EXTRA } from './groups';

/**
 * Layered heightfield ("column voxels").
 * Each vertex stores three material layers, bottom to top:
 *   rock  – not diggable
 *   soil  – compact, cohesive native soil: holds steep (~70°) walls
 *   loose – disturbed / dumped material: slumps at its angle of repose (~36°)
 */

import { N, CELL, SIZE, HALF } from './sim/grid';
export { N, CELL, SIZE, HALF };
/** How far below the old rock bed the diggable ground goes (m): deeper than any machine reaches. */
const DIGGABLE_DEPTH = 120;
const V = N + 1; // vertices per side
const TILE = 64; // collider tile, in cells
const TILES = N / TILE;
/** Render chunks (cells per side) and their level-of-detail vertex steps. */
const CH = 64;
// Relaxation blocks (cells): each keeps its own dirty rectangle, so edits far apart (a dig here, a
// truck's ruts there) relax only around themselves rather than over the rectangle spanning both.
const RB = 32;
const RBS = N / RB;
const CHUNKS = N / CH;
const LOD_STEPS = [1, 2, 4, 8];
const LOD_DIST = [24, 60, 140];

// Loose soil: starts to slide above its static angle of repose and stops at the
// (lower) dynamic angle, so slopes fail in quick slumps and then hold.
const TAN_LOOSE = Math.tan((38 * Math.PI) / 180);
const TAN_LOOSE_STOP = Math.tan((34 * Math.PI) / 180);
const TAN_COMPACT = Math.tan((72 * Math.PI) / 180);
// Under water loose soil turns to mud and spreads out flat.
const TAN_MUD = Math.tan((14 * Math.PI) / 180);
const TAN_MUD_STOP = Math.tan((11 * Math.PI) / 180);

export { surfaceAt };

/** What a dozer blade's sweep did and felt (see Terrain.bladeCut). */
export interface BladeCut {
  loose: number; native: number; areaNative: number; areaLoose: number; heap: number; onRock: number;
  nx: number; nz: number; nv: number;
}

const COL_GRASS_A = new THREE.Color('#4f7a30');
const COL_GRASS_B = new THREE.Color('#7b9a42');
const COL_GRASS_DRY = new THREE.Color('#a39c58');
const COL_GRASS_LUSH = new THREE.Color('#3d6a2a');
const COL_GRAVEL = new THREE.Color('#a59c88');
const COL_GRAVEL_D = new THREE.Color('#857c6a');
const COL_YARD = new THREE.Color('#9a927f');
const COL_FARMYARD = new THREE.Color('#a18c68');
const COL_FURROW = new THREE.Color('#6e4e33');
const COL_FURROW_L = new THREE.Color('#8b6844');
const COL_STUBBLE = new THREE.Color('#b9a05e');
const COL_DIRT_A = new THREE.Color('#985532');
const COL_DIRT_B = new THREE.Color('#7c4127');
const COL_CUT = new THREE.Color('#6a3920');
const COL_PILE = new THREE.Color('#8a4a2c');
const COL_ROCK = new THREE.Color('#aaa294');
const COL_ROCK_DARK = new THREE.Color('#7b746a');
const COL_ROCK_WARM = new THREE.Color('#a8927a');
const COL_MOSS = new THREE.Color('#6f7f4a');
const COL_TOPSOIL = new THREE.Color('#9a6a42');
const COL_WET = new THREE.Color('#6d5a44');
const COL_DEEP = new THREE.Color('#4f5a4c');
const COL_SAND = new THREE.Color('#c4a979');
const COL_ROCK_HIGH = new THREE.Color('#cbc7bd');
const COL_DUNE = new THREE.Color('#d6bd86');
const COL_DUNE_D = new THREE.Color('#bfa070');
const COL_HEATHER = new THREE.Color('#7f6a5a');
const COL_BEACH = new THREE.Color('#dcc795');

export class Terrain {
  rock = new Float32Array(V * V);
  /**
   * Where the solid rock under the topsoil was when the map was made. Under soil the ground goes
   * on down as far as anyone digs (weathered rock, harder and stonier, see Stones): `rock` there
   * is far below; only bare rock (crags, the quarry face) stays rock to the surface.
   */
  bed = new Float32Array(V * V);
  soil = new Float32Array(V * V);
  loose = new Float32Array(V * V);
  /** 0 = pristine meadow … 255 = fully disturbed (grass gone). */
  disturbed = new Uint8Array(V * V);
  /** Freshly cut native soil (darker), decays slowly. */
  fresh = new Float32Array(V * V);
  /** How far heavy wheels and tracks have pressed the native soil down here (mm). */
  pressed = new Uint8Array(V * V);

  /** Water surface height per vertex (-Infinity where dry). */
  water = new Float32Array(V * V);
  /** What people made of the ground here: 0 wild, 1 road, 2 yard, 3 farmyard, 4 corn field, 5 wheat field. */
  paved = new Uint8Array(V * V);
  /** How far into the made ground (0 at its edge … 255 well inside), and the road's wheel ruts. */
  pavedK = new Uint8Array(V * V);
  /** Sand at the surface (0 … 255): the heath's dunes and the lake's beaches. */
  sand = new Uint8Array(V * V);

  /** All terrain chunk meshes. */
  readonly mesh = new THREE.Group();
  private mat: THREE.MeshStandardMaterial;
  private chunks: { mesh: THREE.Mesh; lod: number; dirty: boolean; x0: number; z0: number; x1: number; z1: number }[] = [];
  /** Chunks with edits since the last update(), each with its edited vertex rectangle (see markDirty). */
  private edited: number[] = [];
  private editRect = new Int32Array(CHUNKS * CHUNKS * 4).fill(-1);
  private lodIndex: THREE.BufferAttribute[] = [];
  private view = new THREE.Vector3(4, 0, 6);
  // The physics collider is split into tiles so a dig only rebuilds the tiles it touched. Each tile
  // hangs on its own fixed body: Rapier wakes everything touching a body whose colliders change, so
  // one shared body would wake every sleeping object on the map at each rebuild during a dig.
  private tileBodies: (RAPIER.RigidBody | null)[] = new Array(TILES * TILES).fill(null);
  private tiles: (RAPIER.Collider | null)[] = new Array(TILES * TILES).fill(null);
  private tileDirty = new Uint8Array(TILES * TILES);

  // Dirty rectangles for relaxation, one per RB block (vertex coords, inclusive; x0 < 0: clean), and
  // the blocks that have one. relaxScan holds one iteration's scan rectangles.
  private relaxRect = new Int32Array(RBS * RBS * 4).fill(-1);
  private relaxList: number[] = [];
  private relaxScan = new Int32Array(RBS * RBS * 4).fill(-1);
  private scanList: number[] = [];
  /**
   * Edit count of each RB block, bumped by every change to the ground there: callers that cache work
   * over the ground (GranularSim.excavate) can tell that nothing under them changed.
   */
  readonly blockVer = new Uint32Array(RBS * RBS);
  private meshDirty = false;
  private colliderDirty = false;
  private colliderTimer = 0;
  /** Called after the visual surface changes (grass/clods reseat). */
  onSurfaceChanged: ((x0: number, z0: number, x1: number, z1: number) => void) | null = null;
  private sx0 = V; private sz0 = V; private sx1 = -1; private sz1 = -1;
  /** Vertices changed since the GPU's copy of the heights was last refreshed (see takeGpuRect). */
  private gx0 = V; private gz0 = V; private gx1 = -1; private gz1 = -1;

  constructor(private world: RAPIER.World) {
    // The smooth large-scale land is sampled every metre and interpolated; the fine detail,
    // quarry face and river channel are evaluated per vertex.
    const C = 4, NC = N / C + 1;
    const land = new Float32Array(NC * NC), outc = new Float32Array(NC * NC), noise = new Float32Array(NC * NC), sandC = new Float32Array(NC * NC);
    for (let cz = 0; cz < NC; cz++) for (let cx = 0; cx < NC; cx++) {
      const x = cx * C * CELL - HALF, z = cz * C * CELL - HALF, k = cz * NC + cx;
      land[k] = landAt(x, z); outc[k] = outcrop(x, z); noise[k] = soilNoise(x, z);
      const L = lakeAt(x, z);
      sandC[k] = Math.max(heathAt(x, z), 1 - THREE.MathUtils.smoothstep(L.d, 1.08, 1.32));
    }
    const lerpC = (a: Float32Array, ix: number, iz: number) => {
      const gx = Math.min(ix / C, NC - 1.0001), gz = Math.min(iz / C, NC - 1.0001);
      const x0 = Math.floor(gx), z0 = Math.floor(gz), fx = gx - x0, fz = gz - z0, k = z0 * NC + x0;
      return (a[k] * (1 - fx) + a[k + 1] * fx) * (1 - fz) + (a[k + NC] * (1 - fx) + a[k + NC + 1] * fx) * fz;
    };
    const surf = this.loose; // scratch: surface heights (cleared below)
    for (let iz = 0; iz < V; iz++) for (let ix = 0; ix < V; ix++) {
      const x = ix * CELL - HALF, z = iz * CELL - HALF, i = iz * V + ix;
      surf[i] = finishSurface(x, z, lerpC(land, ix, iz));
      this.sand[i] = Math.round(255 * lerpC(sandC, ix, iz));
      this.water[i] = waterAt(x, z);
      const road = roadAt(x, z);
      if (road.d < ROAD_HALF + 1.2) {
        this.paved[i] = 1;
        // 255 at the centre line falling to 0 at the soft edge; ruts where the wheels run.
        this.pavedK[i] = Math.round(255 * (1 - THREE.MathUtils.smoothstep(road.d, ROAD_HALF - 0.6, ROAD_HALF + 1.2)));
        const rut = Math.abs(road.d - 1.15) < 0.32 ? 1 : 0;
        if (rut && this.pavedK[i] > 250) this.pavedK[i] = 254 - Math.round(hash2(ix, iz) * 2);
        if (!rut && this.pavedK[i] === 255) this.pavedK[i] = 255;
      } else {
        const pad = padAt(x, z, 0.8);
        const f = fieldAt(x, z);
        if (pad) { this.paved[i] = pad.kind === 'yard' ? 2 : 3; this.pavedK[i] = 255; }
        else if (f && Math.abs(riverAt(x, z).sd) > 12) { this.paved[i] = f.crop === 'corn' ? 4 : 5; this.pavedK[i] = 255; }
      }
    }
    for (let iz = 0; iz < V; iz++) for (let ix = 0; ix < V; ix++) {
      const i = iz * V + ix;
      const xl = Math.max(0, ix - 4), xr = Math.min(N, ix + 4), zd = Math.max(0, iz - 4), zu = Math.min(N, iz + 4);
      const slope = Math.hypot(surf[iz * V + xr] - surf[iz * V + xl], surf[zu * V + ix] - surf[zd * V + ix]) / (8 * CELL);
      const d = soilDepthAt(ix * CELL - HALF, iz * CELL - HALF, surf[i], slope, lerpC(outc, ix, iz), lerpC(noise, ix, iz));
      this.bed[i] = surf[i] - d;
      const deep = d >= 0.05 ? DIGGABLE_DEPTH : 0;
      this.rock[i] = surf[i] - d - deep;
      this.soil[i] = d + deep;
    }
    this.loose.fill(0);

    const mat = groundMaterial();
    this.mat = mat;
    for (let l = 0; l < LOD_STEPS.length; l++) this.lodIndex.push(chunkIndex(CH / LOD_STEPS[l]));
    for (let c = 0; c < CHUNKS * CHUNKS; c++) {
      const m = new THREE.Mesh(new THREE.BufferGeometry(), mat);
      m.receiveShadow = true;
      m.castShadow = true;
      m.layers.enable(2); // terrain layer for the outline pass
      this.mesh.add(m);
      this.chunks.push({ mesh: m, lod: -1, dirty: true, x0: 0, z0: 0, x1: N, z1: N });
    }
    this.updateChunks(Infinity);

    this.tileDirty.fill(1);
    this.rebuildCollider();
  }

  index(ix: number, iz: number) { return iz * V + ix; }
  /** Topsoil left over the old rock bed at vertex i (m): 0 once dug down into the weathered rock below. */
  topsoil(i: number) { return Math.max(0, this.rock[i] + this.soil[i] - this.bed[i]); }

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

  /**
   * The vertex rectangle [x0, z0, x1, z1] changed since the last call, or null: for simulations on
   * the GPU that keep their own copy of the heights. Clears it.
   */
  takeGpuRect(): [number, number, number, number] | null {
    if (this.gx1 < 0) return null;
    const r: [number, number, number, number] = [this.gx0, this.gz0, this.gx1, this.gz1];
    this.gx0 = V; this.gz0 = V; this.gx1 = -1; this.gz1 = -1;
    return r;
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
    {
      const b = Math.min(RBS - 1, (iz / RB) | 0) * RBS + Math.min(RBS - 1, (ix / RB) | 0), r = b * 4, rr = this.relaxRect;
      this.blockVer[b]++;
      if (rr[r] < 0) { this.relaxList.push(b); rr[r] = ix; rr[r + 1] = iz; rr[r + 2] = ix; rr[r + 3] = iz; } else {
        if (ix < rr[r]) rr[r] = ix; if (iz < rr[r + 1]) rr[r + 1] = iz;
        if (ix > rr[r + 2]) rr[r + 2] = ix; if (iz > rr[r + 3]) rr[r + 3] = iz;
      }
    }
    if (ix < this.sx0) this.sx0 = ix; if (ix > this.sx1) this.sx1 = ix;
    if (iz < this.sz0) this.sz0 = iz; if (iz > this.sz1) this.sz1 = iz;
    if (ix < this.gx0) this.gx0 = ix; if (ix > this.gx1) this.gx1 = ix;
    if (iz < this.gz0) this.gz0 = iz; if (iz > this.gz1) this.gz1 = iz;
    this.meshDirty = true;
    this.colliderDirty = true;
    // The render chunk's own edit rectangle, so a dig redraws only the rows it changed.
    const c = Math.min(CHUNKS - 1, (iz / CH) | 0) * CHUNKS + Math.min(CHUNKS - 1, (ix / CH) | 0), r = c * 4, er = this.editRect;
    if (er[r] < 0) { this.edited.push(c); er[r] = ix; er[r + 1] = iz; er[r + 2] = ix; er[r + 3] = iz; } else {
      if (ix < er[r]) er[r] = ix; if (iz < er[r + 1]) er[r + 1] = iz;
      if (ix > er[r + 2]) er[r + 2] = ix; if (iz > er[r + 3]) er[r + 3] = iz;
    }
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
        this.markDirty(ix, iz);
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
      } else { this.disturb(jx, jz, 255, 110); this.markDirty(jx, jz); } // disturb() marks only ground not yet disturbed
    }
  }

  /**
   * Rip the native soil at (x, z) down to `floorY` (a ripper shank): it becomes loose, so a
   * blade or bucket moves it far more easily. The surface does not change height. Returns the
   * native volume loosened (m³).
   */
  loosen(x: number, z: number, floorY: number): number {
    const ix = Math.round(this.toGrid(x)), iz = Math.round(this.toGrid(z));
    if (ix < 1 || iz < 1 || ix > N - 1 || iz > N - 1) return 0;
    const i = iz * V + ix;
    const m = Math.min(this.soil[i], this.rock[i] + this.soil[i] - floorY);
    if (m <= 0.005) return 0;
    this.soil[i] -= m; this.loose[i] += m;
    this.disturb(ix, iz, 255, 120);
    this.markDirty(ix, iz);
    return m * CELL * CELL;
  }

  /**
   * A dozer blade's sweep. The steel's footprint is a rotated rectangle: `along` the blade's
   * forward direction (fx, fz) from its back plate (−back) to just past its face (0.05), and
   * `side` across it (−halfW…halfW along (−fz, fx)), measured from the cutting edge's middle
   * (cx, cz). Everything standing above the cutting edge there (edgeY + slope·side) is taken,
   * loose first, then native soil down to the rock, and goes down again just ahead of the face
   * (or behind the blade when it backs up), spread over the next metre or so: the heap the blade
   * shoves along, which then slumps at its angle of repose and spills off the blade's ends.
   * A heap standing as high as the blade's top (topY) spills off its ends, beside the machine.
   *
   * It also reports what the machine feels: the cross-section (m²) of native soil and of loose
   * fill the edge is cutting through just ahead of it, and the loose heap in front of the blade
   * standing above the edge (m³). `out.nx/nz/nv` sum where native soil was cut (for rocks in it).
   */
  bladeCut(cx: number, cz: number, fx: number, fz: number, halfW: number, back: number,
           edgeY: number, slope: number, topY: number, dir: number, out: BladeCut) {
    out.loose = 0; out.native = 0; out.areaNative = 0; out.areaLoose = 0; out.heap = 0; out.onRock = 0;
    out.nx = 0; out.nz = 0; out.nv = 0;
    const sx = -fz, sz = fx, area = CELL * CELL;
    const reach = back + 3.6, r = Math.hypot(halfW + 0.6, reach);
    const ix0 = Math.max(2, Math.floor(this.toGrid(cx - r))), ix1 = Math.min(N - 2, Math.ceil(this.toGrid(cx + r)));
    const iz0 = Math.max(2, Math.floor(this.toGrid(cz - r))), iz1 = Math.min(N - 2, Math.ceil(this.toGrid(cz + r)));
    if (ix0 > ix1 || iz0 > iz1) return;
    // Spread of the shoved earth ahead of the face: deterministic jitter per cell and step.
    this.bladeSeq = (this.bladeSeq + 1) & 1023;
    for (let iz = iz0; iz <= iz1; iz++) {
      for (let ix = ix0; ix <= ix1; ix++) {
        const x = ix * CELL - HALF - cx, z = iz * CELL - HALF - cz;
        const along = x * fx + z * fz, side = x * sx + z * sz;
        if (along < -back - 0.05 || along > reach || Math.abs(side) > halfW + 0.5) continue;
        const i = iz * V + ix;
        const e = edgeY + slope * THREE.MathUtils.clamp(side, -halfW, halfW);
        const h = this.rock[i] + this.soil[i] + this.loose[i];
        if (along > 0.05) {
          if (Math.abs(side) > halfW) continue;
          // Ahead: the edge's cut (a strip just in front) and the heap.
          if (along < 0.45) {
            const native = this.rock[i] + this.soil[i];
            const depthN = Math.max(0, native - Math.max(e, this.rock[i]));
            const depthL = Math.max(0, Math.min(this.loose[i], h - Math.max(e, native)));
            out.areaNative += depthN * CELL / 2; out.areaLoose += depthL * CELL / 2;
            if (this.rock[i] > e + 0.02) out.onRock = Math.max(out.onRock, this.rock[i] - e);
          }
          out.heap += Math.max(0, Math.min(this.loose[i], h - e)) * area;
          continue;
        }
        if (Math.abs(side) > halfW) continue;
        // Under the steel.
        const floor = Math.max(e, this.rock[i]);
        if (h <= floor + 0.003) continue;
        const depth = h - floor;
        const fromLoose = Math.min(this.loose[i], depth);
        this.loose[i] -= fromLoose;
        const fromSoil = Math.min(this.soil[i], depth - fromLoose);
        this.soil[i] -= fromSoil;
        const took = (fromLoose + fromSoil) * area;
        if (took <= 0) continue;
        out.loose += fromLoose * area; out.native += fromSoil * area;
        if (fromSoil > 0) {
          this.fresh[i] = 1;
          out.nx += (ix * CELL - HALF) * fromSoil * area; out.nz += (iz * CELL - HALF) * fromSoil * area; out.nv += fromSoil * area;
        }
        this.disturb(ix, iz, 255, 140);
        this.markDirty(ix, iz);
        // Where it goes: ahead of the face (or behind the back plate, backing up), across from
        // where it was; the blade's wings turn the earth at its ends in a little.
        const j = hash2(ix * 7 + this.bladeSeq, iz * 13 - this.bladeSeq);
        const s = Math.abs(side) > halfW - 0.5 ? side * 0.9 : side;
        let a = dir >= 0 ? 0.3 + j * 0.9 : -back - 0.3 - j * 0.6;
        let px = cx + fx * a + sx * s, pz = cz + fz * a + sz * s;
        if (dir >= 0 && this.heightAt(px, pz) > topY) {
          // Heaped as high as the blade: it rolls off the blade's ends into the windrows beside
          // the machine, clear of the tracks, never back over the top under the machine.
          const out = (side >= 0 ? 1 : -1) * (halfW + 0.35 + j * 0.7);
          a = 0.1 - j * 0.8;
          px = cx + fx * a + sx * out; pz = cz + fz * a + sz * out;
        }
        this.depositAt(px, pz, took);
      }
    }
  }
  private bladeSeq = 0;

  /**
   * A loaded track shoe or tyre pressing on native soil: in its footprint (a rectangle `halfLen`
   * along (dirX, dirZ), `halfWidth` across it) the soil sinks until it has been pressed down
   * `depth` (m), a little a step (`rate`, m). Soil already pressed that far takes no more (the
   * next pass only goes deeper if the load is heavier); paved roads and yards and bare rock do not
   * give. The soil pressed out rises as firm berms just outside the footprint, either side (it is
   * squeezed, not loosened: it holds its shape). Returns the volume moved (m³); nothing is lost.
   */
  press(cx: number, cz: number, dirX: number, dirZ: number, halfWidth: number, halfLen: number, depth: number, rate: number): number {
    const want = Math.min(250, Math.round(depth * 1000));
    if (want <= 0) return 0;
    const r = Math.hypot(halfWidth, halfLen);
    const ix0 = Math.max(1, Math.floor(this.toGrid(cx - r))), ix1 = Math.min(N - 1, Math.ceil(this.toGrid(cx + r)));
    const iz0 = Math.max(1, Math.floor(this.toGrid(cz - r))), iz1 = Math.min(N - 1, Math.ceil(this.toGrid(cz + r)));
    let moved = 0;
    for (let iz = iz0; iz <= iz1; iz++) {
      for (let ix = ix0; ix <= ix1; ix++) {
        const x = ix * CELL - HALF - cx, z = iz * CELL - HALF - cz;
        if (Math.abs(x * dirX + z * dirZ) > halfLen || Math.abs(-x * dirZ + z * dirX) > halfWidth) continue;
        const i = iz * V + ix;
        if (this.pressed[i] >= want || this.loose[i] > 0.06) continue;
        if (this.paved[i] >= 1 && this.paved[i] <= 3 && this.pavedK[i] > 120) continue;
        const d = Math.min((want - this.pressed[i]) / 1000, rate, this.soil[i]);
        const mm = Math.round(d * 1000);
        if (mm < 1) continue;
        // The berm cells: straight out to either side, just past the footprint's edge.
        // (dir is along the footprint, (-dirZ, dirX) across it.)
        const al = x * dirX + z * dirZ, out = halfWidth + CELL * 0.75;
        const bx = [cx + dirX * al - dirZ * out, cx + dirX * al + dirZ * out];
        const bz = [cz + dirZ * al + dirX * out, cz + dirZ * al - dirX * out];
        this.soil[i] -= d;
        this.pressed[i] = Math.min(255, this.pressed[i] + mm);
        moved += d * CELL * CELL;
        this.markDirty(ix, iz);
        for (let k = 0; k < 2; k++) {
          const jx = Math.max(1, Math.min(N - 1, Math.round(this.toGrid(bx[k])))), jz = Math.max(1, Math.min(N - 1, Math.round(this.toGrid(bz[k]))));
          const j = jz * V + jx;
          // Onto loose fill it would only slump back: there it is loose too.
          if (this.loose[j] > 0.02) this.loose[j] += d / 2; else this.soil[j] += d / 2;
          this.disturb(jx, jz, 255, 90);
          this.markDirty(jx, jz);
        }
      }
    }
    return moved;
  }

  /** Mark ground under a track/tyre as driven on (grass torn up, slight rut). */
  trample(x: number, z: number) {
    const ix = Math.round(this.toGrid(x)), iz = Math.round(this.toGrid(z));
    if (ix < 1 || iz < 1 || ix > N - 1 || iz > N - 1) return;
    const i = iz * V + ix;
    // Gravel roads and yards take traffic without tearing up; meadows and crops do not.
    if (this.paved[i] >= 1 && this.paved[i] <= 3 && this.pavedK[i] > 120) return;
    if (this.disturbed[i] < 255) this.disturb(ix, iz, 255, 90);
  }

  /**
   * Sum of the edit counts of the blocks under the world rectangle: it changes whenever the ground
   * there does (the counts only grow).
   */
  groundVersion(x0: number, z0: number, x1: number, z1: number): number {
    const bx0 = Math.max(0, Math.min(RBS - 1, Math.floor((this.toGrid(x0) - 1) / RB))), bx1 = Math.max(0, Math.min(RBS - 1, Math.floor((this.toGrid(x1) + 1) / RB)));
    const bz0 = Math.max(0, Math.min(RBS - 1, Math.floor((this.toGrid(z0) - 1) / RB))), bz1 = Math.max(0, Math.min(RBS - 1, Math.floor((this.toGrid(z1) + 1) / RB)));
    let v = 0;
    for (let bz = bz0; bz <= bz1; bz++) for (let bx = bx0; bx <= bx1; bx++) v += this.blockVer[bz * RBS + bx];
    return v;
  }

  /**
   * One relaxation iteration's scan rectangles: each dirty block's rectangle grown by a vertex (the
   * neighbours of what changed), split along block edges so no vertex is visited twice. Clears the
   * dirty rectangles, which the scan's own transfers then fill for the next iteration.
   */
  private takeRelaxScan() {
    const rr = this.relaxRect, sc = this.relaxScan, list = this.scanList;
    list.length = 0;
    for (const b of this.relaxList) {
      const r = b * 4;
      const x0 = Math.max(1, rr[r] - 1), z0 = Math.max(1, rr[r + 1] - 1), x1 = Math.min(N - 1, rr[r + 2] + 1), z1 = Math.min(N - 1, rr[r + 3] + 1);
      rr[r] = -1;
      if (x0 > x1 || z0 > z1) continue;
      const bx0 = Math.min(RBS - 1, (x0 / RB) | 0), bx1 = Math.min(RBS - 1, (x1 / RB) | 0);
      const bz0 = Math.min(RBS - 1, (z0 / RB) | 0), bz1 = Math.min(RBS - 1, (z1 / RB) | 0);
      for (let bz = bz0; bz <= bz1; bz++) {
        for (let bx = bx0; bx <= bx1; bx++) {
          // This block's share (the last block in a row also owns vertex N).
          const cx0 = Math.max(x0, bx * RB), cx1 = Math.min(x1, bx === RBS - 1 ? N : bx * RB + RB - 1);
          const cz0 = Math.max(z0, bz * RB), cz1 = Math.min(z1, bz === RBS - 1 ? N : bz * RB + RB - 1);
          if (cx0 > cx1 || cz0 > cz1) continue;
          const c = bz * RBS + bx, q = c * 4;
          if (sc[q] < 0) { list.push(c); sc[q] = cx0; sc[q + 1] = cz0; sc[q + 2] = cx1; sc[q + 3] = cz1; } else {
            if (cx0 < sc[q]) sc[q] = cx0; if (cz0 < sc[q + 1]) sc[q + 1] = cz0;
            if (cx1 > sc[q + 2]) sc[q + 2] = cx1; if (cz1 > sc[q + 3]) sc[q + 3] = cz1;
          }
        }
      }
    }
    this.relaxList.length = 0;
    // Row-major by block, as the single rectangle used to be scanned row-major.
    list.sort((a, b) => a - b);
  }

  /** Granular relaxation over the dirty regions. Call every physics step. */
  relax(iterations = 3) {
    if (!this.relaxList.length) return;
    const rock = this.rock, soil = this.soil, loose = this.loose;
    for (let it = 0; it < iterations; it++) {
      this.takeRelaxScan();
      let moved = false;
      for (const c of this.scanList) {
        const q = c * 4, sc = this.relaxScan;
        const x0 = sc[q], z0 = sc[q + 1], x1 = sc[q + 2], z1 = sc[q + 3];
        sc[q] = -1;
        for (let iz = z0; iz <= z1; iz++) {
          for (let ix = x0; ix <= x1; ix++) {
            const i = iz * V + ix;
            // Height of i, kept up to date as it gives material away (same sums as height()).
            let hi = rock[i] + soil[i] + loose[i];
            // Under water, loose soil slumps as mud. Asked only once a neighbour is steep enough for
            // mud to matter (mud's angle is the lower one), as the water lookup is not free.
            let mud = -1;
            for (let n = 0; n < 8; n++) {
              const dx = NX[n], dz = NZ[n];
              const jx = ix + dx, jz = iz + dz;
              if (jx < 0 || jz < 0 || jx > N || jz > N) continue;
              const j = jz * V + jx;
              const dist = ND[n] * CELL;
              const diff = hi - (rock[j] + soil[j] + loose[j]);
              if (diff <= 0) continue;
              if (loose[i] > 0 && diff - TAN_MUD * dist > 0.002) {
                if (mud < 0) mud = this.submerged !== null && this.submerged(ix, iz) ? 1 : 0;
                if (diff - (mud ? TAN_MUD : TAN_LOOSE) * dist > 0.002) {
                  // Move enough to bring this pair down to the stopping angle (shared
                  // between the up-to-8 neighbours that may also be taking material).
                  const m = Math.min(loose[i], (diff - (mud ? TAN_MUD_STOP : TAN_LOOSE_STOP) * dist) * 0.2);
                  loose[i] -= m; loose[j] += m;
                  hi = rock[i] + soil[i] + loose[i];
                  if (this.disturbed[j] < 255) this.disturbed[j] = 255;
                  this.markDirty(ix, iz); this.markDirty(jx, jz);
                  moved = true;
                  continue;
                }
              }
              const excessCompact = diff - TAN_COMPACT * dist;
              if (excessCompact > 0.002 && soil[i] > 0) {
                // Wall failure: native soil collapses into loose material.
                const m = Math.min(soil[i], excessCompact * 0.4);
                soil[i] -= m; loose[j] += m;
                hi = rock[i] + soil[i] + loose[i];
                this.fresh[i] = 1; this.disturbed[i] = 255; this.disturbed[j] = 255;
                this.markDirty(ix, iz); this.markDirty(jx, jz);
                moved = true;
              }
            }
          }
        }
      }
      if (!moved) break;
    }
  }

  /** Whether vertex (ix, iz) is under water (set by the water simulation): loose soil there slumps as mud. */
  submerged: ((ix: number, iz: number) => boolean) | null = null;

  /** Where the camera is: nearby chunks get full detail. */
  setView(p: THREE.Vector3) { this.view.copy(p); }

  /** Push pending changes to GPU and physics. */
  update(dt: number) {
    if (this.meshDirty) {
      // Colours read up to 6 vertices around (ambient occlusion): refresh that far out, in every chunk it reaches.
      const er = this.editRect;
      for (const e of this.edited) {
        const r = e * 4;
        const x0 = Math.max(0, er[r] - 7), x1 = Math.min(N, er[r + 2] + 7);
        const z0 = Math.max(0, er[r + 1] - 7), z1 = Math.min(N, er[r + 3] + 7);
        er[r] = -1;
        const c0x = Math.floor(Math.max(0, x0 - 1) / CH), c1x = Math.min(CHUNKS - 1, Math.floor(x1 / CH));
        const c0z = Math.floor(Math.max(0, z0 - 1) / CH), c1z = Math.min(CHUNKS - 1, Math.floor(z1 / CH));
        for (let cz = c0z; cz <= c1z; cz++) for (let cx = c0x; cx <= c1x; cx++) {
          const ch = this.chunks[cz * CHUNKS + cx];
          if (!ch.dirty) { ch.dirty = true; ch.x0 = x0; ch.z0 = z0; ch.x1 = x1; ch.z1 = z1; continue; }
          ch.x0 = Math.min(ch.x0, x0); ch.z0 = Math.min(ch.z0, z0); ch.x1 = Math.max(ch.x1, x1); ch.z1 = Math.max(ch.z1, z1);
        }
      }
      this.edited.length = 0;
      this.onSurfaceChanged?.(Math.max(0, this.sx0 - 3), Math.max(0, this.sz0 - 3), Math.min(N, this.sx1 + 3), Math.min(N, this.sz1 + 3));
      this.sx0 = V; this.sz0 = V; this.sx1 = -1; this.sz1 = -1;
      this.meshDirty = false;
    }
    this.updateChunks(10);
    this.colliderTimer -= dt;
    if (this.colliderDirty && this.colliderTimer <= 0) {
      this.rebuildCollider();
      this.colliderDirty = false;
      this.colliderTimer = 0.1;
    }
  }

  /** Rebuild edited chunks, and up to `budget` chunks whose level of detail changed. */
  private updateChunks(budget: number) {
    const span = CH * CELL;
    for (let c = 0; c < this.chunks.length; c++) {
      const ch = this.chunks[c];
      const cx = c % CHUNKS, cz = (c / CHUNKS) | 0;
      const wx = -HALF + (cx + 0.5) * span, wz = -HALF + (cz + 0.5) * span;
      const d = Math.max(0, Math.hypot(this.view.x - wx, this.view.z - wz) - span * 0.71);
      let lod = 0;
      while (lod < LOD_DIST.length && d > LOD_DIST[lod]) lod++;
      if (ch.dirty && lod === ch.lod) this.patchChunk(c, lod);
      else if (ch.dirty || (lod !== ch.lod && budget-- > 0)) {
        this.buildChunk(c, lod);
        ch.lod = lod;
        ch.dirty = false;
      }
    }
  }

  private buildChunk(c: number, lod: number) {
    const s = LOD_STEPS[lod], n = CH / s, row = n + 1, gv = row * row;
    const total = gv + 4 * row;
    const pos = new Float32Array(total * 3), col = new Float32Array(total * 3), nrm = new Float32Array(total * 3);
    const rk = new Float32Array(total * 3);
    this.fillChunk(c, s, pos, col, nrm, rk, 0, n, 0, n);
    const old = this.chunks[c].mesh.geometry;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
    geo.setAttribute('normal', new THREE.BufferAttribute(nrm, 3));
    geo.setAttribute('rocky', new THREE.BufferAttribute(rk, 3));
    geo.setIndex(this.lodIndex[lod]);
    geo.computeBoundingSphere();
    this.chunks[c].mesh.geometry = geo;
    old.dispose();
  }

  /** Chunk c's vertices in rows j0..j1, columns k0..k1 (LOD step s), and its skirts. */
  private fillChunk(c: number, s: number, pos: Float32Array, col: Float32Array, nrm: Float32Array, rk: Float32Array,
                    j0: number, j1: number, k0: number, k1: number) {
    const n = CH / s, row = n + 1, gv = row * row;
    const ox = (c % CHUNKS) * CH, oz = ((c / CHUNKS) | 0) * CH;
    const tmp = TMP2;
    for (let j = j0; j <= j1; j++) {
      for (let k = k0; k <= k1; k++) {
        const ix = ox + k * s, iz = oz + j * s, i = iz * V + ix, v = (j * row + k) * 3;
        pos[v] = ix * CELL - HALF; pos[v + 1] = this.height(i); pos[v + 2] = iz * CELL - HALF;
        this.colorFor(i, ix, iz, tmp);
        col[v] = tmp.r; col[v + 1] = tmp.g; col[v + 2] = tmp.b;
        // Rock; looseness (dumped or spilled material is rubbly, native soil firm); bare earth.
        rk[v] = this.rocky;
        rk[v + 1] = Math.min(1, this.loose[i] / 0.12);
        rk[v + 2] = this.bare;
        const hl = this.height(iz * V + Math.max(0, ix - s)), hr = this.height(iz * V + Math.min(N, ix + s));
        const hd = this.height(Math.max(0, iz - s) * V + ix), hu = this.height(Math.min(N, iz + s) * V + ix);
        const nx = hl - hr, ny = 2 * s * CELL, nz = hd - hu, l = Math.hypot(nx, ny, nz);
        nrm[v] = nx / l; nrm[v + 1] = ny / l; nrm[v + 2] = nz / l;
      }
    }
    // Skirts hang below the chunk's edges to hide cracks against coarser neighbours.
    const drop = 0.6 + s * 0.9;
    for (let side = 0; side < 4; side++) {
      for (let t = 0; t <= n; t++) {
        const g = skirtGrid(side, t, n) * 3, v = (gv + side * row + t) * 3;
        pos[v] = pos[g]; pos[v + 1] = pos[g + 1] - drop; pos[v + 2] = pos[g + 2];
        col[v] = col[g]; col[v + 1] = col[g + 1]; col[v + 2] = col[g + 2];
        rk[v] = rk[g]; rk[v + 1] = rk[g + 1]; rk[v + 2] = rk[g + 2];
        nrm[v] = nrm[g]; nrm[v + 1] = nrm[g + 1]; nrm[v + 2] = nrm[g + 2];
      }
    }
  }

  /**
   * An edited chunk at the same level of detail: rewrite only the edited rows in its existing
   * buffers and send only those (and the skirts) to the GPU, instead of a whole new geometry.
   */
  private patchChunk(c: number, lod: number) {
    const ch = this.chunks[c];
    ch.dirty = false;
    const geo = ch.mesh.geometry;
    const P = geo.getAttribute('position') as THREE.BufferAttribute;
    if (!P) { this.buildChunk(c, lod); return; }
    const s = LOD_STEPS[lod], n = CH / s, row = n + 1, gv = row * row;
    const ox = (c % CHUNKS) * CH, oz = ((c / CHUNKS) | 0) * CH;
    const k0 = Math.max(0, Math.floor((ch.x0 - ox) / s)), k1 = Math.min(n, Math.ceil((ch.x1 - ox) / s));
    const j0 = Math.max(0, Math.floor((ch.z0 - oz) / s)), j1 = Math.min(n, Math.ceil((ch.z1 - oz) / s));
    if (k0 > k1 || j0 > j1) return;
    const C = geo.getAttribute('color') as THREE.BufferAttribute, Nm = geo.getAttribute('normal') as THREE.BufferAttribute;
    const R = geo.getAttribute('rocky') as THREE.BufferAttribute;
    this.fillChunk(c, s, P.array as Float32Array, C.array as Float32Array, Nm.array as Float32Array, R.array as Float32Array, j0, j1, k0, k1);
    for (const a of [P, C, Nm, R]) {
      const w = a.itemSize;
      a.clearUpdateRanges();
      a.addUpdateRange(j0 * row * w, (j1 - j0 + 1) * row * w);
      a.addUpdateRange(gv * w, 4 * row * w);
      a.needsUpdate = true;
    }
    geo.computeBoundingSphere();
  }

  /** Water surface at (x, z), or -Infinity where dry. */
  waterAt(x: number, z: number) {
    const ix = Math.round(THREE.MathUtils.clamp(this.toGrid(x), 0, N));
    const iz = Math.round(THREE.MathUtils.clamp(this.toGrid(z), 0, N));
    return this.water[iz * V + ix];
  }

  /** Set by colorFor: whether the vertex is bare rock. */
  private rocky = 0;
  /** Bare earth (0 turf … 1 dug/dumped) of the vertex colorFor last coloured. */
  private bare = 0;
  private colorFor(i: number, ix: number, iz: number, out: THREE.Color) {
    const n = hash2(ix * 7, iz * 13);
    const cover = this.soil[i] + this.loose[i];
    const h = this.height(i);
    this.bare = 0;
    if (cover < 0.06) {
      // Exposed rock: the shader draws the stone itself (in world space, so it stays crisp on
      // steep faces); the vertex colour is what shows between the stones: scrubby moss and grit.
      this.rocky = 1;
      out.copy(COL_MOSS).lerp(COL_TOPSOIL, 0.35 + n * 0.3);
      if (h > 30) out.lerp(COL_ROCK_HIGH, THREE.MathUtils.smoothstep(h, 30, 60) * 0.4);
      return;
    }
    this.rocky = 0;
    const wl = this.water[i];
    if (h < wl - 0.02) {
      // River bed: wet earth, greener and darker with depth.
      out.copy(COL_WET).lerp(COL_DEEP, THREE.MathUtils.clamp((wl - h) / 1.4, 0, 1)).multiplyScalar(0.9 + n * 0.15);
      this.bare = 1;
      return;
    }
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
    this.bare = Math.min(1, d);
    if (d >= 1) { out.copy(dirt).multiplyScalar(ao); return; }

    // Meadow, with an orange topsoil band where the slope is steep (cut edges, cliff tops).
    const made = this.paved[i];
    if (slope > 1.4) {
      out.copy(COL_TOPSOIL).lerp(COL_DIRT_B, n * 0.5);
    } else if (h < wl + 0.7 && made !== 1 && this.sand[i] < 128) {
      out.copy(COL_SAND).lerp(COL_DIRT_A, n * 0.35); // gravelly bank at the water's edge
    } else {
      this.grassColor(ix, iz, h, wl, n, out);
      const sd = this.sand[i] / 255;
      if (sd > 0 && !made) {
        // Dunes: pale sand, darker in the hollows, with patches of heather; beaches paler still.
        const p = fbmCache(ix, iz);
        const sandC = TMP3.copy(COL_DUNE).lerp(COL_DUNE_D, n * 0.4 + Math.max(0, 1 - ao) * 0.8);
        if (wl > -1e9) sandC.lerp(COL_BEACH, 0.6);
        else sandC.lerp(COL_HEATHER, THREE.MathUtils.smoothstep(p, 0.55, 0.75) * 0.7);
        out.lerp(sandC, THREE.MathUtils.smoothstep(sd, 0.15, 0.6));
      }
    }
    if (made) {
      const k = this.pavedK[i] / 255;
      const g = TMP3.copy(COL_GRASS_A);
      if (made === 1) {
        g.copy(COL_GRAVEL).lerp(COL_GRAVEL_D, n * 0.5);
        if (this.pavedK[i] > 250 && this.pavedK[i] < 255) g.lerp(COL_GRAVEL_D, 0.75); // wheel ruts
        else if (k > 0.98) g.lerp(COL_GRASS_DRY, (fbmCache(ix, iz) > 0.62 ? 0.25 : 0)); // weeds down the middle
      } else if (made === 2) {
        g.copy(COL_YARD).lerp(COL_GRAVEL_D, n * 0.4 + (fbmCache(ix, iz) > 0.6 ? 0.25 : 0));
      } else if (made === 3) {
        g.copy(COL_FARMYARD).lerp(COL_GRAVEL_D, n * 0.35);
      } else {
        // Furrows run along x every 0.75 m.
        const row = Math.abs(((iz * CELL) / 0.75) % 1 - 0.5) * 2;
        if (made === 4) g.copy(COL_FURROW).lerp(COL_FURROW_L, row * 0.8 + n * 0.2);
        else g.copy(COL_STUBBLE).lerp(COL_FURROW_L, (1 - row) * 0.35 + n * 0.15);
      }
      out.lerp(g, k);
    }
    out.lerp(dirt, d).multiplyScalar(ao);
  }

  /** Meadow: patchy, drier on rises and lusher near water. */
  private grassColor(ix: number, iz: number, h: number, wl: number, n: number, out: THREE.Color) {
    const patch = fbmCache(ix, iz);
    out.copy(COL_GRASS_A).lerp(COL_GRASS_B, THREE.MathUtils.clamp(patch * 0.8 + n * 0.3, 0, 1));
    const dry = dryCache(ix, iz);
    out.lerp(COL_GRASS_DRY, THREE.MathUtils.smoothstep(dry, 0.5, 0.8) * 0.75);
    if (wl > -1e9) out.lerp(COL_GRASS_LUSH, (1 - THREE.MathUtils.smoothstep(h - wl, 0.7, 4)) * 0.6);
    if (h > 26) out.lerp(COL_GRASS_DRY, THREE.MathUtils.smoothstep(h, 26, 55) * 0.35);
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
      const body = this.tileBodies[t] ??= this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
      this.tiles[t] = this.world.createCollider(desc, body);
    }
  }

  /** Total material above rock, for conservation checks. */
  totalMaterial(): number {
    let s = 0;
    for (let i = 0; i < V * V; i++) s += this.soil[i] + this.loose[i];
    return s * CELL * CELL;
  }
}


/** The ground's material: vertex colours plus world-space detail, and the rock drawn in the shader (attribute `rocky`). */
/** How recently the ground was under free water (water.ts), over the whole map; dark and glossy while wet. */
export const wetUniform: { value: THREE.Texture } = {
  value: Object.assign(new THREE.DataTexture(new Uint8Array(1), 1, 1, THREE.RedFormat, THREE.UnsignedByteType), { needsUpdate: true }),
};

/**
 * Contour lines drawn on the ground: on (1) or off (0), and their spacing (m). Every fifth line is
 * an index contour, drawn bolder. They follow the ground as it is dug and dumped, since they come
 * from each pixel's height.
 */
export const contours = { on: { value: 1 }, step: { value: 1 } };

export function groundMaterial() {
  const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.95, metalness: 0 });
  // Fine-scale procedural detail so the 0.5 m colour grid never reads as squares.
  const rockU = {
    uRock: { value: COL_ROCK }, uRockDark: { value: COL_ROCK_DARK }, uRockWarm: { value: COL_ROCK_WARM },
    uRockHigh: { value: COL_ROCK_HIGH }, uWet: wetUniform, uMapHalf: { value: HALF },
    uDirt: { value: COL_DIRT_A }, uTurf: { value: COL_GRASS_A },
    uContour: contours.on, uContourStep: contours.step,
  };
  mat.onBeforeCompile = (sh) => {
    Object.assign(sh.uniforms, rockU);
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nattribute vec3 rocky; varying float vRocky; varying float vLoose; varying float vBare; varying vec3 vWPos; varying vec3 vWNrm;')
      .replace('#include <worldpos_vertex>', '#include <worldpos_vertex>\nvRocky = rocky.x; vLoose = rocky.y; vBare = rocky.z; vWPos = (modelMatrix * vec4(transformed, 1.0)).xyz; vWNrm = normalize(mat3(modelMatrix) * objectNormal);');
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', `#include <common>
        uniform vec3 uRock; uniform vec3 uRockDark; uniform vec3 uRockWarm; uniform vec3 uRockHigh;
        uniform sampler2D uWet; uniform float uMapHalf; float gWet;
        uniform vec3 uDirt; uniform vec3 uTurf;
        uniform float uContour; uniform float uContourStep;
        /** Coverage of a line every 'step' m of height, about 'px' pixels wide, anti-aliased. */
        float contourLine(float h, float step, float px) {
          float f = h / step, w = fwidth(f);
          float d = abs(fract(f + 0.5) - 0.5) / max(w, 1e-5);
          // Where the lines would crowd closer than a few pixels (cliffs, far away) they fade out.
          return (1.0 - smoothstep(px * 0.5, px * 0.5 + 1.0, d)) * (1.0 - smoothstep(0.15, 0.4, w));
        }
        varying float vRocky; varying float vLoose; varying float vBare; varying vec3 vWPos; varying vec3 vWNrm;
        vec3 gBump = vec3(0.0); float gDirt = 0.0;
        float h21(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
        float vn(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
          return mix(mix(h21(i), h21(i + vec2(1, 0)), f.x), mix(h21(i + vec2(0, 1)), h21(i + vec2(1, 1)), f.x), f.y); }
        // Cells (Worley): x = distance to the nearest centre, y = to the second, z = the cell's id;
        // o = from this point to the nearest centre.
        vec3 cells(vec2 p, out vec2 o) {
          vec2 i = floor(p), f = fract(p);
          float d1 = 9.0, d2 = 9.0, id = 0.0; o = vec2(0.0);
          for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) {
            vec2 g = vec2(float(x), float(y));
            vec2 r = g + 0.15 + vec2(h21(i + g), h21(i + g + 17.3)) * 0.7 - f;
            float d = dot(r, r);
            if (d < d1) { d2 = d1; d1 = d; id = h21(i + g + 5.1); o = r; } else if (d < d2) d2 = d;
          }
          return vec3(sqrt(d1), sqrt(d2), id);
        }`)
      .replace('#include <color_fragment>', `#include <color_fragment>
        float dn = vn(vWPos.xz * 2.7) * 0.6 + vn(vWPos.xz * 9.0) * 0.4;
        // Rock, drawn in world space so it stays crisp on steep faces and far away: horizontal
        // beds, vertical joints and gullies, cracks, iron stains and lichen. Its edge against the
        // turf is broken up by noise rather than following the vertex grid.
        vec3 n = normalize(vWNrm);
        float steep = 1.0 - smoothstep(0.35, 0.8, n.y);
        vec2 face = vec2(dot(vWPos.xz, normalize(vec2(-n.z, n.x) + 1e-4)), vWPos.y);
        // Earth: where the turf is gone the ground is crumbly — rounded clods of dark, mid and
        // light earth with dark gaps between them (bigger and rougher on dumped loose material,
        // finer on firm cut soil), lit as lumps. The edge against the turf is broken and torn,
        // with a dark rim.
        float rawDirt = vBare;
        float brk = (vn(vWPos.xz * 1.7) - 0.5) * 0.5 + (vn(vWPos.xz * 6.5) - 0.5) * 0.25;
        gDirt = smoothstep(0.47, 0.53, rawDirt + brk * min(1.0, rawDirt * 4.0) * min(1.0, (1.0 - rawDirt) * 4.0)) * (1.0 - smoothstep(0.5, 0.9, vRocky));
        // Snap the blended colours either side of the edge to earth or turf.
        diffuseColor.rgb = mix(diffuseColor.rgb, uTurf * (0.85 + dn * 0.3), rawDirt * (1.0 - gDirt) * 0.85);
        diffuseColor.rgb = mix(diffuseColor.rgb, uDirt * (0.85 + dn * 0.3), (1.0 - rawDirt) * gDirt);
        if (gDirt > 0.0) {
          float wall = step(0.55, steep);
          vec2 q = mix(vWPos.xz, face, wall);
          q += vec2(vn(q * 0.9 + 4.0), vn(q * 0.9 - 7.0)) * 0.7; // warp: no two clods alike
          vec2 tW = normalize(vec2(-n.z, n.x) + 1e-4);
          float lo = vLoose;
          vec2 o1; vec3 c1 = cells(q * mix(3.0, 2.4, lo), o1);
          vec2 o2; vec3 c2 = cells(q * 7.5 + 3.7, o2);
          float gap1 = (1.0 - smoothstep(0.0, mix(0.07, 0.12, lo), c1.y - c1.x)) * (0.4 + 0.6 * vn(q * 3.1));
          float gap2 = (1.0 - smoothstep(0.0, 0.08, c2.y - c2.x)) * vn(q * 5.3 + 2.0);
          // Tone per clod: a few dark, most mid, some light and warmer; and dark blotches of damp earth.
          float t1 = c1.z;
          vec3 tone = t1 < 0.25 ? vec3(0.66, 0.62, 0.6) : t1 > 0.78 ? vec3(1.22, 1.12, 1.0) : vec3(1.0);
          tone = mix(vec3(1.0), tone, mix(0.6, 1.0, lo));
          float crumb = c2.z < 0.22 ? 0.78 : c2.z > 0.85 ? 1.15 : 1.0;
          float blot = smoothstep(0.55, 0.66, vn(q * 1.3 + 11.0) * 0.7 + vn(q * 4.0) * 0.3);
          vec3 ec = diffuseColor.rgb * tone * crumb;
          ec = mix(ec, ec * vec3(0.5, 0.45, 0.42), blot * 0.75);
          ec *= 1.0 - gap1 * mix(0.3, 0.42, lo) - gap2 * 0.18;
          // Torn turf: a dark band of roots and shadow just inside the edge.
          float e = rawDirt + brk;
          float rim = smoothstep(0.52, 0.58, e) * (1.0 - smoothstep(0.6, 0.72, e)) * (1.0 - wall);
          ec = mix(ec, vec3(0.07, 0.045, 0.03), rim * 0.5);
          diffuseColor.rgb = mix(diffuseColor.rgb, ec, gDirt);
          // Lumps: the normal leans away from each clod's centre (o points to it).
          vec2 b2 = -(o1 * mix(0.4, 0.7, lo) + o2 * 0.3) * gDirt;
          gBump = wall > 0.5 ? vec3(tW.x * b2.x, b2.y, tW.y * b2.x) : vec3(b2.x, 0.0, b2.y);
        } else {
          // Turf: soft mottling.
          diffuseColor.rgb *= 0.9 + dn * 0.2;
        }
        float edgeN = (vn(vec2(face.x * 0.18, face.y * 0.25) + vWPos.xz * 0.05) - 0.5) * 0.7 + (vn(vWPos.xz * 1.3 + face.y) - 0.5) * 0.25;
        float rk = smoothstep(0.42, 0.58, vRocky + edgeN * (0.6 + steep * 0.4));
        float beds = vn(vec2(face.x * 0.05, face.y * 0.55)) * 0.6 + vn(vec2(face.x * 0.2, face.y * 1.6)) * 0.4;
        float joints = smoothstep(0.78, 0.92, vn(vec2(face.x * 0.45, face.y * 0.08)));
        float gully = vn(vec2(face.x * 0.09, face.y * 0.025));
        float cracks = smoothstep(0.83, 0.95, vn(vec2(face.x * 1.3, face.y * 0.35)));
        vec3 rc = mix(uRock, uRockWarm, smoothstep(0.5, 0.8, vn(face * vec2(0.025, 0.05))) * 0.8);
        rc = mix(rc, uRockDark, smoothstep(0.55, 0.85, vn(face * vec2(0.06, 0.03) + 31.0)) * 0.6);
        rc = mix(rc, uRockHigh, smoothstep(30.0, 60.0, vWPos.y) * 0.6);
        float tone = 0.74 + beds * 0.34 - joints * 0.24 - cracks * 0.2 + (gully - 0.5) * 0.28;
        rc *= mix(0.96 + beds * 0.08, tone, steep);
        float lichen = smoothstep(0.62, 0.88, vn(vWPos.xz * 0.7 + face.y * 0.3)) * (0.35 + 0.65 * (1.0 - steep));
        rc = mix(rc, vec3(0.16, 0.19, 0.1), lichen * 0.4);
        diffuseColor.rgb = mix(diffuseColor.rgb, rc * (0.93 + dn * 0.1), rk);
        // Ground the free water has run over: darker and glossier, drying from the edges in.
        vec2 wuv = (vWPos.xz + uMapHalf) / (2.0 * uMapHalf);
        gWet = all(greaterThan(wuv, vec2(0.0))) && all(lessThan(wuv, vec2(1.0))) ? texture2D(uWet, wuv).r : 0.0;
        gWet = smoothstep(0.05, 0.6, gWet + (dn - 0.5) * 0.25);
        diffuseColor.rgb *= 1.0 - gWet * 0.38;
        if (uContour > 0.5) {
          // Topographic contours: thin lines every step, an index line every five, ink-brown.
          float minor = contourLine(vWPos.y, uContourStep, 1.1);
          float major = contourLine(vWPos.y, uContourStep * 5.0, 2.2);
          float fade = 1.0 - smoothstep(220.0, 380.0, length(vWPos - cameraPosition));
          float ink = max(minor * 0.55, major * 0.85) * fade;
          // Dark ink on turf and rock; on bare earth (dug, dumped) a pale line, which shows on brown.
          float bareK = clamp(max(gDirt, vBare), 0.0, 1.0) * (1.0 - vRocky);
          vec3 inkC = mix(vec3(0.16, 0.1, 0.06), vec3(0.86, 0.75, 0.56), bareK);
          diffuseColor.rgb = mix(diffuseColor.rgb, inkC, ink * (1.0 - bareK * 0.4));
        }`)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
        roughnessFactor = mix(roughnessFactor, 0.42, gWet * 0.8);`)
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
        if (gDirt > 0.0) normal = normalize((viewMatrix * vec4(normalize(normalize(vWNrm) + gBump), 0.0)).xyz);`);
  };
  return mat;
}

const TMP = new THREE.Color();
const TMP2 = new THREE.Color();
const TMP3 = new THREE.Color();

/** Grid vertex index of the t-th vertex along a chunk side (0: z-, 1: x+, 2: z+, 3: x-). */
function skirtGrid(side: number, t: number, n: number) {
  const row = n + 1;
  if (side === 0) return t;
  if (side === 1) return t * row + n;
  if (side === 2) return n * row + t;
  return t * row;
}

/** Shared index buffer for a chunk with n×n cells plus its four skirts. */
function chunkIndex(n: number) {
  const row = n + 1, gv = row * row;
  const idx: number[] = [];
  for (let j = 0; j < n; j++) for (let k = 0; k < n; k++) {
    const a = j * row + k, b = a + 1, c = a + row, d = c + 1;
    idx.push(a, c, b, b, c, d);
  }
  for (let side = 0; side < 4; side++) for (let t = 0; t < n; t++) {
    const g0 = skirtGrid(side, t, n), g1 = skirtGrid(side, t + 1, n);
    const s0 = gv + side * row + t, s1 = s0 + 1;
    idx.push(g0, s0, g1, g1, s0, s1, g0, g1, s0, g1, s1, s0); // both windings
  }
  return new THREE.BufferAttribute(new Uint16Array(idx), 1);
}
const NX = [1, -1, 0, 0, 1, 1, -1, -1];
const NZ = [0, 0, 1, -1, 1, -1, 1, -1];
const ND = [1, 1, 1, 1, Math.SQRT2, Math.SQRT2, Math.SQRT2, Math.SQRT2];

const patchCache = new Float32Array(V * V).fill(NaN);
const dryCacheA = new Float32Array(V * V).fill(NaN);
/** Broad drier patches of meadow (sampled once per vertex). */
function dryCache(ix: number, iz: number) {
  const i = iz * V + ix;
  let v = dryCacheA[i];
  if (Number.isNaN(v)) {
    v = fbm(ix * 0.0045 + 13, iz * 0.0045 - 5, 3) * 0.5 + 0.5;
    dryCacheA[i] = v;
  }
  return v;
}

function fbmCache(ix: number, iz: number) {
  const i = iz * V + ix;
  let v = patchCache[i];
  if (Number.isNaN(v)) {
    v = fbm(ix * 0.02, iz * 0.02, 3) * 0.5 + 0.5;
    patchCache[i] = v;
  }
  return v;
}
