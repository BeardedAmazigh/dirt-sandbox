/**
 * The ground window for the soil threads (engine migration stage 4.1; the Rust core's side is
 * engine/dirt_core/src/ground.rs). Instead of a copy of the whole map's heights per thread
 * (2049² floats, 16.8 MB), the threads hold tiles of 64 x 64 cells (65 x 65 vertices, the edges
 * shared) round where grains and solids are, and a coarse grid (every 8th vertex, 264 kB) that
 * answers any read outside them. The game's thread decides each step which tiles are needed,
 * sends new ones and ones the ground changed in, and drops ones nothing has been near for a while.
 * No imports: the Node check (engine/check) uses it too.
 */

export const TILE = 64;
export const TV = TILE + 1;
export const COARSE = 8;
/** How far round a grain or solid its ground is kept (m): far more than anything moves in the steps a snapshot lags. */
export const MARGIN = 6;
/** Steps a tile stays loaded after nothing is near it (a dig site's grains come and go). */
const KEEP = 600;

/** What one step sends the threads about the ground. */
export interface TileUpdate {
  /** Tiles to load or refresh: index, 65 x 65 vertices. */
  tiles: { k: number; d: Float32Array }[];
  /** Tiles to drop. */
  drop: number[];
  /** The coarse grid: all of it (idx null), or the values at these indices. */
  coarse: { idx: Int32Array | null; vals: Float32Array } | null;
}

export class TileTracker {
  /** Tiles a side, vertices a side of the map, coarse vertices a side. */
  readonly tn: number; readonly cv: number;
  /** Step each tile was last needed at (-1: not loaded). */
  private used: Int32Array;
  private need: Uint8Array;
  private step = 0;
  private sentCoarse = false;

  constructor(private nCells: number, private cell: number, private half: number, private height: (i: number) => number) {
    this.tn = Math.ceil(nCells / TILE);
    this.cv = nCells / COARSE + 1;
    this.used = new Int32Array(this.tn * this.tn).fill(-1);
    this.need = new Uint8Array(this.tn * this.tn);
  }

  get loaded() { let n = 0; for (const u of this.used) if (u >= 0) n++; return n; }

  /** Mark the tiles within MARGIN + r of world point (x, z) as needed this step. */
  mark(x: number, z: number, r = 0) {
    if (!Number.isFinite(x) || !Number.isFinite(z)) return;
    const m = MARGIN + r, s = this.cell * TILE, lim = this.tn - 1;
    const tx0 = Math.max(0, Math.min(lim, Math.floor((x - m + this.half) / s))), tx1 = Math.max(0, Math.min(lim, Math.floor((x + m + this.half) / s)));
    const tz0 = Math.max(0, Math.min(lim, Math.floor((z - m + this.half) / s))), tz1 = Math.max(0, Math.min(lim, Math.floor((z + m + this.half) / s)));
    for (let tz = tz0; tz <= tz1; tz++) for (let tx = tx0; tx <= tx1; tx++) this.need[tz * this.tn + tx] = 1;
  }

  /** Mark round every grain of a positions array (x, y, z, w each). Cheap: grains sit in runs on the same tile. */
  markGrains(X: Float32Array, n: number) {
    const s = this.cell * TILE;
    let lastKey = -1;
    for (let i = 0; i < n; i++) {
      const x = X[i * 4], z = X[i * 4 + 2];
      // Grains well inside the tile already marked from the last one add nothing new.
      const fx = (x + this.half) / s, fz = (z + this.half) / s;
      const key = Math.floor(fx) * 4096 + Math.floor(fz);
      const inner = fx - Math.floor(fx), innz = fz - Math.floor(fz), mt = MARGIN / s;
      if (key === lastKey && inner > mt && inner < 1 - mt && innz > mt && innz < 1 - mt) continue;
      lastKey = key;
      this.mark(x, z);
    }
  }

  private tile(k: number): Float32Array {
    const tx = k % this.tn, tz = Math.floor(k / this.tn), V = this.nCells + 1;
    const d = new Float32Array(TV * TV);
    for (let z = 0; z < TV; z++) {
      const gz = Math.min(this.nCells, tz * TILE + z);
      for (let x = 0; x < TV; x++) d[z * TV + x] = this.height(gz * V + Math.min(this.nCells, tx * TILE + x));
    }
    return d;
  }

  /**
   * This step's update, after mark() / markGrains(): tiles newly needed, loaded tiles the ground
   * changed in (`rect`, vertices x0, z0, x1, z1, inclusive), tiles to drop; the coarse grid the first time
   * and where the ground changed.
   */
  update(rect: [number, number, number, number] | null): TileUpdate {
    this.step++;
    const out: TileUpdate = { tiles: [], drop: [], coarse: null };
    const V = this.nCells + 1;
    for (let k = 0; k < this.used.length; k++) {
      const tx = k % this.tn, tz = Math.floor(k / this.tn);
      if (this.need[k]) {
        this.need[k] = 0;
        const fresh = this.used[k] < 0;
        this.used[k] = this.step;
        if (fresh) { out.tiles.push({ k, d: this.tile(k) }); continue; }
      } else if (this.used[k] >= 0 && this.step - this.used[k] > KEEP) {
        this.used[k] = -1;
        out.drop.push(k);
        continue;
      }
      if (rect && this.used[k] >= 0) {
        const x0 = tx * TILE, z0 = tz * TILE;
        if (rect[0] <= x0 + TILE && rect[2] >= x0 && rect[1] <= z0 + TILE && rect[3] >= z0) out.tiles.push({ k, d: this.tile(k) });
      }
    }
    const cv = this.cv;
    if (!this.sentCoarse) {
      this.sentCoarse = true;
      const vals = new Float32Array(cv * cv);
      for (let z = 0; z < cv; z++) for (let x = 0; x < cv; x++) vals[z * cv + x] = this.height(z * COARSE * V + x * COARSE);
      out.coarse = { idx: null, vals };
    } else if (rect) {
      const idx: number[] = [], vals: number[] = [];
      for (let z = Math.ceil(rect[1] / COARSE); z * COARSE <= rect[3] && z < cv; z++) {
        for (let x = Math.ceil(rect[0] / COARSE); x * COARSE <= rect[2] && x < cv; x++) { idx.push(z * cv + x); vals.push(this.height(z * COARSE * V + x * COARSE)); }
      }
      if (idx.length) out.coarse = { idx: Int32Array.from(idx), vals: Float32Array.from(vals) };
    }
    return out;
  }
}
