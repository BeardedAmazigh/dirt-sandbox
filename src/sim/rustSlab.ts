import type { SlabParams } from './grainSlab';

/**
 * The soil grains' slab solver from the Rust simulation core (engine/dirt_core, built to
 * src/sim/wasm by engine/build.sh), behind the same interface as the TypeScript Slab
 * (grainSlab.ts), so the worker threads (grainWorker.ts) drive either one the same way.
 *
 * The ground: either the whole map's heights (H, as the TypeScript Slab keeps them), or, given no
 * heights (stage 4.1), only tiles of it round the grains and the solids, sent by the game's thread
 * (setTile / dropTile), with a coarse copy of the map behind them (setCoarse).
 *
 * The arrays live in the WebAssembly module's memory. X, P, V, H are typed-array views of them,
 * written and read in place by the worker; they are renewed whenever the module may have moved
 * them (growing its memory, or a slab's arrays). D and F are copied in when set: a step's records
 * (a few kB) and the bucket shapes (when a machine is loaded), never the grains.
 */

interface CoreExports {
  memory: WebAssembly.Memory;
  slab_new(): number;
  slab_free(s: number): void;
  slab_params(s: number, R: number, cellS: number, gy: number, muS: number, muK: number, muG: number,
    vMax: number, vFresh: number, dvMax: number, damp: number, plate: number, underFloor: number,
    tN: number, tV: number, tCell: number, tHalf: number): void;
  slab_ensure(s: number, n: number): number;
  slab_x(s: number): number; slab_p(s: number): number; slab_v(s: number): number;
  slab_h_buf(s: number, len: number): number;
  slab_f_buf(s: number, len: number): number;
  slab_d_buf(s: number, len: number): number;
  slab_counts(s: number, m: number, g: number, nB: number, nBed: number, bkOff: number, bedOff: number, bedHOff: number): void;
  slab_predict(s: number, h: number): void;
  slab_build_hash(s: number): void;
  slab_gather(s: number, margin: number): number;
  slab_contacts(s: number): void;
  slab_boundary(s: number, sub: number): void;
  slab_finish(s: number, h: number): void;
  slab_tile(s: number, k: number): number;
  slab_tile_drop(s: number, k: number): void;
  slab_tile_len(): number;
  slab_coarse(s: number): number;
  slab_coarse_len(s: number): number;
  slab_ground_misses(s: number): number;
  slab_tiles_loaded(s: number): number;
}

export interface Core { exports: CoreExports; simd: boolean }

/** Compile and start the core from its bytes (each worker thread has its own instance). */
export async function instantiateCore(bytes: BufferSource, simd: boolean): Promise<Core> {
  const { instance } = await WebAssembly.instantiate(bytes, {});
  return { exports: instance.exports as unknown as CoreExports, simd };
}

export class RustSlab {
  private e: CoreExports;
  private s: number;
  private buf: ArrayBuffer | null = null;
  cap = 0;
  private x = new Float32Array(0); private p = new Float32Array(0); private v = new Float32Array(0); private h = new Float32Array(0);
  /**
   * Views of the slab's arrays in the module's memory: renewed when read after the memory grew (any
   * slab or call in the same module instance can grow it). Read once into a local in a loop.
   */
  get X() { this.views(); return this.x; }
  get P() { this.views(); return this.p; }
  get V() { this.views(); return this.v; }
  /** The whole map's heights (not tiled), in the module's memory: the worker writes changed rows into it. */
  get H() { this.views(); return this.h; }
  private hLen: number;
  private fLen = 16; private dLen = 16;
  m = 0; g = 0;
  nB = 0; nBed = 0; bkOff = 0; bedOff = 0; bedHOff = 0;
  np = 0;

  /** Whole-map heights (H), or tiles of the ground (H null). */
  readonly tiled: boolean;

  constructor(core: Core, public prm: SlabParams, H: Float32Array | null) {
    const e = this.e = core.exports;
    this.s = e.slab_new();
    e.slab_params(this.s, prm.R, prm.cellS, prm.gy, prm.muS, prm.muK, prm.muG, prm.vMax, prm.vFresh, prm.dvMax,
      prm.damp, prm.plate, prm.underFloor, prm.tN, prm.tV, prm.tCell, prm.tHalf);
    this.tiled = !H;
    this.hLen = H ? H.length : 0;
    if (H) e.slab_h_buf(this.s, H.length);
    this.views(true);
    if (H) this.H.set(H);
  }

  /** Load (or refresh) tile k of the ground: its 65 x 65 vertices. */
  setTile(k: number, d: Float32Array) {
    const p = this.e.slab_tile(this.s, k);
    this.views();
    new Float32Array(this.e.memory.buffer, p, this.e.slab_tile_len()).set(d);
  }
  dropTile(k: number) { this.e.slab_tile_drop(this.s, k); }
  /** The coarse grid behind the tiles: all of it, or `vals` at the indices `idx`. */
  setCoarse(vals: Float32Array, idx?: Int32Array) {
    const c = new Float32Array(this.e.memory.buffer, this.e.slab_coarse(this.s), this.e.slab_coarse_len(this.s));
    if (!idx) c.set(vals.subarray(0, c.length));
    else for (let k = 0; k < idx.length; k++) c[idx[k]] = vals[k];
  }
  /** Ground reads that found no tile (the coarse grid answered). */
  get groundMisses() { return this.e.slab_ground_misses(this.s); }
  get tilesLoaded() { return this.e.slab_tiles_loaded(this.s); }

  /** Renew the views if the module's memory grew or the arrays moved. */
  private views(moved = false) {
    const b = this.e.memory.buffer;
    if (!moved && b === this.buf) return;
    this.buf = b;
    const e = this.e, s = this.s, n = this.cap * 4;
    this.x = new Float32Array(b, e.slab_x(s), n);
    this.p = new Float32Array(b, e.slab_p(s), n);
    this.v = new Float32Array(b, e.slab_v(s), n);
    // slab_*_buf with the current length only returns the pointer
    this.h = new Float32Array(b, e.slab_h_buf(s, this.hLen), this.hLen);
  }

  /** The bucket shapes (as GranularSim.packShapes). */
  set F(a: Float32Array) {
    this.fLen = Math.max(16, a.length);
    const p = this.e.slab_f_buf(this.s, this.fLen);
    this.views();
    new Float32Array(this.e.memory.buffer, p, a.length).set(a);
  }

  /** This step's records (as gpuStep writes them). */
  set D(a: Float32Array) {
    this.dLen = Math.max(16, a.length);
    const p = this.e.slab_d_buf(this.s, this.dLen);
    this.views();
    new Float32Array(this.e.memory.buffer, p, a.length).set(a);
  }

  ensure(n: number) {
    if (n <= this.cap) return;
    this.cap = this.e.slab_ensure(this.s, n);
    this.views(true);
  }

  predict(h: number) {
    this.e.slab_counts(this.s, this.m, this.g, this.nB, this.nBed, this.bkOff, this.bedOff, this.bedHOff);
    this.e.slab_predict(this.s, h);
  }
  buildHash() { this.e.slab_build_hash(this.s); }
  gatherNeighbours(margin: number) {
    this.np = this.e.slab_gather(this.s, margin);
    this.views();
  }
  contacts() { this.e.slab_contacts(this.s); }
  boundary(sub: number) { this.e.slab_boundary(this.s, sub); }
  finish(h: number) { this.e.slab_finish(this.s, h); }
}
