import type { Terrain } from './terrain';
import type { Boulders } from './scenery';
import { rng } from './noise';

/**
 * Stones in the native ground. Every machine that cuts native soil (buckets through
 * GranularSim.excavate, dozer blades through Terrain.bladeCut) reports the volume it cut here,
 * and turns up a few small stones in proportion: more in the thin soil over the rock, few in
 * deep soil. They come out as loose boulders (Boulders.spawn) that ride the bucket or heap, roll
 * off and can be pushed about.
 */
/** Stones per m³ of native soil cut: in deep soil, and in soil right over the rock. */
const RATE_DEEP = 0.12, RATE_ROCKY = 0.45;
/** Soil depth (m) under which it counts as rocky. */
const ROCKY_DEPTH = 2.2;
/** Stone radius (m): smallest, and the most added to it (squared random, so most stay small). */
const SIZE_MIN = 0.1, SIZE_RANGE = 0.24;

export class Stones {
  /** Stones turned up so far. */
  count = 0;
  private debt = 0;
  private r = rng(9157);

  constructor(private terrain: Terrain, private boulders: Boulders) {}

  /** Native soil `vol` (m³) cut around (x, z): how many whole stones it turns up now. */
  due(x: number, z: number, vol: number): number {
    if (vol <= 0) return 0;
    const T = this.terrain;
    if (!T.inBounds(x, z, 1)) return 0;
    // Topsoil over the old rock bed: stonier near it, stoniest dug down into the weathered rock below.
    const soil = T.topsoil(T.index(Math.round(T.toGrid(x)), Math.round(T.toGrid(z)))) ?? ROCKY_DEPTH;
    const rocky = Math.min(1, Math.max(0, 1 - soil / ROCKY_DEPTH));
    this.debt += vol * (RATE_DEEP + (RATE_ROCKY - RATE_DEEP) * rocky);
    const n = Math.floor(this.debt);
    this.debt -= n;
    return n;
  }

  /** A stone's radius (m). */
  size() { return SIZE_MIN + this.r() * this.r() * SIZE_RANGE; }

  /** A random number 0..1 (for callers placing stones). */
  rand() { return this.r(); }

  /** A stone of radius `size` at (x, y, z) moving with (vx, vy, vz). */
  spawn(x: number, y: number, z: number, size: number, vx = 0, vy = 0, vz = 0): boolean {
    if (!this.terrain.inBounds(x, z, 4)) return false;
    if (!this.boulders.spawn(x, y, z, size, vx, vy, vz)) return false;
    this.count++;
    return true;
  }

  /**
   * Native soil `vol` cut by a bucket around (x, y, z) (the middle of the cut): its stones come
   * up where the earth went, into the bucket or the spoil it shoves.
   */
  fromBucket(x: number, y: number, z: number, vol: number, spread: number) {
    const n = this.due(x, z, vol);
    for (let k = 0; k < n; k++) {
      const s = this.size();
      const px = x + (this.r() * 2 - 1) * spread, pz = z + (this.r() * 2 - 1) * spread;
      const py = Math.max(y, this.terrain.heightAt(px, pz)) + s * 0.8;
      this.spawn(px, py, pz, s, 0, 0.4 + this.r() * 0.4, 0);
    }
  }
}
