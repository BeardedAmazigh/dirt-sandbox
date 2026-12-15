import RAPIER from '@dimforge/rapier3d-compat';

/**
 * Puts loose things that have come to rest to sleep, sooner than the physics engine does on its own.
 *
 * Rapier only lets a body sleep once it is almost perfectly still, and a boulder on uneven ground,
 * a log on a slope or a parked truck on its springs keeps trembling for good: on the big map, a
 * couple of hundred of them stay awake and cost the physics step ~10 ms. A sleeping body costs
 * nothing until something touches it (a machine, another body, the ground being dug from under
 * it), which wakes it.
 *
 * Every few steps: a body moving slower than CALM_V (and turning slower than CALM_W) for CALM_T is
 * put to sleep; far from the camera, where nobody sees it, the bar is looser. Parked machines (all
 * but the one being driven) sleep the same way, and are not stepped while they sleep.
 */
const EVERY = 6;
const CALM_V = 0.12, CALM_W = 0.3, CALM_T = 0.5;
const FAR = 140, FAR_V = 0.8, FAR_W = 1.5;
/**
 * Round the machine being driven, loose things (a load on the hook, a log in the bucket) are left to
 * the physics engine's own, stricter sleep; parked machines there still sleep here.
 */
const NEAR_ACTIVE = 15;

export class Sleeper {
  private calm = new Map<number, number>();
  private n = 0;
  /** Bodies put to sleep since the start (for tests). */
  slept = 0;

  /**
   * Bodies joined to each other (a tractor and its trailer): one only sleeps when all of its group
   * are calm together, and they sleep together. Left alone, one asleep would hang off the other.
   */
  private links = new Map<number, number[]>();
  link(handles: number[]) { for (const h of handles) this.links.set(h, handles); }

  /** Bodies found under the ground and put back on top (for tests). */
  rescued = 0;

  /**
   * `parked`: body handles of the machines (they may sleep close to the one being driven).
   * `ground`: height of the ground at (x, z) (-Infinity off the map).
   */
  constructor(private world: RAPIER.World, private dt: number, private parked: Set<number>,
    private ground: (x: number, z: number) => number) {}

  /**
   * The ground changed in this rectangle (world x/z): whatever sleeps on it wakes, to settle onto
   * the new surface (a sleeping body takes no notice of the ground rising into it or falling away).
   */
  wakeArea(x0: number, z0: number, x1: number, z1: number) {
    const woke: RAPIER.RigidBody[] = [];
    this.world.collidersWithAabbIntersectingAabb(
      { x: (x0 + x1) / 2, y: 0, z: (z0 + z1) / 2 }, { x: (x1 - x0) / 2 + 1, y: 1e4, z: (z1 - z0) / 2 + 1 },
      (c) => { const b = c.parent(); if (b && b.isDynamic() && b.isSleeping()) woke.push(b); return true; },
    );
    for (const b of woke) b.wakeUp();
  }

  /** Everything loose that is not a machine to sleep at once (once the map is built: it rests already). */
  settleAll() {
    const all: RAPIER.RigidBody[] = [];
    this.world.forEachActiveRigidBody((rb) => { if (rb.isDynamic() && !this.parked.has(rb.handle)) all.push(rb); });
    const calm = new Set(all.filter((rb) => !this.buried(rb)).map((rb) => rb.handle));
    for (const rb of all) if (!this.buried(rb) && this.restsAmongCalm(rb, calm)) rb.sleep();
  }

  /**
   * `keep`: bodies never put to sleep here (the machine being driven, and what it carries).
   * `fx, fz`: where the camera looks; `ax, az`: the machine being driven.
   */
  step(keep: Set<number>, fx: number, fz: number, ax: number, az: number) {
    this.spreadWake();
    if (++this.n % EVERY) return;
    const add = EVERY * this.dt;
    this.world.forEachActiveRigidBody((rb) => {
      if (!rb.isDynamic()) return;
      const h = rb.handle;
      // Fallen through the ground (squeezed under it, or the ground raised over it): back on top.
      const p0 = rb.translation();
      if (p0.y < this.ground(p0.x, p0.z) - 3) { this.lost.push(rb); return; }
      if (keep.has(h)) { this.calm.delete(h); return; }
      const p = rb.translation();
      if (!this.parked.has(h) && (p.x - ax) * (p.x - ax) + (p.z - az) * (p.z - az) < NEAR_ACTIVE * NEAR_ACTIVE) { this.calm.delete(h); return; }
      const v = rb.linvel(), w = rb.angvel();
      const sv = v.x * v.x + v.y * v.y + v.z * v.z, sw = w.x * w.x + w.y * w.y + w.z * w.z;
      const far = (p.x - fx) * (p.x - fx) + (p.z - fz) * (p.z - fz) > FAR * FAR;
      const vMax = far ? FAR_V : CALM_V, wMax = far ? FAR_W : CALM_W;
      if (sv > vMax * vMax || sw > wMax * wMax) { this.calm.delete(h); return; }
      const t = (this.calm.get(h) ?? 0) + add;
      // (Kept calm, not reset: bodies touching each other, or a machine and its hanging hooks, are
      // not all calm from the same step, and only sleep once a pass finds them drowsy together.)
      this.calm.set(h, Math.min(t, CALM_T));
      if (t < CALM_T) return;
      this.drowsy.push(rb);
    });
    // The engine sleeps touching bodies together: a body put to sleep while one it touches is still
    // awake is left half asleep (still falling, no longer colliding). So a calm body only sleeps if
    // every loose body it touches is calm too (they sleep together) or asleep already.
    const calmNow = new Set(this.drowsy.filter((rb) => !this.buried(rb)).map((rb) => rb.handle));
    for (const rb of this.drowsy) {
      if (this.buried(rb) || !this.restsAmongCalm(rb, calmNow)) continue;
      const group = this.links.get(rb.handle);
      if (group && !group.every((h) => calmNow.has(h) || this.world.getRigidBody(h)?.isSleeping())) continue;
      rb.setLinvel({ x: 0, y: 0, z: 0 }, false);
      rb.setAngvel({ x: 0, y: 0, z: 0 }, false);
      rb.sleep();
      this.calm.delete(rb.handle);
      this.slept++;
    }
    for (const rb of this.lost) {
      const t = rb.translation();
      rb.setTranslation({ x: t.x, y: this.ground(t.x, t.z) + 1.5, z: t.z }, true);
      rb.setLinvel({ x: 0, y: 0, z: 0 }, true);
      rb.setAngvel({ x: 0, y: 0, z: 0 }, true);
      this.rescued++;
    }
    this.drowsy.length = 0;
    this.lost.length = 0;
  }
  private drowsy: RAPIER.RigidBody[] = [];

  /**
   * A body woken (by a machine, a dig, a neighbour) wakes the sleeping bodies it touches, as the
   * engine does for bodies that fell asleep on their own: without it, one put to sleep here and left
   * lying on (or under) a woken neighbour stays half asleep, falling through it.
   */
  private spreadWake() {
    const wake = this.toWake;
    this.world.forEachActiveRigidBody((rb) => {
      if (!rb.isDynamic()) return;
      // A body awake wakes the bodies joined to it, moving or not.
      const group = this.links.get(rb.handle);
      if (group) for (const h of group) { const ob = this.world.getRigidBody(h); if (ob && ob.isSleeping()) wake.push(ob); }
      // (One lying still does not: two calm neighbours would keep waking each other.)
      const v = rb.linvel(), w = rb.angvel();
      if (v.x * v.x + v.y * v.y + v.z * v.z < 0.0025 && w.x * w.x + w.y * w.y + w.z * w.z < 0.01) return;
      for (let i = 0; i < rb.numColliders(); i++) {
        this.world.contactPairsWith(rb.collider(i), (other) => {
          const ob = other.parent();
          if (ob && ob.isDynamic() && ob.isSleeping()) wake.push(ob);
        });
      }
    });
    for (const b of wake) b.wakeUp();
    wake.length = 0;
  }
  private toWake: RAPIER.RigidBody[] = [];

  /** Centre below the ground (earth heaped over it): left awake, to be pushed back out. */
  private buried(rb: RAPIER.RigidBody) {
    const p = rb.translation();
    return p.y < this.ground(p.x, p.z);
  }

  /** Does every movable body touching `rb` sleep already, or come to rest with it now? */
  private restsAmongCalm(rb: RAPIER.RigidBody, calmNow: Set<number>) {
    let ok = true;
    for (let i = 0; i < rb.numColliders() && ok; i++) {
      this.world.contactPairsWith(rb.collider(i), (other) => {
        const ob = other.parent();
        if (!ob || ob.handle === rb.handle || !ob.isDynamic() || ob.isSleeping() || calmNow.has(ob.handle)) return;
        ok = false;
      });
    }
    return ok;
  }
  private lost: RAPIER.RigidBody[] = [];
}
