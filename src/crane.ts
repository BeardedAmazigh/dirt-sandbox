import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { TruckChassis, ChassisSpec, actuate } from './chassis';
import type { CraneRig, CranePose } from './craneModel';
import type { ExcavatorInput } from './excavator';

/**
 * Wheeled cranes: the truck crane on a six-wheeled chassis, ~26 t, rated 16 t on its outriggers,
 * and the mobile crane, a ~76 t lattice-boom crane on its own two-axle carrier, rated 60 t (their
 * measurements and ratings are in craneModel.ts).
 *
 * The chassis drives as the dump truck does (TruckChassis). On it the house slews about its
 * turntable and the boom luffs about its foot; both are part of the truck's rigid body, so where
 * they point moves its centre of mass: with the boom out over the side the truck leans on that
 * side's springs. The hook block is a body of its own hung from the boom head on its ropes (a
 * rope joint: taut or slack, never stretched), so it swings when the crane slews or the truck
 * brakes, and the winch pays the rope out or reels it in. The pull of the rope acts on the boom
 * head: a heavy load out at long reach tips the crane over the tyres on that side unless the
 * outriggers are down. Those slide out from the deck and their jacks press pads onto the ground
 * until they carry the truck, wheels off the ground, on a base twice as wide.
 *
 * The hook takes hold of a loose thing it is lowered onto (a boulder, a log, a pipe, a bale...)
 * where it touches it, so the load hangs from that point and settles under it. A load-moment
 * limiter works out what the crane may lift at the boom's reach, on its outriggers or on its tyres,
 * and stops the motions that would overload it (hoisting up and lowering the boom), as a real one
 * does; slewing and raising the boom stay free so the load can be brought in.
 */
const DEG = Math.PI / 180;
/** Running gear (ChassisSpec) from a crane's measurements (craneModel.ts). */
const specFor = (c: CraneRig['spec']): ChassisSpec => ({
  tyre: { ...c.tyre, rayUp: 0.25, rayExtra: 0.4 },
  drive: { ...c.drive, stiffness: 300000, hold: 200000 },
  frameBottom: c.frameBottom, plough: c.plough, cornerG: 0.18,
});
const SLEW = { speed: 11 * DEG, accel: 9 * DEG };
/** Luffing speeds (its limits come with the crane's measurements). */
const LUFF = { up: 5 * DEG, down: 6 * DEG, accel: 10 * DEG };
const HOIST = { speed: 0.8, accel: 1.6, min: 1.3 };
const OUTRIGGER = {
  beamSpeed: 0.3, // of the stroke per second
  ramSpeed: 0.14, ramMax: 0.9, // m/s, m
  /** Set-up stops with the tyres this far off the ground, the truck level. */
  clear: 0.08,
  pad: 0.07,
  /** Jack, pad and the ground under it: stiff, and damped hard. */
  k: 3.0e6, c: 2.4e5,
  /** Pads bite: they hold their spot sideways up to this share of their load. */
  mu: 0.7, kLat: 1.5e6, cLat: 1.2e5,
};
/**
 * Rating. The boom and winch: their own limit and load moment (with the crane's measurements:
 * 16 t and 70 t·m for the truck crane). Stability: no more than a share of the load that would
 * tip the crane over the edge of what it stands on, the margins rating rules ask for: 85% on
 * outriggers, and less on tyres (they give, and the body rolls on its springs towards the load).
 */
const RATING = { outriggers: 0.85, tyres: 0.6 };
const GRAB_RADIUS = 0.55;

interface Leg {
  ram: number; n: number; comp: number; compPrev: number | null; compRate: number;
  anchor: THREE.Vector3 | null; hit: boolean; reach: number;
}

export class TruckCrane extends TruckChassis {
  readonly name: string;
  readonly model: string;
  readonly travelLabel = 'WHEELS';
  readonly loadLabel = 'HOOK';
  readonly loadUnit = 't';
  readonly movedUnit = 't';
  /** The crane has no digging tools. */
  readonly tools = [];
  readonly hook: RAPIER.RigidBody;
  private rig: CraneRig;
  private houseCollider: RAPIER.Collider;
  private boomCollider: RAPIER.Collider;
  private rope: RAPIER.ImpulseJoint | null = null;
  private ropeLen = 0;
  private sling: RAPIER.ImpulseJoint | null = null;
  /** The load on the hook, if any. */
  load_: RAPIER.RigidBody | null = null;
  /** Bodies the hook will not take hold of (the machines). */
  noLift = new Set<number>();
  private ropes: THREE.Mesh[] = [];
  private legs: Leg[];
  private pose: CranePose = { steerL: 0, steerR: 0, slew: 0, luff: 0, beam: 0, rams: [0, 0, 0, 0] };
  private grabPrev = 0;
  private delivered = 0;

  slew = 0; slewVel = 0;
  luff = 0; luffVel = 0;
  /** Rope from the head sheaves to the hook block (m), and the winch's speed. */
  hoist: number = HOIST.min + 0.6; hoistVel = 0;
  beam = 0;
  /** What the limiter allows now (t) and whether it is stopping motions. */
  capacity = 0;
  overload = false;

  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain, rig: CraneRig, x: number, z: number, yaw = 0) {
    super(world, terrain, specFor(rig.spec), rig.kingpinX, x, terrain.heightAt(x, z) + rig.wheels[0].radius + 0.2, z, yaw);
    this.rig = rig;
    this.name = rig.spec.name; this.model = rig.spec.model;
    const vg = GROUPS.vehicle;
    const hull = (pts: number[][]) => RAPIER.ColliderDesc.convexHull(new Float32Array(pts.flat()))!;
    // The carrier's fixed solids (frame, deck, cab...), shaped for its approach and departure.
    for (const b of rig.spec.bodies) world.createCollider(hull(b.hull).setMass(b.mass).setFriction(0.5).setCollisionGroups(vg), this.body);
    // House and boom: placed each step where they point. The boom meets props and machines but
    // not the ground (it is lowered onto its rest, not into the earth).
    const hb = rig.houseBox.half, bb = rig.boomBox.half;
    this.houseCollider = world.createCollider(RAPIER.ColliderDesc.cuboid(hb.x, hb.y, hb.z)
      .setMass(rig.spec.house).setFriction(0.5).setCollisionGroups(vg), this.body);
    this.boomCollider = world.createCollider(RAPIER.ColliderDesc.cuboid(bb.x, bb.y, bb.z)
      .setMass(rig.spec.boom).setFriction(0.4).setCollisionGroups(GROUPS.vehicleNoGround), this.body);
    this.addWheels(rig.wheels);
    this.legs = rig.outriggers.map(() => ({ ram: 0, n: 0, comp: 0, compPrev: null, compRate: 0, anchor: null, hit: false, reach: 0 }));

    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
    this.updateCraneColliders();

    // The hook block hangs under the head on its ropes.
    const tip = this.tipWorld(new THREE.Vector3());
    const hy = tip.y - this.hoist - rig.hookTop;
    this.hook = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(tip.x, hy, tip.z)
      .setLinearDamping(0.15).setAngularDamping(1.5).setCanSleep(false));
    const half = (rig.hookTop - rig.hookThroat) / 2 - 0.15;
    world.createCollider(RAPIER.ColliderDesc.capsule(half, 0.2).setTranslation(0, (rig.hookTop + rig.hookThroat) / 2, 0)
      .setMass(rig.spec.hookMass).setFriction(0.6).setCollisionGroups(vg), this.hook);
    rig.hook.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(rig.hook);
    this.makeRope();

    // Ropes: two falls from the head to the hook block, and the luffing ropes from the back of the
    // house to the block on the boom.
    const ropeMat = new THREE.MeshStandardMaterial({ color: '#2b2a28', roughness: 0.7, metalness: 0.4 });
    const ropeGeo = new THREE.CylinderGeometry(0.016, 0.016, 1, 5).translate(0, 0.5, 0);
    for (let i = 0; i < 6; i++) {
      const m = new THREE.Mesh(ropeGeo, ropeMat);
      m.castShadow = true; m.frustumCulled = false;
      scene.add(m);
      this.ropes.push(m);
    }
    this.updateVisual();
  }

  /** Hook load (t), and what the limiter allows at this reach (t), for the panel. */
  get load() { return this.load_ ? this.load_.mass() / 1000 : 0; }
  get bucketCapacity() { return Math.max(0.1, this.capacity); }
  /** Tonnes set down. */
  get moved() { return this.delivered; }
  get swingSpeed() { return this.slewVel; }
  /**
   * Set up on outriggers: beams out and every jack has been down on the ground (until they come up
   * again). The limiter works from the set-up, as the operator selects it on a real one, not from
   * how the load happens to share between the pads, or whether the crane has rocked onto its tyres.
   */
  get onOutriggers() { return this.setUp; }
  private setUp = false;

  step(dt: number, input: ExcavatorInput) {
    this.steerStep(dt, input);
    this.limiter();
    // Slew: the boom must be up off its rest, clear of the cab.
    const L = this.rig.spec;
    const canSlew = this.luff >= L.luffClear - 1e-3;
    let swing = canSlew ? input.swing : 0;
    if (swing && this.blocked(this.slew + Math.sign(swing) * (this.slewVel ** 2 / (2 * SLEW.accel) + 2 * DEG), this.luff)) swing = 0;
    [this.slew, this.slewVel] = actuate(this.slew, this.slewVel, this.slew + swing * 10,
      SLEW.speed, SLEW.accel, dt, -1e9, 1e9);
    if (!canSlew) this.slewVel = 0;
    // Luff: down onto the rest only with the house facing forward.
    const fwd = Math.abs(Math.atan2(Math.sin(this.slew), Math.cos(this.slew))) < 2 * DEG;
    const minLuff = fwd ? 0 : Math.min(L.luffClear, this.luff);
    let boomCmd = input.boom;
    if (boomCmd < 0 && this.blocked(this.slew, this.luff - (this.luffVel ** 2 / (2 * LUFF.accel) + 1 * DEG))) boomCmd = 0;
    [this.luff, this.luffVel] = actuate(this.luff, this.luffVel, this.luff + boomCmd * 10,
      boomCmd >= 0 ? LUFF.up : LUFF.down, LUFF.accel, dt, minLuff, L.luffMax);
    // Hoist: J reels in, L pays out. The winch takes up slack as it reels in.
    const hoistCmd = this.overload && this.load_ && input.stick < 0 ? 0 : input.stick;
    const want = hoistCmd * HOIST.speed;
    this.hoistVel += THREE.MathUtils.clamp(want - this.hoistVel, -HOIST.accel * dt, HOIST.accel * dt);
    this.hoist = THREE.MathUtils.clamp(this.hoist + this.hoistVel * dt, HOIST.min, L.hoistMax);
    if (this.hoist === HOIST.min || this.hoist === L.hoistMax) this.hoistVel = 0;
    // Paying out onto the ground, the rope goes no slacker than this; reeling in takes up the slack
    // at once rather than at winch speed.
    const slackTo = this.hookDistance() + 0.3;
    if (this.hoist > slackTo && this.hoistVel !== 0) this.hoist = Math.max(HOIST.min, slackTo);
    // Outriggers: T puts them out (beams, then jacks down); G brings them in (jacks, then beams).
    this.outriggerControl(dt, input.aux1 ?? 0);
    this.grab(input.bucket);

    this.syncVisual();
    this.updateWheelColliders();
    this.updateCraneColliders();
    this.makeRope();
    this.tyres(dt, input);
    this.outriggerForces(dt);
  }

  // ---- crane geometry (machine frame) ---------------------------------------------------------

  private houseQuat(out: THREE.Quaternion, slew = this.slew) { return out.setFromAxisAngle(new THREE.Vector3(0, 1, 0), slew); }
  private boomQuat(out: THREE.Quaternion, slew = this.slew, luff = this.luff) {
    return this.houseQuat(out, slew).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -luff));
  }
  /** Boom foot (machine frame). */
  private pivot(out: THREE.Vector3, slew = this.slew) {
    return out.copy(this.rig.boomPivot).applyQuaternion(this.houseQuat(new THREE.Quaternion(), slew)).add(this.rig.slewAxis);
  }
  /** A point on the boom (boom frame) in the machine frame, for the boom as it is or as given. */
  private onBoom(p: THREE.Vector3, out: THREE.Vector3, slew = this.slew, luff = this.luff) {
    const pv = this.pivot(new THREE.Vector3(), slew);
    return out.copy(p).applyQuaternion(this.boomQuat(new THREE.Quaternion(), slew, luff)).add(pv);
  }
  /** House's centre of mass (machine frame). */
  private houseCentre(out: THREE.Vector3, slew = this.slew) {
    return out.copy(this.rig.houseBox.centre).applyQuaternion(this.houseQuat(new THREE.Quaternion(), slew)).add(this.rig.slewAxis);
  }
  tipLocal(out: THREE.Vector3, slew = this.slew, luff = this.luff) { return this.onBoom(this.rig.tip, out, slew, luff); }
  tipWorld(out: THREE.Vector3) {
    this.tipLocal(out);
    const t = this.body.translation(), r = this.body.rotation();
    return out.applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w)).add(new THREE.Vector3(t.x, t.y, t.z));
  }
  /** Horizontal reach from the slew axis to the head (m). */
  get radius() {
    const t = this.tipLocal(new THREE.Vector3());
    return Math.hypot(t.x - this.rig.slewAxis.x, t.z - this.rig.slewAxis.z);
  }

  private updateCraneColliders() {
    this.houseCollider.setTranslationWrtParent(this.houseCentre(new THREE.Vector3()));
    this.houseCollider.setRotationWrtParent(this.houseQuat(new THREE.Quaternion()));
    const bq = this.boomQuat(new THREE.Quaternion());
    const c = this.onBoom(this.rig.boomBox.centre, new THREE.Vector3());
    this.boomCollider.setTranslationWrtParent(c);
    this.boomCollider.setRotationWrtParent(bq.multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -this.rig.boomRest)));
  }

  private hookDistance() {
    const tip = this.tipWorld(new THREE.Vector3());
    const top = this.hookPoint(this.rig.hookTop, new THREE.Vector3());
    return tip.distanceTo(top);
  }
  /** A point on the hook block's axis (its frame y), world. */
  private hookPoint(y: number, out: THREE.Vector3) {
    const t = this.hook.translation(), r = this.hook.rotation();
    return out.set(0, y, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w)).add(new THREE.Vector3(t.x, t.y, t.z));
  }

  /**
   * The rope joint between the head and the hook block. Its length can't be changed in place, so
   * it is made afresh when the winch has moved it; the anchor on the boom follows the boom.
   */
  private makeRope() {
    const tip = this.tipLocal(new THREE.Vector3());
    if (this.rope && Math.abs(this.ropeLen - this.hoist) < 0.004) {
      this.rope.setAnchor1(tip);
      return;
    }
    if (this.rope) this.world.removeImpulseJoint(this.rope, true);
    this.ropeLen = this.hoist;
    this.rope = this.world.createImpulseJoint(
      RAPIER.JointData.rope(this.hoist, tip, { x: 0, y: this.rig.hookTop, z: 0 }), this.body, this.hook, true);
    this.rope.setContactsEnabled(false);
  }

  // ---- hook and load ---------------------------------------------------------------------------

  /** U takes hold of what the hook is resting on or against; O lets it go. */
  private grab(cmd: number) {
    const pressed = cmd <= -0.5 && this.grabPrev > -0.5, released = cmd >= 0.5 && this.grabPrev < 0.5;
    this.grabPrev = cmd;
    if (released && this.sling) {
      if (this.load_) this.delivered += this.load_.mass() / 1000;
      this.world.removeImpulseJoint(this.sling, true);
      this.sling = null; this.load_ = null;
      return;
    }
    if (!pressed || this.sling) return;
    const throat = this.hookPoint(this.rig.hookThroat, new THREE.Vector3());
    let best: { body: RAPIER.RigidBody; d: number; p: THREE.Vector3 } | null = null;
    this.world.intersectionsWithShape(throat, { x: 0, y: 0, z: 0, w: 1 }, new RAPIER.Ball(GRAB_RADIUS), (c) => {
      const b = c.parent();
      if (!b || !b.isDynamic() || b.handle === this.body.handle || b.handle === this.hook.handle || this.noLift.has(b.handle)) return true;
      const pr = c.projectPoint(throat, true);
      if (!pr) return true;
      const p = new THREE.Vector3(pr.point.x, pr.point.y, pr.point.z), d = p.distanceTo(throat);
      if (!best || d < best.d) best = { body: b, d, p };
      return true;
    });
    if (!best) return;
    const { body, p } = best as { body: RAPIER.RigidBody; d: number; p: THREE.Vector3 };
    // Slung over its balance point, as riggers would: the sling goes on straight above the centre
    // of mass (at the height the hook found it) when that is within reach of the hook, so the load
    // hangs level instead of by a corner.
    const com = body.worldCom();
    const top = new THREE.Vector3(com.x, Math.max(p.y, com.y), com.z);
    if (top.distanceTo(throat) < 1.6) p.copy(top);
    // Both ends of the sling start where they are (no snap that would fling the load): on the
    // hook, the point's place in the hook block's frame.
    const t = body.translation(), r = body.rotation();
    const at = p.clone().sub(new THREE.Vector3(t.x, t.y, t.z)).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w).invert());
    const ht = this.hook.translation(), hr = this.hook.rotation();
    const onHook = p.clone().sub(new THREE.Vector3(ht.x, ht.y, ht.z)).applyQuaternion(new THREE.Quaternion(hr.x, hr.y, hr.z, hr.w).invert());
    this.sling = this.world.createImpulseJoint(RAPIER.JointData.spherical(onHook, at), this.hook, body, true);
    this.sling.setContactsEnabled(false);
    this.load_ = body;
    body.wakeUp();
  }

  /**
   * Load-moment limiter. What the crane may lift where the boom points now: within the boom's own
   * rating, and within a margin of the load that would tip it about the nearest edge of its footing
   * (the pads when set up on outriggers, else the tyres), from where its centre of mass is with
   * the house and boom as they are. So it lifts most over the back and the sides on outriggers,
   * less over the cab (the front jacks are close under the centre of mass), and a fraction on its
   * tyres. Load and hook block together count against it.
   */
  private limiter() {
    this.capacity = this.capacityAt(this.slew, this.luff);
    this.overload = !!this.load_ && this.load_.mass() / 1000 > this.capacity;
  }

  /** Rated net load (t) with the boom slewed and luffed as given. */
  capacityAt(slew: number, luff: number) {
    const tip = this.tipLocal(new THREE.Vector3(), slew, luff);
    const R = Math.max(1, Math.hypot(tip.x - this.rig.slewAxis.x, tip.z - this.rig.slewAxis.z));
    let cap = Math.min(this.rig.spec.rating.max, this.rig.spec.rating.moment / R) * 1000;
    // Footing, as a convex outline in the machine's ground plane (x, z): left front, round by the back.
    const foot: [number, number][] = [];
    if (this.onOutriggers) {
      const p = new THREE.Vector3();
      for (const i of [0, 2, 3, 1]) { this.jackLocal(i, p); foot.push([p.x, p.z]); } // FL RL RR FR
    } else {
      // Each tyre carries its load along its centre line (twin tyres: between the pair).
      const f = this.wheels.filter((w) => w.front), r = this.wheels.filter((w) => !w.front);
      const fz = f[0].local.z, rz = Math.min(...r.map((w) => w.local.z)), fx = Math.abs(f[0].local.x), rx = Math.abs(r[0].local.x);
      foot.push([fx, fz], [rx, rz], [-rx, rz], [-fx, fz]);
    }
    // Centre of mass with the house and boom moved to where they'd be.
    const M = this.body.mass(), lc = this.body.localCom();
    const margin = this.onOutriggers ? RATING.outriggers : RATING.tyres;
    const hNow = this.houseCentre(new THREE.Vector3()), bNow = this.onBoom(this.rig.boomBox.centre, new THREE.Vector3());
    const c = new THREE.Vector3(lc.x, lc.y, lc.z).multiplyScalar(M)
      .addScaledVector(hNow, -this.rig.spec.house).addScaledVector(bNow, -this.rig.spec.boom)
      .addScaledVector(this.houseCentre(hNow, slew), this.rig.spec.house)
      .addScaledVector(this.onBoom(this.rig.boomBox.centre, bNow, slew, luff), this.rig.spec.boom)
      .divideScalar(M);
    for (let k = 0; k < foot.length; k++) {
      const [ax, az] = foot[k], [bx, bz] = foot[(k + 1) % foot.length];
      const ex = bx - ax, ez = bz - az, len = Math.hypot(ex, ez);
      // Outward distance from the edge.
      const out = (x: number, z: number) => ((z - az) * ex - (x - ax) * ez) / len;
      const lever = out(tip.x, tip.z), arm = -out(c.x, c.z);
      if (lever > 0.05) cap = Math.min(cap, arm > 0 ? (margin * M * arm) / lever : 0);
    }
    return Math.max(0, cap - this.rig.spec.hookMass) / 1000;
  }

  /**
   * Whether a motion of the boom would take it where the load is more than it may lift, looking
   * ahead by the distance it takes to stop. Motions towards more capacity are always allowed.
   */
  private blocked(slew: number, luff: number) {
    if (!this.load_) return false;
    const load = this.load_.mass() / 1000, cap = this.capacityAt(slew, luff);
    return load > cap && cap <= this.capacity + 1e-6;
  }

  // ---- outriggers --------------------------------------------------------------------------

  /**
   * Outrigger set-up. T: the beams slide out, then the jacks come down; each runs until its pad
   * carries weight, they all lift the truck until its tyres are clear of the ground, and they level
   * it (the low corners keep extending while the high ones wait). G: the jacks come up together,
   * then the beams slide in.
   */
  private outriggerControl(dt: number, cmd: number) {
    if (this.beam > 0.99 && this.legs.every((l) => l.n > 500)) this.setUp = true;
    if (this.beam < 0.99 || this.legs.some((l) => l.ram < 0.05)) this.setUp = false;
    const anyRam = this.legs.some((l) => l.ram > 0.001);
    const step = OUTRIGGER.ramSpeed * dt;
    if (cmd > 0) {
      if (this.beam < 1) { this.beam = Math.min(1, this.beam + OUTRIGGER.beamSpeed * dt); return; }
      const loaded = this.wheels.some((w) => w.n > 0);
      const gap = Math.min(...this.wheels.map((w) => -w.comp));
      const t = this.body.translation(), r = this.body.rotation();
      const rot = new THREE.Quaternion(r.x, r.y, r.z, r.w), pos = new THREE.Vector3(t.x, t.y, t.z), p = new THREE.Vector3();
      const ys = this.legs.map((_, i) => this.jackLocal(i, p).applyQuaternion(rot).add(pos).y);
      const mean = ys.reduce((a, b) => a + b, 0) / ys.length;
      this.legs.forEach((l, i) => {
        const touching = l.n > 500;
        let ext = !touching || loaded || gap < OUTRIGGER.clear * cmd;
        if (touching && ys[i] > mean + 0.01) ext = false; // high corner waits
        if (touching && ys[i] < mean - 0.01) ext = true; // low corner comes up
        if (ext) l.ram = Math.min(OUTRIGGER.ramMax, l.ram + step);
      });
    } else if (cmd < 0) {
      if (anyRam) for (const l of this.legs) l.ram = Math.max(0, l.ram - step);
      else this.beam = Math.max(0, this.beam - OUTRIGGER.beamSpeed * dt);
    }
  }

  /** Jack barrel bottom (machine frame). */
  private jackLocal(i: number, out: THREE.Vector3) {
    const o = this.rig.outriggers[i];
    return out.copy(o.jack).setX(o.jack.x + (o.left ? 1 : -1) * this.beam * this.rig.stroke);
  }

  /** Each jack presses its pad onto the ground: a stiff spring once the ram reaches it. */
  private outriggerForces(dt: number) {
    const t = this.body.translation(), r = this.body.rotation();
    const pos = new THREE.Vector3(t.x, t.y, t.z), rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot), down = up.clone().negate();
    const p = new THREE.Vector3();
    this.legs.forEach((l, i) => {
      const reach = l.ram + OUTRIGGER.pad;
      const top = this.jackLocal(i, p).applyQuaternion(rot).add(pos);
      const origin = top.clone().addScaledVector(up, 0.1);
      const len = 0.1 + reach + 0.4;
      const hit = l.ram > 0.001 ? this.world.castRay(new RAPIER.Ray(origin, down), len, true, undefined, GROUPS.groundQuery, undefined, this.body) : null;
      const dist = hit ? hit.timeOfImpact - 0.1 : len;
      l.reach = Math.min(reach, Math.max(0, dist));
      l.comp = reach - dist;
      l.hit = !!hit && l.comp > 0;
      const raw = l.hit && l.compPrev !== null ? (l.comp - l.compPrev) / dt : 0;
      l.compRate += (raw - l.compRate) * 0.5;
      l.compPrev = l.hit ? l.comp : null;
      if (!l.hit) { l.n = 0; l.anchor = null; return; }
      const n = Math.max(0, OUTRIGGER.k * l.comp + OUTRIGGER.c * l.compRate);
      l.n = n;
      const foot = top.clone().addScaledVector(down, dist);
      // The pad holds its place on the ground sideways, up to its grip.
      if (!l.anchor) l.anchor = foot.clone();
      const v = this.body.linvel(), w = this.body.angvel();
      const rel = foot.clone().sub(pos);
      const vel = new THREE.Vector3(v.x, v.y, v.z).add(new THREE.Vector3(w.x, w.y, w.z).cross(rel));
      const off = foot.clone().sub(l.anchor);
      const lat = off.multiplyScalar(-OUTRIGGER.kLat).addScaledVector(vel, -OUTRIGGER.cLat);
      lat.addScaledVector(up, -lat.dot(up));
      const lim = OUTRIGGER.mu * n;
      if (lat.length() > lim) {
        lat.setLength(lim);
        l.anchor.copy(foot); // it slides
      }
      const f = up.clone().multiplyScalar(n).add(lat);
      this.body.applyImpulseAtPoint(f.multiplyScalar(dt), foot, true);
    });
  }

  // ---- visuals -----------------------------------------------------------------------------

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const [al, ar] = this.wheelAngles(this.steer);
    const p = this.pose;
    p.steerL = al; p.steerR = ar; p.slew = this.slew; p.luff = this.luff; p.beam = this.beam;
    this.legs.forEach((l, i) => { p.rams[i] = l.ram > 0.001 ? Math.max(0, l.reach - OUTRIGGER.pad) : 0; });
    this.rig.pose(p);
  }

  updateVisual() {
    this.syncVisual();
    this.wheelVisuals();
    this.root.updateMatrixWorld(true);
    const t = this.hook.translation(), r = this.hook.rotation();
    this.rig.hook.position.set(t.x, t.y, t.z);
    this.rig.hook.quaternion.set(r.x, r.y, r.z, r.w);
    this.rig.hook.updateMatrixWorld(true);
    // Falls: from the head sheaves (either side) down to the hook block's sheave.
    const m = this.root.matrixWorld;
    const tip = this.tipLocal(new THREE.Vector3());
    const across = new THREE.Vector3(1, 0, 0).applyQuaternion(this.houseQuat(new THREE.Quaternion()));
    const hookTop = this.hookPoint(this.rig.hookTop - 0.08, new THREE.Vector3());
    const hq = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    for (let k = 0; k < 2; k++) {
      const s = k ? 1 : -1;
      const a = tip.clone().addScaledVector(across, s * 0.27).applyMatrix4(m);
      const b = hookTop.clone().add(new THREE.Vector3(s * 0.1, 0, 0).applyQuaternion(hq));
      this.setRope(this.ropes[k], a, b);
    }
    // Luffing ropes: back of the house to the block on the boom.
    const hqm = this.houseQuat(new THREE.Quaternion());
    const lb = this.onBoom(this.rig.luffBlock, new THREE.Vector3());
    for (let k = 0; k < 4; k++) {
      const x = -0.36 + k * 0.24;
      const a = this.rig.houseSheave.clone().add(new THREE.Vector3(x * 0.8 + 0.1, 0, 0)).applyQuaternion(hqm).add(this.rig.slewAxis).applyMatrix4(m);
      const b = lb.clone().addScaledVector(across, x).applyMatrix4(m);
      this.setRope(this.ropes[2 + k], a, b);
    }
  }

  private setRope(mesh: THREE.Mesh, a: THREE.Vector3, b: THREE.Vector3) {
    const d = b.clone().sub(a), len = d.length();
    mesh.position.copy(a);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), len > 1e-6 ? d.divideScalar(len) : new THREE.Vector3(0, 1, 0));
    mesh.scale.set(1, Math.max(1e-3, len), 1);
  }

  resetContacts() {
    super.resetContacts();
    if (this.sling) { this.world.removeImpulseJoint(this.sling, true); this.sling = null; this.load_ = null; }
    for (const l of this.legs) { l.compPrev = null; l.compRate = 0; l.anchor = null; }
    // The hook comes back under the head.
    const tip = this.tipWorld(new THREE.Vector3());
    this.hook.setTranslation({ x: tip.x, y: tip.y - this.hoist - this.rig.hookTop, z: tip.z }, true);
    this.hook.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
    this.hook.setLinvel({ x: 0, y: 0, z: 0 }, true);
    this.hook.setAngvel({ x: 0, y: 0, z: 0 }, true);
  }
}
