import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { actuate } from './chassis';
import { Crawler } from './crawler';
import { recoveryTracks, type RecoveryRig } from './recoveryModel';
import type { ExcavatorInput } from './excavator';

/**
 * The crawler recovery crane (RecoverySpec): ~54 t on two tracks, with a house that slews right
 * round on its turntable and a short, stout A-frame boom with a hook under each end of its head
 * shaft, rated 30 t. Made for getting things (and other machines) out of where they ended up.
 *
 * It travels on its tracks as the dozers do (Crawler). The house and boom are part of its body,
 * so slewing and luffing move its centre of mass. Each hook block is a body of its own on a rope
 * from its sheaves (taut or slack, never stretched), both on the one winch; it swings when the
 * crane slews or stops. The rope's pull acts on the boom head, so a heavy load far out tips the
 * crane over the edge of its tracks: a limiter works out what it may lift where the boom points
 * and stops hoisting up, lowering the boom and slewing towards less, as a real one does.
 *
 * U hooks on: each hook takes hold of what its throat is touching. When both find the same thing
 * (a log, a pipe, a car) it hangs from both, level; with one, it is slung over its balance point
 * when that is within reach. O lets go.
 */
const DEG = Math.PI / 180;
const SLEW = { speed: 10 * DEG, accel: 8 * DEG };
const LUFF = { up: 6 * DEG, down: 7 * DEG, accel: 12 * DEG };
const HOIST = { speed: 0.7, accel: 1.4 };
/** Rating margin: the share of the load that would tip it over the edge of its tracks. */
const MARGIN = 0.75;
const GRAB_RADIUS = 0.6;

interface Hook {
  body: RAPIER.RigidBody;
  rope: RAPIER.ImpulseJoint | null;
  ropeLen: number;
  sling: RAPIER.ImpulseJoint | null;
  load: RAPIER.RigidBody | null;
  falls: THREE.Mesh[];
}

export class RecoveryCrane extends Crawler {
  readonly name: string;
  readonly model: string;
  readonly travelLabel = 'TRACKS';
  readonly loadLabel = 'HOOK';
  readonly loadUnit = 't';
  readonly movedUnit = 't';
  readonly tools = [];
  readonly cutting = false;
  /** Bodies the hooks will not take hold of (its own, and anything named by the game). */
  noLift = new Set<number>();
  private rig: RecoveryRig;
  private houseCollider: RAPIER.Collider;
  private boomCollider: RAPIER.Collider;
  private hooks: Hook[] = [];
  private grabPrev = 0;
  private delivered = 0;
  private houseMass: number; private boomMass: number;

  slew = 0; slewVel = 0;
  luff = 0; luffVel = 0;
  /** Rope from the sheaves to each hook block (m), and the winch's speed. */
  hoist = 1.2; hoistVel = 0;
  /** What the limiter allows now (t) and whether it is stopping motions. */
  capacity = 0;
  overload = false;

  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain, rig: RecoveryRig, x: number, z: number, yaw = 0) {
    const S = rig.spec;
    const mass = S.frameMass + S.hull.reduce((m, h) => m + h.mass, 0) + S.houseBox.mass + S.boomBox.mass;
    super(world, terrain, recoveryTracks(S), S.travel, mass, S.frameMass, x, z, yaw, GROUPS.vehicle);
    this.rig = rig;
    this.name = S.name; this.model = S.model;
    this.houseMass = S.houseBox.mass; this.boomMass = S.boomBox.mass;
    // Its tracks are twice as long as their gauge: their ends bear lightly so it can still turn.
    this.turnEase = 0.3;
    this.bellyW = 0.9; this.bellyY = 0.45 - S.ride; this.bellyZ = [-2.4, -1.2, 0, 1.2, 2.4];
    const vg = GROUPS.vehicle;
    for (const h of S.hull) {
      world.createCollider(RAPIER.ColliderDesc.cuboid(...h.half).setTranslation(h.at[0], h.at[1] - S.ride, h.at[2])
        .setMass(h.mass).setFriction(0.5).setCollisionGroups(vg), this.body);
    }
    // House and boom: placed each step where they point. The boom meets props and machines but
    // not the ground.
    const hb = S.houseBox.half, bb = S.boomBox.half;
    this.houseCollider = world.createCollider(RAPIER.ColliderDesc.cuboid(hb[0], hb[1], hb[2])
      .setMass(S.houseBox.mass).setFriction(0.5).setCollisionGroups(vg), this.body);
    this.boomCollider = world.createCollider(RAPIER.ColliderDesc.cuboid(bb[0], bb[1], bb[2])
      .setMass(S.boomBox.mass).setFriction(0.4).setCollisionGroups(GROUPS.vehicleNoGround), this.body);

    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
    this.updateCraneColliders();
    this.noLift.add(this.body.handle);

    // The hook blocks hang under their sheaves.
    const ropeMat = new THREE.MeshStandardMaterial({ color: '#2b2a28', roughness: 0.7, metalness: 0.4 });
    const ropeGeo = new THREE.CylinderGeometry(0.018, 0.018, 1, 5).translate(0, 0.5, 0);
    rig.hooks.forEach((g, i) => {
      const s = this.sheaveWorld(i, new THREE.Vector3());
      const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(s.x, s.y - this.hoist, s.z)
        .setLinearDamping(0.15).setAngularDamping(1.5));
      const th = rig.throat[i];
      world.createCollider(RAPIER.ColliderDesc.capsule(Math.max(0.05, -th / 2 - 0.12), 0.16).setTranslation(0, th / 2, 0)
        .setMass(S.hookMass).setFriction(0.6).setCollisionGroups(vg), body);
      this.noLift.add(body.handle);
      g.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
      scene.add(g);
      const falls: THREE.Mesh[] = [];
      for (let k = 0; k < 2; k++) {
        const m = new THREE.Mesh(ropeGeo, ropeMat);
        m.castShadow = true; m.frustumCulled = false;
        scene.add(m);
        falls.push(m);
      }
      this.hooks.push({ body, rope: null, ropeLen: 0, sling: null, load: null, falls });
    });
    this.hooks.forEach((_, i) => this.makeRope(i));
    this.updateVisual();
  }

  /** Hook bodies (for the game's lists of things that are part of a machine). */
  get hookBodies() { return this.hooks.map((h) => h.body); }
  /** Load on the hooks (t), and what the limiter allows here (t), for the panel. */
  get load() { return this.loads().reduce((m, b) => m + b.mass(), 0) / 1000; }
  get bucketCapacity() { return Math.max(0.1, this.capacity); }
  /** Tonnes set down. */
  get moved() { return this.delivered; }
  get swingSpeed() { return this.slewVel; }

  private loads() {
    const out: RAPIER.RigidBody[] = [];
    for (const h of this.hooks) if (h.load && !out.includes(h.load)) out.push(h.load);
    return out;
  }

  step(dt: number, input: ExcavatorInput) {
    // Parked, the hooks sleep with the crane (they hang still); running, they swing on their ropes.
    for (const h of this.hooks) if (h.body.isSleeping()) h.body.wakeUp();
    this.limiter();
    const S = this.rig.spec;
    // Slew: right round. Towards less capacity only within the rating.
    let swing = input.swing;
    if (swing && this.blocked(this.slew + Math.sign(swing) * (this.slewVel ** 2 / (2 * SLEW.accel) + 2 * DEG), this.luff)) swing = 0;
    [this.slew, this.slewVel] = actuate(this.slew, this.slewVel, this.slew + swing * 10, SLEW.speed, SLEW.accel, dt, -1e9, 1e9);
    // Luff: lowering reaches further out.
    let boomCmd = input.boom;
    if (boomCmd < 0 && this.blocked(this.slew, this.luff - (this.luffVel ** 2 / (2 * LUFF.accel) + 1 * DEG))) boomCmd = 0;
    [this.luff, this.luffVel] = actuate(this.luff, this.luffVel, this.luff + boomCmd * 10,
      boomCmd >= 0 ? LUFF.up : LUFF.down, LUFF.accel, dt, S.luffMin, S.luffMax);
    // Hoist: J reels in, L pays out; both hooks on the one winch.
    const hoistCmd = this.overload && input.stick < 0 ? 0 : input.stick;
    this.hoistVel += THREE.MathUtils.clamp(hoistCmd * HOIST.speed - this.hoistVel, -HOIST.accel * dt, HOIST.accel * dt);
    this.hoist = THREE.MathUtils.clamp(this.hoist + this.hoistVel * dt, S.hoistMin, S.hoistMax);
    if (this.hoist === S.hoistMin || this.hoist === S.hoistMax) this.hoistVel = 0;
    // Paying out onto the ground, the ropes go no slacker than this; reeling in takes up the slack at once.
    const slackTo = Math.max(...this.hooks.map((_, i) => this.hookDistance(i))) + 0.3;
    if (this.hoist > slackTo && this.hoistVel !== 0) this.hoist = Math.max(S.hoistMin, slackTo);
    this.grab(input.bucket);

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.updateCraneColliders();
    this.hooks.forEach((_, i) => this.makeRope(i));
    this.tracks(dt, input);
  }

  // ---- geometry (machine frame) ----------------------------------------------------------------

  private houseQuat(out: THREE.Quaternion, slew = this.slew) { return out.setFromAxisAngle(new THREE.Vector3(0, 1, 0), slew); }
  private boomQuat(out: THREE.Quaternion, slew = this.slew, luff = this.luff) {
    return this.houseQuat(out, slew).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -luff));
  }
  /** A point on the boom (boom frame, as drawn) in the machine frame, for the boom as it is or as given. */
  private onBoom(p: THREE.Vector3, out: THREE.Vector3, slew = this.slew, luff = this.luff) {
    const foot = this.rig.boomFoot.clone().applyQuaternion(this.houseQuat(new THREE.Quaternion(), slew)).add(this.rig.slewAxis);
    return out.copy(p).applyQuaternion(this.boomQuat(new THREE.Quaternion(), slew, luff)).add(foot);
  }
  private houseCentre(out: THREE.Vector3, slew = this.slew) {
    return out.copy(this.rig.houseCentre).applyQuaternion(this.houseQuat(new THREE.Quaternion(), slew)).add(this.rig.slewAxis);
  }
  tipLocal(out: THREE.Vector3, slew = this.slew, luff = this.luff) { return this.onBoom(this.rig.head, out, slew, luff); }
  private toWorld(p: THREE.Vector3) {
    const t = this.body.translation(), r = this.body.rotation();
    return p.applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w)).add(new THREE.Vector3(t.x, t.y, t.z));
  }
  private sheaveWorld(i: number, out: THREE.Vector3) { return this.toWorld(this.onBoom(this.rig.sheaves[i], out)); }
  /** Horizontal reach from the slew axis to the head (m). */
  get radius() {
    const t = this.tipLocal(new THREE.Vector3());
    return Math.hypot(t.x - this.rig.slewAxis.x, t.z - this.rig.slewAxis.z);
  }

  private updateCraneColliders() {
    this.houseCollider.setTranslationWrtParent(this.houseCentre(new THREE.Vector3()));
    this.houseCollider.setRotationWrtParent(this.houseQuat(new THREE.Quaternion()));
    const bq = this.boomQuat(new THREE.Quaternion());
    this.boomCollider.setTranslationWrtParent(this.onBoom(this.rig.boomCentre, new THREE.Vector3()));
    this.boomCollider.setRotationWrtParent(bq.multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -this.rig.boomSlope)));
  }

  private hookDistance(i: number) {
    const s = this.sheaveWorld(i, new THREE.Vector3());
    const t = this.hooks[i].body.translation();
    return s.distanceTo(new THREE.Vector3(t.x, t.y, t.z));
  }
  /** A point on a hook block's axis (its frame y; 0 is the block's top), world. */
  private hookPoint(i: number, y: number, out: THREE.Vector3) {
    const b = this.hooks[i].body, t = b.translation(), r = b.rotation();
    return out.set(0, y, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w)).add(new THREE.Vector3(t.x, t.y, t.z));
  }

  /** A hook's rope joint, made afresh when the winch has moved its length; its anchor follows the boom. */
  private makeRope(i: number) {
    const h = this.hooks[i];
    const s = this.onBoom(this.rig.sheaves[i], new THREE.Vector3());
    if (h.rope && Math.abs(h.ropeLen - this.hoist) < 0.004) {
      h.rope.setAnchor1(s);
      return;
    }
    if (h.rope) this.world.removeImpulseJoint(h.rope, true);
    h.ropeLen = this.hoist;
    h.rope = this.world.createImpulseJoint(RAPIER.JointData.rope(this.hoist, s, { x: 0, y: 0, z: 0 }), this.body, h.body, true);
    h.rope.setContactsEnabled(false);
  }

  // ---- hooking on ------------------------------------------------------------------------------

  private grab(cmd: number) {
    const pressed = cmd <= -0.5 && this.grabPrev > -0.5, released = cmd >= 0.5 && this.grabPrev < 0.5;
    this.grabPrev = cmd;
    if (released) {
      for (const b of this.loads()) this.delivered += b.mass() / 1000;
      for (const h of this.hooks) {
        if (h.sling) this.world.removeImpulseJoint(h.sling, true);
        h.sling = null; h.load = null;
      }
      return;
    }
    if (!pressed) return;
    // What each free hook's throat touches.
    const found = this.hooks.map((h, i) => {
      if (h.sling) return null;
      const throat = this.hookPoint(i, this.rig.throat[i], new THREE.Vector3());
      let best: { body: RAPIER.RigidBody; d: number; p: THREE.Vector3 } | null = null;
      this.world.intersectionsWithShape(throat, { x: 0, y: 0, z: 0, w: 1 }, new RAPIER.Ball(GRAB_RADIUS), (c) => {
        const b = c.parent();
        if (!b || !b.isDynamic() || this.noLift.has(b.handle)) return true;
        const pr = c.projectPoint(throat, true);
        if (!pr) return true;
        const p = new THREE.Vector3(pr.point.x, pr.point.y, pr.point.z), d = p.distanceTo(throat);
        if (!best || d < best.d) best = { body: b, d, p };
        return true;
      });
      return best as { body: RAPIER.RigidBody; d: number; p: THREE.Vector3 } | null;
    });
    found.forEach((f, i) => {
      if (!f) return;
      const both = found.every((o) => o && o.body.handle === f.body.handle);
      const p = f.p.clone();
      if (!both) {
        // One hook: slung over its balance point, as riggers would, when that is within reach.
        const com = f.body.worldCom();
        const top = new THREE.Vector3(com.x, Math.max(p.y, com.y), com.z);
        const throat = this.hookPoint(i, this.rig.throat[i], new THREE.Vector3());
        if (top.distanceTo(throat) < 1.6) p.copy(top);
      }
      this.sling(i, f.body, p);
    });
  }

  /** Join hook `i` to `body` at world point `p`, both ends where they are (no snap). */
  private sling(i: number, body: RAPIER.RigidBody, p: THREE.Vector3) {
    const h = this.hooks[i];
    const t = body.translation(), r = body.rotation();
    const at = p.clone().sub(new THREE.Vector3(t.x, t.y, t.z)).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w).invert());
    const ht = h.body.translation(), hr = h.body.rotation();
    const onHook = p.clone().sub(new THREE.Vector3(ht.x, ht.y, ht.z)).applyQuaternion(new THREE.Quaternion(hr.x, hr.y, hr.z, hr.w).invert());
    h.sling = this.world.createImpulseJoint(RAPIER.JointData.spherical(onHook, at), h.body, body, true);
    h.sling.setContactsEnabled(false);
    h.load = body;
    body.wakeUp();
  }

  // ---- load-moment limiter ---------------------------------------------------------------------

  private limiter() {
    this.capacity = this.capacityAt(this.slew, this.luff);
    this.overload = this.load > this.capacity;
  }

  /**
   * Rated load (t) with the boom slewed and luffed as given: within the boom's own rating, and a
   * margin of what would tip the crane over the nearest edge of its tracks, from where its centre
   * of mass is with the house and boom there. Both hook blocks count against it.
   */
  capacityAt(slew: number, luff: number) {
    const S = this.rig.spec, D = this.D;
    const tip = this.tipLocal(new THREE.Vector3(), slew, luff);
    const R = Math.max(1, Math.hypot(tip.x - this.rig.slewAxis.x, tip.z - this.rig.slewAxis.z));
    let cap = Math.min(S.rating.max, S.rating.moment / R) * 1000;
    // The tracks' bearing outline: outer edges, from the sprocket to the idler.
    const xo = D.halfSpan + D.shoeW / 2, zb = D.sprocket.z + 0.1, zf = D.idler.z - 0.1;
    const foot: [number, number][] = [[xo, zf], [xo, zb], [-xo, zb], [-xo, zf]];
    const M = this.body.mass(), lc = this.body.localCom();
    const hNow = this.houseCentre(new THREE.Vector3()), bNow = this.onBoom(this.rig.boomCentre, new THREE.Vector3());
    const c = new THREE.Vector3(lc.x, lc.y, lc.z).multiplyScalar(M)
      .addScaledVector(hNow, -this.houseMass).addScaledVector(bNow, -this.boomMass)
      .addScaledVector(this.houseCentre(hNow, slew), this.houseMass)
      .addScaledVector(this.onBoom(this.rig.boomCentre, bNow, slew, luff), this.boomMass)
      .divideScalar(M);
    for (let k = 0; k < foot.length; k++) {
      const [ax, az] = foot[k], [bx, bz] = foot[(k + 1) % foot.length];
      const ex = bx - ax, ez = bz - az, len = Math.hypot(ex, ez);
      const out = (x: number, z: number) => ((z - az) * ex - (x - ax) * ez) / len;
      const lever = out(tip.x, tip.z), arm = -out(c.x, c.z);
      if (lever > 0.05) cap = Math.min(cap, arm > 0 ? (MARGIN * M * arm) / lever : 0);
    }
    return Math.max(0, cap - S.hookMass * this.hooks.length) / 1000;
  }

  /** Whether moving the boom there would take a load past what it may lift (moves towards more are free). */
  private blocked(slew: number, luff: number) {
    const load = this.load;
    if (load <= 0) return false;
    const cap = this.capacityAt(slew, luff);
    return load > cap && cap <= this.capacity + 1e-6;
  }

  // ---- visuals ---------------------------------------------------------------------------------

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    this.rig.pose({ slew: this.slew, luff: this.luff });
  }

  updateVisual() {
    this.syncVisual();
    this.rig.tracks(this.beltTravel);
    this.root.updateMatrixWorld(true);
    const m = this.root.matrixWorld;
    const along = new THREE.Vector3(0, 0, 1).applyQuaternion(this.houseQuat(new THREE.Quaternion()));
    this.hooks.forEach((h, i) => {
      const t = h.body.translation(), r = h.body.rotation();
      const g = this.rig.hooks[i];
      g.position.set(t.x, t.y, t.z);
      g.quaternion.set(r.x, r.y, r.z, r.w);
      g.updateMatrixWorld(true);
      // Two falls: from the sheaves' front and back down to the block.
      const s = this.onBoom(this.rig.sheaves[i], new THREE.Vector3());
      const hq = new THREE.Quaternion(r.x, r.y, r.z, r.w);
      for (let k = 0; k < 2; k++) {
        const o = k ? 0.08 : -0.08;
        const a = s.clone().addScaledVector(along, o).applyMatrix4(m);
        const b = new THREE.Vector3(0, -0.02, o).applyQuaternion(hq).add(new THREE.Vector3(t.x, t.y, t.z));
        const d = b.clone().sub(a), len = d.length();
        const f = h.falls[k];
        f.position.copy(a);
        f.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), len > 1e-6 ? d.divideScalar(len) : new THREE.Vector3(0, 1, 0));
        f.scale.set(1, Math.max(1e-3, len), 1);
      }
    });
  }

  resetContacts() {
    this.resetTracks();
    for (const h of this.hooks) {
      if (h.sling) this.world.removeImpulseJoint(h.sling, true);
      h.sling = null; h.load = null;
    }
    // The hooks come back under their sheaves.
    this.hooks.forEach((h, i) => {
      const s = this.sheaveWorld(i, new THREE.Vector3());
      h.body.setTranslation({ x: s.x, y: s.y - this.hoist, z: s.z }, true);
      h.body.setRotation({ x: 0, y: 0, z: 0, w: 1 }, true);
      h.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
      h.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    });
  }
}
