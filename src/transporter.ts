import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS, GROUPS_EXTRA } from './groups';
import { TruckChassis, ChassisSpec, actuate } from './chassis';
import { tyreGround } from './tracks';
import { pressProp, onDeck } from './propLoad';
import type { TransporterRig } from './transporterModel';
import type { ExcavatorInput } from './excavator';

/**
 * The TL-60 machine transporter: an 8x8 tractor towing a six-axle low trailer on a drawbar, with
 * two ramps that fold down at the back. Lower the ramps (K), drive a machine up onto the deck,
 * raise them (I), and take it where it is wanted.
 *
 * The tractor is a truck like the others (TruckChassis: tyres, gearbox, brakes; both front axles
 * steer, about one point, and all eight wheels drive). The trailer is a body of its own on twelve
 * twin-tyre springs, pinned to the tractor's hitch: the pin holds it fore and aft and sideways,
 * and a stiff spring carries the drawbar's end up and down, so it follows over a bump without
 * hanging on the tractor. Its six axles steer themselves, as a heavy trailer's do: the bogie holds
 * its line as one axle at its middle would, rather than scrubbing all six round a bend.
 *
 * The deck and the ramps are ground to the machines (see GROUPS_EXTRA.deck): their wheel and
 * track rays stand on them, their grip goes by their speed over the deck (see surfaceVel), and
 * their weight bears on the trailer. A machine parked on the deck rides with it.
 */
const DEG = Math.PI / 180;
const TYRE = {
  front: { k: 900000, c: 90000 },
  rear: { k: 1000000, c: 100000 },
  rayUp: 0.25, rayExtra: 0.4,
};
const DRIVE = {
  maxSpeed: 9, // m/s (≈ 32 km/h): a heavy low-loader on site roads
  maxReverse: 2.5,
  force: 240000, // N at a crawl, all eight wheels
  power: 360000, // W at the wheels
  spool: 1.3,
  engineBrake: 2600,
  brake: 200000, // N, the tractor's own (the trailer brakes with it)
  lock: 90000,
  stiffness: 600000, hold: 400000, wheelMass: 700,
  allWheel: true,
};
/** The trailer's running gear: one contact per twin-tyre pair, at this distance either side. */
const TRAILER = {
  x: 1.2, k: 1300000, c: 35000, rayUp: 0.25, rayExtra: 0.35, width: 0.62,
  /** Its brakes (N, all twelve pairs), applied with the tractor's. */
  brake: 230000, stiffness: 500000, hold: 300000,
  /** Grip and rolling resistance on site ground. */
  mu: 0.7, roll: 0.03,
};
/** The bogie's side grip builds like a tyre's (see chassis.ts): carcass stiffness and relaxation length. */
const KT = 0.1, RELAX = 0.6, SAT = 4;
/** The drawbar's end on the hitch, up and down (N/m, N·s/m). */
const DRAWBAR = { k: 400000, c: 50000 };
/** Ramps: how fast they fold (rad/s), and as far as they go down (from upright). */
const RAMP = { speed: 32 * DEG, accel: 80 * DEG, max: 130 * DEG };
/** A load is counted as hauled once it has ridden this far (m). */
const HAUL = 25;

interface TContact { local: THREE.Vector3; r: number; comp: number; compPrev: number | null; compRate: number; n: number }

export class Transporter extends TruckChassis {
  readonly name: string;
  readonly model: string;
  readonly travelLabel = 'WHEELS';
  readonly loadLabel = 'DECK';
  readonly loadUnit = 't';
  readonly movedUnit = 't';
  readonly movedLabel = 'HAULED';
  readonly tools = [];
  readonly swingSpeed = 0;
  readonly trailer: RAPIER.RigidBody;
  readonly trailerRoot = new THREE.Group();
  private rig: TransporterRig;
  private hitchT: THREE.Vector3; // on the tractor (machine frame)
  private hitchR: THREE.Vector3; // the drawbar's eye on the trailer (trailer frame)
  private contacts: TContact[] = [];
  private jt = 0; private jl = 0;
  private bogieZ: number;
  private axleSpin = 0;
  /** Ramp angles from upright (rad), and their speeds. */
  ramps = [0, 0]; private rampVel = [0, 0];
  /** Ramps let down (K) or put up (I). */
  rampsDown = false;
  private rampColliders: RAPIER.Collider[];
  private rampAt = [-1, -1];
  /** Machines (bodies) on the deck, and how far each has ridden. */
  carried: RAPIER.RigidBody[] = [];
  private rode = new Map<number, number>();
  private hauled = 0;
  private lastTrailerPos = new THREE.Vector3();
  private tq = new THREE.Quaternion(); private tp = new THREE.Vector3();
  private joint: RAPIER.ImpulseJoint;

  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain, rig: TransporterRig, x: number, z: number, yaw = 0) {
    const S = rig.spec;
    const spec: ChassisSpec = {
      tyre: TYRE, drive: DRIVE, frameBottom: 0.38 - S.axleY, plough: [-1.4, 5.6], cornerG: 0.18,
    };
    // Set down on the highest ground under it, so no wheel starts buried.
    let h = -Infinity;
    const fwd = new THREE.Vector3(Math.sin(yaw), 0, Math.cos(yaw));
    for (let d = -14; d <= 7; d += 1) h = Math.max(h, terrain.heightAt(x + fwd.x * d, z + fwd.z * d));
    const y0 = h + S.axleY + 0.12;
    super(world, terrain, spec, S.kingpinX, x, y0, z, yaw);
    this.rig = rig;
    this.name = S.name; this.model = S.model;
    const Y = S.axleY, vg = GROUPS.vehicle, M = S.tractor;
    // The tractor: frame and running gear low, the cab over the front axles, the gear behind it.
    world.createCollider(RAPIER.ColliderDesc.cuboid(1.15, 0.28, 3.6).setTranslation(0, 0.78 - Y, 1.8).setMass(M.frame).setFriction(0.5).setCollisionGroups(vg), this.body);
    world.createCollider(RAPIER.ColliderDesc.cuboid(1.3, 0.75, 0.85).setTranslation(0, 1.9 - Y, 6.0).setMass(M.front).setFriction(0.5).setCollisionGroups(vg), this.body);
    world.createCollider(RAPIER.ColliderDesc.cuboid(1.25, 0.6, 2.6).setTranslation(0, 1.75 - Y, 2.4).setMass(M.gear).setFriction(0.5).setCollisionGroups(vg), this.body);
    this.addWheels(rig.wheels);

    // The trailer: built in the tractor's frame, where the tractor is.
    const r = this.body.rotation();
    this.trailer = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y0, z).setRotation(r)
      .setLinearDamping(0.03).setAngularDamping(0.4));
    const D = S.deck, T = S.trailer, dy = D.y - Y, len = D.zFront - D.zBack;
    // Its frame (meets the ground if it bottoms) carries the mass; the deck's top is ground to the machines.
    world.createCollider(RAPIER.ColliderDesc.cuboid(1.3, 0.16, len / 2).setTranslation(0, dy - 0.25, (D.zFront + D.zBack) / 2)
      .setMass(T.frame).setFriction(0.5).setCollisionGroups(vg), this.trailer);
    world.createCollider(RAPIER.ColliderDesc.cuboid(D.halfW + 0.05, 0.05, len / 2).setTranslation(0, dy - 0.05, (D.zFront + D.zBack) / 2)
      .setMass(400).setFriction(0.9).setCollisionGroups(GROUPS_EXTRA.deck), this.trailer);
    // The running gear's mass, low over the axles.
    const az = rig.axles.map((a) => a.z);
    this.bogieZ = (Math.min(...az) + Math.max(...az)) / 2;
    world.createCollider(RAPIER.ColliderDesc.cuboid(1.0, 0.15, (Math.max(...az) - Math.min(...az)) / 2).setTranslation(0, rig.axles[0].y + 0.1, this.bogieZ)
      .setMass(T.axles).setCollisionGroups(0), this.trailer);
    // The tail, sloping from the deck's end down to the ramps' hinges.
    {
      const a = new THREE.Vector2(D.zBack, dy), b = new THREE.Vector2(S.ramp.z + S.ramp.thick * 0.4, S.ramp.y - Y + S.ramp.thick);
      const d = a.clone().sub(b), ang = Math.atan2(d.y, d.x);
      world.createCollider(RAPIER.ColliderDesc.cuboid(D.halfW, 0.05, d.length() / 2 + 0.05)
        .setTranslation(0, (a.y + b.y) / 2 - 0.05, (a.x + b.x) / 2)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), ang))
        .setMass(150).setFriction(0.9).setCollisionGroups(GROUPS_EXTRA.deck), this.trailer);
    }
    // The ramps (their pose is set each step).
    this.rampColliders = [1, -1].map((side) => world.createCollider(
      RAPIER.ColliderDesc.cuboid(S.ramp.halfW + 0.04, S.ramp.length / 2, S.ramp.thick / 2).setTranslation(side * S.ramp.x, 0, 0)
        .setMass(300).setFriction(0.9).setCollisionGroups(GROUPS_EXTRA.deck), this.trailer));
    // Its tyres.
    for (const a of rig.axles) for (const side of [1, -1]) {
      this.contacts.push({ local: new THREE.Vector3(side * TRAILER.x, a.y, a.z), r: a.r, comp: 0, compPrev: null, compRate: 0, n: 0 });
    }
    // The drawbar's eye on the hitch: held fore and aft and sideways, free up and down (see DRAWBAR).
    this.hitchT = new THREE.Vector3(S.hitch[0], S.hitch[1] - Y, S.hitch[2]);
    this.hitchR = this.hitchT.clone();
    const j = this.joint = world.createImpulseJoint(RAPIER.JointData.generic(this.hitchT, this.hitchR, { x: 1, y: 0, z: 0 },
      RAPIER.JointAxesMask.LinX | RAPIER.JointAxesMask.LinZ), this.body, this.trailer, true);
    j.setContactsEnabled(false);

    this.root.add(rig.model);
    this.trailerRoot.add(rig.trailer);
    for (const g of [this.root, this.trailerRoot]) g.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    // The trailer is drawn under the tractor's root (posed relative to it), so the rig is one
    // thing to the camera, the garage's pictures and the shadows.
    this.root.add(this.trailerRoot);
    scene.add(this.root);
    this.updateRampColliders();
    this.updateVisual();
  }

  get load() { return this.carried.reduce((m, b) => m + b.mass(), 0) / 1000; }
  get bucketCapacity() { return this.rig.spec.rating; }
  get moved() { return this.hauled; }
  get totalMass() { return this.body.mass() + this.trailer.mass(); }

  step(dt: number, input: ExcavatorInput) {
    if (this.trailer.isSleeping()) this.trailer.wakeUp();
    this.steerStep(dt, input);
    if (input.boom < -0.3) this.rampsDown = true;
    if (input.boom > 0.3) this.rampsDown = false;
    for (let i = 0; i < 2; i++) {
      const target = this.rampsDown ? this.rampGround(i) : 0;
      [this.ramps[i], this.rampVel[i]] = actuate(this.ramps[i], this.rampVel[i], target, RAMP.speed, RAMP.accel, dt, 0, RAMP.max);
    }
    this.updateRampColliders();
    this.syncVisual();
    this.updateWheelColliders();
    this.tyres(dt, input);
    this.trailerTyres(dt);
    this.drawbar(dt);
    this.countHaul();
  }

  /** Where a lowered ramp comes to rest: its tip on the ground (rad from upright). */
  private rampGround(i: number) {
    const S = this.rig.spec, Y = S.axleY, t = this.trailer.translation(), r = this.trailer.rotation();
    this.tq.set(r.x, r.y, r.z, r.w);
    const side = i === 0 ? 1 : -1, L = S.ramp.length, th = S.ramp.thick;
    const gap = (a: number) => {
      // The ramp's tip, its tread face, in the trailer's frame then the world.
      this.tp.set(side * S.ramp.x, S.ramp.y - Y + L * Math.cos(a) + th * Math.sin(a), S.ramp.z - L * Math.sin(a) + th * Math.cos(a))
        .applyQuaternion(this.tq).add(t as THREE.Vector3);
      // The ground under the tip, or a bridge, or another deck: whatever the machines stand on.
      const hit = this.world.castRay(new RAPIER.Ray({ x: this.tp.x, y: this.tp.y + 3, z: this.tp.z }, { x: 0, y: -1, z: 0 }),
        8, true, undefined, GROUPS.groundQuery, undefined, this.trailer);
      return hit ? hit.timeOfImpact - 3 : 5;
    };
    let lo = 60 * DEG, hi = RAMP.max;
    if (gap(hi) > 0) return hi; // hanging over a drop: all the way down
    if (gap(lo) < 0) return lo;
    for (let k = 0; k < 12; k++) { const m = (lo + hi) / 2; if (gap(m) > 0) lo = m; else hi = m; }
    return lo;
  }

  private updateRampColliders() {
    const S = this.rig.spec, Y = S.axleY, L = S.ramp.length, th = S.ramp.thick;
    for (let i = 0; i < 2; i++) {
      const a = this.ramps[i];
      if (Math.abs(a - this.rampAt[i]) < 0.002) continue;
      this.rampAt[i] = a;
      const side = i === 0 ? 1 : -1;
      // The board's middle: up along it half its length and in half its thickness from the hinge.
      const y = L / 2, z = th / 2;
      this.rampColliders[i].setTranslationWrtParent({ x: side * S.ramp.x, y: S.ramp.y - Y + y * Math.cos(a) + z * Math.sin(a), z: S.ramp.z - y * Math.sin(a) + z * Math.cos(a) });
      this.rampColliders[i].setRotationWrtParent(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -a));
    }
  }

  /**
   * The trailer on its twelve twin-tyre pairs: each a spring on a ray to the ground (or whatever it
   * stands on). Grip acts on the bogie as a whole, at its middle, as one self-steering axle would.
   */
  private trailerTyres(dt: number) {
    const b = this.trailer, t = b.translation(), r = b.rotation();
    const pos = new THREE.Vector3(t.x, t.y, t.z), rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot), down = up.clone().negate();
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot), right = new THREE.Vector3(-1, 0, 0).applyQuaternion(rot);
    const pts: { p: THREE.Vector3; n: number; prop: RAPIER.Collider | null }[] = [];
    let N = 0;
    for (const c of this.contacts) {
      const centre = c.local.clone().applyQuaternion(rot).add(pos);
      const origin = centre.clone().addScaledVector(up, TRAILER.rayUp);
      const len = TRAILER.rayUp + c.r + TRAILER.rayExtra;
      const hit = this.world.castRay(new RAPIER.Ray(origin, down), len, true, undefined, GROUPS.groundQuery, undefined, b);
      const dist = hit ? hit.timeOfImpact : len;
      c.comp = TRAILER.rayUp + c.r - dist;
      const raw = hit && c.compPrev !== null ? (c.comp - c.compPrev) / dt : 0;
      c.compRate += (raw - c.compRate) * 0.35;
      c.compPrev = hit ? c.comp : null;
      c.n = hit && c.comp > 0 ? Math.max(0, TRAILER.k * c.comp + TRAILER.c * c.compRate) : 0;
      if (c.n <= 0) continue;
      N += c.n;
      pts.push({ p: origin.addScaledVector(down, dist), n: c.n, prop: hit?.collider ?? null });
    }
    // The bogie's middle: its speed along and across.
    const mid = new THREE.Vector3(0, this.contacts[0].local.y - this.contacts[0].r, this.bogieZ).applyQuaternion(rot).add(pos);
    const v = b.velocityAtPoint(mid), vel = new THREE.Vector3(v.x, v.y, v.z);
    const vf = vel.dot(fwd), vl = vel.dot(right);
    let fl = 0, ft = 0;
    if (N > 0) {
      const fmax = N * TRAILER.mu;
      // Across: the carcass takes up the side slip and relaxes as it rolls (see chassis.ts).
      const SUB = 8, h = dt / SUB;
      for (let s = 0; s < SUB; s++) {
        this.jt += (-vl - (Math.abs(vf) * this.jt) / RELAX) * h;
        const m = Math.abs(this.jt) / KT;
        if (m > SAT) this.jt *= SAT / m;
        ft += (fmax * (1 - Math.exp(-Math.min(m, SAT))) * Math.sign(this.jt) + (m < SAT ? (0.1 * fmax / KT) * -vl : 0)) / SUB;
      }
      ft = THREE.MathUtils.clamp(ft, -fmax, fmax);
      // Along: rolling resistance, and the brakes with the tractor's (holding it still once stopped).
      fl = -TRAILER.roll * N * Math.tanh(vf / 0.05);
      const bmax = Math.min(fmax, this.brakePedal * TRAILER.brake);
      if (bmax > 0) {
        this.jl = THREE.MathUtils.clamp(this.jl + vf * dt, -bmax / TRAILER.hold, bmax / TRAILER.hold);
        fl += THREE.MathUtils.clamp(-TRAILER.stiffness * vf - TRAILER.hold * this.jl, -bmax, bmax);
      } else this.jl = 0;
    } else { this.jt = 0; this.jl = 0; }
    const moving = Math.abs(vf) > 0.05;
    for (const c of pts) {
      const k = c.n / Math.max(1, N);
      const f = up.clone().multiplyScalar(c.n).addScaledVector(fwd, fl * k).addScaledVector(right, ft * k);
      pressProp(c.prop, f, c.p);
      b.applyImpulseAtPoint(f.multiplyScalar(dt), c.p, true);
      if (moving && !onDeck(c.prop)) {
        this.terrain.trample(c.p.x, c.p.z);
        tyreGround(this.terrain, `${b.handle}:${pts.indexOf(c)}`, c.p, fwd, TRAILER.width, this.contacts[0].r, c.n, dt);
      }
    }
    this.axleSpin += (vf * dt) / this.contacts[0].r;
  }

  /** The drawbar's end rides on the hitch: a stiff spring up and down between them. */
  private drawbar(_dt: number) {
    const a = this.body, b = this.trailer;
    const pa = this.hitchT.clone().applyQuaternion(this.rotOf(a)).add(a.translation() as THREE.Vector3);
    const pb = this.hitchR.clone().applyQuaternion(this.rotOf(b)).add(b.translation() as THREE.Vector3);
    const va = a.velocityAtPoint(pa), vb = b.velocityAtPoint(pb);
    const f = DRAWBAR.k * (pa.y - pb.y) + DRAWBAR.c * (va.y - vb.y);
    b.applyImpulseAtPoint({ x: 0, y: f * _dt, z: 0 }, pb, true);
    a.applyImpulseAtPoint({ x: 0, y: -f * _dt, z: 0 }, pa, true);
  }
  private rotOf(b: RAPIER.RigidBody) { const r = b.rotation(); return new THREE.Quaternion(r.x, r.y, r.z, r.w); }

  /**
   * Which of these bodies stand on the deck (in its outline, at its height): they ride with it,
   * so they are woken with it, and count as its load.
   */
  updateCarried(bodies: RAPIER.RigidBody[]) {
    const S = this.rig.spec, D = S.deck, Y = S.axleY;
    const inv = this.rotOf(this.trailer).invert(), t = this.trailer.translation();
    this.carried = bodies.filter((b) => {
      if (b.handle === this.body.handle || b.handle === this.trailer.handle) return false;
      const p = b.translation();
      this.tp.set(p.x - t.x, p.y - t.y, p.z - t.z).applyQuaternion(inv);
      return Math.abs(this.tp.x) < D.halfW + 0.4 && this.tp.z < D.zFront + 0.6 && this.tp.z > S.ramp.z - 0.6
        && this.tp.y > D.y - Y - 0.4 && this.tp.y < D.y - Y + 4;
    });
  }

  /** Loads that ride far enough count as hauled (t) when they come off. */
  private countHaul() {
    const t = this.trailer.translation();
    const step = Math.hypot(t.x - this.lastTrailerPos.x, t.z - this.lastTrailerPos.z);
    this.lastTrailerPos.set(t.x, t.y, t.z);
    const on = new Set(this.carried.map((b) => b.handle));
    for (const b of this.carried) this.rode.set(b.handle, (this.rode.get(b.handle) ?? 0) + (step < 1 ? step : 0));
    for (const [h, d] of this.rode) {
      if (on.has(h)) continue;
      const b = this.world.getRigidBody(h);
      if (d >= HAUL && b) this.hauled += b.mass() / 1000;
      this.rode.delete(h);
    }
  }

  /** After the tractor has been put back on its wheels (reset): the trailer behind it, in line. */
  bringTrailer() {
    const t = this.body.translation(), r = this.body.rotation();
    this.trailer.setTranslation(t, true);
    this.trailer.setRotation(r, true);
    this.trailer.setLinvel({ x: 0, y: 0, z: 0 }, true);
    this.trailer.setAngvel({ x: 0, y: 0, z: 0 }, true);
  }

  resetContacts() {
    super.resetContacts();
    for (const c of this.contacts) { c.compPrev = null; c.compRate = 0; }
    this.jt = 0; this.jl = 0;
  }

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const u = this.trailer.translation(), q = this.trailer.rotation();
    const inv = this.tq.copy(this.root.quaternion).invert();
    this.trailerRoot.position.set(u.x - t.x, u.y - t.y, u.z - t.z).applyQuaternion(inv);
    this.trailerRoot.quaternion.set(q.x, q.y, q.z, q.w).premultiply(inv);
    for (const w of this.wheels) if (w.front) (w.obj.parent as THREE.Object3D).rotation.y = this.wheelAngle(w);
    this.rig.pose({ rampL: this.ramps[0], rampR: this.ramps[1], axleSpin: this.axleSpin });
  }

  updateVisual() {
    this.syncVisual();
    this.wheelVisuals();
    this.rig.syncWheels();
    this.root.updateMatrixWorld(true);
  }
}
