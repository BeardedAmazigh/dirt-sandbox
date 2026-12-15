import * as THREE from 'three';
import { tyreGround } from './tracks';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bucket } from './granular';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { ToolPush, PushShape, contactMass } from './machineContact';
import { actuate } from './loader';
import type { BackhoeRig, BackhoePose } from './backhoeModel';
import type { ExcavatorInput } from './excavator';
import { pressProp, surfaceVel, onDeck } from './propLoad';

/**
 * Backhoe loader, ~8.5 t: a loader bucket on the front, a backhoe on a swing post at the back, two
 * stabiliser legs beside it, four-wheel drive and front-wheel steering.
 *
 * The operator works one end at a time (C turns the seat round). Facing forward they drive and work
 * the loader, which digs and carries like the wheel loader. Facing back the machine is braked, the
 * keys work the backhoe like an excavator's arm (swing, boom, dipper, bucket), and the stabilisers
 * (T/G, either way round) are let down to take the machine's weight off its rear tyres so that it
 * stays put while it digs. Both buckets cut the ground the same way as the other machines', and
 * what they dig into, shove or meet resists through the rams.
 *
 * Tyres are ray contacts with stiff springs and soil-shear grip, as on the wheel loader; the front
 * axle oscillates, so the front tyres share their load, and the steered front wheels turn about the
 * point on the rear axle line (Ackermann).
 */
const DEG = Math.PI / 180;
const MASS = { chassis: 5200, cab: 1500, arm: 650, ldrBucket: 420, hoe: 1050 };
const TYRE = { k: 420000, c: 36000, rayUp: 0.2, rayExtra: 0.45 };
const DRIVE = {
  maxSpeed: 2.8, // m/s (≈ 10 km/h, working gear)
  ramp: 1.0, decel: 1.8,
  force: 62000, brake: 100000,
  stiffness: 150000, hold: 100000, wheelMass: 320, roll: 0.02,
};
const STEER = { max: 36 * DEG, speed: 30 * DEG, accel: 70 * DEG };
const ARM = { min: -3 * DEG, max: 62 * DEG, up: 16 * DEG, down: 24 * DEG, accel: 40 * DEG };
/** Loader bucket relative to the arm (+ rolled back) and to the ground. */
const TILT = { min: -95 * DEG, max: 42 * DEG, groundMin: -60 * DEG, speed: 45 * DEG, accel: 90 * DEG };
/** Backhoe joints: range, rate. */
const HOE = {
  swing: { min: -88 * DEG, max: 88 * DEG, speed: 32 * DEG, accel: 60 * DEG },
  boom: { min: -85 * DEG, max: 25 * DEG, speed: 26 * DEG, accel: 60 * DEG },
  dipper: { min: -35 * DEG, max: 115 * DEG, speed: 36 * DEG, accel: 80 * DEG },
  bucket: { min: -150 * DEG, max: 60 * DEG, speed: 55 * DEG, accel: 110 * DEG },
};
/**
 * Stabilisers: stroke (m) and rate (m/s); pad, ram and ground as a stiff, hard-damped spring; the pad's grip sideways.
 * Let down, each leg stops once its pad bears and the rear tyre beside it is `clear` off the ground.
 */
const X_AXIS = new THREE.Vector3(1, 0, 0), Y_AXIS = new THREE.Vector3(0, 1, 0), Z_AXIS = new THREE.Vector3(0, 0, 1);
const STAB = { max: 0.68, speed: 0.2, k: 1.0e6, c: 2.5e4, mu: 0.7, kLat: 4e5, cLat: 2.5e4, clear: 0.05 };
const GROUND = {
  compact: { mu: 0.8, K: 0.025 },
  loose: { mu: 0.6, K: 0.04 },
  rock: { mu: 0.75, K: 0.01 },
};
const SHEAR_SAT = 4;
const LATERAL = 0.9;
/** Digging: N per m³/s cut / shoved, the most the earth resists, ground bearing under a bucket pressed into it. */
const CUT_N = 7000, PUSH_N = 20000, DIG_N_MAX = 32000;
const BEAR_C = 60000, BEAR_MAX = 0.15;
const PUSH_LIMIT = 4.0;
/** Most force the loader / backhoe rams put on what the bucket meets (N). */
const LOADER_FORCE = 85000, HOE_FORCE = 80000;

interface Wheel {
  local: THREE.Vector3; front: boolean; left: boolean; r: number;
  angle: number; // steer angle (rad, + turns the wheel's front towards +X)
  w: number; hold: number; jl: number; jt: number;
  prev: THREE.Vector3 | null; spin: number; comp: number; compPrev: number | null; compRate: number; n: number;
  obj: THREE.Group; steer: THREE.Group | null; collider: RAPIER.Collider;
}

/** One bucket and what it meets: the ground (digging), loose things and other machines (through its rams). */
class Tool {
  readonly h: Bucket;
  readonly body: RAPIER.RigidBody;
  readonly collider: RAPIER.Collider;
  private push: ToolPush;
  private shape: PushShape;
  prevTip = new THREE.Vector3();
  private prevW = new THREE.Vector3();
  private prevPen = 0;
  cutResist = 1;
  cutting = false;
  /** Last step's digging numbers (debug/tests). */
  debug: Record<string, number> = {};

  constructor(private m: BackhoeLoader, readonly group: THREE.Group, readonly tipLocal: THREE.Vector3, grains: GranularSim,
              world: RAPIER.World, readonly force: number) {
    this.h = grains.attachBucket(group);
    this.body = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
    const hull = this.h.hullPoints();
    this.collider = world.createCollider(
      (hull ? RAPIER.ColliderDesc.convexHull(hull) : null) ?? RAPIER.ColliderDesc.cuboid(0.9, 0.4, 0.4), this.body);
    this.collider.setCollisionGroups(GROUPS.tool);
    this.shape = { key: 'bucket', shape: this.collider.shape, pos: new THREE.Vector3(), rot: new THREE.Quaternion() };
    this.push = new ToolPush(world, force, [m.body, this.body]);
    this.moveBody();
    this.reset();
  }

  tipWorld(out: THREE.Vector3) { return this.group.localToWorld(out.copy(this.tipLocal)); }
  reset() { this.m.root.worldToLocal(this.tipWorld(this.prevTip)); this.group.getWorldPosition(this.prevW); }

  moveBody() {
    const p = this.group.getWorldPosition(new THREE.Vector3()), q = this.group.getWorldQuaternion(new THREE.Quaternion());
    this.body.setNextKinematicTranslation(p);
    this.body.setNextKinematicRotation(q);
  }

  /** Loose things and other machines the bucket meets push back on the machine; true when the rams stall. */
  react(dt: number, world: RAPIER.World): boolean {
    let stall = false;
    const imp = new THREE.Vector3(), at = new THREE.Vector3();
    world.contactPairsWith(this.collider, (other) => {
      world.contactPair(this.collider, other, (mf, flipped) => {
        const n = mf.normal(), sgn = flipped ? -1 : 1;
        for (let i = 0; i < mf.numSolverContacts(); i++) {
          const j = mf.contactImpulse(i), p = mf.solverContactPoint(i);
          if (!p || j <= 0) continue;
          imp.x -= n.x * j * sgn; imp.y -= n.y * j * sgn; imp.z -= n.z * j * sgn;
          at.set(p.x, p.y, p.z);
        }
      });
    });
    if (imp.lengthSq() > 1e-6) stall = this.m.ramReaction(imp.divideScalar(Math.max(dt, 1e-4)), at, dt, this.force) || stall;
    this.group.getWorldPosition(this.shape.pos);
    this.group.getWorldQuaternion(this.shape.rot);
    const r = this.push.step([this.shape], dt);
    if (r.force.lengthSq() > 1e-6) stall = this.m.ramReaction(r.force, r.at, dt, this.force) || r.stall || stall;
    return stall;
  }

  /** The bucket in the ground (as the wheel loader's): returns true when the rams should stall. */
  dig(dt: number, terrain: Terrain): { stall: boolean; moved: number } {
    const m = this.m, body = m.body;
    const tip = this.tipWorld(new THREE.Vector3());
    const tipL = m.root.worldToLocal(tip.clone());
    const rq = m.root.getWorldQuaternion(new THREE.Quaternion());
    const ramVel = tipL.clone().sub(this.prevTip).divideScalar(Math.max(dt, 1e-4)).applyQuaternion(rq);
    this.prevTip.copy(tipL);
    const bw = this.group.getWorldPosition(new THREE.Vector3());
    this.prevW.copy(bw);
    // The bucket's own motion through the earth: the rams' plus the machine driving. Not the frame
    // rocking on its tyres and pads: earth resisting that would push it back the other way next step
    // and set the machine buzzing.
    const lv = body.linvel();
    const bucketVel = ramVel.clone().add(new THREE.Vector3(lv.x, lv.y, lv.z));
    this.cutting = false;

    const probe = this.h.excavate(false);
    const cutRate = probe.cut / Math.max(dt, 1e-4), pushRate = probe.pushed / Math.max(dt, 1e-4);
    let stall = false;
    if (pushRate > 3 * PUSH_LIMIT && ramVel.length() > 0.02 && ramVel.y < 0.1) {
      stall = true;
      // Pressed down into firm ground, the bucket bears on it and lifts that end of the machine.
      if (ramVel.y < -0.05) m.ramReaction(new THREE.Vector3(0, m.totalMass * 9.81 * 0.2, 0), tip, dt, Infinity);
    }
    const horiz = new THREE.Vector3(bucketVel.x, 0, bucketVel.z);
    const sp = horiz.length();
    if (sp > 0.02 && (cutRate > 0 || pushRate > 0)) {
      const f = Math.min(DIG_N_MAX, CUT_N * cutRate + PUSH_N * pushRate);
      body.applyImpulseAtPoint(horiz.divideScalar(sp).multiplyScalar(-f * dt), tip, true);
    }
    // The ground bears the bucket pressed down into it: that end of the machine rises instead (through the rams,
    // so only so far); once it has risen a few degrees the rams stall.
    if (bucketVel.y < -0.08 && (probe.cut + probe.pushed) > 0) {
      const f = Math.min(BEAR_MAX * m.totalMass * 9.81, (-bucketVel.y - 0.08) * BEAR_C);
      m.ramReaction(new THREE.Vector3(0, f, 0), tip, dt, Infinity);
      if (m.lifted() > 0.16 && ramVel.y < 0) stall = true;
    }
    const dug = this.h.excavate(true);
    const rate = (dug.cut + dug.pushed) / Math.max(dt, 1e-4);
    this.cutResist = rate > 0.02 ? Math.max(0.85, 1 / (1 + rate / 10)) : 1;
    this.cutting = rate > 0.02;

    // Rock under the edge: the bucket bears on it, and the rams stall going deeper.
    const rockY = terrain.inBounds(tip.x, tip.z, 1) ? terrain.rockAt(tip.x, tip.z) : -1e9;
    const pen = rockY - tip.y;
    if (pen > 0) {
      const e = 0.35;
      const n = new THREE.Vector3(terrain.rockAt(tip.x - e, tip.z) - terrain.rockAt(tip.x + e, tip.z), 2 * e,
        terrain.rockAt(tip.x, tip.z - e) - terrain.rockAt(tip.x, tip.z + e)).normalize();
      m.ramReaction(n.multiplyScalar(Math.min(pen * 1000000, this.force)), tip, dt, this.force);
      this.cutting = true;
      if (pen > 0.06 && pen > this.prevPen + 1e-4) stall = true;
    }
    this.prevPen = Math.max(pen, 0);
    this.debug = { cutRate, pushRate, pen, stall: stall ? 1 : 0, ramVy: ramVel.y };
    return { stall, moved: dug.native };
  }
}

export type Seat = 'loader' | 'backhoe';

export class BackhoeLoader {
  readonly name = 'BACKHOE LOADER';
  readonly model = 'BL-8';
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  readonly totalMass: number;
  readonly loader: Tool;
  readonly hoe: Tool;
  private wheels: Wheel[] = [];
  private rig: BackhoeRig;
  /** Which way the operator faces: the loader end (drive) or the backhoe. */
  seat: Seat = 'loader';

  steer = 0; steerVel = 0;
  arm = 12 * DEG; armVel = 0; // carrying: bucket off the ground
  /** Loader bucket angle relative to the machine (+ rolled back): held as the arm moves, so the load stays level. */
  bucketF = 0; bucketFVel = 0;
  get tilt() { return this.bucketF - this.arm; }
  // The backhoe starts folded up for travel.
  swing = 0; swingVel = 0;
  boom = 22 * DEG; boomVel = 0;
  dipper = -28 * DEG; dipperVel = 0;
  bucket = 15 * DEG; bucketVel = 0;
  stab = [0, 0]; stabVel = 0;
  /** Pad forces (N) and how far each pad is pressed in (m), last step. */
  padN = [0, 0];
  private padPrev: (number | null)[] = [null, null];
  private padAnchor: (THREE.Vector3 | null)[] = [null, null];
  private padRate = [0, 0];
  private cmd = 0;
  moved = 0;
  /** Steps the backhoe was held back from running into the machine (debug/tests). */
  hoeHeld = 0;
  private pose: BackhoePose = { steerL: 0, steerR: 0, arm: 0, tilt: 0, swing: 0, boom: 0, dipper: 0, bucket: 0, stabL: 0, stabR: 0 };

  readonly beltSpeeds = [0, 0];
  readonly shoePitch = 1;

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain,
              grains: GranularSim, rig: BackhoeRig, x: number, z: number, yaw = 0) {
    this.rig = rig;
    const y = terrain.heightAt(x, z) + rig.axleHeight + 0.15;
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.05).setAngularDamping(0.5).setCanSleep(false),
    );
    const vg = GROUPS.vehicle;
    // Chassis with engine and the backhoe's mount (ground clearance ~0.45 m), and the cab.
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.62, 0.48, 2.1).setTranslation(0, 0.4, 0.2)
      .setMass(MASS.chassis).setFriction(0.5).setCollisionGroups(vg), this.body);
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.85, 0.8, 1.0).setTranslation(0, 1.75, -0.2)
      .setMass(MASS.cab).setFriction(0.5).setCollisionGroups(vg), this.body);
    this.totalMass = MASS.chassis + MASS.cab + MASS.arm + MASS.ldrBucket + MASS.hoe;

    for (const w of rig.wheels) {
      const collider = world.createCollider(
        RAPIER.ColliderDesc.cylinder(w.width / 2, w.radius).setTranslation(w.centre.x, w.centre.y, w.centre.z)
          .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2))
          .setDensity(0).setFriction(0.8).setCollisionGroups(GROUPS.tyre), this.body);
      this.wheels.push({
        local: w.centre.clone(), front: w.front, left: w.left, r: w.radius, angle: 0,
        w: 0, hold: 0, jl: 0, jt: 0, prev: null, spin: 0, comp: 0, compPrev: null, compRate: 0, n: 0,
        obj: w.obj, steer: w.steer, collider,
      });
    }

    this.root.add(rig.model);
    this.root.traverse((o) => { const m = o as THREE.Mesh; if (m.isMesh && !(m.material as THREE.Material).transparent) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.loader = new Tool(this, rig.ldrBucket, rig.ldrTipLocal, grains, world, LOADER_FORCE);
    this.hoe = new Tool(this, rig.hoeBucket, rig.hoeTipLocal, grains, world, HOE_FORCE);
  }

  get travelLabel() { return this.seat === 'loader' ? 'WHEELS' : 'BRAKED'; }
  get loadLabel() { return this.seat === 'loader' ? 'LOADER' : 'BACKHOE'; }
  private get toolInUse() { return this.seat === 'loader' ? this.loader : this.hoe; }
  get load() { return this.toolInUse.h.load; }
  get bucketCapacity() { return this.toolInUse.h.volume || (this.seat === 'loader' ? 1 : 0.25); }
  get tools() { return [this.loader.h, this.hoe.h]; }
  get speed() { const v = this.body.linvel(); return Math.hypot(v.x, v.z); }
  /** Fastest it travels (m/s), in its top gear. */
  get topSpeed() { return DRIVE.maxSpeed; }
  get swingSpeed() { return Math.max(Math.abs(this.swingVel) * 2.5, Math.abs(this.steerVel)); }
  get cutting() { return this.loader.cutting || this.hoe.cutting; }

  /** Turn the seat round (C). */
  toggleSeat() { this.seat = this.seat === 'loader' ? 'backhoe' : 'loader'; }

  step(dt: number, input: ExcavatorInput) {
    const loaderSeat = this.seat === 'loader';
    const saved = { arm: this.arm, bucketF: this.bucketF, swing: this.swing, boom: this.boom, dipper: this.dipper, bucket: this.bucket };
    [this.steer, this.steerVel] = actuate(this.steer, this.steerVel, loaderSeat ? -input.steer * STEER.max : this.steer,
      STEER.speed, STEER.accel, dt, -STEER.max, STEER.max);
    // Loader: arm up/down (I/K), bucket roll back/dump (U/O); the bucket keeps its angle to the ground as the arm moves.
    const lr = this.loader.cutResist;
    const armIn = loaderSeat ? input.boom : 0, tiltIn = loaderSeat ? -input.bucket : 0;
    [this.arm, this.armVel] = actuate(this.arm, this.armVel, this.arm + armIn * 10, (armIn >= 0 ? ARM.up : ARM.down) * lr, ARM.accel, dt, ARM.min, ARM.max);
    [this.bucketF, this.bucketFVel] = actuate(this.bucketF, this.bucketFVel, this.bucketF + tiltIn * 10, TILT.speed * lr, TILT.accel, dt, TILT.groundMin, 1e9);
    const rel = this.bucketF - this.arm;
    if (rel < TILT.min) { this.bucketF = this.arm + TILT.min; this.bucketFVel = Math.max(this.bucketFVel, this.armVel); }
    if (rel > TILT.max) { this.bucketF = this.arm + TILT.max; this.bucketFVel = Math.min(this.bucketFVel, this.armVel); }
    // Backhoe: swing (Q/E), boom (I/K), dipper (J/L), bucket (U/O), from the back-facing seat.
    const hr = this.hoe.cutResist;
    const hoeIn = (v: number) => (loaderSeat ? 0 : v);
    [this.swing, this.swingVel] = actuate(this.swing, this.swingVel, this.swing + hoeIn(input.swing) * 10, HOE.swing.speed, HOE.swing.accel, dt, HOE.swing.min, HOE.swing.max);
    [this.boom, this.boomVel] = actuate(this.boom, this.boomVel, this.boom + hoeIn(input.boom) * 10, HOE.boom.speed * hr, HOE.boom.accel, dt, HOE.boom.min, HOE.boom.max);
    [this.dipper, this.dipperVel] = actuate(this.dipper, this.dipperVel, this.dipper + hoeIn(input.stick) * 10, HOE.dipper.speed * hr, HOE.dipper.accel, dt, HOE.dipper.min, HOE.dipper.max);
    [this.bucket, this.bucketVel] = actuate(this.bucket, this.bucketVel, this.bucket - hoeIn(input.bucket) * 10, HOE.bucket.speed * hr, HOE.bucket.accel, dt, HOE.bucket.min, HOE.bucket.max);
    // Stabilisers (T down / G up), either seat.
    this.stabControl(dt, input.aux1 ?? 0);

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    if (!this.keepHoeClear(saved)) { this.syncVisual(); this.root.updateMatrixWorld(true); }
    this.updateColliders();
    this.tyres(dt, loaderSeat ? input.throttle : 0, !loaderSeat);
    this.stabilisers(dt);
    this.weights(dt);
    const stallL = this.loader.react(dt, this.world), stallH = this.hoe.react(dt, this.world);
    const dl = this.loader.dig(dt, this.terrain), dh = this.hoe.dig(dt, this.terrain);
    this.moved += dl.moved + dh.moved;
    let undo = false;
    if (dl.stall || stallL) { this.arm = saved.arm; this.bucketF = saved.bucketF; this.armVel *= 0.3; this.bucketFVel *= 0.3; undo = true; }
    if (dh.stall || stallH) {
      this.boom = saved.boom; this.dipper = saved.dipper; this.bucket = saved.bucket; this.swing = saved.swing;
      this.boomVel *= 0.3; this.dipperVel *= 0.3; this.bucketVel *= 0.3; this.swingVel *= 0.3;
      undo = true;
    }
    if (undo) {
      this.syncVisual();
      this.root.updateMatrixWorld(true);
      this.loader.reset(); this.hoe.reset();
    }
    this.loader.moveBody(); this.hoe.moveBody();
  }

  /**
   * The backhoe must not swing or fold into the machine (its rear, wheels and stabilisers): a move
   * that takes the bucket or dipper end further into the space behind the cab is not made.
   */
  private keepHoeClear(saved: { swing: number; boom: number; dipper: number; bucket: number }): boolean {
    const inside = () => {
      let worst = 0;
      const p = new THREE.Vector3();
      // The stabiliser legs, as segments from the top of their housings to their pads (machine frame).
      const legs = this.rig.stabs.map((leg, i) => [
        this.root.worldToLocal(leg.getWorldPosition(new THREE.Vector3())),
        this.root.worldToLocal(leg.localToWorld(this.rig.padLocal[i].clone())),
      ]);
      const seg = new THREE.Line3(), c = new THREE.Vector3();
      for (const q of this.rig.hoeProbes) {
        p.copy(q); this.rig.hoeBucket.localToWorld(p); this.root.worldToLocal(p);
        // The machine, seen from the backhoe: up to its back face at z = -2 within the wheels' width, between the
        // underside of the frame and the cab roof (a bucket down in a trench may curl in under the back); and the
        // stabiliser legs.
        worst = Math.max(worst, Math.min(p.z + 2.0, 1.35 - Math.abs(p.x), 3.1 - p.y, p.y + 0.1));
        for (const [a, b] of legs) {
          seg.set(a, b).closestPointToPoint(p, true, c);
          worst = Math.max(worst, 0.42 - c.distanceTo(p));
        }
      }
      return worst;
    };
    const now = inside();
    if (now <= 0) return true;
    const cur = { swing: this.swing, boom: this.boom, dipper: this.dipper, bucket: this.bucket };
    Object.assign(this, { swing: saved.swing, boom: saved.boom, dipper: saved.dipper, bucket: saved.bucket });
    this.syncVisual(); this.root.updateMatrixWorld(true);
    const before = inside();
    if (now <= before + 1e-4) { Object.assign(this, cur); this.syncVisual(); this.root.updateMatrixWorld(true); return true; }
    this.swingVel = 0; this.boomVel = 0; this.dipperVel = 0; this.bucketVel = 0;
    this.hoeHeld++;
    return false;
  }

  /** Per-wheel steer angles for the bicycle angle `d` (+ = left): the inner wheel turns more. */
  private wheelAngles(d: number): [number, number] {
    if (Math.abs(d) < 1e-4) return [0, 0];
    const fl = this.wheels.find((w) => w.front && w.left)!, rl = this.wheels.find((w) => !w.front)!;
    const L = fl.local.z - rl.local.z, R = L / Math.tan(d), x = fl.local.x;
    return [Math.atan(L / (R - x)), Math.atan(L / (R + x))];
  }

  private updateColliders() {
    const [al, ar] = this.wheelAngles(this.steer);
    const tq = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
    for (const w of this.wheels) {
      w.angle = w.front ? (w.left ? al : ar) : 0;
      if (!w.front) continue;
      w.collider.setRotationWrtParent(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), w.angle).multiply(tq));
    }
  }

  /** Commanded speed of each tyre relative to the machine's: in a turn the outer ones run faster. */
  private turnRatios(): number[] {
    if (Math.abs(this.steer) < 0.01) return this.wheels.map(() => 1);
    const fl = this.wheels.find((w) => w.front)!, rl = this.wheels.find((w) => !w.front)!;
    const L = fl.local.z - rl.local.z, R = L / Math.tan(this.steer);
    const r = this.wheels.map((w) => Math.hypot(w.local.x - R, w.local.z - rl.local.z));
    const mean = r.reduce((s, x) => s + x, 0) / r.length;
    return r.map((x) => x / mean);
  }

  private tyres(dt: number, throttle: number, parked: boolean) {
    const target = THREE.MathUtils.clamp(throttle, -1, 1) * DRIVE.maxSpeed;
    const slowing = Math.abs(target) < Math.abs(this.cmd) || target * this.cmd < 0;
    const rate = (slowing ? DRIVE.decel : DRIVE.ramp) * dt;
    this.cmd += THREE.MathUtils.clamp(target - this.cmd, -rate, rate);
    if (parked) this.cmd = 0;
    const travelling = !parked && (Math.abs(throttle) > 0.02 || Math.abs(this.cmd) > 0.05);
    const t = this.body.translation(), r = this.body.rotation();
    const pos = new THREE.Vector3(t.x, t.y, t.z), rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot), down = up.clone().negate();
    const ratios = this.turnRatios();
    const yq = new THREE.Quaternion(), Y = new THREE.Vector3(0, 1, 0);

    const st = this.wheels.map((w, i) => {
      const q = rot.clone().multiply(yq.setFromAxisAngle(Y, w.angle));
      const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
      const right = new THREE.Vector3(-1, 0, 0).applyQuaternion(q);
      const centre = w.local.clone().applyQuaternion(rot).add(pos);
      const origin = centre.clone().addScaledVector(up, TYRE.rayUp);
      const len = TYRE.rayUp + w.r + TYRE.rayExtra;
      const hit = this.world.castRay(new RAPIER.Ray(origin, down), len, true, undefined, GROUPS.groundQuery, undefined, this.body);
      const dist = hit ? hit.timeOfImpact : len;
      const point = origin.clone().addScaledVector(down, dist);
      // The tyre's speed over the ground: the body's own velocity there (the ray's hit point jitters over the ground's facets).
      const bv = this.body.velocityAtPoint(point), pv = new THREE.Vector3(bv.x, bv.y, bv.z);
      w.prev = point.clone();
      // Speed over what it stands on (a moving deck carries it).
      if (hit) pv.sub(surfaceVel(hit.collider, point, new THREE.Vector3()));
      w.comp = TYRE.rayUp + w.r - dist;
      const rawRate = hit && w.compPrev !== null ? (w.comp - w.compPrev) / dt : 0;
      w.compRate += (rawRate - w.compRate) * 0.35;
      w.compPrev = hit ? w.comp : null;
      const normal = hit && w.comp > 0 ? Math.max(0, TYRE.k * w.comp + TYRE.c * w.compRate) : 0;
      return { w, i, fwd, right, point, normal, prop: hit?.collider, vf: pv.dot(fwd), vl: pv.dot(right), soil: this.groundAt(point), fl: 0, ft: 0, capL: 0, capT: 0 };
    });
    // Oscillating front axle: the front tyres share their load.
    const front = st.filter((s) => s.w.front);
    if (front.length === 2 && front[0].normal > 0 && front[1].normal > 0) {
      const m = (front[0].normal + front[1].normal) / 2;
      front[0].normal = m; front[1].normal = m;
    }
    for (const s of st) s.w.n = s.normal;
    // The tyres' slip damping acts at the ground, well below the centre of mass: kept under what the
    // body can take there in one step (all the tyres in contact pushing together), or it rocks the
    // machine one way then the other every step.
    const touching = st.filter((s) => s.normal > 0).length + this.padN.filter((n) => n > 0).length;
    for (const s of st) {
      if (s.normal <= 0) continue;
      s.capL = (0.6 * contactMass(this.body, s.point, s.fwd)) / (dt * touching);
      s.capT = (0.6 * contactMass(this.body, s.point, s.right)) / (dt * touching);
    }

    const SUB = 8, h = dt / SUB;
    const fMax = (travelling ? DRIVE.force : DRIVE.brake) / 4;
    for (let sub = 0; sub < SUB; sub++) {
      for (const s of st) {
        const w = s.w;
        let fl = 0, ft = 0;
        if (s.normal > 0) {
          const fmax = s.normal * s.soil.mu, K = s.soil.K;
          const slipL = w.w - s.vf, slipT = -s.vl;
          w.jl += slipL * h; w.jt += slipT * h;
          let m = Math.hypot(w.jl, w.jt) / K;
          if (m > SHEAR_SAT) { const k = SHEAR_SAT / m; w.jl *= k; w.jt *= k; m = SHEAR_SAT; }
          if (m > 1e-9) {
            const mag = fmax * (1 - Math.exp(-m));
            fl = (mag * (w.jl / K)) / m;
            ft = (LATERAL * mag * (w.jt / K)) / m;
            if (m < SHEAR_SAT) {
              const cd = (0.1 * fmax) / K;
              fl += Math.min(cd, s.capL) * slipL; ft += Math.min(LATERAL * cd, s.capT) * slipT;
              const lim = Math.hypot(fl, ft / LATERAL) / fmax;
              if (lim > 1) { fl /= lim; ft /= lim; }
            }
          }
        } else { w.jl = 0; w.jt = 0; }
        s.fl += fl / SUB; s.ft += ft / SUB;
        const e = this.cmd * ratios[s.i] - w.w;
        w.hold = THREE.MathUtils.clamp(w.hold + e * h, -fMax / DRIVE.hold, fMax / DRIVE.hold);
        const motor = THREE.MathUtils.clamp(DRIVE.stiffness * e + DRIVE.hold * w.hold, -fMax, fMax);
        const roll = DRIVE.roll * s.normal * Math.tanh(w.w / 0.05);
        w.w += ((motor - roll - fl) / DRIVE.wheelMass) * h;
      }
    }
    for (const s of st) {
      const w = s.w;
      w.spin += (w.w * dt) / w.r;
      if (s.normal <= 0) continue;
      const f = up.clone().multiplyScalar(s.normal).addScaledVector(s.fwd, s.fl).addScaledVector(s.right, s.ft);
      pressProp(s.prop, f, s.point);
      this.body.applyImpulseAtPoint(f.multiplyScalar(dt), s.point, true);
      if ((Math.abs(s.vf) > 0.05 || Math.abs(w.w) > 0.05) && !onDeck(s.prop)) {
        this.terrain.trample(s.point.x, s.point.z);
        tyreGround(this.terrain, `${this.body.handle}:${s.i ?? 0}`, s.point, s.fwd, w.r * 0.6, w.r, s.normal, dt);
      }
    }
  }

  private groundAt(p: THREE.Vector3) {
    const tr = this.terrain;
    if (!tr.inBounds(p.x, p.z, 1)) return GROUND.compact;
    const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
    const loose = tr.loose[i] ?? 0, soil = tr.soil[i] ?? 0;
    if (loose + soil < 0.03) return GROUND.rock;
    if (loose > 0.12) return GROUND.loose;
    return GROUND.compact;
  }

  /** T: each leg slides down until its pad bears and the rear tyre on its side is just off the ground. G: both come up. */
  private stabControl(dt: number, cmd: number) {
    this.stabVel = 0;
    for (let i = 0; i < 2; i++) {
      if (cmd < 0) { this.stab[i] = Math.max(0, this.stab[i] + cmd * STAB.speed * dt); this.stabVel = cmd * STAB.speed; continue; }
      if (cmd <= 0) continue;
      const tyre = this.wheels.find((w) => !w.front && w.left === (i === 0))!;
      const bearing = this.padN[i] > 500;
      const go = !bearing || tyre.n > 0 || -tyre.comp < STAB.clear * cmd;
      if (!go) continue;
      // Slowly once the pad bears: it is lifting the machine.
      this.stab[i] = Math.min(STAB.max, this.stab[i] + cmd * STAB.speed * (bearing ? 0.35 : 1) * dt);
      this.stabVel = cmd * STAB.speed;
    }
  }

  /** Each stabiliser pad that reaches the ground presses on it: a stiff spring, and it holds its spot sideways. */
  private stabilisers(dt: number) {
    // Everything holding the machine up acts together: each pad's damping and lateral grip are kept
    // under what the body can take at that pad in one step (see contactMass), or it buzzes.
    const supports = Math.max(1, this.wheels.filter((w) => w.n > 0).length + this.padN.filter((n) => n > 0).length);
    for (let i = 0; i < 2; i++) {
      const pad = this.rig.stabs[i].localToWorld(this.rig.padLocal[i].clone());
      const g = this.terrain.inBounds(pad.x, pad.z, 0) ? this.terrain.heightAt(pad.x, pad.z) : -1e9;
      const pen = g - pad.y;
      if (pen <= 0 || this.stab[i] < 0.1) {
        this.padN[i] = 0; this.padPrev[i] = null; this.padRate[i] = 0; this.padAnchor[i] = null;
        continue;
      }
      const foot = new THREE.Vector3(pad.x, g, pad.z);
      const bv = this.body.velocityAtPoint(foot), vel = new THREE.Vector3(bv.x, bv.y, bv.z);
      // How fast the pad is pressing in: the frame's own velocity there (no lag from differencing).
      this.padRate[i] = -vel.y;
      this.padPrev[i] = pen;
      const cap = (d: THREE.Vector3) => contactMass(this.body, foot, d) / (dt * supports);
      const c = Math.min(STAB.c, 0.6 * cap(Y_AXIS));
      const n = Math.max(0, STAB.k * pen + c * this.padRate[i]);
      this.padN[i] = n;
      if (!this.padAnchor[i]) this.padAnchor[i] = foot.clone();
      const mLat = Math.min(cap(X_AXIS), cap(Z_AXIS));
      const cLat = Math.min(STAB.cLat, 0.6 * mLat), kLat = Math.min(STAB.kLat, (0.3 * mLat) / dt);
      const lat = foot.clone().sub(this.padAnchor[i]!).multiplyScalar(-kLat).addScaledVector(vel, -cLat);
      lat.y = 0;
      if (lat.length() > STAB.mu * n) { lat.setLength(STAB.mu * n); this.padAnchor[i]!.copy(foot); }
      this.body.applyImpulseAtPoint({ x: lat.x * dt, y: n * dt, z: lat.z * dt }, foot, true);
    }
  }

  /** The loader arm, the backhoe and what is in the buckets weigh on the machine where they are. */
  private weights(dt: number) {
    const g = 9.81;
    const at = (o: THREE.Object3D, x = 0, y = 0, z = 0) => o.localToWorld(new THREE.Vector3(x, y, z));
    const parts: [number, THREE.Vector3][] = [
      [MASS.arm, at(this.rig.arm, 0, -0.7, 1.2)],
      [MASS.ldrBucket + Math.min(this.loader.h.load, 1.3) * 1700, at(this.rig.ldrBucket)],
      [MASS.hoe * 0.6, at(this.rig.boom, 0, 1.0, -0.5)],
      [MASS.hoe * 0.4 + Math.min(this.hoe.h.load, 0.4) * 1700, at(this.rig.hoeBucket)],
    ];
    for (const [m, p] of parts) {
      // A bucket resting on the ground is carried by it.
      const ground = this.terrain.inBounds(p.x, p.z, 0) ? this.terrain.heightAt(p.x, p.z) : -1e9;
      const k = THREE.MathUtils.clamp((p.y - ground - 0.15) / 0.5, 0, 1);
      this.body.applyImpulseAtPoint({ x: 0, y: -m * g * dt * k, z: 0 }, p, true);
    }
  }

  /** Something a bucket meets pushes the machine back, through the rams (capped: relief valves). True when they stall. */
  ramReaction(force: THREE.Vector3, at: THREE.Vector3, dt: number, cap: number): boolean {
    const f = force.length();
    let stall = false;
    if (f > cap) { force.multiplyScalar(cap / f); stall = true; }
    this.body.applyImpulseAtPoint(force.multiplyScalar(dt * this.liftable()), at, true);
    return stall;
  }

  /** How far the machine is tilted off the ground under it (rad). */
  lifted() {
    const r = this.body.rotation(), t = this.body.translation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    const T = this.terrain, e = 2.5;
    const n = new THREE.Vector3(T.heightAt(t.x - e, t.z) - T.heightAt(t.x + e, t.z), 2 * e, T.heightAt(t.x, t.z - e) - T.heightAt(t.x, t.z + e)).normalize();
    return Math.acos(THREE.MathUtils.clamp(up.dot(n), -1, 1));
  }

  /** How much more the rams may lever the machine (1 level with the ground under it … 0 at 18° off it). */
  private liftable() { return THREE.MathUtils.clamp(1 - this.lifted() / 0.31, 0, 1); }

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const p = this.pose;
    [p.steerL, p.steerR] = this.wheelAngles(this.steer);
    p.arm = this.arm; p.tilt = this.tilt;
    p.swing = this.swing; p.boom = this.boom; p.dipper = this.dipper; p.bucket = this.bucket;
    p.stabL = this.stab[0]; p.stabR = this.stab[1];
    this.rig.pose(p);
  }

  updateVisual() {
    this.syncVisual();
    for (const w of this.wheels) {
      w.obj.rotation.x = w.spin;
      const drop = THREE.MathUtils.clamp(w.comp > 0 ? 0 : w.comp, -0.12, 0);
      (w.steer ?? w.obj).position.y = w.local.y + drop;
    }
    this.root.updateMatrixWorld(true);
  }

  resetContacts() {
    for (const w of this.wheels) { w.prev = null; w.compPrev = null; w.compRate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0; }
    this.padPrev = [null, null];
    this.cmd = 0;
  }
}
