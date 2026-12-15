import * as THREE from 'three';
import { tyreGround } from './tracks';
import { pressProp, surfaceVel, onDeck } from './propLoad';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bucket } from './granular';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { ToolPush, PushShape, contactMass } from './machineContact';
import type { LoaderRig } from './loaderModel';
import type { ExcavatorInput } from './excavator';

/**
 * Articulated wheel loader, ~19 t with a 3 m wide bucket.
 *
 * The rigid body is the rear frame. The front frame turns about the centre hinge (steering
 * cylinders, rate-limited) and carries the front axle and the loader linkage; its collider and
 * wheel contacts follow it. Each tyre is a ray contact with a stiff spring (no suspension on a
 * loader: the tyres are the springs) and the rear axle oscillates, so the two rear tyres share
 * their load equally. Drive is hydrostatic to all four wheels: each wheel's surface speed is
 * held to the commanded speed (scaled for its path in a turn) up to its share of the tractive
 * force, and the tyre grips the ground through soil shear like the excavator's tracks, so the
 * machine pushes hard, spins its tyres when the bucket is stuck in firm ground, and holds on a
 * slope with the brakes on.
 *
 * Driving the bucket into the ground or a pile cuts earth into it (the same digging as the
 * excavator: the bucket's steel takes exactly the earth it overlaps). The earth resists the
 * machine in proportion to how much it cuts and shoves; rock stops it.
 */
const DEG = Math.PI / 180;
const MASS = { rear: 9500, cab: 1000, front: 5500, arm: 1800, bucket: 1400 };
const TYRE = { k: 800000, c: 70000, rayUp: 0.2, rayExtra: 0.45 };
const DRIVE = {
  maxSpeed: 3.1, // m/s (≈ 11 km/h: a loader's working gear)
  ramp: 0.7, // m/s² commanded speed ramp: 19 t picks up speed slowly
  decel: 1.3, // m/s² the hydrostat slows it when the pedal comes up
  force: 125000, // N, total tractive force (all four wheels)
  brake: 240000, // N, total brake force
  stiffness: 300000, hold: 200000, wheelMass: 700, roll: 0.02,
};
const STEER = { max: 37 * DEG, speed: 20 * DEG, accel: 45 * DEG };
const ARM = { min: -3 * DEG, max: 66 * DEG, up: 11 * DEG, down: 17 * DEG, accel: 28 * DEG };
/**
 * Bucket angle relative to the arm (rolled back +, dumped −), and relative to the frame. With the
 * arm up, the bucket dumps to ~50° below horizontal; at the ground it rolls back ~45°.
 */
const TILT = { min: -118 * DEG, max: 48 * DEG, frameMin: -55 * DEG, speed: 34 * DEG, accel: 70 * DEG };
/** Ground under a tyre: friction coefficient, shear deformation modulus K (m). */
const GROUND = {
  compact: { mu: 0.8, K: 0.025 },
  loose: { mu: 0.6, K: 0.04 },
  rock: { mu: 0.75, K: 0.01 },
};
const SHEAR_SAT = 4;
const LATERAL = 0.9;
/** Earth cut into the bucket / shoved by it, and what that costs the machine (N per m³/s). */
const CUT_N = 20000, PUSH_N = 60000, DIG_N_MAX = 115000;
/** Ground bearing under the bucket: resistance to it being pressed down (N per m/s), and its cap (× machine weight). */
const BEAR_C = 500000, BEAR_MAX = 0.9;
/** Firm earth shoved per second past which the lift and tilt rams stall. */
const PUSH_LIMIT = 4.5;
/** Most force the lift/tilt rams can put on rock or the ground (N). */
const ARM_FORCE = 140000;

/** Rate- and acceleration-limited actuator moving towards a target position: [position, velocity]. */
export function actuate(x: number, v: number, target: number, speed: number, accel: number, dt: number, min: number, max: number): [number, number] {
  const want = THREE.MathUtils.clamp((target - x) * 6, -speed, speed);
  v += THREE.MathUtils.clamp(want - v, -accel * dt, accel * dt);
  x += v * dt;
  if (x < min) { x = min; v = 0; }
  if (x > max) { x = max; v = 0; }
  return [x, v];
}

interface Wheel {
  local: THREE.Vector3; // centre, machine frame, at rest
  front: boolean; left: boolean; r: number; width: number;
  w: number; // tyre surface speed (m/s)
  hold: number; // drive's integrated speed error
  jl: number; jt: number; // soil shear displacement along / across the tyre
  prev: THREE.Vector3 | null;
  spin: number; // visual rotation (rad)
  comp: number; // last compression (m)
  compPrev: number | null; // compression the step before (for the damper)
  compRate: number;
  n: number; // last normal force (N)
  obj: THREE.Group;
  collider: RAPIER.Collider;
}

export class WheelLoader {
  readonly name = 'WHEEL LOADER';
  readonly model = 'WL-19';
  readonly travelLabel = 'WHEELS';
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  readonly bucketH: Bucket;
  readonly totalMass: number;
  private frontCollider: RAPIER.Collider;
  private bucketBody: RAPIER.RigidBody;
  private bucketCollider: RAPIER.Collider;
  private wheels: Wheel[] = [];
  private rig: LoaderRig;
  private tipLocal: THREE.Vector3;
  private openingLocal = new THREE.Vector3();

  steer = 0; steerVel = 0;
  arm = 5 * DEG; armVel = 0; // carry position: bucket just off the ground
  /** Bucket angle relative to the front frame (rad): held as the arm lifts, so the load stays level. */
  tilt = 5 * DEG; tiltVel = 0;
  private cmd = 0; // commanded travel speed (m/s)
  private cutResist = 1;
  cutting = false;
  moved = 0;
  private prevTip = new THREE.Vector3();
  private prevBucketW = new THREE.Vector3();
  private prevPen = 0;
  /** Last step's digging numbers (debug/tests). */
  debug: Record<string, number> = {};
  private v3 = new THREE.Vector3(); private q = new THREE.Quaternion();

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain,
              grains: GranularSim, rig: LoaderRig, x: number, z: number, yaw = 0) {
    this.rig = rig;
    this.tipLocal = rig.tipLocal.clone();
    const y = terrain.heightAt(x, z) + rig.wheels[0].radius + 0.15;
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.05).setAngularDamping(0.5).setCanSleep(false),
    );
    const vg = GROUPS.vehicle;
    // Rear frame: engine, transmission and counterweight sit behind the rear axle.
    world.createCollider(RAPIER.ColliderDesc.cuboid(1.15, 0.55, 1.55).setTranslation(0, 0.35, -2.2)
      .setMass(MASS.rear).setFriction(0.5).setCollisionGroups(vg), this.body);
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.85, 0.8, 0.95).setTranslation(0, 1.85, -0.55)
      .setMass(MASS.cab).setFriction(0.5).setCollisionGroups(vg), this.body);
    this.frontCollider = world.createCollider(RAPIER.ColliderDesc.cuboid(0.75, 0.5, 0.9).setTranslation(0, 0.4, 0.95)
      .setMass(MASS.front).setFriction(0.5).setCollisionGroups(vg), this.body);
    this.totalMass = MASS.rear + MASS.cab + MASS.front + MASS.arm + MASS.bucket;

    for (const w of rig.wheels) {
      // A tyre-shaped collider for boulders, logs and other machines (the ground is the ray's job).
      const collider = world.createCollider(
        RAPIER.ColliderDesc.cylinder(w.width / 2, w.radius).setTranslation(w.centre.x, w.centre.y, w.centre.z)
          .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2))
          .setDensity(0).setFriction(0.8).setCollisionGroups(GROUPS.tyre), this.body);
      this.wheels.push({
        local: w.centre.clone(), front: w.front, left: w.left, r: w.radius, width: w.width,
        w: 0, hold: 0, jl: 0, jt: 0, prev: null, spin: 0, comp: 0, compPrev: null, compRate: 0, n: 0, obj: w.obj, collider,
      });
    }

    this.bucketBody = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.bucketH = grains.attachBucket(rig.bucket);
    this.bucketH.openingLocal(this.openingLocal);
    const hull = this.bucketH.hullPoints();
    this.bucketCollider = world.createCollider(
      (hull ? RAPIER.ColliderDesc.convexHull(hull) : null) ?? RAPIER.ColliderDesc.cuboid(1.5, 0.5, 0.6),
      this.bucketBody);
    this.bucketCollider.setCollisionGroups(GROUPS.tool);
    this.moveBucketBody();
    this.root.worldToLocal(this.tipWorld(this.prevTip));
    rig.bucket.getWorldPosition(this.prevBucketW);
  }

  get load() { return this.bucketH.load; }
  /** Every tool the grains and trees see. */
  get tools() { return [this.bucketH]; }
  get bucketCapacity() { return this.bucketH.volume || 3; }
  get speed() { const v = this.body.linvel(); return Math.hypot(v.x, v.z); }
  /** Fastest it travels (m/s), in its top gear. */
  get topSpeed() { return DRIVE.maxSpeed; }
  /** For the shared audio: no track clank. */
  readonly beltSpeeds = [0, 0];
  readonly shoePitch = 1;
  /** Trees: how fast the front frame is swinging about the hinge. */
  get swingSpeed() { return this.steerVel * 2; }

  step(dt: number, input: ExcavatorInput) {
    const saved = [this.arm, this.tilt];
    // Steering: the front frame turns about the hinge (steer + = right = front towards -X).
    [this.steer, this.steerVel] = actuate(this.steer, this.steerVel, -input.steer * STEER.max, STEER.speed, STEER.accel, dt, -STEER.max, STEER.max);
    // Lift arm, and the bucket held at its angle to the frame while the arm moves.
    const armSpeed = (input.boom >= 0 ? ARM.up : ARM.down) * this.cutResist;
    [this.arm, this.armVel] = actuate(this.arm, this.armVel, this.arm + input.boom * 10, armSpeed, ARM.accel, dt, ARM.min, ARM.max);
    [this.tilt, this.tiltVel] = actuate(this.tilt, this.tiltVel, this.tilt - input.bucket * 10, TILT.speed * this.cutResist, TILT.accel, dt, -1e9, 1e9);
    this.clampTilt();

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.updateColliders();
    this.tyres(dt, input);
    this.armForces(dt);
    const propStall = this.propReaction(dt) || this.machineReaction(dt);
    if (this.dig(dt) || propStall) {
      [this.arm, this.tilt] = saved;
      this.armVel *= 0.3; this.tiltVel *= 0.3;
      this.syncVisual();
      this.root.updateMatrixWorld(true);
      this.root.worldToLocal(this.tipWorld(this.prevTip));
    }
    this.moveBucketBody();
  }

  private clampTilt() {
    if (this.tilt < TILT.frameMin) { this.tilt = TILT.frameMin; this.tiltVel = Math.max(0, this.tiltVel); }
    const rel = this.tilt - this.arm;
    if (rel < TILT.min) { this.tilt = this.arm + TILT.min; this.tiltVel = Math.max(this.tiltVel, this.armVel); }
    if (rel > TILT.max) { this.tilt = this.arm + TILT.max; this.tiltVel = Math.min(this.tiltVel, this.armVel); }
  }

  private updateColliders() {
    const q = this.q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), this.steer);
    const p = this.v3.set(0, 0.4, 0.95).applyQuaternion(q);
    this.frontCollider.setTranslationWrtParent(p);
    this.frontCollider.setRotationWrtParent(q);
    const tq = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
    for (const w of this.wheels) {
      if (!w.front) continue;
      const c = w.local.clone().applyQuaternion(q);
      w.collider.setTranslationWrtParent(c);
      w.collider.setRotationWrtParent(q.clone().multiply(tq));
    }
  }

  private moveBucketBody() {
    this.rig.bucket.getWorldPosition(this.v3);
    this.rig.bucket.getWorldQuaternion(this.q);
    this.bucketBody.setNextKinematicTranslation(this.v3);
    this.bucketBody.setNextKinematicRotation(this.q);
  }

  /** Wheel centre (machine frame) with the front frame turned. */
  private wheelLocal(w: Wheel, out: THREE.Vector3) {
    out.copy(w.local);
    if (w.front) out.applyAxisAngle(new THREE.Vector3(0, 1, 0), this.steer);
    return out;
  }

  /** Commanded speed of each tyre relative to the machine's: in a turn the outer ones run faster. */
  private turnRatios(): number[] {
    const g = this.steer;
    if (Math.abs(g) < 0.01) return [1, 1, 1, 1];
    // Instant centre: where the rear axle line meets the front axle line.
    const a = this.wheels.find((w) => w.front)!.local.z, b = -this.wheels.find((w) => !w.front)!.local.z;
    const t = (a * Math.cos(g) + b) / Math.sin(g);
    const icr = new THREE.Vector2(a * Math.sin(g) + t * Math.cos(g), -b);
    const p = new THREE.Vector3();
    const r = this.wheels.map((w) => { this.wheelLocal(w, p); return Math.hypot(p.x - icr.x, p.z - icr.y); });
    const mean = r.reduce((s, x) => s + x, 0) / r.length;
    return r.map((x) => x / mean);
  }

  private tyres(dt: number, input: ExcavatorInput) {
    const target = THREE.MathUtils.clamp(input.throttle, -1, 1) * DRIVE.maxSpeed;
    const slowing = Math.abs(target) < Math.abs(this.cmd) || target * this.cmd < 0;
    const rate = (slowing ? DRIVE.decel : DRIVE.ramp) * dt;
    this.cmd += THREE.MathUtils.clamp(target - this.cmd, -rate, rate);
    const travelling = Math.abs(input.throttle) > 0.02 || Math.abs(this.cmd) > 0.05;
    const t = this.body.translation(), r = this.body.rotation();
    const pos = new THREE.Vector3(t.x, t.y, t.z), rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot), down = up.clone().negate();
    const steerQ = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), this.steer);
    const ratios = this.turnRatios();
    const lp = new THREE.Vector3();

    const st = this.wheels.map((w, i) => {
      const q = w.front ? rot.clone().multiply(steerQ) : rot;
      const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
      const right = new THREE.Vector3(-1, 0, 0).applyQuaternion(q);
      const centre = this.wheelLocal(w, lp).applyQuaternion(rot).add(pos);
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
      // The tyre's damping acts on how fast it is being squashed (not on the ground point's
      // motion, which barely moves vertically).
      // Smoothed a little: the ground mesh is faceted, and its kinks are not real jolts.
      const rawRate = hit && w.compPrev !== null ? (w.comp - w.compPrev) / dt : 0;
      w.compRate += (rawRate - w.compRate) * 0.35;
      const compRate = w.compRate;
      w.compPrev = hit ? w.comp : null;
      const normal = hit && w.comp > 0 ? Math.max(0, TYRE.k * w.comp + TYRE.c * compRate) : 0;
      return { w, i, fwd, right, point, normal, prop: hit?.collider, vf: pv.dot(fwd), vl: pv.dot(right), soil: this.groundAt(point), fl: 0, ft: 0, capL: 0, capT: 0 };
    });
    // Oscillating rear axle: the rear tyres share their load.
    const rear = st.filter((s) => !s.w.front);
    if (rear.length === 2 && rear[0].normal > 0 && rear[1].normal > 0) {
      const m = (rear[0].normal + rear[1].normal) / 2;
      rear[0].normal = m; rear[1].normal = m;
    }
    for (const s of st) s.w.n = s.normal;
    // The tyres' slip damping acts at the ground, well below the centre of mass: kept under what the
    // body can take there in one step (all the tyres in contact pushing together), or it rocks the
    // machine one way then the other every step.
    const touching = st.filter((s) => s.normal > 0).length;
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
        // Hydrostatic drive holds this tyre's speed up to its share of the force; brakes when idle.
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
        tyreGround(this.terrain, `${this.body.handle}:${s.i ?? 0}`, s.point, s.fwd, w.width, w.r, s.normal, dt);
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

  /**
   * Arm, bucket and load weigh on the front frame where they are. Like the excavator's, their
   * tipping moment (here about the front axle) is held below the machine's own, so no load
   * tips it onto its nose; only the bucket pushing on something can lift the rear.
   */
  private armForces(dt: number) {
    const g = 9.81;
    const armMid = this.rig.arm.localToWorld(new THREE.Vector3(0, -0.8, 1.4));
    const bucketAt = this.rig.bucket.getWorldPosition(new THREE.Vector3());
    let bucketMass = MASS.bucket + Math.min(this.load, 3.2) * 1700;
    const ground = this.terrain.heightAt(bucketAt.x, bucketAt.z);
    bucketMass *= THREE.MathUtils.clamp((bucketAt.y - ground - 0.2) / 0.6, 0, 1);
    const r = this.body.rotation();
    const rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot); fwd.y = 0; fwd.normalize();
    const axle = this.wheelLocal(this.wheels.find((w) => w.front)!, new THREE.Vector3()).applyQuaternion(rot).add(this.body.translation() as THREE.Vector3);
    const ahead = (p: THREE.Vector3) => Math.max(0, (p.x - axle.x) * fwd.x + (p.z - axle.z) * fwd.z);
    const com = this.body.worldCom();
    const behind = Math.max(0.3, -((com.x - axle.x) * fwd.x + (com.z - axle.z) * fwd.z));
    const moment = MASS.arm * ahead(armMid) + bucketMass * ahead(bucketAt);
    const limit = 0.7 * (MASS.rear + MASS.cab + MASS.front) * behind;
    const k = moment > limit ? limit / moment : 1;
    this.body.applyImpulseAtPoint({ x: 0, y: -MASS.arm * g * dt * k, z: 0 }, armMid, true);
    this.body.applyImpulseAtPoint({ x: 0, y: -bucketMass * g * dt * k, z: 0 }, bucketAt, true);
  }

  /** Boulders and logs the bucket pushes push back, through the rams (capped: relief valves). */
  private propReaction(dt: number): boolean {
    const imp = new THREE.Vector3(), at = new THREE.Vector3();
    this.world.contactPairsWith(this.bucketCollider, (other) => {
      this.world.contactPair(this.bucketCollider, other, (m, flipped) => {
        const n = m.normal(), sgn = flipped ? -1 : 1;
        for (let i = 0; i < m.numSolverContacts(); i++) {
          const j = m.contactImpulse(i), p = m.solverContactPoint(i);
          if (!p || j <= 0) continue;
          imp.x -= n.x * j * sgn; imp.y -= n.y * j * sgn; imp.z -= n.z * j * sgn;
          at.set(p.x, p.y, p.z);
        }
      });
    });
    if (imp.lengthSq() < 1e-6) return false;
    return this.armReaction(imp.divideScalar(Math.max(dt, 1e-4)), at, dt);
  }

  /** The bucket meeting another machine pushes it, up to what the rams give (machineContact.ts). */
  private machineReaction(dt: number): boolean {
    if (!this.pushShape) {
      this.pushShape = { key: 'bucket', shape: this.bucketCollider.shape, pos: new THREE.Vector3(), rot: new THREE.Quaternion() };
      this.push = new ToolPush(this.world, ARM_FORCE, [this.body, this.bucketBody]);
    }
    this.rig.bucket.getWorldPosition(this.pushShape.pos);
    this.rig.bucket.getWorldQuaternion(this.pushShape.rot);
    const r = this.push!.step([this.pushShape], dt);
    if (r.force.lengthSq() < 1e-6) return false;
    return this.armReaction(r.force, r.at, dt) || r.stall;
  }
  private pushShape: PushShape | null = null;
  private push: ToolPush | null = null;

  private armReaction(force: THREE.Vector3, at: THREE.Vector3, dt: number): boolean {
    const f = force.length();
    let stall = false;
    if (f > ARM_FORCE) { force.multiplyScalar(ARM_FORCE / f); stall = true; }
    this.body.applyImpulseAtPoint(force.multiplyScalar(dt * this.liftable()), at, true);
    return stall;
  }

  /** How much more the rams may lever the machine (1 level with the ground under it … 0 at 18° off it). */
  private liftable() {
    const r = this.body.rotation(), t = this.body.translation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    const T = this.terrain, e = 2.5;
    const n = new THREE.Vector3(T.heightAt(t.x - e, t.z) - T.heightAt(t.x + e, t.z), 2 * e, T.heightAt(t.x, t.z - e) - T.heightAt(t.x, t.z + e)).normalize();
    return THREE.MathUtils.clamp(1 - Math.acos(THREE.MathUtils.clamp(up.dot(n), -1, 1)) / 0.31, 0, 1);
  }

  private tipWorld(out: THREE.Vector3) { return this.rig.bucket.localToWorld(out.copy(this.tipLocal)); }

  /**
   * The bucket in the ground. Its steel takes the earth it overlaps (into the bucket or heaped
   * aside); that work resists the machine's travel and slows the rams. Shoving firm earth with
   * the back or underside stalls the rams and bears on the ground instead, lifting the front.
   * Rock stops the bucket. Returns true when the arm should stall.
   */
  private dig(dt: number): boolean {
    const tip = this.tipWorld(new THREE.Vector3());
    const tipL = this.root.worldToLocal(tip.clone());
    // Arm-driven motion of the edge (machine frame), for what the rams are doing.
    const rq = this.root.getWorldQuaternion(new THREE.Quaternion());
    const armVel = tipL.clone().sub(this.prevTip).divideScalar(Math.max(dt, 1e-4)).applyQuaternion(rq);
    this.prevTip.copy(tipL);
    // The bucket's motion through the ground (machine travel included), for what the earth resists.
    const bw = this.rig.bucket.getWorldPosition(new THREE.Vector3());
    const bucketVel = bw.clone().sub(this.prevBucketW).divideScalar(Math.max(dt, 1e-4));
    this.prevBucketW.copy(bw);
    this.cutting = false;

    const probe = this.bucketH.excavate(false);
    const cutRate = probe.cut / Math.max(dt, 1e-4), pushRate = probe.pushed / Math.max(dt, 1e-4);
    let stall = false;
    // The rams: the more the bucket shoves, the slower they go; far too much and they stall.
    const armSpeed = armVel.length();
    if (pushRate > 3 * PUSH_LIMIT && armSpeed > 0.02 && armVel.y < 0.1) {
      stall = true;
      // Pressed down into firm ground, the bucket bears on it and lifts the front.
      if (armVel.y < -0.05) this.armReaction(new THREE.Vector3(0, this.totalMass * 9.81 * 0.4, 0), tip, dt);
    }
    // The earth resists the bucket's travel into it (horizontally, at ground level, like the
    // tyres' thrust): this is what the tyres push against.
    const horiz = new THREE.Vector3(bucketVel.x, 0, bucketVel.z);
    const sp = horiz.length();
    if (sp > 0.02 && (cutRate > 0 || pushRate > 0)) {
      const f = Math.min(DIG_N_MAX, CUT_N * cutRate + PUSH_N * pushRate);
      this.body.applyImpulseAtPoint(horiz.divideScalar(sp).multiplyScalar(-f * dt), tip, true);
    }
    // The ground bears the bucket: pressed down into it (by the arm, or by the machine pitching
    // forward), the bucket is held up rather than sinking, and the front rises instead.
    // (Small bobbing as the machine rolls along is left alone: it would pump the front up.)
    if (bucketVel.y < -0.08 && (probe.cut + probe.pushed) > 0) {
      const f = Math.min(BEAR_MAX * this.totalMass * 9.81, (-bucketVel.y - 0.08) * BEAR_C);
      this.body.applyImpulseAtPoint({ x: 0, y: f * dt, z: 0 }, tip, true);
    }
    const dug = this.bucketH.excavate(true);
    this.moved += dug.native;
    const rate = (dug.cut + dug.pushed) / Math.max(dt, 1e-4);
    this.cutResist = rate > 0.02 ? Math.max(0.8, 1 / (1 + rate / 10)) : 1;
    this.cutting = rate > 0.02;

    // Rock under the edge: the bucket bears on it (lifting the front), and the arm stalls going deeper.
    const rockY = this.terrain.inBounds(tip.x, tip.z, 1) ? this.terrain.rockAt(tip.x, tip.z) : -1e9;
    const pen = rockY - tip.y;
    this.debug = { cutRate, pushRate, pen, tipY: tip.y, rockY, ground: this.terrain.heightAt(tip.x, tip.z), liftable: this.liftable() };
    if (pen > 0) {
      const e = 0.35, T = this.terrain;
      const n = new THREE.Vector3(T.rockAt(tip.x - e, tip.z) - T.rockAt(tip.x + e, tip.z), 2 * e,
        T.rockAt(tip.x, tip.z - e) - T.rockAt(tip.x, tip.z + e)).normalize();
      this.armReaction(n.multiplyScalar(Math.min(pen * 2000000, ARM_FORCE)), tip, dt);
      this.cutting = true;
      if (pen > 0.06 && pen > this.prevPen + 1e-4) stall = true;
    }
    this.prevPen = Math.max(pen, 0);
    return stall;
  }

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    this.rig.pose(this.steer, this.arm - this.rig.armRest, this.tilt - this.arm);
  }

  updateVisual() {
    this.syncVisual();
    for (const w of this.wheels) {
      w.obj.rotation.x = w.spin;
      w.obj.position.y = w.local.y + THREE.MathUtils.clamp(w.comp > 0 ? 0 : w.comp, -0.15, 0);
    }
    this.root.updateMatrixWorld(true);
  }

  resetContacts() {
    for (const w of this.wheels) { w.prev = null; w.compPrev = null; w.compRate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0; }
    this.cmd = 0;
  }

  debugFill(volume: number) { this.bucketH.prefill(volume); this.bucketH.load = volume; }
  openingDir() { return this.openingLocal.clone().applyQuaternion(this.rig.bucket.getWorldQuaternion(new THREE.Quaternion())); }
}
