import * as THREE from 'three';
import { tyreGround } from './tracks';
import { pressProp, surfaceVel, onDeck } from './propLoad';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bucket } from './granular';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { ToolPush, PushShape } from './machineContact';
import type { GraderRig, GraderPose } from './graderModel';
import type { ExcavatorInput } from './excavator';

/**
 * Motor grader, ~16 t, with a 3.5 m moldboard, a front push blade and a rear ripper.
 *
 * One rigid body carries the whole frame. Six tyres are ray contacts with stiff springs: the
 * front axle oscillates (its two tyres share their load) and each side's tandem pair rocks on its
 * pivot (the pair shares its load). The four tandem wheels are driven (hydrostatic-like: each
 * held to its speed in the turn, up to its share of the force); the front wheels roll free and
 * steer with Ackermann geometry. Tyres grip through soil shear, as the loader's do.
 *
 * The moldboard hangs under the middle of the machine: lift (both lift cylinders), bank (one
 * against the other), circle turn (blade angle) and side shift. It and the push blade cut and
 * shove earth with the same grain simulation as the buckets, but open-ended: earth spills off
 * the trailing end of an angled blade as a windrow. The earth pushes back on the blade's face,
 * so an angled blade also pulls the machine sideways, as a real one does. The ripper's shanks
 * loosen native soil to their depth, which then blades off far more easily.
 */
const DEG = Math.PI / 180;
const MASS = { rear: 7000, cab: 1200, frame: 2600, front: 1400, blade: 2300, push: 1000, ripper: 900 };
const TYRE = { k: 650000, c: 50000, rayUp: 0.2, rayExtra: 0.45 };
const DRIVE = {
  maxSpeed: 3.9, // m/s (≈ 14 km/h)
  ramp: 0.6, // m/s² commanded speed ramp
  decel: 1.2, // m/s² slowing when the pedal comes up
  force: 110000, // N, total tractive force (four tandem wheels)
  brake: 200000, // N, total brake force (tandem wheels)
  stiffness: 300000, hold: 200000, wheelMass: 600, roll: 0.02,
};
const STEER = { max: 42 * DEG, speed: 22 * DEG, accel: 50 * DEG };
/** Tool joints: range, speed (per second), acceleration. */
const JOINT = {
  lift: { min: -0.2, max: 0.26, speed: 0.13, accel: 0.6 },
  bank: { min: -0.24, max: 0.24, speed: 0.14, accel: 0.6 },
  circle: { min: -50 * DEG, max: 50 * DEG, speed: 22 * DEG, accel: 80 * DEG },
  shift: { min: -0.55, max: 0.55, speed: 0.3, accel: 1.2 },
  push: { min: 0, max: 76 * DEG, speed: 30 * DEG, accel: 120 * DEG },
  ripper: { min: -25 * DEG, max: 52 * DEG, speed: 25 * DEG, accel: 100 * DEG },
};
const GROUND = {
  compact: { mu: 0.8, K: 0.025 },
  loose: { mu: 0.6, K: 0.04 },
  rock: { mu: 0.75, K: 0.01 },
};
const SHEAR_SAT = 4;
const LATERAL = 0.9;
/** Earth cut by a blade / shoved by it, and what that costs the machine (N per m³/s). */
const CUT_N = 13000, PUSH_N = 40000, DIG_N_MAX = 75000;
/** Loose earth shoved ahead of a blade: friction against the ground (N per m³). */
const DRAG_N = 0.6 * 1700 * 9.81;
const BEAR_C = 500000, BEAR_MAX = 0.6;
const PUSH_LIMIT = 4.5;
/** Most force the blade cylinders can put on rock or the ground (N). */
const ARM_FORCE = 110000;
/** Ripper shank in native soil: draft per metre of depth (N/m), and on rock (N). */
const RIP_N = 90000, RIP_ROCK = 60000;

function actuate(x: number, v: number, target: number, speed: number, accel: number, dt: number, min: number, max: number): [number, number] {
  const want = THREE.MathUtils.clamp((target - x) * 6, -speed, speed);
  v += THREE.MathUtils.clamp(want - v, -accel * dt, accel * dt);
  x += v * dt;
  if (x < min) { x = min; v = 0; }
  if (x > max) { x = max; v = 0; }
  return [x, v];
}

interface Wheel {
  local: THREE.Vector3;
  front: boolean; left: boolean; tandem: number; r: number; width: number;
  w: number; hold: number; jl: number; jt: number;
  prev: THREE.Vector3 | null;
  spin: number; comp: number; n: number;
  compPrev: number | null;
  compRate: number;
  obj: THREE.Group;
  collider: RAPIER.Collider;
}

/** A blade the grains see: its bucket handle, collider for props, and motion tracking. */
interface Blade {
  name: string;
  obj: THREE.Object3D;
  bucket: Bucket;
  tip: THREE.Vector3; // cutting edge centre, blade frame
  body: RAPIER.RigidBody;
  collider: RAPIER.Collider;
  prevTip: THREE.Vector3; // machine frame
  prevW: THREE.Vector3; // world
  prevPen: number;
  normal: THREE.Vector3; // blade frame: direction the face points
}

type JointName = keyof typeof JOINT;

export class MotorGrader {
  readonly name = 'MOTOR GRADER';
  readonly model = 'MG-14';
  readonly travelLabel = 'WHEELS';
  readonly loadLabel = 'BLADE';
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  readonly totalMass: number;
  private wheels: Wheel[] = [];
  private rig: GraderRig;
  readonly blades: Blade[] = [];

  steer = 0; steerVel = 0;
  /** Tool joints: position and velocity. */
  j: Record<JointName, number> = { lift: 0.1, bank: 0, circle: 0, shift: 0, push: 0, ripper: 50 * DEG };
  jv: Record<JointName, number> = { lift: 0, bank: 0, circle: 0, shift: 0, push: 0, ripper: 0 };
  private cmd = 0;
  private cutResist = 1;
  cutting = false;
  moved = 0;
  /** Native ground loosened by the ripper (m³). */
  ripped = 0;
  debug: Record<string, number> = {};
  private pose: GraderPose = { steerL: 0, steerR: 0, lift: 0, bank: 0, circle: 0, shift: 0, push: 0, ripper: 0 };
  private wheelbase: number;
  private v3 = new THREE.Vector3(); private q = new THREE.Quaternion();

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain,
              grains: GranularSim, rig: GraderRig, x: number, z: number, yaw = 0) {
    this.rig = rig;
    const y = terrain.heightAt(x, z) + rig.wheels[0].radius + 0.15;
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.05).setAngularDamping(0.5).setCanSleep(false),
    );
    const vg = GROUPS.vehicle;
    // Boxes from source-unit extents (x across, y up, z: front towards −z), see graderModel.ts.
    const K = 0.34, AY = 1.8, Z0 = 2.1;
    const box = (x0: number, x1: number, y0: number, y1: number, z0: number, z1: number, mass: number, groups = vg) =>
      world.createCollider(RAPIER.ColliderDesc.cuboid((x1 - x0) * K / 2, (y1 - y0) * K / 2, (z1 - z0) * K / 2)
        .setTranslation(-(x0 + x1) * K / 2, ((y0 + y1) / 2 - AY) * K, -((z0 + z1) / 2 - Z0) * K)
        .setMass(mass).setFriction(0.5).setCollisionGroups(groups), this.body);
    box(-2.1, 2.1, 1.0, 6.9, -0.4, 7.45, MASS.rear); // engine, transmission, rear frame over the tandems
    box(-2.3, 2.3, 3.3, 9.8, -5.5, -0.4, MASS.cab); // cab
    box(-0.5, 0.5, 3.8, 5.7, -14.5, -5.5, MASS.frame); // gooseneck main frame
    box(-1.0, 1.0, 1.2, 4.6, -17.0, -14.5, MASS.front); // front of the frame, over the front axle
    // Mass only (the tools have their own colliders): drawbar/circle/moldboard, push blade, ripper.
    box(-1.5, 1.5, 0.5, 3.0, -11, -7, MASS.blade, 0);
    box(-1.5, 1.5, 1.8, 4.5, -20.4, -18.5, MASS.push, 0);
    box(-1.5, 1.5, 0.5, 2.5, 8.5, 10.5, MASS.ripper, 0);
    this.totalMass = Object.values(MASS).reduce((s, m) => s + m, 0);

    for (const w of rig.wheels) {
      const collider = world.createCollider(
        RAPIER.ColliderDesc.cylinder(w.width / 2, w.radius).setTranslation(w.centre.x, w.centre.y, w.centre.z)
          .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2))
          .setDensity(0).setFriction(0.8).setCollisionGroups(GROUPS.tyre), this.body);
      this.wheels.push({
        local: w.centre.clone(), front: w.front, left: w.left, tandem: w.tandem, r: w.radius, width: w.width,
        w: 0, hold: 0, jl: 0, jt: 0, prev: null, spin: 0, comp: 0, compPrev: null, compRate: 0, n: 0, obj: w.obj, collider,
      });
    }
    const fz = this.wheels.find((w) => w.front)!.local.z;
    this.wheelbase = fz; // origin is between the tandem axles

    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.addBlade('moldboard', rig.moldboard, rig.moldTip, grains);
    this.addBlade('push', rig.pushBlade, rig.pushTip, grains);
  }

  private addBlade(name: string, obj: THREE.Object3D, tip: THREE.Vector3, grains: GranularSim) {
    const bucket = grains.attachBucket(obj, { open: true });
    const body = this.world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
    const hull = bucket.hullPoints();
    const collider = this.world.createCollider(
      (hull ? RAPIER.ColliderDesc.convexHull(hull) : null) ?? RAPIER.ColliderDesc.cuboid(1.7, 0.3, 0.2), body);
    collider.setCollisionGroups(GROUPS.tool);
    const normal = bucket.openingLocal(new THREE.Vector3());
    const b: Blade = {
      name, obj, bucket, tip: tip.clone(), body, collider, normal,
      prevTip: new THREE.Vector3(), prevW: new THREE.Vector3(), prevPen: 0,
    };
    this.blades.push(b);
    this.moveBladeBody(b);
    this.root.worldToLocal(obj.localToWorld(b.prevTip.copy(b.tip)));
    obj.getWorldPosition(b.prevW);
  }

  /** The moldboard's grain handle (trees, HUD, tests). */
  get bucketH() { return this.blades[0].bucket; }
  /** Every tool the grains and trees see. */
  get tools() { return this.blades.map((b) => b.bucket); }
  /** Earth on the blades: carried in their curve and shoved ahead of them (m³). */
  get load() { return this.blades.reduce((s, b) => s + b.bucket.load + b.bucket.dragged, 0); }
  readonly bucketCapacity = 3;
  get speed() { const v = this.body.linvel(); return Math.hypot(v.x, v.z); }
  /** Fastest it travels (m/s), in its top gear. */
  get topSpeed() { return DRIVE.maxSpeed; }
  readonly beltSpeeds = [0, 0];
  readonly shoePitch = 1;
  get swingSpeed() { return this.jv.circle; }

  step(dt: number, input: ExcavatorInput) {
    const saved = { ...this.j };
    [this.steer, this.steerVel] = actuate(this.steer, this.steerVel, -input.steer * STEER.max, STEER.speed, STEER.accel, dt, -STEER.max, STEER.max);
    const drive = (name: JointName, cmd: number, slow = 1) => {
      const J = JOINT[name];
      [this.j[name], this.jv[name]] = actuate(this.j[name], this.jv[name], this.j[name] + cmd * 10, J.speed * slow, J.accel, dt, J.min, J.max);
    };
    drive('lift', input.boom, this.cutResist);
    drive('bank', -input.bucket, this.cutResist);
    drive('circle', input.stick, this.cutResist);
    drive('shift', input.swing, this.cutResist);
    drive('push', -(input.aux1 ?? 0), this.cutResist);
    drive('ripper', input.aux2 ?? 0);

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.updateColliders();
    this.tyres(dt, input);
    let stall = this.propReaction(dt);
    stall = this.machineReaction(dt) || stall;
    let cutting = false, rate = 0;
    for (const b of this.blades) {
      const r = this.dig(b, dt);
      stall ||= r.stall; cutting ||= r.cutting; rate += r.rate;
    }
    this.cutResist = rate > 0.02 ? Math.max(0.8, 1 / (1 + rate / 10)) : 1;
    if (this.rip(dt)) { this.j.ripper = saved.ripper; this.jv.ripper = 0; cutting = true; }
    this.cutting = cutting;
    if (stall) {
      for (const k of ['lift', 'bank', 'push'] as JointName[]) { this.j[k] = saved[k]; this.jv[k] *= 0.3; }
      this.syncVisual();
      this.root.updateMatrixWorld(true);
      for (const b of this.blades) this.root.worldToLocal(b.obj.localToWorld(b.prevTip.copy(b.tip)));
    }
    for (const b of this.blades) this.moveBladeBody(b);
  }

  /** Front wheel angles for a centre steering angle: Ackermann, so both roll about one point. */
  private wheelAngles(g: number): [number, number] {
    if (Math.abs(g) < 1e-4) return [0, 0];
    const L = this.wheelbase, R = L / Math.tan(g), t = this.rig.kingpinX;
    return [Math.atan(L / (R - t)), Math.atan(L / (R + t))];
  }

  private updateColliders() {
    const [al, ar] = this.wheelAngles(this.steer);
    const tq = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
    for (const w of this.wheels) {
      if (!w.front) continue;
      const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), w.left ? al : ar);
      w.collider.setTranslationWrtParent(this.wheelLocal(w, this.v3));
      w.collider.setRotationWrtParent(q.multiply(tq));
    }
  }

  private moveBladeBody(b: Blade) {
    b.obj.getWorldPosition(this.v3);
    b.obj.getWorldQuaternion(this.q);
    b.body.setNextKinematicTranslation(this.v3);
    b.body.setNextKinematicRotation(this.q);
  }

  /** Wheel centre (machine frame), front wheels turned about their kingpins. */
  private wheelLocal(w: Wheel, out: THREE.Vector3) {
    out.copy(w.local);
    if (w.front) {
      const [al, ar] = this.wheelAngles(this.steer);
      const a = w.left ? al : ar, kx = w.left ? this.rig.kingpinX : -this.rig.kingpinX;
      const dx = out.x - kx, dz = 0;
      out.x = kx + dx * Math.cos(a) + dz * Math.sin(a);
      out.z = w.local.z - dx * Math.sin(a) + dz * Math.cos(a);
    }
    return out;
  }

  /** Commanded speed of each driven tyre relative to the machine's: in a turn the outer ones run faster. */
  private turnRatios(): number[] {
    const g = this.steer;
    if (Math.abs(g) < 0.01) return this.wheels.map(() => 1);
    const R = this.wheelbase / Math.tan(g); // instant centre on the tandem centre line, at x = R
    return this.wheels.map((w) => Math.hypot(R - w.local.x, w.local.z) / Math.abs(R));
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
    const [al, ar] = this.wheelAngles(this.steer);
    const ratios = this.turnRatios();
    const lp = new THREE.Vector3();

    const st = this.wheels.map((w, i) => {
      const q = w.front ? rot.clone().multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), w.left ? al : ar)) : rot;
      const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
      const right = new THREE.Vector3(-1, 0, 0).applyQuaternion(q);
      const centre = this.wheelLocal(w, lp).applyQuaternion(rot).add(pos);
      const origin = centre.clone().addScaledVector(up, TYRE.rayUp);
      const len = TYRE.rayUp + w.r + TYRE.rayExtra;
      const hit = this.world.castRay(new RAPIER.Ray(origin, down), len, true, undefined, GROUPS.groundQuery, undefined, this.body);
      const dist = hit ? hit.timeOfImpact : len;
      const point = origin.clone().addScaledVector(down, dist);
      const pv = w.prev ? point.clone().sub(w.prev).divideScalar(dt) : new THREE.Vector3();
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
      // Spring force, unclamped (a tyre off the ground pulls nothing, but its pair's pivot needs the sum).
      const raw = TYRE.k * w.comp + TYRE.c * compRate;
      const normal = hit && w.comp > 0 ? Math.max(0, raw) : 0;
      return { w, i, fwd, right, point, normal, raw, hit: !!hit, prop: hit?.collider, vf: pv.dot(fwd), vl: pv.dot(right), soil: this.groundAt(point), fl: 0, ft: 0 };
    });
    // Oscillating front axle, and a tandem on each side rocking on its pivot: the pair turns about
    // its pivot to keep both tyres down (within its travel), so they share the load equally.
    const share = (a: typeof st) => {
      if (a.length !== 2 || !a[0].hit || !a[1].hit || Math.abs(a[0].w.comp - a[1].w.comp) > 0.45) return;
      const m = Math.max(0, (a[0].raw + a[1].raw) / 2);
      a[0].normal = m; a[1].normal = m;
    };
    share(st.filter((s) => s.w.front));
    share(st.filter((s) => !s.w.front && s.w.left));
    share(st.filter((s) => !s.w.front && !s.w.left));
    for (const s of st) s.w.n = s.normal;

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
              fl += cd * slipL; ft += LATERAL * cd * slipT;
              const lim = Math.hypot(fl, ft / LATERAL) / fmax;
              if (lim > 1) { fl /= lim; ft /= lim; }
            }
          }
        } else { w.jl = 0; w.jt = 0; }
        s.fl += fl / SUB; s.ft += ft / SUB;
        // Tandem wheels: driven, braked when idle. Front wheels: free rolling.
        let motor = 0;
        if (!w.front) {
          const e = this.cmd * ratios[s.i] - w.w;
          w.hold = THREE.MathUtils.clamp(w.hold + e * h, -fMax / DRIVE.hold, fMax / DRIVE.hold);
          motor = THREE.MathUtils.clamp(DRIVE.stiffness * e + DRIVE.hold * w.hold, -fMax, fMax);
        }
        const roll = DRIVE.roll * s.normal * Math.tanh(w.w / 0.05);
        w.w += ((motor - roll - fl) / (w.front ? DRIVE.wheelMass * 0.5 : DRIVE.wheelMass)) * h;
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

  /** Boulders and logs a blade pushes push back, through its cylinders (capped: relief valves). */
  private propReaction(dt: number): boolean {
    let stall = false;
    for (const b of this.blades) {
      const imp = new THREE.Vector3(), at = new THREE.Vector3();
      this.world.contactPairsWith(b.collider, (other) => {
        this.world.contactPair(b.collider, other, (m, flipped) => {
          const n = m.normal(), sgn = flipped ? -1 : 1;
          for (let i = 0; i < m.numSolverContacts(); i++) {
            const j = m.contactImpulse(i), p = m.solverContactPoint(i);
            if (!p || j <= 0) continue;
            imp.x -= n.x * j * sgn; imp.y -= n.y * j * sgn; imp.z -= n.z * j * sgn;
            at.set(p.x, p.y, p.z);
          }
        });
      });
      if (imp.lengthSq() < 1e-6) continue;
      stall = this.toolReaction(imp.divideScalar(Math.max(dt, 1e-4)), at, dt) || stall;
    }
    return stall;
  }

  /** The blades meeting another machine push it, up to what the cylinders give (machineContact.ts). */
  private machineReaction(dt: number): boolean {
    if (!this.push) {
      this.pushShapes = this.blades.map((b) => ({ key: b.name, shape: b.collider.shape, pos: new THREE.Vector3(), rot: new THREE.Quaternion() }));
      this.push = new ToolPush(this.world, ARM_FORCE, [this.body, ...this.blades.map((b) => b.body)]);
    }
    this.blades.forEach((b, i) => { b.obj.getWorldPosition(this.pushShapes[i].pos); b.obj.getWorldQuaternion(this.pushShapes[i].rot); });
    const r = this.push.step(this.pushShapes, dt);
    if (r.force.lengthSq() < 1e-6) return false;
    return this.toolReaction(r.force, r.at, dt) || r.stall;
  }
  private pushShapes: PushShape[] = [];
  private push: ToolPush | null = null;

  private toolReaction(force: THREE.Vector3, at: THREE.Vector3, dt: number): boolean {
    const f = force.length();
    let stall = false;
    if (f > ARM_FORCE) { force.multiplyScalar(ARM_FORCE / f); stall = true; }
    this.body.applyImpulseAtPoint(force.multiplyScalar(dt * this.liftable()), at, true);
    return stall;
  }

  /** How much more the cylinders may lever the machine (1 level with the ground … 0 at 18° off it). */
  private liftable() {
    const r = this.body.rotation(), t = this.body.translation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    const T = this.terrain, e = 3;
    const n = new THREE.Vector3(T.heightAt(t.x - e, t.z) - T.heightAt(t.x + e, t.z), 2 * e, T.heightAt(t.x, t.z - e) - T.heightAt(t.x, t.z + e)).normalize();
    return THREE.MathUtils.clamp(1 - Math.acos(THREE.MathUtils.clamp(up.dot(n), -1, 1)) / 0.31, 0, 1);
  }

  /**
   * A blade in the ground. Its steel takes the earth it overlaps (into its curve, or shoved
   * aside); that, and the loose earth it shoves along, resists the machine. The earth pushes on
   * the blade's face, so an angled blade also pulls the machine sideways. Pressed down into firm
   * ground, the cylinders stall and the blade bears on it, lifting the front; rock stops it.
   */
  private dig(b: Blade, dt: number): { stall: boolean; cutting: boolean; rate: number } {
    const idt = 1 / Math.max(dt, 1e-4);
    const tip = b.obj.localToWorld(b.tip.clone());
    const tipL = this.root.worldToLocal(tip.clone());
    const rq = this.root.getWorldQuaternion(new THREE.Quaternion());
    const toolVel = tipL.clone().sub(b.prevTip).multiplyScalar(idt).applyQuaternion(rq);
    b.prevTip.copy(tipL);
    const bw = b.obj.getWorldPosition(new THREE.Vector3());
    const vel = bw.clone().sub(b.prevW).multiplyScalar(idt);
    b.prevW.copy(bw);

    const probe = b.bucket.excavate(false);
    const cutRate = probe.cut * idt, pushRate = probe.pushed * idt;
    let stall = false;
    if (pushRate > 3 * PUSH_LIMIT && toolVel.length() > 0.02 && toolVel.y < 0.05) {
      stall = true;
      if (toolVel.y < -0.03) this.toolReaction(new THREE.Vector3(0, this.totalMass * 9.81 * 0.35, 0), tip, dt);
    }
    // Resistance: cutting, shoving firm earth, and dragging the loose heap along.
    const horiz = new THREE.Vector3(vel.x, 0, vel.z);
    const sp = horiz.length();
    const dragged = b.bucket.dragged + b.bucket.load;
    if (sp > 0.02 && (cutRate > 0 || pushRate > 0 || dragged > 0)) {
      const f = Math.min(DIG_N_MAX, CUT_N * cutRate + PUSH_N * pushRate + DRAG_N * dragged * Math.min(1, sp / 0.3));
      const dir = horiz.divideScalar(sp);
      // On the blade's face: the face normal (horizontal), scaled so the part against the
      // travel is f. Pushing with the back of the blade, the resistance is simply against travel.
      const n = b.normal.clone().transformDirection(b.obj.matrixWorld);
      n.y = 0;
      const nl = n.length();
      const along = nl > 1e-3 ? n.dot(dir) / nl : 0;
      const F = along > 0.5 ? n.multiplyScalar(-f / (nl * along)) : dir.multiplyScalar(-f);
      this.body.applyImpulseAtPoint(F.multiplyScalar(dt), tip, true);
    }
    if (vel.y < -0.08 && (probe.cut + probe.pushed) > 0) {
      const f = Math.min(BEAR_MAX * this.totalMass * 9.81, (-vel.y - 0.08) * BEAR_C);
      this.body.applyImpulseAtPoint({ x: 0, y: f * dt, z: 0 }, tip, true);
    }
    const dug = b.bucket.excavate(true);
    this.moved += dug.native;
    const rate = (dug.cut + dug.pushed) * idt;

    // Rock under the edge.
    const T = this.terrain;
    const rockY = T.inBounds(tip.x, tip.z, 1) ? T.rockAt(tip.x, tip.z) : -1e9;
    const pen = rockY - tip.y;
    let cutting = rate > 0.02;
    if (pen > 0) {
      const e = 0.35;
      const n = new THREE.Vector3(T.rockAt(tip.x - e, tip.z) - T.rockAt(tip.x + e, tip.z), 2 * e,
        T.rockAt(tip.x, tip.z - e) - T.rockAt(tip.x, tip.z + e)).normalize();
      this.toolReaction(n.multiplyScalar(Math.min(pen * 2000000, ARM_FORCE)), tip, dt);
      cutting = true;
      if (pen > 0.05 && pen > b.prevPen + 1e-4) stall = true;
    }
    b.prevPen = Math.max(pen, 0);
    if (b.name === 'moldboard') this.debug = { cutRate, pushRate, dragged, pen, tipY: tip.y, ground: T.heightAt(tip.x, tip.z), liftable: this.liftable() };
    return { stall, cutting, rate };
  }

  /**
   * Ripper shanks below the native surface loosen it to their depth, and drag on the machine
   * in proportion to how deep they run in firm ground. On rock they bear on it: going deeper
   * stalls (returns true).
   */
  private rip(dt: number): boolean {
    const T = this.terrain;
    const beam = this.rig.ripperBeam;
    const v = this.body.linvel();
    const sp = Math.hypot(v.x, v.z);
    let draft = 0, onRock = false, inGround = 0;
    const at = new THREE.Vector3(), p = new THREE.Vector3();
    for (const tl of this.rig.ripperTips) {
      beam.localToWorld(p.copy(tl));
      if (!T.inBounds(p.x, p.z, 2)) continue;
      const i = T.index(Math.round(T.toGrid(p.x)), Math.round(T.toGrid(p.z)));
      const native = T.rock[i] + T.soil[i];
      if (p.y < T.rock[i] - 0.02) { onRock = true; draft += RIP_ROCK; at.add(p); inGround++; continue; }
      const depth = Math.max(0, native - p.y);
      if (depth <= 0) continue;
      draft += RIP_N * Math.min(depth, T.soil[i]);
      at.add(p); inGround++;
      this.ripped += T.loosen(p.x, p.z, p.y);
    }
    if (draft > 0 && sp > 0.02) {
      at.divideScalar(inGround);
      const dir = new THREE.Vector3(v.x, 0, v.z).divideScalar(sp);
      this.body.applyImpulseAtPoint(dir.multiplyScalar(-draft * Math.min(1, sp / 0.2) * dt), at, true);
    }
    return onRock && this.jv.ripper < 0;
  }

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const [al, ar] = this.wheelAngles(this.steer);
    const P = this.pose;
    P.steerL = al; P.steerR = ar;
    P.lift = this.j.lift; P.bank = this.j.bank; P.circle = this.j.circle; P.shift = this.j.shift;
    P.push = this.j.push; P.ripper = this.j.ripper;
    this.rig.pose(P);
  }

  updateVisual() {
    this.syncVisual();
    for (const w of this.wheels) {
      w.obj.rotation.x = w.spin;
      const droop = THREE.MathUtils.clamp(w.comp > 0 ? 0 : w.comp, -0.15, 0);
      w.obj.position.y = (w.front ? 0 : w.local.y) + droop;
    }
    this.root.updateMatrixWorld(true);
  }

  resetContacts() {
    for (const w of this.wheels) { w.prev = null; w.compPrev = null; w.compRate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0; }
    this.cmd = 0;
  }
}
