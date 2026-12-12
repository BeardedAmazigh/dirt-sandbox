import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bed } from './granular';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import type { TruckRig, TruckPose } from './truckModel';
import type { ExcavatorInput } from './excavator';

/**
 * Six-wheeled dump truck, ~12 t empty, carrying up to ~13 m³ (over 20 t) of earth.
 *
 * One rigid body carries the frame, cab and engine. Six tyres are ray contacts with stiff
 * springs and dampers (tyres and leaf springs together); each side's rear tandem pair rocks on
 * its pivot, so the pair shares its load. The four tandem wheels are driven through a gearbox
 * the engine's power limits (full force when crawling, less the faster it goes); the front wheels
 * roll free and steer with Ackermann geometry. Tyres grip through soil shear, as the loader's do.
 *
 * The body tips about its hinge pin at the back of the frame, lifted by a telescopic ram. Earth
 * dropped into it by a bucket settles into a heap (see Bed in granular.ts) whose weight sits on
 * the frame where the heap is: a loaded truck is heavy, slow to speed up and slow to stop, and
 * leans on its springs in a turn. Tip the body and the heap slides back and pours out over the
 * tail; a load heaped too high spills off the back or the sides on its own.
 */
const DEG = Math.PI / 180;
const MASS = { frame: 3800, front: 4300, body: 3600 };
/** Loose earth (kg/m³). */
const EARTH = 1700;
/**
 * Tyre and leaf spring together, per wheel position: a truck rides on its springs, settling
 * ~4 cm empty and ~10 cm loaded, damped so a bump is gone in one swing.
 */
const TYRE = {
  front: { k: 480000, c: 52000 },
  rear: { k: 640000, c: 72000 }, // twin tyres
  rayUp: 0.25, rayExtra: 0.4,
};
const DRIVE = {
  maxSpeed: 11, // m/s (≈ 40 km/h), held by the governor
  maxReverse: 2.5,
  force: 95000, // N, total tractive force at a crawl (four tandem wheels), full pedal
  power: 110000, // W at the wheels
  /** Pedal response: the engine takes a moment to come up to torque (s). */
  spool: 1.1,
  /** Engine braking (N per m/s, total, through the driven wheels) when the pedal is up in gear. */
  engineBrake: 500,
  brake: 85000, // N, total brake force (all wheels), full pedal: ~0.7 g empty, ~0.3 g loaded
  /** How firmly the driven wheels are tied together (inter-axle and cross-axle diff locks), N per m/s. */
  lock: 40000,
  stiffness: 300000, hold: 200000, wheelMass: 450,
};
/** Rolling resistance (fraction of load): firm ground, and soft fill the tyres sink into. */
const ROLL = { firm: 0.015, loose: 0.06 };
/** Steering: lock at a crawl, eased off with speed (a truck is not steered to full lock at 50 km/h). */
const STEER = { max: 36 * DEG, fast: 9 * DEG, speed: 32 * DEG, accel: 90 * DEG };
const TIP = { max: 52 * DEG, up: 8 * DEG, down: 12 * DEG, accel: 30 * DEG };
const GROUND = {
  compact: { mu: 0.8, K: 0.025, roll: ROLL.firm },
  loose: { mu: 0.6, K: 0.04, roll: ROLL.loose },
  rock: { mu: 0.75, K: 0.01, roll: ROLL.firm },
};
const SHEAR_SAT = 4;
const LATERAL = 0.9;
/** Underside of the frame rails and axles (body frame, m). */
const FRAME_BOTTOM = -0.15;
/**
 * A tyre's side grip builds with its slip angle, not as a dragged block: the carcass deflects
 * sideways over a stiffness `TYRE_KT` (m) and recovers as it rolls over its relaxation length
 * (m). Steady cornering stiffness is then about RELAX / TYRE_KT × the tyre's grip per radian,
 * ~6 for a truck tyre: progressive grip in a bend, and a tandem that scrubs round a tight turn
 * rather than pinning the truck straight.
 */
const TYRE_KT = 0.1;
const RELAX = 0.6;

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
  k: number; c: number;
  w: number; hold: number; jl: number; jt: number;
  prev: THREE.Vector3 | null;
  spin: number; comp: number; n: number;
  compPrev: number | null;
  compRate: number;
  obj: THREE.Group;
  collider: RAPIER.Collider;
}

export class DumpTruck {
  readonly name = 'DUMP TRUCK';
  readonly model = 'DT-25';
  readonly travelLabel = 'WHEELS';
  readonly loadLabel = 'BODY';
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  readonly bed: Bed;
  private wheels: Wheel[] = [];
  private rig: TruckRig;
  private bodyCollider: RAPIER.Collider;
  private payload: RAPIER.Collider;
  private payloadMass = 0;
  private payloadAt = new THREE.Vector3();
  readonly emptyMass: number;

  steer = 0; steerVel = 0;
  tip = 0; tipVel = 0;
  /** Engine torque the pedal has called up so far (0..1), and the brake pedal (0..1). */
  private torque = 0;
  private brakePedal = 0;
  cutting = false;
  debug: Record<string, number> = {};
  private pose: TruckPose = { steerL: 0, steerR: 0, tip: 0 };
  private wheelbase: number;
  private v3 = new THREE.Vector3(); private q = new THREE.Quaternion();

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain,
              grains: GranularSim, rig: TruckRig, x: number, z: number, yaw = 0) {
    this.rig = rig;
    const y = terrain.heightAt(x, z) + rig.wheels[0].radius + 0.15;
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.03).setAngularDamping(0.4).setCanSleep(false),
    );
    const vg = GROUPS.vehicle;
    // Frame rails and the gear under the body, and the cab and engine over the front axle. Their
    // undersides follow the truck's: the bumper and the frame's rear end are swept up behind the
    // tyres, giving ~30° approach and departure angles, and ~0.5 m under the frame between the
    // axles, so the truck can nose into a dip or over a heap without grounding at once.
    const hull = (pts: number[][]) => RAPIER.ColliderDesc.convexHull(new Float32Array(pts.flat()))!;
    const fy = -0.15, fx = 0.55;
    world.createCollider(hull([-fx, fx].flatMap((x) => [
      [x, fy, 4.9], [x, fy, -1.2], [x, 0.18, -2.3], [x, 0.45, -2.3], [x, 0.45, 4.9]]))
      .setMass(MASS.frame).setFriction(0.5).setCollisionGroups(vg), this.body);
    world.createCollider(hull([-1.3, 1.3].flatMap((x) => [
      [x, -0.05, 3.95], [x, -0.05, 6.35], [x, 0.3, 7.3], [x, 2.15, 7.25], [x, 2.15, 3.95]]))
      .setMass(MASS.front).setFriction(0.5).setCollisionGroups(vg), this.body);
    // The body follows its tip angle; the load is a mass of its own where the heap is.
    const s = rig.bed;
    // The body's outline: floor, tail ramp up to the lip, walls. It meets other machines and
    // props, not the ground: a truck that has dumped against its own heap can still drive off.
    const hw = s.halfW + s.wall, pts: number[] = [];
    for (const x of [-hw, hw]) {
      pts.push(x, s.bottomY, s.zFront + s.wall, x, s.bottomY, s.zRamp, x, s.lipY - 0.05, s.zTail,
        x, s.wallTop, s.zTail + 0.35, x, s.wallTop, s.zFront + s.wall);
    }
    this.bodyCollider = world.createCollider(
      (RAPIER.ColliderDesc.convexHull(new Float32Array(pts)) ?? RAPIER.ColliderDesc.cuboid(hw, 0.5, 2.5))
        .setMass(MASS.body).setFriction(0.5).setCollisionGroups(GROUPS.vehicleNoGround), this.body);
    this.payload = world.createCollider(RAPIER.ColliderDesc.cuboid(0.3, 0.3, 0.3).setMass(1).setCollisionGroups(0), this.body);
    this.emptyMass = MASS.frame + MASS.front + MASS.body;

    const tyre = (front: boolean) => (front ? TYRE.front : TYRE.rear);
    for (const w of rig.wheels) {
      const collider = world.createCollider(
        RAPIER.ColliderDesc.cylinder(w.width / 2, w.radius).setTranslation(w.centre.x, w.centre.y, w.centre.z)
          .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2))
          .setDensity(0).setFriction(0.8).setCollisionGroups(GROUPS.tyre), this.body);
      this.wheels.push({
        local: w.centre.clone(), front: w.front, left: w.left, tandem: w.tandem, r: w.radius, width: w.width,
        k: tyre(w.front).k, c: tyre(w.front).c,
        w: 0, hold: 0, jl: 0, jt: 0, prev: null, spin: 0, comp: 0, compPrev: null, compRate: 0, n: 0, obj: w.obj, collider,
      });
    }
    this.wheelbase = this.wheels.find((w) => w.front)!.local.z; // origin is between the tandem axles

    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.bed = grains.attachBed(rig.body, rig.bed);
    this.updateBodyColliders();
  }

  /** Earth in the body (m³). */
  get load() { return this.bed.volume; }
  readonly bucketCapacity = 13;
  /** Earth delivered: poured out of the body (m³). */
  get moved() { return this.bed.poured; }
  /** The truck has no digging tools. */
  readonly tools = [];
  get speed() { const v = this.body.linvel(); return Math.hypot(v.x, v.z); }
  readonly beltSpeeds = [0, 0];
  readonly shoePitch = 1;
  readonly swingSpeed = 0;
  get totalMass() { return this.emptyMass + this.payloadMass; }

  step(dt: number, input: ExcavatorInput) {
    const v = this.speed;
    const lock = THREE.MathUtils.lerp(STEER.max, STEER.fast, THREE.MathUtils.smoothstep(v, 3, 15));
    [this.steer, this.steerVel] = actuate(this.steer, this.steerVel, -input.steer * lock, STEER.speed, STEER.accel, dt, -lock, lock);
    // Tipping: the ram lifts slowly against the load, and the body comes down under its weight.
    const up = input.boom >= 0;
    [this.tip, this.tipVel] = actuate(this.tip, this.tipVel, this.tip + input.boom * 10, up ? TIP.up : TIP.down, TIP.accel, dt, 0, TIP.max);

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.updateColliders();
    this.updateBodyColliders();
    this.tyres(dt, input);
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

  /** The body's collider follows its tip; the load's mass sits where the heap is. */
  private updateBodyColliders() {
    const rq = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -this.tip);
    this.bodyCollider.setTranslationWrtParent(this.rig.hinge); // its hull is in the body's frame
    this.bodyCollider.setRotationWrtParent(rq);
    const mass = this.bed.volume * EARTH;
    const at = this.bed.massCentre(this.v3) ? this.v3.applyQuaternion(rq).add(this.rig.hinge) : this.rig.hinge.clone();
    if (Math.abs(mass - this.payloadMass) > 25 || at.distanceToSquared(this.payloadAt) > 0.01) {
      this.payloadMass = mass;
      this.payloadAt.copy(at);
      this.payload.setTranslationWrtParent(at);
      this.payload.setMass(Math.max(1, mass));
    }
  }

  /** Wheel centre (machine frame), front wheels turned about their kingpins. */
  private wheelLocal(w: Wheel, out: THREE.Vector3) {
    out.copy(w.local);
    if (w.front) {
      const [al, ar] = this.wheelAngles(this.steer);
      const a = w.left ? al : ar, kx = w.left ? this.rig.kingpinX : -this.rig.kingpinX;
      const dx = out.x - kx;
      out.x = kx + dx * Math.cos(a);
      out.z = w.local.z - dx * Math.sin(a);
    }
    return out;
  }

  /** Commanded speed of each driven tyre relative to the truck's: in a turn the outer ones run faster. */
  private turnRatios(): number[] {
    const g = this.steer;
    if (Math.abs(g) < 0.01) return this.wheels.map(() => 1);
    const R = this.wheelbase / Math.tan(g); // instant centre on the tandem centre line, at x = R
    return this.wheels.map((w) => Math.hypot(R - w.local.x, w.local.z) / Math.abs(R));
  }

  private tyres(dt: number, input: ExcavatorInput) {
    const thr = THREE.MathUtils.clamp(input.throttle, -1, 1);
    const r0 = this.body.rotation(), lv = this.body.linvel();
    const vf = new THREE.Vector3(lv.x, lv.y, lv.z).dot(new THREE.Vector3(0, 0, 1).applyQuaternion(new THREE.Quaternion(r0.x, r0.y, r0.z, r0.w)));
    // An automatic truck, driven with one pedal per direction as in the other machines: W/S
    // against the motion is the brake, pressed as hard as the stick; once (nearly) stopped, it
    // selects that direction and drives. With W/S along the motion the engine gives torque in
    // proportion (it spools up over a moment), up to what its power allows at this road speed,
    // and the governor eases it off at top speed. Pedal up, the truck coasts against engine
    // braking and rolling resistance, and the brakes hold it once it has stopped.
    const against = thr * vf < 0 && Math.abs(vf) > 0.3;
    const parked = thr === 0 && Math.abs(vf) < 0.4;
    this.brakePedal = against ? Math.abs(thr) : parked ? 1 : 0;
    const want = against || thr === 0 ? 0 : Math.abs(thr);
    this.torque += (want - this.torque) * Math.min(1, dt / DRIVE.spool);
    const dirn = thr !== 0 ? Math.sign(thr) : Math.sign(vf);
    const top = dirn >= 0 ? DRIVE.maxSpeed : DRIVE.maxReverse;
    const governor = THREE.MathUtils.clamp((top - Math.abs(vf)) / 1.0, 0, 1);
    const tract = dirn * this.torque * governor * Math.min(DRIVE.force, DRIVE.power / Math.max(1, Math.abs(vf)));
    const engineBrake = thr === 0 && !parked ? -DRIVE.engineBrake * vf : 0;
    const braking = this.brakePedal > 0;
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
      w.comp = TYRE.rayUp + w.r - dist;
      // Damping on how fast the tyre is being squashed, smoothed over the ground mesh's facets.
      const rawRate = hit && w.compPrev !== null ? (w.comp - w.compPrev) / dt : 0;
      w.compRate += (rawRate - w.compRate) * 0.35;
      w.compPrev = hit ? w.comp : null;
      const raw = w.k * w.comp + w.c * w.compRate;
      const normal = hit && w.comp > 0 ? Math.max(0, raw) : 0;
      return { w, i, fwd, right, point, normal, raw, hit: !!hit, vf: pv.dot(fwd), vl: pv.dot(right), soil: this.groundAt(point), fl: 0, ft: 0 };
    });
    // Each side's tandem rocks on its pivot: the pair shares its load (within its travel). The
    // front axle's springs and the frame's twist let the front pair share most of theirs.
    const share = (a: typeof st, k: number, travel: number) => {
      if (a.length !== 2 || !a[0].hit || !a[1].hit || Math.abs(a[0].w.comp - a[1].w.comp) > travel) return;
      const m = Math.max(0, (a[0].raw + a[1].raw) / 2);
      for (const x of a) x.normal = Math.max(0, x.normal + (m - x.normal) * k);
    };
    share(st.filter((s) => s.w.front), 0.7, 0.25);
    share(st.filter((s) => !s.w.front && s.w.left), 1, 0.3);
    share(st.filter((s) => !s.w.front && !s.w.left), 1, 0.3);
    for (const s of st) s.w.n = s.normal;

    const SUB = 8, h = dt / SUB;
    const brakeMax = this.brakePedal * DRIVE.brake / 6;
    const driven = st.filter((s) => !s.w.front);
    for (let sub = 0; sub < SUB; sub++) {
      // The driven wheels' mean speed, each scaled to where it runs in the turn: the diff locks
      // pull each one towards it, so a wheel off the ground or on a slick patch can't run away
      // with the drive.
      let mean = 0;
      for (const s of driven) mean += s.w.w / ratios[s.i];
      mean /= driven.length;
      for (const s of st) {
        const w = s.w;
        let fl = 0, ft = 0;
        if (s.normal > 0) {
          const fmax = s.normal * s.soil.mu, K = s.soil.K;
          const slipL = w.w - s.vf, slipT = -s.vl;
          w.jl += slipL * h;
          w.jt += (slipT - (Math.abs(s.vf) * w.jt) / RELAX) * h;
          const ml = w.jl / K, mt = w.jt / TYRE_KT;
          let m = Math.hypot(ml, mt);
          if (m > SHEAR_SAT) { const k = SHEAR_SAT / m; w.jl *= k; w.jt *= k; m = SHEAR_SAT; }
          if (m > 1e-9) {
            const mag = fmax * (1 - Math.exp(-m));
            fl = (mag * (w.jl / K)) / m;
            ft = (LATERAL * mag * (w.jt / TYRE_KT)) / m;
            if (m < SHEAR_SAT) {
              fl += ((0.1 * fmax) / K) * slipL; ft += LATERAL * ((0.1 * fmax) / TYRE_KT) * slipT;
              const lim = Math.hypot(fl, ft / LATERAL) / fmax;
              if (lim > 1) { fl /= lim; ft /= lim; }
            }
          }
        } else { w.jl = 0; w.jt = 0; }
        s.fl += fl / SUB; s.ft += ft / SUB;
        // Tandem wheels: driven (and engine-braked), and braked. Front wheels: free rolling, braked.
        let motor = 0;
        if (!w.front) {
          const lockF = THREE.MathUtils.clamp(DRIVE.lock * (mean * ratios[s.i] - w.w), -DRIVE.force / 4, DRIVE.force / 4);
          motor = (tract + engineBrake) / 4 + lockF;
        }
        if (braking) {
          // The brake holds the wheel still up to its force (stiff, so it doesn't creep).
          const e = -w.w;
          w.hold = THREE.MathUtils.clamp(w.hold + e * h, -brakeMax / DRIVE.hold, brakeMax / DRIVE.hold);
          motor += THREE.MathUtils.clamp(DRIVE.stiffness * e + DRIVE.hold * w.hold, -brakeMax, brakeMax);
        } else w.hold = 0;
        const roll = s.soil.roll * s.normal * Math.tanh(w.w / 0.05);
        w.w += ((motor - roll - fl) / (w.front ? DRIVE.wheelMass * 0.5 : DRIVE.wheelMass)) * h;
      }
    }
    for (const s of st) {
      const w = s.w;
      w.spin += (w.w * dt) / w.r;
      if (s.normal <= 0) continue;
      const f = up.clone().multiplyScalar(s.normal).addScaledVector(s.fwd, s.fl).addScaledVector(s.right, s.ft);
      this.body.applyImpulseAtPoint(f.multiplyScalar(dt), s.point, true);
      if (Math.abs(s.vf) > 0.05 || Math.abs(w.w) > 0.05) this.terrain.trample(s.point.x, s.point.z);
    }
    this.plough(pos, rot, up);
  }

  /**
   * The frame and axles plough loose fill: where they would ride up on a windrow of loose soil,
   * it is shoved out past the wheels instead of holding the truck up off them. A bank of firm
   * ground still grounds it. Volume is conserved.
   */
  private plough(pos: THREE.Vector3, rot: THREE.Quaternion, up: THREE.Vector3) {
    const tr = this.terrain;
    if (up.y < 0.5) return;
    const p = this.v3, fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot), right = new THREE.Vector3(-1, 0, 0).applyQuaternion(rot);
    for (let lz = -2.0; lz <= 4.6; lz += 0.95) {
      p.set(0, FRAME_BOTTOM, lz).applyQuaternion(rot).add(pos);
      if (!tr.inBounds(p.x, p.z, 3)) continue;
      const ground = tr.heightAt(p.x, p.z);
      if (ground < p.y - 0.02) continue;
      const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
      const floor = Math.max(p.y - 0.06, ground - (tr.loose[i] ?? 0));
      if (floor >= ground - 0.005) continue;
      const got = tr.cut(p.x, p.z, fwd.x, fwd.z, 0.7, 0.48, floor, 0.3);
      if (got <= 0) continue;
      tr.depositAt(p.x + right.x * 1.9, p.z + right.z * 1.9, got / 2);
      tr.depositAt(p.x - right.x * 1.9, p.z - right.z * 1.9, got / 2);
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

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const [al, ar] = this.wheelAngles(this.steer);
    this.pose.steerL = al; this.pose.steerR = ar; this.pose.tip = this.tip;
    this.rig.pose(this.pose);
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
    this.torque = 0; this.brakePedal = 0;
  }
}
