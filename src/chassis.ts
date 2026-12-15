import * as THREE from 'three';
import { tyreGround } from './tracks';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { GROUPS } from './groups';
import { beingPushed } from './machineContact';
import type { ExcavatorInput } from './excavator';
import { pressProp, surfaceVel, onDeck } from './propLoad';

/**
 * The running gear shared by the wheeled road machines (the dump trucks, the cranes and the
 * cars): one rigid body on its tyres, six on a truck with a rear tandem or four on two axles.
 * Each tyre is a ray contact with a stiff spring and damper (tyre and spring together); on a
 * tandem each side's pair rocks on its pivot, so the pair shares its load. The rear wheels (or,
 * on a four-wheel-drive machine, all of them) are driven through a gearbox the engine's power
 * limits (full force when crawling, less the faster it goes) and tied together by diff locks;
 * the front wheels steer with Ackermann geometry. Tyres grip through soil shear, as the
 * loader's do, with a carcass that relaxes as it rolls (progressive side grip in a bend).
 *
 * What the ground does to a tyre: grass and firm dirt roll with a few per cent of the load
 * against them, loose fill the tyre sinks into with several times that (and less grip), bare
 * rock with little; wet ground (shallow water over it) is slippery and draggy. With the pedal up
 * the engine holds the truck back in gear and, once it is down to a walk, the driver's foot
 * holds it on the brake, on a hill as on the flat; pulling away, the brake comes off as the
 * engine takes up. Braking is anti-locked, so a truck braked hard in a bend still steers instead
 * of skating sideways on locked wheels.
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin at axle height between the tandem axles
 * (on a two-axle machine, on the rear axle).
 */
const DEG = Math.PI / 180;
/**
 * Rolling resistance (fraction of load): bare rock, grass and firm dirt, and soft fill the tyres
 * sink into (more the deeper it is), and wet ground.
 */
const ROLL = { rock: 0.02, firm: 0.035, loose: 0.07, looseDeep: 0.22, wet: 0.09 };
/**
 * Steering: full lock at a crawl; with speed, only as much lock as turns the truck at the
 * sideways pull it can take (`cornerG`), as a driver steers: a dump truck yanked to full lock
 * at 30 km/h would slide its tandem and lift its inside wheels. `min` is kept for correcting.
 */
const STEER = { max: 36 * DEG, min: 3 * DEG, speed: 32 * DEG, accel: 90 * DEG };
interface Ground { mu: number; K: number; roll: number }
const GROUND = {
  compact: { mu: 0.75, K: 0.025, roll: ROLL.firm },
  loose: { mu: 0.55, K: 0.045, roll: ROLL.loose },
  rock: { mu: 0.75, K: 0.01, roll: ROLL.rock },
  wet: { mu: 0.4, K: 0.05, roll: ROLL.wet },
};
/** Pedal up below this speed (m/s), the driver holds the truck on the brake. */
const HOLD_SPEED = 1.2;
/** Anti-lock: a braked tyre's longitudinal shear is kept below this (of its saturation, in e-folds). */
const ABS_SHEAR = 1.4;
const SHEAR_SAT = 4;
const LATERAL = 0.9;
/**
 * A tyre's side grip builds with its slip angle, not as a dragged block: the carcass deflects
 * sideways over a stiffness `TYRE_KT` (m) and recovers as it rolls over its relaxation length
 * (m). Steady cornering stiffness is then about RELAX / TYRE_KT × the tyre's grip per radian,
 * ~6 for a truck tyre: progressive grip in a bend, and a tandem that scrubs round a tight turn
 * rather than pinning the truck straight.
 */
const TYRE_KT = 0.1;
const RELAX = 0.6;


export function actuate(x: number, v: number, target: number, speed: number, accel: number, dt: number, min: number, max: number): [number, number] {
  const want = THREE.MathUtils.clamp((target - x) * 6, -speed, speed);
  v += THREE.MathUtils.clamp(want - v, -accel * dt, accel * dt);
  x += v * dt;
  if (x < min) { x = min; v = 0; }
  if (x > max) { x = max; v = 0; }
  return [x, v];
}

export interface ChassisSpec {
  /** Per wheel position: spring rate (N/m) and damping (N·s/m), and the contact ray's reach. */
  tyre: { front: { k: number; c: number }; rear: { k: number; c: number }; rayUp: number; rayExtra: number };
  drive: {
    maxSpeed: number; maxReverse: number;
    /** N, total tractive force at a crawl (all the driven wheels), full pedal. */
    force: number;
    /** W at the wheels. */
    power: number;
    /** Pedal response: the engine takes a moment to come up to torque (s). */
    spool: number;
    /** Engine braking (N per m/s, total, through the driven wheels) when the pedal is up in gear. */
    engineBrake: number;
    /** N, total brake force (all wheels), full pedal. */
    brake: number;
    /** How firmly the driven wheels are tied together (inter-axle and cross-axle diff locks), N per m/s. */
    lock: number;
    stiffness: number; hold: number; wheelMass: number;
    /** All the wheels driven (four-wheel drive), not only the rear ones. */
    allWheel?: boolean;
  };
  /** Underside of the frame rails and axles (machine frame, m). */
  frameBottom: number;
  /** Stretch of the frame (machine z, m) that ploughs loose fill aside rather than riding up on it. */
  plough: [number, number];
  /** Sideways pull (g) the driver will corner at: what keeps the machine on its wheels and gripping. */
  cornerG?: number;
  /**
   * Road tyres (the cars): the carcass's side stiffness (m, smaller is stiffer) and relaxation
   * length (m), for the steady cornering stiffness of a car tyre rather than a truck's.
   */
  tyreKT?: number; relax?: number;
  /** Side grip of the rear tyres relative to the front's (a car is set up to understeer: > 1). */
  rearGrip?: number;
  /** Share of the braking on the front axle (weight comes forward under braking). */
  brakeFront?: number;
  /** Traction control: the drive eases off a driven wheel that starts to spin. */
  traction?: boolean;
  /** How fast (1/s) the anti-lock puts a released brake back on, and the tyre shear it lets the
   * brake reach before easing off: a road car's works quicker and closer to the tyre's peak grip. */
  absRecover?: number; absShear?: number;
}

/** A wheel as the rig gives it. */
export interface RigWheel {
  obj: THREE.Group; front: boolean; left: boolean; tandem: number;
  centre: THREE.Vector3; radius: number; width: number;
}

export interface Wheel {
  local: THREE.Vector3;
  front: boolean; left: boolean; tandem: number; r: number; width: number;
  k: number; c: number;
  w: number; hold: number; jl: number; jt: number;
  prev: THREE.Vector3 | null;
  spin: number; comp: number; n: number;
  /** Anti-lock: the share of the brake let through to this wheel. */
  abs: number;
  compPrev: number | null;
  compRate: number;
  obj: THREE.Group;
  collider: RAPIER.Collider;
}

export abstract class TruckChassis {
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  protected wheels: Wheel[] = [];
  protected wheelbase = 1;
  steer = 0; steerVel = 0;
  /** Engine torque the pedal has called up so far (0..1), and the brake pedal (0..1). */
  protected torque = 0;
  protected brakePedal = 0;
  /** The driver's foot on the brake, holding the truck once it is down to a walk (0..1). */
  protected holdPedal = 0;
  /** The direction it was last driven in (+1 forward, -1 reverse). */
  protected gear = 1;
  /** Water depth over the ground (m), when the world has water: wet ground is slippery. */
  static waterAt: ((x: number, z: number) => number) | null = null;
  cutting = false;
  debug: Record<string, number> = {};
  protected v3 = new THREE.Vector3();

  constructor(protected world: RAPIER.World, protected terrain: Terrain, protected spec: ChassisSpec,
              protected kingpinX: number, x: number, y: number, z: number, yaw: number) {
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.03).setAngularDamping(0.4).setCanSleep(false),
    );
  }

  get speed() { const v = this.body.linvel(); return Math.hypot(v.x, v.z); }
  /** Fastest it travels (m/s), in its top gear. */
  get topSpeed() { return this.spec.drive.maxSpeed; }
  /**
   * The selected gear's share of top speed (0..1): the governor holds the truck to it, and engine
   * braking brings it back down to it after a change down.
   */
  speedLimit = 1;
  readonly beltSpeeds = [0, 0];
  readonly shoePitch = 1;

  /** The wheels' tyres (colliders that meet props and machines) and ground contacts. */
  protected addWheels(rigWheels: RigWheel[]) {
    for (const w of rigWheels) {
      const collider = this.world.createCollider(
        RAPIER.ColliderDesc.cylinder(w.width / 2, w.radius).setTranslation(w.centre.x, w.centre.y, w.centre.z)
          .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2))
          .setDensity(0).setFriction(0.8).setCollisionGroups(GROUPS.tyre), this.body);
      const k = w.front ? this.spec.tyre.front : this.spec.tyre.rear;
      this.wheels.push({
        local: w.centre.clone(), front: w.front, left: w.left, tandem: w.tandem, r: w.radius, width: w.width,
        k: k.k, c: k.c,
        w: 0, hold: 0, jl: 0, jt: 0, prev: null, spin: 0, comp: 0, abs: 1, compPrev: null, compRate: 0, n: 0, obj: w.obj, collider,
      });
    }
    // Origin between the tandem axles (or on the rear axle); with two steered axles, the front one's.
    this.wheelbase = Math.max(...this.wheels.filter((w) => w.front).map((w) => w.local.z));
  }

  /** Steering towards the wheel's lock (A/D), eased off with speed. */
  protected steerStep(dt: number, input: ExcavatorInput) {
    const v = this.speed, a = (this.spec.cornerG ?? 0.25) * 9.81;
    const lock = THREE.MathUtils.clamp(Math.atan((this.wheelbase * a) / Math.max(1e-3, v * v)), STEER.min, STEER.max);
    [this.steer, this.steerVel] = actuate(this.steer, this.steerVel, -input.steer * lock, STEER.speed, STEER.accel, dt, -lock, lock);
  }

  /** Front wheel angles for a centre steering angle: Ackermann, so both roll about one point. */
  protected wheelAngles(g: number, z = this.wheelbase): [number, number] {
    if (Math.abs(g) < 1e-4) return [0, 0];
    const L = this.wheelbase, R = L / Math.tan(g), t = this.kingpinX;
    return [Math.atan(z / (R - t)), Math.atan(z / (R + t))];
  }

  /** A steered wheel's angle: an axle behind the front one turns less, about the same point. */
  protected wheelAngle(w: Wheel) {
    const [al, ar] = this.wheelAngles(this.steer, w.local.z);
    return w.left ? al : ar;
  }

  protected updateWheelColliders() {
    const tq = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
    for (const w of this.wheels) {
      if (!w.front) continue;
      const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), this.wheelAngle(w));
      w.collider.setTranslationWrtParent(this.wheelLocal(w, this.v3));
      w.collider.setRotationWrtParent(q.multiply(tq));
    }
  }

  /** Wheel centre (machine frame), front wheels turned about their kingpins. */
  protected wheelLocal(w: Wheel, out: THREE.Vector3) {
    out.copy(w.local);
    if (w.front) {
      const a = this.wheelAngle(w), kx = w.left ? this.kingpinX : -this.kingpinX;
      const dx = out.x - kx;
      out.x = kx + dx * Math.cos(a);
      out.z = w.local.z - dx * Math.sin(a);
    }
    return out;
  }

  /** Commanded speed of each driven tyre relative to the truck's: in a turn the outer ones run faster. */
  protected turnRatios(): number[] {
    const g = this.steer;
    if (Math.abs(g) < 0.01) return this.wheels.map(() => 1);
    const R = this.wheelbase / Math.tan(g); // instant centre on the tandem centre line, at x = R
    return this.wheels.map((w) => Math.hypot(R - w.local.x, w.local.z) / Math.abs(R));
  }

  protected tyres(dt: number, input: ExcavatorInput) {
    const D = this.spec.drive, T = this.spec.tyre;
    const thr = THREE.MathUtils.clamp(input.throttle, -1, 1);
    const r0 = this.body.rotation(), lv = this.body.linvel();
    const vf = new THREE.Vector3(lv.x, lv.y, lv.z).dot(new THREE.Vector3(0, 0, 1).applyQuaternion(new THREE.Quaternion(r0.x, r0.y, r0.z, r0.w)));
    // An automatic truck, driven with one pedal per direction as in the other machines: W/S
    // against the motion is the brake, pressed as hard as the stick; once (nearly) stopped, it
    // selects that direction and drives. With W/S along the motion the engine gives torque in
    // proportion (it spools up over a moment), up to what its power allows at this road speed,
    // and the governor eases it off at top speed (and holds it back running downhill past it).
    // Pedal up, the truck slows against engine braking and rolling resistance, and once it is
    // down to a walk the driver brakes it to a stop and holds it there, on a slope too.
    const against = thr * vf < 0 && Math.abs(vf) > 0.3;
    // Pushed by another machine with no one driving, it rolls (brakes off, in neutral).
    const pushedNow = beingPushed(this.body.handle);
    if (thr !== 0 && !against) this.gear = Math.sign(thr);
    // Pedal up: the driver brakes to a stop from a walk, and never lets it roll back against its gear.
    const rollingBack = Math.sign(vf) !== this.gear && Math.abs(vf) > 0.05;
    const holding = thr === 0 && !pushedNow && (Math.abs(vf) < (vf < 0 ? 2 * HOLD_SPEED : HOLD_SPEED) || rollingBack);
    // The foot goes onto the brake over a moment, and comes off as the engine takes up (a hill start).
    if (holding) this.holdPedal = Math.min(1, this.holdPedal + dt / 0.4);
    else this.holdPedal = Math.max(0, this.holdPedal - dt / (thr !== 0 ? Math.max(0.2, D.spool * 0.5) : 0.1));
    this.brakePedal = Math.max(against ? Math.abs(thr) : 0, this.holdPedal);
    const want = against || thr === 0 ? 0 : Math.abs(thr);
    // On the brake the drive is off at once (the driver's foot has left the accelerator): the
    // leftover torque must not turn the driven wheels backwards against the motion.
    this.torque = against ? 0 : this.torque + (want - this.torque) * Math.min(1, dt / D.spool);
    const dirn = thr !== 0 && !against ? Math.sign(thr) : Math.sign(vf);
    const top = (dirn >= 0 ? D.maxSpeed : D.maxReverse) * this.speedLimit;
    // The engine turns the driven wheels: its power and its governor go by how fast they turn, so
    // a wheel spinning on a slick patch runs out of power and revs rather than racing away.
    let spinW = 0, nDriven = 0;
    for (const w of this.wheels) if (!w.front || D.allWheel) { spinW += Math.abs(w.w); nDriven++; }
    const vDrive = Math.max(Math.abs(vf), spinW / Math.max(1, nDriven));
    const governor = THREE.MathUtils.clamp((top - vDrive) / 1.0, 0, 1);
    const tract = dirn * this.torque * governor * Math.min(D.force, D.power / Math.max(1, vDrive));
    // Engine braking in gear, pedal up; and the retarder holding it back past its top speed downhill.
    const over = Math.max(0, Math.abs(vf) - top - 0.3);
    const engineBrake = pushedNow ? 0 : -Math.sign(vf) * ((thr === 0 ? D.engineBrake * Math.abs(vf) : 0) + D.engineBrake * 4 * over);
    const braking = this.brakePedal > 0;
    const t = this.body.translation(), r = this.body.rotation();
    const pos = new THREE.Vector3(t.x, t.y, t.z), rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot), down = up.clone().negate();
    const ratios = this.turnRatios();
    const lp = new THREE.Vector3();

    const st = this.wheels.map((w, i) => {
      const q = w.front ? rot.clone().multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), this.wheelAngle(w))) : rot;
      const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
      const right = new THREE.Vector3(-1, 0, 0).applyQuaternion(q);
      const centre = this.wheelLocal(w, lp).applyQuaternion(rot).add(pos);
      const origin = centre.clone().addScaledVector(up, T.rayUp);
      const len = T.rayUp + w.r + T.rayExtra;
      const hit = this.world.castRay(new RAPIER.Ray(origin, down), len, true, undefined, GROUPS.groundQuery, undefined, this.body);
      const dist = hit ? hit.timeOfImpact : len;
      const point = origin.clone().addScaledVector(down, dist);
      const pv = w.prev ? point.clone().sub(w.prev).divideScalar(dt) : new THREE.Vector3();
      w.prev = point.clone();
      // Speed over what it stands on (a moving deck carries it).
      if (hit) pv.sub(surfaceVel(hit.collider, point, this.v3));
      w.comp = T.rayUp + w.r - dist;
      // Damping on how fast the tyre is being squashed, smoothed over the ground mesh's facets.
      const rawRate = hit && w.compPrev !== null ? (w.comp - w.compPrev) / dt : 0;
      w.compRate += (rawRate - w.compRate) * 0.35;
      w.compPrev = hit ? w.comp : null;
      const raw = w.k * w.comp + w.c * w.compRate;
      const normal = hit && w.comp > 0 ? Math.max(0, raw) : 0;
      return { w, i, fwd, right, point, normal, raw, hit: !!hit, prop: hit?.collider, vf: pv.dot(fwd), vl: pv.dot(right), soil: this.groundAt(point), fl: 0, ft: 0 };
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
    const absUp = this.spec.absRecover ?? 4, absAt = this.spec.absShear ?? ABS_SHEAR, KT = this.spec.tyreKT ?? TYRE_KT, RLX = this.spec.relax ?? RELAX, rearGrip = this.spec.rearGrip ?? 1;
    const nFront = st.filter((s) => s.w.front).length, nRear = st.length - nFront;
    const bf = this.spec.brakeFront ?? nFront / st.length;
    const brakeOf = (front: boolean) => this.brakePedal * D.brake * (front ? bf / Math.max(1, nFront) : (1 - bf) / Math.max(1, nRear));
    const driven = D.allWheel ? st : st.filter((s) => !s.w.front);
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
          const lat = LATERAL * (w.front ? 1 : rearGrip);
          const slipL = w.w - s.vf, slipT = -s.vl;
          w.jl += slipL * h;
          w.jt += (slipT - (Math.abs(s.vf) * w.jt) / RLX) * h;
          const ml = w.jl / K, mt = w.jt / KT;
          // Anti-lock: ease this wheel's brake off while its tyre is near sliding, back on as it grips.
          w.abs = Math.abs(ml) > absAt && Math.abs(s.vf) > 0.5 ? Math.max(0.15, w.abs - 12 * h) : Math.min(1, w.abs + absUp * h);
          let m = Math.hypot(ml, mt);
          if (m > SHEAR_SAT) { const k = SHEAR_SAT / m; w.jl *= k; w.jt *= k; m = SHEAR_SAT; }
          if (m > 1e-9) {
            const mag = fmax * (1 - Math.exp(-m));
            fl = (mag * (w.jl / K)) / m;
            ft = (lat * mag * (w.jt / KT)) / m;
            if (m < SHEAR_SAT) {
              fl += ((0.1 * fmax) / K) * slipL; ft += lat * ((0.1 * fmax) / KT) * slipT;
              const lim = Math.hypot(fl, ft / lat) / fmax;
              if (lim > 1) { fl /= lim; ft /= lim; }
            }
          }
        } else { w.jl = 0; w.jt = 0; }
        s.fl += fl / SUB; s.ft += ft / SUB;
        // Driven wheels (the rear ones, or all four): driven and engine-braked; all are braked.
        let motor = 0;
        if (!w.front || D.allWheel) {
          const nd = driven.length;
          // A limited-slip lock: it lets the wheels run at the slightly different speeds a turn and
          // the tandem's scrub call for, and only bites when one starts to run away (spinning in mud).
          const dw = mean * ratios[s.i] - w.w, slack = 0.15 + 0.04 * Math.abs(mean);
          const lockF = THREE.MathUtils.clamp(D.lock * Math.sign(dw) * Math.max(0, Math.abs(dw) - slack), -D.force / nd, D.force / nd);
          // Traction control: a driven wheel running ahead of the ground gets less of the drive.
          let tc = 1;
          if (this.spec.traction && tract !== 0) {
            const spin = (w.w - s.vf) * Math.sign(tract), allow = 0.35 + 0.08 * Math.abs(s.vf);
            tc = THREE.MathUtils.clamp(1 - (spin - allow) / allow, 0.15, 1);
          }
          motor = (tract * tc + engineBrake) / nd + lockF;
        }
        if (braking) {
          // The brake holds the wheel still up to its force (stiff, so it doesn't creep).
          const e = -w.w, bm = brakeOf(w.front) * w.abs;
          w.hold = THREE.MathUtils.clamp(w.hold + e * h, -bm / D.hold, bm / D.hold);
          motor += THREE.MathUtils.clamp(D.stiffness * e + D.hold * w.hold, -bm, bm);
        } else w.hold = 0;
        // Rolling resistance grows a little with speed (the tyre flexing faster, mud thrown off).
        const roll = s.soil.roll * (1 + Math.abs(w.w) / 25) * s.normal * Math.tanh(w.w / 0.05);
        w.w += ((motor - roll - fl) / (w.front && !D.allWheel ? D.wheelMass * 0.5 : D.wheelMass)) * h;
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
    this.plough(pos, rot, up);
  }

  /**
   * The frame and axles plough loose fill: where they would ride up on a windrow of loose soil,
   * it is shoved out past the wheels instead of holding the truck up off them. A bank of firm
   * ground still grounds it. Volume is conserved.
   */
  protected plough(pos: THREE.Vector3, rot: THREE.Quaternion, up: THREE.Vector3) {
    const tr = this.terrain;
    if (up.y < 0.5) return;
    const p = this.v3, fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot), right = new THREE.Vector3(-1, 0, 0).applyQuaternion(rot);
    for (let lz = this.spec.plough[0]; lz <= this.spec.plough[1] + 1e-6; lz += 0.95) {
      p.set(0, this.spec.frameBottom, lz).applyQuaternion(rot).add(pos);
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

  protected groundAt(p: THREE.Vector3): Ground {
    const tr = this.terrain;
    if (!tr.inBounds(p.x, p.z, 1)) return GROUND.compact;
    if ((TruckChassis.waterAt?.(p.x, p.z) ?? 0) > 0.03) return GROUND.wet;
    const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
    const loose = tr.loose[i] ?? 0, soil = tr.soil[i] ?? 0;
    if (loose + soil < 0.03) return GROUND.rock;
    if (loose > 0.12) {
      // The deeper the fill, the further the tyre sinks into it and the harder it rolls.
      const sink = THREE.MathUtils.clamp((loose - 0.12) / 0.6, 0, 1);
      return { mu: GROUND.loose.mu, K: GROUND.loose.K, roll: THREE.MathUtils.lerp(ROLL.loose, ROLL.looseDeep, sink) };
    }
    return GROUND.compact;
  }

  /** Wheels spin and droop on their springs (visual). */
  protected wheelVisuals() {
    for (const w of this.wheels) {
      w.obj.rotation.x = w.spin;
      const droop = THREE.MathUtils.clamp(w.comp > 0 ? 0 : w.comp, -0.15, 0);
      w.obj.position.y = (w.front ? 0 : w.local.y) + droop;
    }
  }

  resetContacts() {
    for (const w of this.wheels) { w.prev = null; w.compPrev = null; w.compRate = 0; w.jl = 0; w.jt = 0; w.w = 0; w.hold = 0; w.abs = 1; }
    this.torque = 0; this.brakePedal = 0; this.holdPedal = 0; this.gear = 1;
  }
}
