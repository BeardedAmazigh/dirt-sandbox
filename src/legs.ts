import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { GROUPS } from './groups';
import { WALKER_SCALE as K, type LegRig, type LegName } from './walkerModel';

/**
 * Four hydraulic legs that carry and walk a machine.
 *
 * A foot on the ground is planted: it stays where it was put down, and its leg presses the body
 * up and pushes it along against it, as far as the foot's grip on the ground allows. Each leg is
 * an actuator holding its hip at the height that keeps the body level at its standing height over
 * the feet, within the leg's reach, so the machine stands level across a slope or a step, and
 * leans once a leg is at the end of its travel. To walk, the legs step one at a time in a crawl
 * (back left, front left, back right, front right), so three feet always carry the machine; each
 * lifts, swings forward in an arc and is put down ahead, where the body will be over it halfway
 * through its next stroke. Pushed by something, the feet slide on the ground once their grip is
 * used up, and the machine re-centres its feet with a few steps.
 */

/** Height of the body's origin over the ground under the feet when standing (m). */
const STAND = 2.75 * K;
/** Top walking speed (m/s), turning rate (rad/s), how fast the command ramps (m/s², rad/s²). */
const WALK = { speed: 0.384 * K, turn: 0.18, accel: 0.3 * K, turnAccel: 0.24 };
/** How far each foot travels under the body in one stroke (m), and step height (m). */
const STROKE = 1.0 * K;
const STEP_HIGH = 0.45 * K;
/**
 * Crawl: when in the cycle each foot is in the air. Between steps all four feet are down while
 * the body moves over the three that will carry it through the next step.
 */
const SWING_AT: Record<LegName, [number, number]> = { BL: [0.11, 0.25], FL: [0.36, 0.5], BR: [0.61, 0.75], FR: [0.86, 1.0] };
const SWING_SHARE = 0.14;
/** Where the body is swayed to (sideways, +X left; fore and aft) through each step. */
const SWAY_KEYS: [number, number, number][] = [
  [0.11, -1, 1], [0.25, -1, 1], [0.36, -1, -1], [0.5, -1, -1],
  [0.61, 1, 1], [0.75, 1, 1], [0.86, 1, -1], [1.0, 1, -1], [1.11, -1, 1],
];
/**
 * Leg actuator, per 30 t of machine: stiffness (N/m) and damping (N·s/m) holding the hip's height,
 * and its force limit (N). Scaled by the machine's mass, so it stands and settles the same at any size.
 */
const LEG_K = 2.2e6, LEG_C = 2.4e5, LEG_MAX = 320000, LEG_PER = 30000;
/** Feet: grip on the ground (friction coefficient), stiffness holding the body over them (per kg, 1/s²), damping (1/s). */
const GRIP = 0.75, HOLD_W2 = 25, HOLD_D = 7;
/**
 * Body sway (m): before a foot lifts, the body moves over the three that stay down, sideways away
 * from the side that steps and fore and aft away from the end that steps.
 */
const SWAY = { side: 0.17 * K, fore: 0.11 * K };
/** A foot this far (m) off where it should be under the body is moved back with a step. */
const RECENTRE = 0.45 * K;

interface LegState {
  rig: LegRig;
  /** Where the foot rests on the ground, under the body, standing (machine frame, the sole's centre; y unused). */
  home: THREE.Vector3;
  /** The sole's centre (world): planted, or in the air. */
  foot: THREE.Vector3;
  planted: boolean;
  /** Where the foot should be under the body (machine frame, x and z): moves back as the body walks. */
  want: THREE.Vector3;
  /** Swing: where it left the ground, how far through (0..1). */
  from: THREE.Vector3;
  swing: number;
  load: number;
  /** Rest-pose IK numbers: in the leg's plane (u outwards, v up) from the hip. */
  yaw0: number;
  thighAng0: number; shinAng0: number; L1: number; L2: number;
  /** Reach of the leg, hip to ankle (m): least and most. */
  reach: [number, number];
}

export class Legs {
  private legs: LegState[];
  private phase = 0;
  private cmd = { v: 0, w: 0 };
  /** Middle of the feet, standing (machine frame). */
  private centre = new THREE.Vector3();
  /** Debug/tests. */
  dbg: { sway: THREE.Vector3; phase: number } = { sway: new THREE.Vector3(), phase: 0 };
  /** How much of the sway is on (0 standing, 1 walking). */
  private swayOn = 0;
  /** Body speed over the ground (m/s) and footfalls, for the HUD and the sound. */
  speed = 0;
  footfalls = 0;
  /** From the centre to the nearest edge of the feet (m): how far the machine can lean before it tips. */
  readonly tipBase: number;
  private legK: number; private legC: number; private legMax: number;

  constructor(private world: RAPIER.World, private terrain: Terrain, private body: RAPIER.RigidBody,
              rigs: LegRig[], private mass: number) {
    const m = mass / LEG_PER;
    this.legK = LEG_K * m; this.legC = LEG_C * m; this.legMax = LEG_MAX * m;
    this.legs = rigs.map((rig) => {
      const out = new THREE.Vector3(rig.A.x - rig.H.x, 0, rig.A.z - rig.H.z);
      const u = (p: THREE.Vector3) => new THREE.Vector3(p.x - rig.H.x, 0, p.z - rig.H.z).dot(out.clone().normalize());
      const K = { u: u(rig.K), v: rig.K.y - rig.H.y }, A = { u: u(rig.A), v: rig.A.y - rig.H.y };
      const L1 = Math.hypot(K.u, K.v), L2 = Math.hypot(A.u - K.u, A.v - K.v);
      const home = new THREE.Vector3(rig.A.x, 0, rig.A.z);
      return {
        rig, home, foot: new THREE.Vector3(), planted: true, want: home.clone(), from: new THREE.Vector3(), swing: 0, load: 0,
        yaw0: Math.atan2(rig.A.x - rig.Y.x, rig.A.z - rig.Y.z),
        thighAng0: Math.atan2(K.v, K.u), shinAng0: Math.atan2(A.v - K.v, A.u - K.u), L1, L2,
        reach: [Math.max(Math.abs(L1 - L2) + 0.15, 0.55 * (L1 + L2)), 0.985 * (L1 + L2)] as [number, number],
      };
    });
    this.centre = this.legs.reduce((c, l) => c.add(l.home), new THREE.Vector3()).multiplyScalar(1 / this.legs.length);
    const r = Math.min(...this.legs.map((l) => Math.min(Math.abs(l.home.x), Math.abs(l.home.z))));
    this.tipBase = r;
    this.reset();
  }

  /** Body origin height above the ground it stands on (m). */
  static get standHeight() { return STAND; }

  /** Put every foot down where it belongs under the body (after a teleport or reset). */
  reset() {
    const pose = this.pose();
    for (const l of this.legs) {
      l.foot.copy(l.home).applyQuaternion(pose.q).add(pose.p);
      l.foot.y = this.groundY(l.foot.x, l.foot.z, pose.p.y);
      l.planted = true; l.swing = 0; l.want.copy(l.home);
    }
    this.phase = 0; this.cmd.v = 0; this.cmd.w = 0;
  }

  private pose() {
    const t = this.body.translation(), r = this.body.rotation();
    return { p: new THREE.Vector3(t.x, t.y, t.z), q: new THREE.Quaternion(r.x, r.y, r.z, r.w) };
  }

  /** Ground (or whatever is on it) under a point: the top of what a foot would stand on. */
  private groundY(x: number, z: number, fromY: number) {
    const top = Math.max(fromY, this.terrain.heightAt(x, z)) + 1.5 * K;
    const hit = this.world.castRay(new RAPIER.Ray({ x, y: top, z }, { x: 0, y: -1, z: 0 }), 12, true,
      undefined, GROUPS.groundQuery, undefined, this.body);
    return hit ? top - hit.timeOfImpact : this.terrain.heightAt(x, z);
  }

  /**
   * @param machineCom the whole machine's centre of mass, arm and load included (machine frame, x and
   *   z, m): walking, the body stands off from its feet by as much as that is off their centre,
   *   so that its weight stays over them.
   */
  /** Walking speed at full stick (m/s). */
  get topSpeed() { return WALK.speed; }

  step(dt: number, throttle: number, steer: number, machineCom = new THREE.Vector3()) {
    const { p: pos, q: rot } = this.pose();
    const qInv = rot.clone().invert();
    // Heading only (yaw), for planning steps on the level.
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot); fwd.y = 0; fwd.normalize();
    const heading = Math.atan2(fwd.x, fwd.z);
    const yawQ = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), heading);

    // The operator's command, ramped like the pump's flow.
    const vT = THREE.MathUtils.clamp(throttle, -1, 1) * WALK.speed;
    const wT = -THREE.MathUtils.clamp(steer, -1, 1) * WALK.turn; // steer + = right = turning clockwise from above
    this.cmd.v += THREE.MathUtils.clamp(vT - this.cmd.v, -WALK.accel * dt, WALK.accel * dt);
    this.cmd.w += THREE.MathUtils.clamp(wT - this.cmd.w, -WALK.turnAccel * dt, WALK.turnAccel * dt);
    const { v: cv, w: cw } = this.cmd;

    // Gait: the cycle runs on as fast as the feet must travel under the body.
    const footSpeed = Math.abs(cv) + Math.abs(cw) * 2.2 * K;
    let rate = footSpeed / (STROKE / (1 - SWING_SHARE));
    // Standing still: finish any step under way, and step the feet back under the body if they were pushed off.
    const inAir = this.legs.some((l) => !l.planted);
    const off = this.legs.some((l) => l.planted && this.footLocal(l, pos, qInv).setY(0).distanceTo(l.home) > RECENTRE);
    if (footSpeed < 0.02 && (inAir || off)) rate = Math.max(rate, 0.3);
    const cycleT = rate > 1e-4 ? 1 / rate : Infinity;
    this.phase = (this.phase + rate * dt) % 1;
    // Sway: over the right feet while the left ones step, and back; forward while a back foot
    // steps, back while a front one does.
    this.swayOn += THREE.MathUtils.clamp((rate > 1e-4 ? 1 : 0) - this.swayOn, -dt, dt);
    const shift = new THREE.Vector3(machineCom.x - this.centre.x, 0, machineCom.z - this.centre.z);
    if (shift.length() > 0.7 * K) shift.setLength(0.7 * K);
    const sway = this.swayAt(this.phase).sub(shift).multiplyScalar(this.swayOn);
    // How fast the sway carries the body (world, m/s): the legs drive it along, not only towards it.
    const swayVel = this.swayAt((this.phase + rate * dt) % 1).sub(this.swayAt(this.phase))
      .multiplyScalar(this.swayOn / dt).applyQuaternion(yawQ);
    this.dbg.sway = sway.clone(); this.dbg.phase = this.phase;

    // Each leg: in the air, or planted.
    let nPlanted = 0;
    for (const l of this.legs) {
      const [s0, s1] = SWING_AT[l.rig.name];
      const ph = (this.phase - s0 + 1) % 1;
      const shouldSwing = rate > 1e-4 && ph < s1 - s0;
      if (shouldSwing && l.planted && this.legs.filter((o) => o.planted).length >= 4) {
        // Lift off (never with another foot already up).
        l.planted = false; l.swing = 0; l.from.copy(l.foot);
      }
      if (!l.planted) {
        l.swing = shouldSwing ? Math.min(1, ph / (s1 - s0)) : 1;
        // Aim for where the body will be over this foot halfway through its next stroke.
        const left = (1 - l.swing) * SWING_SHARE * cycleT;
        const ahead = Number.isFinite(cycleT) ? (1 - SWING_SHARE) * cycleT / 2 + left : 0;
        const target = this.ahead(l.home, cv, cw, ahead, pos, yawQ, heading);
        const s = l.swing * l.swing * (3 - 2 * l.swing);
        l.foot.copy(l.from).lerp(target, s);
        const gy = this.groundY(l.foot.x, l.foot.z, pos.y);
        const lift = STEP_HIGH * Math.sin(Math.PI * Math.min(1, l.swing * 1.15));
        l.foot.y = Math.max(l.from.y + (target.y - l.from.y) * s, gy) + lift;
        if (l.swing >= 1) {
          // Down.
          l.foot.y = gy;
          l.planted = true;
          l.want.copy(this.footLocal(l, pos, qInv)).setY(0);
          this.terrain.trample(l.foot.x, l.foot.z);
          this.footfalls++;
        }
      }
      if (l.planted) nPlanted++;
    }

    // Forces of the planted legs on the body.
    const lv = this.body.linvel(), av = this.body.angvel();
    const com = this.body.worldCom();
    const vel = (pt: THREE.Vector3) => new THREE.Vector3(lv.x, lv.y, lv.z).add(
      new THREE.Vector3(av.x, av.y, av.z).cross(new THREE.Vector3(pt.x - com.x, pt.y - com.y, pt.z - com.z)));
    const planted = this.legs.filter((l) => l.planted);
    const groundMean = planted.reduce((s, l) => s + l.foot.y, 0) / Math.max(1, planted.length);
    const share = this.mass / Math.max(1, planted.length);
    const g = 9.81;
    for (const l of this.legs) {
      l.load = 0;
      if (!l.planted) continue;
      // The commanded stroke: the foot moves back under the walking body.
      // (ω about +Y: ω×r = (ω r.z, 0, -ω r.x))
      const dWant = new THREE.Vector3(0, 0, cv).add(new THREE.Vector3(cw * l.want.z, 0, -cw * l.want.x));
      l.want.addScaledVector(dWant, -dt);

      // Hip: held at the height that keeps the body level over the feet, within the leg's reach.
      const hip = l.rig.H.clone().applyQuaternion(rot).add(pos);
      const levelY = groundMean + STAND + l.rig.H.y;
      const span = hip.y - (l.foot.y + l.rig.soleBelowAnkle); // hip above the ankle
      const dx = Math.hypot(hip.x - l.foot.x, hip.z - l.foot.z);
      const maxUp = Math.sqrt(Math.max(0, l.reach[1] ** 2 - dx * dx));
      const minUp = Math.sqrt(Math.max(0, l.reach[0] ** 2 - dx * dx));
      const yWant = THREE.MathUtils.clamp(levelY, l.foot.y + l.rig.soleBelowAnkle + minUp, l.foot.y + l.rig.soleBelowAnkle + maxUp);
      const vh = vel(hip);
      let fUp = share * g + this.legK * (yWant - hip.y) - this.legC * vh.y;
      // Straight, the leg can't lift the body any further; folded, it bottoms out hard.
      if (span > maxUp) fUp = Math.min(fUp, share * g * Math.max(0, 1 - (span - maxUp) / (0.05 * K)));
      if (span < minUp) fUp += this.legK * 4 * (minUp - span);
      fUp = THREE.MathUtils.clamp(fUp, 0, this.legMax);
      l.load = fUp;

      // Along the ground: push the body so the foot sits where the stroke says it should.
      const act = this.footLocal(l, pos, qInv);
      // (Swayed over by `sway`, the body wants each foot that much further the other way.)
      const err = new THREE.Vector3(act.x - l.want.x + sway.x, 0, act.z - l.want.z + sway.z).applyQuaternion(yawQ);
      // A foot dragged far off its line (slid, or the body shoved) gives up and resets its stroke.
      if (err.length() > 0.35 * K) { err.setLength(0.35 * K); const e = err.clone().applyQuaternion(yawQ.clone().invert()); l.want.set(act.x - e.x + sway.x, 0, act.z - e.z + sway.z); }
      const vDes = new THREE.Vector3(0, 0, cv).applyQuaternion(yawQ).add(swayVel)
        .add(new THREE.Vector3(0, cw, 0).cross(new THREE.Vector3(hip.x - pos.x, 0, hip.z - pos.z)));
      const vErr = vDes.sub(new THREE.Vector3(vh.x, 0, vh.z));
      const fH = err.multiplyScalar(share * HOLD_W2).add(vErr.multiplyScalar(share * HOLD_D));
      const grip = GRIP * fUp;
      if (fH.length() > grip) {
        fH.setLength(grip);
        // Past its grip the foot slides along with the body.
        const slip = new THREE.Vector3(vh.x, 0, vh.z).multiplyScalar(dt * 0.5);
        l.foot.add(slip);
      }
      const at = new THREE.Vector3(l.foot.x, hip.y, l.foot.z);
      this.body.applyImpulseAtPoint({ x: fH.x * dt, y: fUp * dt, z: fH.z * dt }, at, true);
      // The horizontal push acts at the ground: it pitches the body as a real stride would.
      const lever = new THREE.Vector3(0, l.foot.y - hip.y, 0);
      const tq = lever.cross(fH).multiplyScalar(dt);
      this.body.applyTorqueImpulse({ x: tq.x, y: tq.y, z: tq.z }, true);
    }
    void nPlanted;
    const v = this.body.linvel();
    this.speed = Math.hypot(v.x, v.z);
  }

  /** Body sway (machine frame) at a point in the cycle. */
  private swayAt(ph: number) {
    if (ph < SWAY_KEYS[0][0]) ph += 1;
    let i = 0;
    while (i < SWAY_KEYS.length - 2 && ph > SWAY_KEYS[i + 1][0]) i++;
    const [p0, x0, z0] = SWAY_KEYS[i], [p1, x1, z1] = SWAY_KEYS[i + 1];
    const f = THREE.MathUtils.smoothstep(ph, p0, p1);
    return new THREE.Vector3((x0 + (x1 - x0) * f) * SWAY.side, 0, (z0 + (z1 - z0) * f) * SWAY.fore);
  }

  /** Where a body-frame point will be in the world after `t` seconds of walking at the command. */
  private ahead(home: THREE.Vector3, v: number, w: number, t: number, pos: THREE.Vector3, yawQ: THREE.Quaternion, heading: number) {
    const turn = w * t;
    // Arc of the body origin over t.
    let dx = 0, dz = v * t;
    if (Math.abs(w) > 1e-4) { const R = v / w; dx = R * (1 - Math.cos(turn)); dz = R * Math.sin(turn); }
    const q2 = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), heading + turn);
    const p2 = new THREE.Vector3(dx, 0, dz).applyQuaternion(yawQ).add(pos);
    const out = home.clone().setY(0).applyQuaternion(q2).add(p2);
    out.y = this.groundY(out.x, out.z, pos.y);
    return out;
  }

  /** A foot's position in the body frame. */
  private footLocal(l: LegState, pos: THREE.Vector3, qInv: THREE.Quaternion) {
    return l.foot.clone().sub(pos).applyQuaternion(qInv);
  }

  /** Pose the legs to reach their feet (two-bone IK in each leg's plane; the feet stay level). */
  updateVisual(root: THREE.Object3D) {
    root.updateMatrixWorld(true);
    const inv = root.matrixWorld.clone().invert();
    for (const l of this.legs) {
      const { rig } = l;
      // Ankle target in machine space.
      const ankle = l.foot.clone().applyMatrix4(inv);
      ankle.y += rig.soleBelowAnkle;
      const yaw = Math.atan2(ankle.x - rig.Y.x, ankle.z - rig.Y.z) - l.yaw0;
      rig.yaw.rotation.set(0, yaw, 0);
      // Into the leg's rest frame.
      const local = ankle.clone().sub(rig.Y).applyAxisAngle(new THREE.Vector3(0, 1, 0), -yaw).add(rig.Y);
      const out = new THREE.Vector3(rig.A.x - rig.H.x, 0, rig.A.z - rig.H.z).normalize();
      const tu = new THREE.Vector3(local.x - rig.H.x, 0, local.z - rig.H.z).dot(out), tv = local.y - rig.H.y;
      let d = Math.hypot(tu, tv);
      d = THREE.MathUtils.clamp(d, Math.abs(l.L1 - l.L2) + 1e-3, l.L1 + l.L2 - 1e-3);
      // Knee up and out, as modelled.
      const base = Math.atan2(tv, tu);
      const cosA = (l.L1 * l.L1 + d * d - l.L2 * l.L2) / (2 * l.L1 * d);
      const a1 = base + Math.acos(THREE.MathUtils.clamp(cosA, -1, 1));
      const kx = l.L1 * Math.cos(a1), ky = l.L1 * Math.sin(a1);
      const a2 = Math.atan2(tv - ky, tu - kx);
      const dThigh = a1 - l.thighAng0, dShin = (a2 - a1) - (l.shinAng0 - l.thighAng0);
      rig.thigh.quaternion.setFromAxisAngle(rig.axis, dThigh);
      rig.shin.quaternion.setFromAxisAngle(rig.axis, dShin);
      rig.foot.quaternion.setFromAxisAngle(rig.axis, -(dThigh + dShin));
    }
  }

  /** Debug/tests: each foot's state. */
  get feet() { return this.legs.map((l) => ({ name: l.rig.name, planted: l.planted, load: l.load, foot: l.foot.clone() })); }
}
