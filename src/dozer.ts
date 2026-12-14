import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bucket, GRAIN_VOL, GRAIN_R } from './granular';
import { Terrain, BladeCut } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { ToolPush, PushShape } from './machineContact';
import type { ExcavatorInput } from './excavator';
import { beltTargets, rampBelts, plough, rutGround, trackPrint } from './tracks';
import type { Stones } from './stones';
import { dozerGeometry, type DozerRig, type DozerPose, type DozerGeometry } from './dozerModel';
import { rng } from './noise';
import { pressProp } from './propLoad';

/**
 * Crawler dozer (DozerSpec: the bulldozer and the small crawler dozer), with a straight blade on
 * push arms.
 *
 * Tracks: as the excavator's (each a hydraulic belt gripping through soil shear, contacts along
 * the bottom run and round the idler and sprocket), with the power of the dozer's engine, so
 * pushing a full blade it slows and, past what the ground holds, spins.
 *
 * The blade works the ground directly (Terrain.bladeCut): whatever stands above its cutting edge
 * is shoved ahead, where it piles up into a heap that rides in front of the blade, slumps at its
 * angle of repose, spills off the ends into windrows and, overfilled, over the top. The machine
 * feels it: the edge cutting native soil (by its cross-section), loose fill, and the heap's weight
 * dragged over the ground. Bedrock stops the edge.
 *
 * Native ground holds stones (Stones): the blade turns them up as loose boulders that ride the
 * heap, tumble down its face and roll off its sides, and that the blade shoves like any other.
 * Clods break off the heap's crest and roll down its front.
 */
const DEG = Math.PI / 180;
/** Joints: range, speed (per second), acceleration (see DozerPose); lift's range is the spec's. */
const JOINT = {
  lift: { min: -10 * DEG, max: 24 * DEG, speed: 14 * DEG, accel: 60 * DEG },
  pitch: { min: -10 * DEG, max: 12 * DEG, speed: 10 * DEG, accel: 40 * DEG },
  tilt: { min: -8 * DEG, max: 8 * DEG, speed: 7 * DEG, accel: 30 * DEG },
};
type JointName = keyof typeof JOINT;
/** Track contacts: suspension per bottom contact per kg of machine (the frame is near-rigid, the soil gives). */
const SUSP_K_PER_KG = 12, SUSP_C_PER_KG = 1.5;
const RAY_LEN = 0.95;
/** A shoe's footprint as felt under the bottom run: points (along, across) and weights. */
const FOOT: [number, number, number][] = [[0, 0, 0.36], [1, 0, 0.16], [-1, 0, 0.16], [0, 1, 0.16], [0, -1, 0.16]];
const ARC_CONTACTS = [35, 60, 82];
const ARC_STIFF = 3, ARC_LATERAL = 0.15;
const SHEAR_SAT = 4;
const SINK_PRESSURE = 80000;
const BELLY_Y = -0.15;
/**
 * Soil under the shoes: cohesion (Pa), friction, shear deformation modulus (m: how much slip
 * builds full grip) and how fast a spinning track digs. Grousers bite deep, so a dozer's track
 * grips far better than a tyre: about its own weight in pull on firm ground.
 */
const GROUND = {
  compact: { c: 16000, tanPhi: 0.8, K: 0.02, dig: 0.02 },
  loose: { c: 5000, tanPhi: 0.72, K: 0.03, dig: 0.06 },
  rock: { c: 0, tanPhi: 0.7, K: 0.01, dig: 0 },
};
/** Specific cutting resistance of native soil and of loose fill at the edge (Pa = N per m² of cut). */
const CUT_NATIVE = 28000, CUT_LOOSE = 3000;
/** The heap ahead of the blade dragged over the ground: friction × its weight (N per m³). */
const HEAP_N = 0.3 * 1600 * 9.81;

interface Contact {
  local: THREE.Vector3; dir: THREE.Vector3; tan: THREE.Vector3; bottom: boolean; side: number;
  jl: number; jt: number; prev: THREE.Vector3 | null; n: number;
}

export class Dozer {
  readonly name: string;
  readonly model: string;
  readonly travelLabel = 'TRACKS';
  readonly loadLabel = 'BLADE';
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  readonly totalMass: number;
  /** Rated blade load (m³): what the HUD's bar fills to. */
  readonly bucketCapacity: number;
  readonly shoePitch = 0.27;
  readonly swingSpeed = 0;
  /** The heap in front of the blade (m³, loose earth above the cutting edge). */
  load = 0;
  /** Native ground the blade has cut (m³). */
  moved = 0;
  /** Stones the blade has turned up. */
  stones = 0;
  cutting = false;
  relief = 0;
  debug: Record<string, number> = {};
  private bladeF = 0;

  j: Record<JointName, number> = { lift: 6 * DEG, pitch: 0, tilt: 0 };
  jv: Record<JointName, number> = { lift: 0, pitch: 0, tilt: 0 };
  private pose: DozerPose = { lift: 0, pitch: 0, tilt: 0 };
  private rig: DozerRig;
  private D: DozerGeometry;
  private joint: typeof JOINT;
  private TRAVEL: { maxSpeed: number; turnSpeed: number; ramp: number; decel: number; motorForce: number; brakeForce: number; stiffness: number;
    hold: number; beltMass: number; internal: number; lateral: number; power: number };
  private suspK: number; private suspC: number;
  private armForce: number;
  readonly bladeH: Bucket;
  private bladeBody: RAPIER.RigidBody;
  private bladeCollider: RAPIER.Collider;
  private contacts: Contact[] = [];
  private segLen = 0.4;
  private belt = [0, 0];
  private beltCmd = [0, 0];
  private beltTarget = [0, 0];
  private pl = [0, 0];
  private beltHold = [0, 0];
  private beltTravel = [0, 0];
  readonly slip = [0, 0];
  private cut: BladeCut = { loose: 0, native: 0, areaNative: 0, areaLoose: 0, heap: 0, onRock: 0, nx: 0, nz: 0, nv: 0 };
  private prevEdge = new THREE.Vector3();
  private prevPen = 0;
  /** Blade control: the edge's height above the machine's origin it holds while the lift key is off (null: not set). */
  private holdRef: number | null = null;
  private spillDebt = 0;
  /**
   * What the track rollers stand on: the ground and anything heavy (boulders, logs). Stones and
   * small things are pressed into the soil under 20-odd tonnes of machine rather than lifting it.
   */
  private rayFilter = (c: RAPIER.Collider) => {
    const b = c.parent();
    return !b || !b.isDynamic() || b.mass() > this.totalMass * 0.1;
  };
  private r = rng(4242);
  private v3 = new THREE.Vector3(); private v3b = new THREE.Vector3(); private q = new THREE.Quaternion();

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain,
              private grains: GranularSim, private stoneSrc: Stones, rig: DozerRig, x: number, z: number, yaw = 0) {
    this.rig = rig;
    const S = rig.spec;
    const D = this.D = dozerGeometry(S);
    this.name = S.name; this.model = S.model; this.bucketCapacity = S.capacity;
    this.armForce = S.armForce;
    this.joint = { ...JOINT, lift: { ...JOINT.lift, min: S.liftMin * DEG, max: S.liftMax * DEG } };
    const mass = S.frameMass + S.bladeMass + S.hull.reduce((m, h) => m + h.mass, 0);
    // Hydraulic/power-shift travel per track; the belt's stiffness and inertia scale with the machine.
    this.TRAVEL = {
      // Heavy: it gathers speed slowly and stops short (the hydrostatic drive brakes as the lever comes back).
      ...S.travel, ramp: 0.8, decel: 3.5,
      brakeForce: S.travel.motorForce * 1.6, stiffness: mass * 28, hold: mass * 19, beltMass: mass * 0.08,
      internal: 0.035, lateral: 1.0,
    };
    this.suspK = mass * SUSP_K_PER_KG; this.suspC = mass * SUSP_C_PER_KG;
    const y = terrain.heightAt(x, z) + D.ride + 0.25;
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.05).setAngularDamping(1.5).setCanSleep(false),
    );
    const vg = GROUPS.crawler;
    // The tracks touch the ground through the contacts in tracks(); these solids only stop the
    // machine sinking into the ground or what it drives onto. Track frames: long, nearly
    // frictionless capsules just clear of the ground, so on a crest they slide and ride up.
    const frameR = 0.3, frameY = -D.ride + 0.36 + frameR;
    const frameHalf = (D.idler.z - D.sprocket.z) / 2 - 0.25, frameZ = (D.idler.z + D.sprocket.z) / 2;
    for (const side of [-1, 1]) {
      world.createCollider(
        RAPIER.ColliderDesc.capsule(frameHalf, frameR).setRotation({ x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 })
          .setTranslation(side * D.halfSpan, frameY, frameZ).setMass(S.frameMass / 2)
          .setFriction(0.05).setCollisionGroups(vg), this.body);
    }
    const col = (desc: RAPIER.ColliderDesc, mass: number, groups = vg) =>
      world.createCollider(desc.setMass(mass).setFriction(0.4).setCollisionGroups(groups), this.body);
    for (const h of S.hull) {
      col(RAPIER.ColliderDesc.cuboid(...h.half).setTranslation(h.at[0], h.at[1] - S.ride, h.at[2] - S.zMid), h.mass);
    }
    // Mass only (the blade has its own collider).
    const bz = D.trunnion.z + D.pin.z;
    col(RAPIER.ColliderDesc.cuboid(D.bladeHalfW * 0.7, 0.5, 0.35).setTranslation(0, D.trunnion.y + D.pin.y + 0.3, bz), S.bladeMass, 0);
    this.totalMass = mass;

    // Track contacts along the bottom run, and round the idler's front and the sprocket's back.
    const I = D.idler, SP = D.sprocket, NB = 9;
    const z0 = SP.z + 0.2, z1 = I.z - 0.2;
    this.segLen = (z1 - z0) / (NB - 1);
    for (const side of [-1, 1]) {
      for (let k = 0; k < NB; k++) {
        this.contacts.push({ local: new THREE.Vector3(side * D.halfSpan, 0, z0 + (k * (z1 - z0)) / (NB - 1)), dir: new THREE.Vector3(0, -1, 0),
          tan: new THREE.Vector3(0, 0, 1), bottom: true, side, jl: 0, jt: 0, prev: null, n: 0 });
      }
      for (const [w, front] of [[I, 1], [SP, -1]] as const) {
        for (const deg of ARC_CONTACTS) {
          const a = deg * DEG;
          const dir = new THREE.Vector3(0, -Math.cos(a), front * Math.sin(a));
          const surf = new THREE.Vector3(side * D.halfSpan, w.y, w.z).addScaledVector(dir, w.r + 0.05);
          const tan = new THREE.Vector3(0, front * Math.sin(a), Math.cos(a));
          this.contacts.push({ local: surf.addScaledVector(dir, -D.ride), dir, tan, bottom: false, side, jl: 0, jt: 0, prev: null, n: 0 });
        }
      }
    }

    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.bladeH = grains.attachBucket(rig.blade, { open: true });
    this.bladeBody = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
    const hull = this.bladeH.hullPoints();
    this.bladeCollider = world.createCollider(
      (hull ? RAPIER.ColliderDesc.convexHull(hull) : null) ?? RAPIER.ColliderDesc.cuboid(D.bladeHalfW, 0.9, 0.3).setTranslation(0, 0.9, -0.2),
      this.bladeBody);
    this.bladeCollider.setCollisionGroups(GROUPS.tool);
    this.moveBladeBody();
    rig.blade.localToWorld(this.prevEdge.set(0, 0, 0.1));
  }

  get tools() { return [this.bladeH]; }
  get beltSpeeds() { return this.belt; }
  get speed() { const v = this.body.linvel(); return Math.hypot(v.x, v.z); }
  /** Fastest it travels (m/s), in its top gear. */
  get topSpeed() { return this.TRAVEL.maxSpeed; }

  step(dt: number, input: ExcavatorInput) {
    const saved = { ...this.j };
    const drive = (name: JointName, cmd: number) => {
      const J = this.joint[name];
      const target = this.j[name] + cmd * 10;
      const want = THREE.MathUtils.clamp((target - this.j[name]) * 6, -J.speed, J.speed);
      this.jv[name] += THREE.MathUtils.clamp(want - this.jv[name], -J.accel * dt, J.accel * dt);
      this.j[name] += this.jv[name] * dt;
      if (this.j[name] < J.min) { this.j[name] = J.min; this.jv[name] = 0; }
      if (this.j[name] > J.max) { this.j[name] = J.max; this.jv[name] = 0; }
    };
    drive('lift', this.bladeControl(input.boom, dt));
    drive('pitch', -input.bucket);
    drive('tilt', input.swing);
    this.relief = Math.max(0, this.relief - dt);

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.tracks(dt, input);
    let stall = this.propReaction(dt);
    stall = this.machineReaction(dt) || stall;
    const blade = this.bladeWork(dt);
    stall ||= blade.stall;
    this.cutting = blade.cutting;
    if (stall) {
      for (const k of ['lift', 'pitch', 'tilt'] as JointName[]) { this.j[k] = saved[k]; this.jv[k] *= 0.3; }
      this.relief = 0.15;
      this.syncVisual();
      this.root.updateMatrixWorld(true);
    }
    this.rig.blade.localToWorld(this.prevEdge.set(0, 0, 0.1));
    this.moveBladeBody();
  }

  /**
   * Automatic blade control (as on real dozers' grade control): with the lift key off, the blade
   * holds the cut depth it was left at below the native ground just ahead of it. So it follows
   * the lie of the land, and neither the machine pitching nor its tracks dropping into its own
   * cut drives the edge deeper (or lifts it out). And load control: when the tracks start to slip
   * under a cut, it eases the blade up until they bite again, so the machine keeps pushing
   * rather than spinning. The lift command to use.
   */
  private bladeControl(boom: number, dt: number): number {
    if (Math.abs(boom) > 0.05) { this.holdRef = null; return boom; }
    const ref = this.groundAhead();
    if (ref === null) { this.holdRef = null; return 0; }
    const h = this.prevEdge.y - ref;
    if (this.holdRef === null) { this.holdRef = h; return 0; }
    const slip = Math.max(this.slip[0], this.slip[1]);
    if (slip > 0.25 && this.cut.areaNative > 0.05 && this.speed < 1.2) this.holdRef += Math.min(0.3, (slip - 0.25) * 0.6) * dt;
    const err = h - this.holdRef;
    if (Math.abs(err) < 0.01) return 0;
    const arm = this.D.pin.length() + this.D.edge.length();
    // drive() turns a command into a joint rate of about 60× it (capped at the joint's speed).
    return THREE.MathUtils.clamp((-err / arm) * 5 / 60, -1, 1);
  }

  /** Native ground (under any loose earth) a little ahead of the blade's edge, across its width. */
  private groundAhead(): number | null {
    const T = this.terrain, e = this.prevEdge;
    const f = this.v3.set(0, 0, 1).applyQuaternion(this.root.quaternion).setY(0);
    if (f.lengthSq() < 1e-6) return null;
    f.normalize();
    const a = 0.9, w = this.D.bladeHalfW * 0.6;
    let sum = 0, n = 0;
    for (const o of [-w, 0, w]) {
      const x = e.x + f.x * a - f.z * o, z = e.z + f.z * a + f.x * o;
      if (!T.inBounds(x, z, 2)) continue;
      const i = T.index(Math.round(T.toGrid(x)), Math.round(T.toGrid(z)));
      sum += T.rock[i] + T.soil[i]; n++;
    }
    return n ? sum / n : null;
  }

  private moveBladeBody() {
    this.rig.blade.getWorldPosition(this.v3);
    this.rig.blade.getWorldQuaternion(this.q);
    this.bladeBody.setNextKinematicTranslation(this.v3);
    this.bladeBody.setNextKinematicRotation(this.q);
  }

  // ------------------------------------------------------------------ tracks

  private tracks(dt: number, input: ExcavatorInput) {
    const target = beltTargets(input, this.TRAVEL.maxSpeed, this.TRAVEL.turnSpeed, this.beltTarget);
    const travelling = Math.abs(input.throttle) > 0.02 || Math.abs(input.steer) > 0.02;
    rampBelts(target, this.beltCmd, this.belt, this.TRAVEL.ramp, this.TRAVEL.decel, dt);

    const t = this.body.translation(), r = this.body.rotation();
    const pos = new THREE.Vector3(t.x, t.y, t.z);
    const rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot);
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot);
    const right = new THREE.Vector3(-1, 0, 0).applyQuaternion(rot);
    const area = this.D.shoeW * this.segLen;

    const st = this.contacts.map((ct) => {
      const origin = ct.local.clone().applyQuaternion(rot).add(pos);
      const dir = ct.dir.clone().applyQuaternion(rot), tan = ct.tan.clone().applyQuaternion(rot);
      const pv = ct.prev ? origin.clone().sub(ct.prev).divideScalar(dt) : new THREE.Vector3();
      ct.prev = origin.clone();
      // The ground straight from the height grid (always current: the physics collider only
      // catches up with digging a few times a second, and the tracks would feel every catch-up as
      // a jolt); anything heavy standing on it through a ray.
      const hitProp = this.world.castRay(new RAPIER.Ray(origin, dir), RAY_LEN, true, undefined, GROUPS.propQuery, undefined, this.body, this.rayFilter);
      const dGround = this.groundRay(origin, dir, fwd, right, ct.bottom);
      const dist = Math.min(hitProp ? hitProp.timeOfImpact : RAY_LEN, dGround);
      const hit = dist < RAY_LEN;
      const point = origin.clone().addScaledVector(dir, dist);
      const compression = this.D.ride - dist;
      const k = ct.bottom ? 1 : ARC_STIFF;
      const normal = hit && compression > 0 ? Math.max(0, k * (this.suspK * compression + this.suspC * pv.dot(dir))) : 0;
      ct.n = normal;
      const soil = this.groundAt(point);
      return { ct, point, normal, dir, tan, prop: hitProp && hitProp.timeOfImpact <= dGround ? hitProp.collider : null, vf: pv.dot(tan), vl: pv.dot(right), fmax: soil.c * area + normal * soil.tanPhi, K: soil.K, soil, fl: 0, ft: 0 };
    });

    const SUB = 8, h = dt / SUB;
    const sideLoad = [0, 0];
    for (const c of st) sideLoad[c.ct.side > 0 ? 0 : 1] += c.normal;
    for (let sub = 0; sub < SUB; sub++) {
      const ground = [0, 0];
      for (const c of st) {
        const si = c.ct.side > 0 ? 0 : 1;
        if (c.normal <= 0) { c.ct.jl = 0; c.ct.jt = 0; continue; }
        const slipL = this.belt[si] - c.vf, slipT = -c.vl;
        c.ct.jl += slipL * h; c.ct.jt += slipT * h;
        let m = Math.hypot(c.ct.jl, c.ct.jt) / c.K;
        if (m > SHEAR_SAT) { const k = SHEAR_SAT / m; c.ct.jl *= k; c.ct.jt *= k; m = SHEAR_SAT; }
        let fl = 0, ft = 0;
        const lat = c.ct.bottom ? this.TRAVEL.lateral : ARC_LATERAL;
        if (m > 1e-9) {
          const mag = c.fmax * (1 - Math.exp(-m));
          fl = (mag * (c.ct.jl / c.K)) / m;
          ft = (lat * mag * (c.ct.jt / c.K)) / m;
          if (m < SHEAR_SAT) {
            const cd = (0.1 * c.fmax) / c.K;
            fl += cd * slipL; ft += lat * cd * slipT;
            const lim = Math.hypot(fl, ft / lat) / c.fmax;
            if (lim > 1) { fl /= lim; ft /= lim; }
          }
        }
        if (c.ct.bottom) { plough(c.normal, slipL, slipT, this.pl); fl += this.pl[0]; ft += this.pl[1]; }
        c.fl += fl / SUB; c.ft += ft / SUB;
        ground[si] += fl;
      }
      for (let si = 0; si < 2; si++) {
        const v = this.belt[si];
        const fMax = travelling ? Math.min(this.TRAVEL.motorForce, this.TRAVEL.power / Math.max(Math.abs(v), 0.4)) : this.TRAVEL.brakeForce;
        const e = this.beltCmd[si] - v;
        this.beltHold[si] = THREE.MathUtils.clamp(this.beltHold[si] + e * h, -fMax / this.TRAVEL.hold, fMax / this.TRAVEL.hold);
        const motor = THREE.MathUtils.clamp(this.TRAVEL.stiffness * e + this.TRAVEL.hold * this.beltHold[si], -fMax, fMax);
        const internal = this.TRAVEL.internal * sideLoad[si] * Math.tanh(v / 0.05);
        this.belt[si] += ((motor - internal - ground[si]) / this.TRAVEL.beltMass) * h;
      }
    }
    for (let si = 0; si < 2; si++) this.beltTravel[si] += this.belt[si] * dt;

    const slipSum = [0, 0], slipN = [0, 0];
    // Each track's print, laid from the middle of its bearing length.
    const px = [0, 0], pz = [0, 0], pn = [0, 0];
    for (const c of st) {
      if (c.normal <= 0) continue;
      const si = c.ct.side > 0 ? 0 : 1;
      const f = c.dir.clone().multiplyScalar(-c.normal).addScaledVector(c.tan, c.fl).addScaledVector(right, c.ft);
      pressProp(c.prop, f, c.point);
      this.body.applyImpulseAtPoint(f.multiplyScalar(dt), c.point, true);
      const vb = this.belt[si];
      const slipSpeed = Math.abs(vb - c.vf);
      slipSum[si] += slipSpeed / Math.max(Math.abs(vb), Math.abs(c.vf), 0.1);
      slipN[si]++;
      if (!c.ct.bottom) continue;
      if (Math.abs(c.vf) > 0.05 || Math.abs(vb) > 0.05) {
        this.terrain.trample(c.point.x, c.point.z);
        px[si] += c.point.x; pz[si] += c.point.z; pn[si]++;
        if (c.soil.loose <= 0.06) rutGround(this.terrain, c.point, c.tan, this.D.shoeW, this.segLen, c.normal, dt);
      }
      this.workGround(c.point, c.soil, slipSpeed, vb - c.vf, fwd, right, c.normal, area, dt);
    }
    for (let si = 0; si < 2; si++) this.slip[si] = slipN[si] ? Math.min(1, slipSum[si] / slipN[si]) : 0;
    for (let si = 0; si < 2; si++) if (pn[si]) trackPrint(this.terrain, `${this.body.handle}:t${si}`, px[si] / pn[si], pz[si] / pn[si], this.D.shoeW);
    this.belly(pos, rot, fwd, right, up);
    this.clearTrackPaths(pos, rot, fwd, right, up, dt);
    this.steady(up);
  }

  /**
   * Loose earth slumping into the tracks' way (off the heap's ends, round the blade's corners) is
   * shoved out sideways by the track's front as it rolls on, into the windrow beside the machine,
   * so the machine keeps running level on the ground it is cutting instead of climbing its own
   * spill. Fill much thicker than that (a ramp or a pile driven onto on purpose) is climbed.
   */
  private clearTrackPaths(pos: THREE.Vector3, rot: THREE.Quaternion, fwd: THREE.Vector3, right: THREE.Vector3, up: THREE.Vector3, dt: number) {
    const tr = this.terrain, D = this.D;
    if (up.y < 0.7) return;
    const v = this.body.linvel(), vf = v.x * fwd.x + v.z * fwd.z;
    if (Math.abs(vf) < 0.05) return;
    const dir = Math.sign(vf);
    // The ground the tracks stand on: their bottom run's height.
    const bottomY = pos.y - D.ride * up.y;
    const p = this.v3b;
    const z0 = dir > 0 ? D.idler.z - 0.3 : D.sprocket.z + 0.3;
    const reach = dir > 0 ? Math.max(1.2, D.trunnion.z + D.pin.z - D.idler.z) : 1.2;
    const maxVol = (0.4 + 1.2 * Math.abs(vf)) * dt;
    for (const side of [-1, 1]) {
      for (let a = 0; a <= reach; a += 0.35) {
        p.set(side * D.halfSpan, 0, z0 + dir * a).applyQuaternion(rot).add(pos);
        if (!tr.inBounds(p.x, p.z, 3)) continue;
        const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
        const loose = tr.loose[i] ?? 0;
        if (loose < 0.05) continue;
        const native = tr.rock[i] + tr.soil[i];
        const top = native + loose;
        // Only fill a track would ride up onto: above the run it is on, and not a deliberate ramp.
        if (top < bottomY + 0.04 || top > bottomY + 1.1) continue;
        const floor = Math.max(native + 0.02, bottomY);
        const got = tr.cut(p.x, p.z, fwd.x, fwd.z, D.shoeW / 2 + 0.12, 0.2, floor, maxVol);
        if (got <= 0) continue;
        const off = D.shoeW / 2 + 0.6 + this.r() * 0.6;
        tr.depositAt(p.x - right.x * off * side + fwd.x * dir * 0.2, p.z - right.z * off * side + fwd.z * dir * 0.2, got);
      }
    }
  }

  /**
   * A dozer's weight and stiff undercarriage: it does not hop or bounce. Bumps under the tracks
   * and the ground's collider catching up with fresh spill cannot throw it about.
   */
  private steady(up: THREE.Vector3) {
    const v = this.body.linvel(), w = this.body.angvel();
    let changed = false;
    if (v.y > 1.2) { v.y = 1.2; changed = true; }
    if (changed) this.body.setLinvel(v, true);
    // Pitch and roll rates (about horizontal axes), not turning.
    const wy = w.x * up.x + w.y * up.y + w.z * up.z;
    const hx = w.x - up.x * wy, hy = w.y - up.y * wy, hz = w.z - up.z * wy;
    const hm = Math.hypot(hx, hy, hz), lim = 0.9;
    if (hm > lim) {
      const k = lim / hm;
      this.body.setAngvel({ x: up.x * wy + hx * k, y: up.y * wy + hy * k, z: up.z * wy + hz * k }, true);
    }
  }

  /**
   * Distance along a roller's ray (from `o` along `d`, at most RAY_LEN) to the ground, from the
   * height grid. A shoe is a stiff steel plate: under the bottom run the ground is felt as the
   * average over the shoe's footprint, so the machine rides over clods and ruts rather than
   * dropping into every one.
   */
  private groundRay(o: THREE.Vector3, d: THREE.Vector3, fwd: THREE.Vector3, right: THREE.Vector3, bottom: boolean): number {
    const T = this.terrain;
    if (!T.inBounds(o.x, o.z, 2)) return RAY_LEN;
    if (bottom && d.y < -0.5) {
      const a = this.segLen * 0.35, w = this.D.shoeW * 0.35;
      // Where the ray meets the ground, near enough (the machine is never tipped far on its tracks).
      const cx = o.x + d.x * this.D.ride, cz = o.z + d.z * this.D.ride;
      let h = 0;
      for (const [u, v, k] of FOOT) h += k * T.heightAt(cx + fwd.x * u * a + right.x * v * w, cz + fwd.z * u * a + right.z * v * w);
      const t = (o.y - h) / -d.y;
      return t < 0 ? 0 : Math.min(t, RAY_LEN);
    }
    // Round the idler and sprocket: march down the ray, then close in on the crossing.
    const above = (t: number) => o.y + d.y * t - T.heightAt(o.x + d.x * t, o.z + d.z * t);
    if (above(0) <= 0) return 0;
    let t0 = 0, t1 = -1;
    for (let t = 0.06; t <= RAY_LEN + 1e-6; t += 0.06) { if (above(t) <= 0) { t1 = t; break; } t0 = t; }
    if (t1 < 0) return RAY_LEN;
    for (let k = 0; k < 6; k++) { const m = (t0 + t1) / 2; if (above(m) > 0) t0 = m; else t1 = m; }
    return (t0 + t1) / 2;
  }

  /** The belly between the tracks ploughs loose fill aside rather than being held up by it. */
  private belly(pos: THREE.Vector3, rot: THREE.Quaternion, fwd: THREE.Vector3, right: THREE.Vector3, up: THREE.Vector3) {
    const tr = this.terrain;
    if (up.y < 0.5) return;
    const p = this.v3b, carW = 0.62;
    for (const lz of [-1.6, -0.8, 0, 0.8, 1.6]) {
      for (const lx of [-0.5, 0.5]) {
        p.set(lx * carW, BELLY_Y, lz).applyQuaternion(rot).add(pos);
        if (!tr.inBounds(p.x, p.z, 3)) continue;
        const ground = tr.heightAt(p.x, p.z);
        if (ground < p.y - 0.02) continue;
        const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
        const loose = tr.loose[i] ?? 0;
        const floor = Math.max(p.y - 0.06, ground - loose);
        if (floor >= ground - 0.005) continue;
        const got = tr.cut(p.x, p.z, fwd.x, fwd.z, carW * 0.5, 0.45, floor, 0.4);
        if (got <= 0) continue;
        const off = (this.D.halfSpan + this.D.shoeW / 2 + 0.35) * Math.sign(lx || 1);
        tr.depositAt(p.x - right.x * off, p.z - right.z * off, got);
      }
    }
  }

  private groundAt(p: THREE.Vector3) {
    const tr = this.terrain;
    if (!tr.inBounds(p.x, p.z, 1)) return { ...GROUND.compact, loose: 0 };
    const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
    const loose = tr.loose[i] ?? 0, soil = tr.soil[i] ?? 0;
    if (loose + soil < 0.03) return { ...GROUND.rock, loose };
    if (loose > 0.12) return { ...GROUND.loose, loose };
    return { ...GROUND.compact, loose };
  }

  /** Ruts in loose fill, and a spinning track digging in and throwing earth back. */
  private workGround(p: THREE.Vector3, g: { loose: number; dig: number }, slipSpeed: number, slipDir: number,
                     fwd: THREE.Vector3, right: THREE.Vector3, normal: number, area: number, dt: number) {
    const tr = this.terrain;
    if (!tr.inBounds(p.x, p.z, 3)) return;
    const ground = tr.heightAt(p.x, p.z);
    if (g.loose > 0.06 && normal > 0) {
      const press = Math.min(1, normal / area / SINK_PRESSURE);
      const vol = Math.min((g.loose - 0.06) * area, 0.05 * press * dt * area);
      const got = tr.cut(p.x, p.z, fwd.x, fwd.z, this.D.shoeW / 2, this.segLen / 2, ground - (g.loose - 0.06), vol);
      if (got > 0) {
        const off = this.D.shoeW / 2 + 0.3;
        tr.depositAt(p.x + right.x * off, p.z + right.z * off, got / 2);
        tr.depositAt(p.x - right.x * off, p.z - right.z * off, got / 2);
      }
    }
    // Spinning: the grousers scuff loose fill out behind; firm ground they only polish.
    if (slipSpeed > 0.35 && g.dig > 0 && g.loose > 0.02) {
      const vol = g.dig * area * (slipSpeed - 0.35) * dt;
      const got = tr.cut(p.x, p.z, fwd.x, fwd.z, this.D.shoeW / 2, this.segLen / 2, Math.max(ground - 0.1, ground - g.loose), vol);
      if (got > 0) {
        const back = -Math.sign(slipDir) * (0.8 + this.r() * 0.6);
        tr.depositAt(p.x + fwd.x * back, p.z + fwd.z * back, got);
      }
    }
  }

  // ------------------------------------------------------------------ blade

  /**
   * The blade on the ground: cut and shove (Terrain.bladeCut), feel it, turn up stones and let
   * clods tumble off the heap. Returns whether the cylinders stall (edge pressed into rock, or
   * driven down into firm ground with the machine standing).
   */
  private bladeWork(dt: number): { stall: boolean; cutting: boolean } {
    const T = this.terrain, B = this.rig.blade, D = this.D;
    const idt = 1 / Math.max(dt, 1e-4);
    const edge = B.localToWorld(new THREE.Vector3(0, 0, 0.1));
    const vel = edge.clone().sub(this.prevEdge).multiplyScalar(idt);
    const left = B.localToWorld(new THREE.Vector3(D.bladeHalfW, 0, 0.1));
    const rightP = B.localToWorld(new THREE.Vector3(-D.bladeHalfW, 0, 0.1));
    const top = B.localToWorld(new THREE.Vector3(0, D.bladeH, 0)).y;
    // Forward: the blade's facing, flat.
    const f = new THREE.Vector3(0, 0, 1).transformDirection(B.matrixWorld).setY(0);
    if (f.lengthSq() < 1e-6) return { stall: false, cutting: false };
    f.normalize();
    const sx = -f.z, sz = f.x;
    const sL = (left.x - edge.x) * sx + (left.z - edge.z) * sz, sR = (rightP.x - edge.x) * sx + (rightP.z - edge.z) * sz;
    const slope = Math.abs(sL - sR) > 1e-3 ? (left.y - rightP.y) / (sL - sR) : 0;
    const vf = vel.x * f.x + vel.z * f.z;
    const out = this.cut;
    const ground = T.inBounds(edge.x, edge.z, 6) ? T.heightAt(edge.x, edge.z) : -1e9;
    if (edge.y > ground + 2.5 || !T.inBounds(edge.x, edge.z, 6)) {
      out.heap = 0; this.load = 0;
      return { stall: false, cutting: false };
    }
    T.bladeCut(edge.x, edge.z, f.x, f.z, D.bladeHalfW, 0.55, edge.y, slope, top, vf < -0.03 ? -1 : 1, out);
    this.load = out.heap;
    this.moved += out.native;
    let stall = false;
    // The blade's push comes back through the push arms into the track frames: there it acts.
    const arms = this.root.localToWorld(this.D.trunnion.clone());

    // What the machine feels: the edge cutting, and the heap dragged along (forward only).
    if (vf > 0.01) {
      const ramp = Math.min(1, vf / 0.15);
      const F = (CUT_NATIVE * out.areaNative + CUT_LOOSE * out.areaLoose) * ramp + HEAP_N * out.heap * Math.min(1, vf / 0.25);
      this.bladeF = F;
      this.body.applyImpulseAtPoint({ x: -f.x * F * dt, y: 0, z: -f.z * F * dt }, arms, true);
    } else if (vf < -0.01 && out.loose > 0) {
      // Back-dragging: the back of the blade smears loose earth along.
      const F = HEAP_N * 0.3 * out.loose * idt * 0.5;
      this.body.applyImpulseAtPoint({ x: f.x * Math.min(F, 60000) * dt, y: 0, z: f.z * Math.min(F, 60000) * dt }, arms, true);
    }
    // Driven down into firm ground standing still: the cylinders stall and the blade bears on it.
    const vy = vel.y;
    if (this.jv.lift < -0.01 && vy < -0.05 && out.areaNative > 0.12 && vf < 0.25) {
      stall = true;
      const Fb = Math.min(0.55 * this.totalMass * 9.81, (-vy - 0.05) * 600000 + 0.2 * this.totalMass * 9.81);
      this.body.applyImpulseAtPoint({ x: 0, y: Fb * dt, z: 0 }, edge, true);
    }
    // Rock under the edge: it cannot cut it; the cylinders bear on it and the machine stops.
    const pen = out.onRock;
    if (pen > 0) {
      // Rock just under the edge bears it up; a rock face in front stops it.
      const up = Math.min(Math.min(pen, 0.15) * 2500000, this.armForce);
      const back = vf > 0 ? Math.min(pen * 4000000, this.armForce * 1.5) : 0;
      this.body.applyImpulseAtPoint({ x: 0, y: up * dt * this.liftable(), z: 0 }, edge, true);
      this.body.applyImpulseAtPoint({ x: -f.x * back * dt, y: 0, z: -f.z * back * dt }, arms, true);
      if (pen > 0.04 && pen > this.prevPen + 1e-4) stall = true;
    }
    this.prevPen = pen;

    // Stones in the soil the edge cut: out onto the heap.
    if (out.nv > 0) {
      const n = this.stoneSrc.due(out.nx / out.nv, out.nz / out.nv, out.nv);
      for (let k = 0; k < n; k++) {
        const size = this.stoneSrc.size();
        const s = (this.r() * 2 - 1) * (D.bladeHalfW - 0.3);
        const a = 0.45 + size + this.r() * 0.4;
        this.stone(edge.x + f.x * a + sx * s, edge.z + f.z * a + sz * s, size, f, Math.max(0, vf));
      }
    }
    // Clods breaking off the heap's crest and rolling down its face.
    if (vf > 0.15 && out.heap > 0.4) {
      this.spillDebt += Math.min(1.5, out.heap / 4) * vf * 24 * dt;
      while (this.spillDebt >= 1) {
        this.spillDebt -= 1;
        const s = (this.r() * 2 - 1) * (D.bladeHalfW - 0.3);
        const a = 0.35 + this.r() * 0.7;
        const x = edge.x + f.x * a + sx * s, z = edge.z + f.z * a + sz * s;
        const ix = Math.round(T.toGrid(x)), iz = Math.round(T.toGrid(z)), i = T.index(ix, iz);
        if (T.loose[i] * T.cellArea < GRAIN_VOL * 1.5) continue;
        const h = T.heightAt(x, z);
        if (h < edge.y + 0.5) continue; // only off a real heap
        if (!this.grains.spill(x, h + GRAIN_R * 1.3, z, f.x * (vf + 0.5 + this.r() * 0.6), 0.3 + this.r() * 0.5, f.z * (vf + 0.5 + this.r() * 0.6))) break;
        T.take(ix, iz, GRAIN_VOL / T.cellArea);
      }
    }
    this.debug = { F: this.bladeF, vf, areaNative: out.areaNative, areaLoose: out.areaLoose, heap: out.heap, cutN: out.native, cutL: out.loose, pen, edgeY: edge.y, ground };
    return { stall, cutting: out.native + out.loose > 0.002 || pen > 0 };
  }

  /** A stone of `size` turned up at (x, z): out on top of whatever is there, moving with the blade. */
  private stone(x: number, z: number, size: number, f: THREE.Vector3, v: number) {
    const T = this.terrain;
    if (!T.inBounds(x, z, 4)) return;
    const y = T.heightAt(x, z) + size * 1.05;
    const kick = v + 0.3 + this.r() * 0.5;
    if (this.stoneSrc.spawn(x, y, z, size, f.x * kick, 0.6 + this.r() * 0.6, f.z * kick)) this.stones++;
  }

  /** How much more the cylinders may lever the machine (1 level with the ground … 0 at 18° off it). */
  private liftable() {
    const r = this.body.rotation(), t = this.body.translation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    const T = this.terrain, e = 3;
    const n = new THREE.Vector3(T.heightAt(t.x - e, t.z) - T.heightAt(t.x + e, t.z), 2 * e, T.heightAt(t.x, t.z - e) - T.heightAt(t.x, t.z + e)).normalize();
    return THREE.MathUtils.clamp(1 - Math.acos(THREE.MathUtils.clamp(up.dot(n), -1, 1)) / 0.31, 0, 1);
  }

  /** Boulders and logs the blade pushes push back, through its cylinders (capped: relief valves). */
  private propReaction(dt: number): boolean {
    const imp = new THREE.Vector3(), at = new THREE.Vector3();
    let n = 0;
    this.world.contactPairsWith(this.bladeCollider, (other) => {
      this.world.contactPair(this.bladeCollider, other, (m, flipped) => {
        const nn = m.normal(), sgn = flipped ? -1 : 1;
        for (let i = 0; i < m.numSolverContacts(); i++) {
          const j = m.contactImpulse(i), p = m.solverContactPoint(i);
          if (!p || j <= 0) continue;
          imp.x -= nn.x * j * sgn; imp.y -= nn.y * j * sgn; imp.z -= nn.z * j * sgn;
          at.add(p as THREE.Vector3); n++;
        }
      });
    });
    if (imp.lengthSq() < 1e-6 || !n) return false;
    return this.toolReaction(imp.divideScalar(Math.max(dt, 1e-4)), at.divideScalar(n), dt);
  }

  /** The blade meeting another machine pushes it, up to what the cylinders give. */
  private machineReaction(dt: number): boolean {
    if (!this.push) {
      this.pushShapes = [{ key: 'blade', shape: this.bladeCollider.shape, pos: new THREE.Vector3(), rot: new THREE.Quaternion() }];
      this.push = new ToolPush(this.world, this.armForce, [this.body, this.bladeBody]);
    }
    this.rig.blade.getWorldPosition(this.pushShapes[0].pos);
    this.rig.blade.getWorldQuaternion(this.pushShapes[0].rot);
    const r = this.push.step(this.pushShapes, dt);
    if (r.force.lengthSq() < 1e-6) return false;
    return this.toolReaction(r.force, r.at, dt) || r.stall;
  }
  private pushShapes: PushShape[] = [];
  private push: ToolPush | null = null;

  /**
   * What the blade meets (a boulder, another machine) pushes back on the machine. The push along
   * the ground comes through the push arms into the track frames, on the machine's centre line,
   * so a rock caught at one end of the blade or under its edge neither levers the machine up nor
   * slews it round; only what bears up on the blade lifts it, at the blade, up to a third of its
   * weight (and less the more it is already tipped).
   */
  private toolReaction(force: THREE.Vector3, at: THREE.Vector3, dt: number): boolean {
    const f = force.length();
    let stall = false;
    if (f > this.armForce) { force.multiplyScalar(this.armForce / f); stall = true; }
    const arms = this.root.localToWorld(this.D.trunnion.clone());
    this.body.applyImpulseAtPoint({ x: force.x * dt, y: 0, z: force.z * dt }, arms, true);
    const up = THREE.MathUtils.clamp(force.y, -0.15 * this.totalMass * 9.81, 0.33 * this.totalMass * 9.81) * this.liftable();
    this.body.applyImpulseAtPoint({ x: 0, y: up * dt, z: 0 }, at, true);
    return stall;
  }

  // ------------------------------------------------------------------ visuals

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const P = this.pose;
    P.lift = this.j.lift; P.pitch = this.j.pitch; P.tilt = this.j.tilt;
    this.rig.pose(P);
  }

  updateVisual() {
    this.syncVisual();
    this.rig.tracks(this.beltTravel);
    this.root.updateMatrixWorld(true);
  }

  resetContacts() {
    for (const c of this.contacts) { c.prev = null; c.jl = 0; c.jt = 0; }
    this.belt = [0, 0]; this.beltCmd = [0, 0]; this.beltHold = [0, 0];
    this.prevPen = 0;
    this.holdRef = null;
  }
}
