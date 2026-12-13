import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bucket, GRAIN_VOL, GRAIN_R } from './granular';
import { Terrain, BladeCut } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { ToolPush, PushShape } from './machineContact';
import type { ExcavatorInput } from './excavator';
import type { Boulders } from './scenery';
import { DOZER, type DozerRig, type DozerPose } from './dozerModel';
import { rng } from './noise';

/**
 * Crawler dozer, ~50 t, with a 4.4 m semi-U blade and a single-shank ripper.
 *
 * Tracks: as the excavator's (each a hydraulic belt gripping through soil shear, contacts along
 * the bottom run and round the idler and sprocket), stronger, faster and with the power of a big
 * dozer's engine, so pushing a full blade it slows and, past what the ground holds, spins.
 *
 * The blade works the ground directly (Terrain.bladeCut): whatever stands above its cutting edge
 * is shoved ahead, where it piles up into a heap that rides in front of the blade, slumps at its
 * angle of repose, spills off the ends into windrows and, overfilled, over the top. The machine
 * feels it: the edge cutting native soil (by its cross-section), loose fill, and the heap's weight
 * dragged over the ground. Bedrock stops the edge; the ripper breaks it into rubble.
 *
 * Native ground holds stones: the blade and ripper turn them up as loose boulders that ride the
 * heap, tumble down its face and roll off its sides, and that the blade shoves like any other.
 * Clods break off the heap's crest and roll down its front.
 */
const DEG = Math.PI / 180;
const MASS = { frames: 14000, carbody: 16000, hood: 9000, cab: 4000, blade: 6500, ripper: 4000 };
/** Joints: range, speed (per second), acceleration (see DozerPose). */
const JOINT = {
  lift: { min: -10 * DEG, max: 26 * DEG, speed: 14 * DEG, accel: 60 * DEG },
  pitch: { min: -10 * DEG, max: 12 * DEG, speed: 10 * DEG, accel: 40 * DEG },
  tilt: { min: -8 * DEG, max: 8 * DEG, speed: 7 * DEG, accel: 30 * DEG },
  ripper: { min: 0, max: 1, speed: 0.4, accel: 1.5 },
};
type JointName = keyof typeof JOINT;
/** Hydraulic/power-shift travel for a ~50 t dozer (per track): ~11 km/h top, ~300 kN at a crawl. */
const TRAVEL = {
  maxSpeed: 3.0, turnSpeed: 1.0, ramp: 1.1,
  motorForce: 280000, brakeForce: 450000, stiffness: 1600000, hold: 1100000, beltMass: 4500,
  internal: 0.035, lateral: 0.8,
  power: 140000, // W per track at the sprocket
};
/** Track contacts: suspension per bottom contact (the frame is near-rigid, the soil gives). */
const SUSP_K = 240000, SUSP_C = 33000;
const RAY_LEN = 0.95;
const ARC_CONTACTS = [35, 60, 82];
const ARC_STIFF = 3, ARC_LATERAL = 0.15;
const SHEAR_SAT = 4;
const SINK_PRESSURE = 80000;
const BELLY_Y = -0.15;
const GROUND = {
  compact: { c: 9000, tanPhi: 0.65, K: 0.035, dig: 0.02 },
  loose: { c: 2500, tanPhi: 0.62, K: 0.05, dig: 0.06 },
  rock: { c: 0, tanPhi: 0.6, K: 0.01, dig: 0 },
};
/** Specific cutting resistance of native soil and of loose fill at the edge (Pa = N per m² of cut). */
const CUT_NATIVE = 120000, CUT_LOOSE = 15000;
/** The heap ahead of the blade dragged over the ground: friction × its weight (N per m³). */
const HEAP_N = 0.6 * 1700 * 9.81;
/** Most the cylinders push the blade with against rock, a boulder or another machine (N). */
const ARM_FORCE = 420000;
/** Ripper shank: draft in native soil per metre of depth (N/m), and on rock at full bite (N). */
const RIP_N = 260000, RIP_ROCK = 330000;
/** Deepest the shank bites into rock (m below its surface). */
const RIP_ROCK_MAX = 0.6;
/** Stones turned up per m³ of native soil cut: deep soil, and soil near the rock. */
const STONES_DEEP = 0.45, STONES_ROCKY = 1.4;
/** Boulders per m³ of rock the ripper breaks. */
const STONES_RIPPED = 2.2;

interface Contact {
  local: THREE.Vector3; dir: THREE.Vector3; tan: THREE.Vector3; bottom: boolean; side: number;
  jl: number; jt: number; prev: THREE.Vector3 | null; n: number;
}

export class Dozer {
  readonly name = 'BULLDOZER';
  readonly model = 'DZ-50';
  readonly travelLabel = 'TRACKS';
  readonly loadLabel = 'BLADE';
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  readonly totalMass: number;
  /** Rated blade load (m³): what the HUD's bar fills to. */
  readonly bucketCapacity = 13;
  readonly shoePitch = 0.27;
  readonly swingSpeed = 0;
  /** The heap in front of the blade (m³, loose earth above the cutting edge). */
  load = 0;
  /** Native ground the blade has cut (m³). */
  moved = 0;
  /** Native ground loosened and rock broken by the ripper (m³). */
  ripped = 0;
  /** Stones the blade and ripper have turned up. */
  stones = 0;
  cutting = false;
  relief = 0;
  debug: Record<string, number> = {};

  j: Record<JointName, number> = { lift: 6 * DEG, pitch: 0, tilt: 0, ripper: 0 };
  jv: Record<JointName, number> = { lift: 0, pitch: 0, tilt: 0, ripper: 0 };
  private pose: DozerPose = { lift: 0, pitch: 0, tilt: 0, ripper: 0 };
  private rig: DozerRig;
  readonly bladeH: Bucket;
  private bladeBody: RAPIER.RigidBody;
  private bladeCollider: RAPIER.Collider;
  private contacts: Contact[] = [];
  private segLen = 0.4;
  private belt = [0, 0];
  private beltCmd = [0, 0];
  private beltHold = [0, 0];
  private beltTravel = [0, 0];
  readonly slip = [0, 0];
  private cut: BladeCut = { loose: 0, native: 0, areaNative: 0, areaLoose: 0, heap: 0, onRock: 0, nx: 0, nz: 0, nv: 0 };
  private prevEdge = new THREE.Vector3();
  private prevPen = 0;
  private stoneDebt = 0;
  private ripDebt = 0;
  private spillDebt = 0;
  private r = rng(4242);
  private v3 = new THREE.Vector3(); private v3b = new THREE.Vector3(); private q = new THREE.Quaternion();

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain,
              private grains: GranularSim, private boulders: Boulders, rig: DozerRig, x: number, z: number, yaw = 0) {
    this.rig = rig;
    const D = DOZER;
    const y = terrain.heightAt(x, z) + D.ride + 0.25;
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.05).setAngularDamping(0.6).setCanSleep(false),
    );
    const vg = GROUPS.vehicle;
    // The tracks touch the ground through the contacts in tracks(); these solids only stop the
    // machine sinking into the ground or what it drives onto. Track frames: long, nearly
    // frictionless capsules just clear of the ground, so on a crest they slide and ride up.
    const frameR = 0.3, frameY = -D.ride + 0.36 + frameR;
    const frameHalf = (D.idler.z - D.sprocket.z) / 2 - 0.25, frameZ = (D.idler.z + D.sprocket.z) / 2;
    for (const side of [-1, 1]) {
      world.createCollider(
        RAPIER.ColliderDesc.capsule(frameHalf, frameR).setRotation({ x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 })
          .setTranslation(side * D.halfSpan, frameY, frameZ).setMass(MASS.frames / 2)
          .setFriction(0.05).setCollisionGroups(vg), this.body);
    }
    const col = (desc: RAPIER.ColliderDesc, mass: number, groups = vg) =>
      world.createCollider(desc.setMass(mass).setFriction(0.4).setCollisionGroups(groups), this.body);
    col(RAPIER.ColliderDesc.roundCuboid(0.62, 0.22, 2.0, 0.08).setTranslation(0, 0.18, 0.05), MASS.carbody);
    col(RAPIER.ColliderDesc.cuboid(0.8, 0.55, 1.05).setTranslation(0, 1.0, 1.35), MASS.hood);
    col(RAPIER.ColliderDesc.cuboid(0.92, 1.05, 1.15).setTranslation(0, 1.5, -0.85), MASS.cab);
    // Mass only (the blade has its own collider; the ripper rides clear of things).
    col(RAPIER.ColliderDesc.cuboid(1.5, 0.6, 0.4).setTranslation(0, 0.1, 3.0), MASS.blade, 0);
    col(RAPIER.ColliderDesc.cuboid(0.6, 0.6, 0.4).setTranslation(0, 0.3, -2.9), MASS.ripper, 0);
    this.totalMass = Object.values(MASS).reduce((s, m) => s + m, 0);

    // Track contacts along the bottom run, and round the idler's front and the sprocket's back.
    const I = D.idler, S = D.sprocket, NB = 9;
    const z0 = S.z + 0.2, z1 = I.z - 0.2;
    this.segLen = (z1 - z0) / (NB - 1);
    for (const side of [-1, 1]) {
      for (let k = 0; k < NB; k++) {
        this.contacts.push({ local: new THREE.Vector3(side * D.halfSpan, 0, z0 + (k * (z1 - z0)) / (NB - 1)), dir: new THREE.Vector3(0, -1, 0),
          tan: new THREE.Vector3(0, 0, 1), bottom: true, side, jl: 0, jt: 0, prev: null, n: 0 });
      }
      for (const [w, front] of [[I, 1], [S, -1]] as const) {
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

  step(dt: number, input: ExcavatorInput) {
    const saved = { ...this.j };
    const drive = (name: JointName, cmd: number) => {
      const J = JOINT[name];
      const target = this.j[name] + cmd * 10;
      const want = THREE.MathUtils.clamp((target - this.j[name]) * 6, -J.speed, J.speed);
      this.jv[name] += THREE.MathUtils.clamp(want - this.jv[name], -J.accel * dt, J.accel * dt);
      this.j[name] += this.jv[name] * dt;
      if (this.j[name] < J.min) { this.j[name] = J.min; this.jv[name] = 0; }
      if (this.j[name] > J.max) { this.j[name] = J.max; this.jv[name] = 0; }
    };
    drive('lift', input.boom);
    drive('pitch', -input.bucket);
    drive('tilt', input.swing);
    drive('ripper', -(input.aux2 ?? 0));
    this.relief = Math.max(0, this.relief - dt);

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.tracks(dt, input);
    let stall = this.propReaction(dt);
    stall = this.machineReaction(dt) || stall;
    const blade = this.bladeWork(dt);
    stall ||= blade.stall;
    const rip = this.rip(dt);
    if (rip.stall) { this.j.ripper = saved.ripper; this.jv.ripper = 0; this.relief = 0.15; }
    this.cutting = blade.cutting || rip.cutting;
    if (stall) {
      for (const k of ['lift', 'pitch', 'tilt'] as JointName[]) { this.j[k] = saved[k]; this.jv[k] *= 0.3; }
      this.relief = 0.15;
      this.syncVisual();
      this.root.updateMatrixWorld(true);
    }
    this.rig.blade.localToWorld(this.prevEdge.set(0, 0, 0.1));
    this.moveBladeBody();
  }

  private moveBladeBody() {
    this.rig.blade.getWorldPosition(this.v3);
    this.rig.blade.getWorldQuaternion(this.q);
    this.bladeBody.setNextKinematicTranslation(this.v3);
    this.bladeBody.setNextKinematicRotation(this.q);
  }

  // ------------------------------------------------------------------ tracks

  private tracks(dt: number, input: ExcavatorInput) {
    const target = [
      THREE.MathUtils.clamp(input.throttle * TRAVEL.maxSpeed + input.steer * TRAVEL.turnSpeed, -TRAVEL.maxSpeed, TRAVEL.maxSpeed),
      THREE.MathUtils.clamp(input.throttle * TRAVEL.maxSpeed - input.steer * TRAVEL.turnSpeed, -TRAVEL.maxSpeed, TRAVEL.maxSpeed),
    ];
    const travelling = Math.abs(input.throttle) > 0.02 || Math.abs(input.steer) > 0.02;
    for (let s = 0; s < 2; s++) this.beltCmd[s] += THREE.MathUtils.clamp(target[s] - this.beltCmd[s], -TRAVEL.ramp * dt, TRAVEL.ramp * dt);

    const t = this.body.translation(), r = this.body.rotation();
    const pos = new THREE.Vector3(t.x, t.y, t.z);
    const rot = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot);
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot);
    const right = new THREE.Vector3(-1, 0, 0).applyQuaternion(rot);
    const area = DOZER.shoeW * this.segLen;

    const st = this.contacts.map((ct) => {
      const origin = ct.local.clone().applyQuaternion(rot).add(pos);
      const dir = ct.dir.clone().applyQuaternion(rot), tan = ct.tan.clone().applyQuaternion(rot);
      const pv = ct.prev ? origin.clone().sub(ct.prev).divideScalar(dt) : new THREE.Vector3();
      ct.prev = origin.clone();
      const hit = this.world.castRay(new RAPIER.Ray(origin, dir), RAY_LEN, true, undefined, GROUPS.groundQuery, undefined, this.body);
      const dist = hit ? hit.timeOfImpact : RAY_LEN;
      const point = origin.clone().addScaledVector(dir, dist);
      const compression = DOZER.ride - dist;
      const k = ct.bottom ? 1 : ARC_STIFF;
      const normal = hit && compression > 0 ? Math.max(0, k * (SUSP_K * compression + SUSP_C * pv.dot(dir))) : 0;
      ct.n = normal;
      const soil = this.groundAt(point);
      return { ct, point, normal, dir, tan, vf: pv.dot(tan), vl: pv.dot(right), fmax: soil.c * area + normal * soil.tanPhi, K: soil.K, soil, fl: 0, ft: 0 };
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
        const lat = c.ct.bottom ? TRAVEL.lateral : ARC_LATERAL;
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
        c.fl += fl / SUB; c.ft += ft / SUB;
        ground[si] += fl;
      }
      for (let si = 0; si < 2; si++) {
        const v = this.belt[si];
        const fMax = travelling ? Math.min(TRAVEL.motorForce, TRAVEL.power / Math.max(Math.abs(v), 0.4)) : TRAVEL.brakeForce;
        const e = this.beltCmd[si] - v;
        this.beltHold[si] = THREE.MathUtils.clamp(this.beltHold[si] + e * h, -fMax / TRAVEL.hold, fMax / TRAVEL.hold);
        const motor = THREE.MathUtils.clamp(TRAVEL.stiffness * e + TRAVEL.hold * this.beltHold[si], -fMax, fMax);
        const internal = TRAVEL.internal * sideLoad[si] * Math.tanh(v / 0.05);
        this.belt[si] += ((motor - internal - ground[si]) / TRAVEL.beltMass) * h;
      }
    }
    for (let si = 0; si < 2; si++) this.beltTravel[si] += this.belt[si] * dt;

    const slipSum = [0, 0], slipN = [0, 0];
    for (const c of st) {
      if (c.normal <= 0) continue;
      const si = c.ct.side > 0 ? 0 : 1;
      const f = c.dir.clone().multiplyScalar(-c.normal).addScaledVector(c.tan, c.fl).addScaledVector(right, c.ft);
      this.body.applyImpulseAtPoint(f.multiplyScalar(dt), c.point, true);
      const vb = this.belt[si];
      const slipSpeed = Math.abs(vb - c.vf);
      slipSum[si] += slipSpeed / Math.max(Math.abs(vb), Math.abs(c.vf), 0.1);
      slipN[si]++;
      if (!c.ct.bottom) continue;
      if (Math.abs(c.vf) > 0.05 || Math.abs(vb) > 0.05) this.terrain.trample(c.point.x, c.point.z);
      this.workGround(c.point, c.soil, slipSpeed, vb - c.vf, fwd, right, c.normal, area, dt);
    }
    for (let si = 0; si < 2; si++) this.slip[si] = slipN[si] ? Math.min(1, slipSum[si] / slipN[si]) : 0;
    this.belly(pos, rot, fwd, right, up);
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
        const off = (DOZER.halfSpan + DOZER.shoeW / 2 + 0.35) * Math.sign(lx || 1);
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
      const got = tr.cut(p.x, p.z, fwd.x, fwd.z, DOZER.shoeW / 2, this.segLen / 2, ground - (g.loose - 0.06), vol);
      if (got > 0) {
        const off = DOZER.shoeW / 2 + 0.3;
        tr.depositAt(p.x + right.x * off, p.z + right.z * off, got / 2);
        tr.depositAt(p.x - right.x * off, p.z - right.z * off, got / 2);
      }
    }
    // Spinning: the grousers scuff loose fill out behind; firm ground they only polish.
    if (slipSpeed > 0.35 && g.dig > 0 && g.loose > 0.02) {
      const vol = g.dig * area * (slipSpeed - 0.35) * dt;
      const got = tr.cut(p.x, p.z, fwd.x, fwd.z, DOZER.shoeW / 2, this.segLen / 2, Math.max(ground - 0.1, ground - g.loose), vol);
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
    const T = this.terrain, B = this.rig.blade, D = DOZER;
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
    const arms = this.root.localToWorld(DOZER.trunnion.clone());

    // What the machine feels: the edge cutting, and the heap dragged along (forward only).
    if (vf > 0.01) {
      const ramp = Math.min(1, vf / 0.15);
      const F = (CUT_NATIVE * out.areaNative + CUT_LOOSE * out.areaLoose) * ramp + HEAP_N * out.heap * Math.min(1, vf / 0.25);
      this.body.applyImpulseAtPoint({ x: -f.x * F * dt, y: 0, z: -f.z * F * dt }, arms, true);
    } else if (vf < -0.01 && out.loose > 0) {
      // Back-dragging: the back of the blade smears loose earth along.
      const F = HEAP_N * 0.3 * out.loose * idt * 0.5;
      this.body.applyImpulseAtPoint({ x: f.x * Math.min(F, 60000) * dt, y: 0, z: f.z * Math.min(F, 60000) * dt }, arms, true);
    }
    // Driven down into firm ground standing still: the cylinders stall and the blade bears on it.
    const vy = vel.y;
    if (vy < -0.05 && out.areaNative > 0.12 && vf < 0.25) {
      stall = true;
      const Fb = Math.min(0.55 * this.totalMass * 9.81, (-vy - 0.05) * 600000 + 0.2 * this.totalMass * 9.81);
      this.body.applyImpulseAtPoint({ x: 0, y: Fb * dt, z: 0 }, edge, true);
    }
    // Rock under the edge: it cannot cut it; the cylinders bear on it and the machine stops.
    const pen = out.onRock;
    if (pen > 0) {
      // Rock just under the edge bears it up; a rock face in front stops it.
      const up = Math.min(Math.min(pen, 0.15) * 2500000, ARM_FORCE);
      const back = vf > 0 ? Math.min(pen * 4000000, ARM_FORCE * 1.5) : 0;
      this.body.applyImpulseAtPoint({ x: 0, y: up * dt * this.liftable(), z: 0 }, edge, true);
      this.body.applyImpulseAtPoint({ x: -f.x * back * dt, y: 0, z: -f.z * back * dt }, arms, true);
      if (pen > 0.04 && pen > this.prevPen + 1e-4) stall = true;
    }
    this.prevPen = pen;

    // Stones in the soil the edge cut: out onto the heap.
    if (out.nv > 0) {
      const cx = out.nx / out.nv, cz = out.nz / out.nv;
      const soil = T.soil[T.index(Math.round(T.toGrid(cx)), Math.round(T.toGrid(cz)))] ?? 2;
      const rate = STONES_DEEP + (STONES_ROCKY - STONES_DEEP) * THREE.MathUtils.clamp(1 - soil / 2.2, 0, 1);
      this.stoneDebt += out.nv * rate;
      while (this.stoneDebt >= 1) {
        this.stoneDebt -= 1;
        const size = 0.2 + this.r() * this.r() * 0.75;
        const s = (this.r() * 2 - 1) * (D.bladeHalfW - 0.4);
        const a = 0.55 + size + this.r() * 0.5;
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
    this.debug = { vf, areaNative: out.areaNative, areaLoose: out.areaLoose, heap: out.heap, cutN: out.native, cutL: out.loose, pen, edgeY: edge.y, ground };
    return { stall, cutting: out.native + out.loose > 0.002 || pen > 0 };
  }

  /** A stone of `size` turned up at (x, z): out on top of whatever is there, moving with the blade. */
  private stone(x: number, z: number, size: number, f: THREE.Vector3, v: number) {
    const T = this.terrain;
    if (!T.inBounds(x, z, 4)) return;
    const y = T.heightAt(x, z) + size * 1.05;
    const kick = v + 0.3 + this.r() * 0.5;
    if (this.boulders.spawn(x, y, z, size, f.x * kick, 0.8 + this.r() * 0.8, f.z * kick)) this.stones++;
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
      this.push = new ToolPush(this.world, ARM_FORCE, [this.body, this.bladeBody]);
    }
    this.rig.blade.getWorldPosition(this.pushShapes[0].pos);
    this.rig.blade.getWorldQuaternion(this.pushShapes[0].rot);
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

  // ------------------------------------------------------------------ ripper

  /**
   * The shank below the native surface loosens it to its depth; below the rock surface it breaks
   * the rock into rubble (turning up boulders) down to RIP_ROCK_MAX into it. Both drag on the
   * machine. Pushing the shank deeper into rock than that stalls it.
   */
  private rip(dt: number): { stall: boolean; cutting: boolean } {
    const T = this.terrain;
    const tip = this.rig.ripperBeam.localToWorld(DOZER.ripperTip.clone());
    if (!T.inBounds(tip.x, tip.z, 3)) return { stall: false, cutting: false };
    const v = this.body.linvel();
    const sp = Math.hypot(v.x, v.z);
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(this.root.quaternion).setY(0).normalize();
    const side = new THREE.Vector3(-fwd.z, 0, fwd.x);
    const i = T.index(Math.round(T.toGrid(tip.x)), Math.round(T.toGrid(tip.z)));
    const rockY = T.rock[i], native = rockY + T.soil[i];
    let draft = 0, stall = false, cutting = false;
    const soilDepth = Math.max(0, Math.min(native, native) - Math.max(tip.y, rockY));
    if (tip.y < native && soilDepth > 0) {
      draft += RIP_N * soilDepth;
      for (const o of [-0.25, 0, 0.25]) this.ripped += T.loosen(tip.x + side.x * o, tip.z + side.z * o, Math.max(tip.y, rockY));
      cutting = true;
    }
    // The point bears on the rock just ahead of it (where it has broken out already is behind).
    const inRock = Math.max(rockY, T.rockAt(tip.x + fwd.x * 0.3, tip.z + fwd.z * 0.3)) - tip.y;
    if (inRock > 0) {
      cutting = true;
      draft += RIP_ROCK * Math.min(1, inRock / 0.4);
      if (inRock > RIP_ROCK_MAX && this.jv.ripper > 0) stall = true;
      if (sp > 0.05) {
        // The point breaks out the rock in front of it as it is dragged through.
        let broken = 0;
        for (const o of [-0.25, 0, 0.25]) {
          broken += T.breakRock(tip.x + side.x * o, tip.z + side.z * o, tip.y, RIP_ROCK_MAX);
        }
        this.ripped += broken;
        this.ripDebt += broken * STONES_RIPPED;
        while (this.ripDebt >= 1) {
          this.ripDebt -= 1;
          const size = 0.25 + this.r() * this.r() * 0.55;
          const s = (this.r() - 0.5) * 0.8;
          this.stone(tip.x - fwd.x * (0.6 + size) + side.x * s, tip.z - fwd.z * (0.6 + size) + side.z * s, size, fwd, 0);
        }
      }
    }
    if (draft > 0 && sp > 0.02) {
      const d = new THREE.Vector3(v.x, 0, v.z).divideScalar(sp);
      this.body.applyImpulseAtPoint(d.multiplyScalar(-draft * Math.min(1, sp / 0.2) * dt), tip, true);
    }
    return { stall, cutting };
  }

  // ------------------------------------------------------------------ visuals

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const P = this.pose;
    P.lift = this.j.lift; P.pitch = this.j.pitch; P.tilt = this.j.tilt; P.ripper = this.j.ripper;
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
  }
}
