import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bucket, GRAIN_VOL, GRAIN_R } from './granular';
import { Terrain, BladeCut } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { ToolPush, PushShape } from './machineContact';
import type { ExcavatorInput } from './excavator';
import type { Stones } from './stones';
import { dozerGeometry, type DozerRig, type DozerPose, type DozerGeometry } from './dozerModel';
import { Crawler } from './crawler';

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
/** Specific cutting resistance of native soil and of loose fill at the edge (Pa = N per m² of cut). */
const CUT_NATIVE = 28000, CUT_LOOSE = 3000;
/** The heap ahead of the blade dragged over the ground: friction × its weight (N per m³). */
const HEAP_N = 0.3 * 1600 * 9.81;


export class Dozer extends Crawler {
  readonly name: string;
  readonly model: string;
  readonly travelLabel = 'TRACKS';
  readonly loadLabel = 'BLADE';
  /** Rated blade load (m³): what the HUD's bar fills to. */
  readonly bucketCapacity: number;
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
  declare protected D: DozerGeometry;
  private joint: typeof JOINT;
  private armForce: number;
  readonly bladeH: Bucket;
  private bladeBody: RAPIER.RigidBody;
  private bladeCollider: RAPIER.Collider;
  private cut: BladeCut = { loose: 0, native: 0, areaNative: 0, areaLoose: 0, heap: 0, onRock: 0, nx: 0, nz: 0, nv: 0 };
  private prevEdge = new THREE.Vector3();
  private prevPen = 0;
  /** Blade control: the edge's height above the machine's origin it holds while the lift key is off (null: not set). */
  private holdRef: number | null = null;
  private spillDebt = 0;
  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain,
              private grains: GranularSim, private stoneSrc: Stones, rig: DozerRig, x: number, z: number, yaw = 0) {
    const S = rig.spec;
    const D = dozerGeometry(S);
    super(world, terrain, D, S.travel, S.frameMass + S.bladeMass + S.hull.reduce((m, h) => m + h.mass, 0), S.frameMass, x, z, yaw);
    this.rig = rig;
    this.name = S.name; this.model = S.model; this.bucketCapacity = S.capacity;
    this.armForce = S.armForce;
    this.joint = { ...JOINT, lift: { ...JOINT.lift, min: S.liftMin * DEG, max: S.liftMax * DEG } };
    const vg = GROUPS.crawler;
    const col = (desc: RAPIER.ColliderDesc, mass: number, groups = vg) =>
      world.createCollider(desc.setMass(mass).setFriction(0.4).setCollisionGroups(groups), this.body);
    for (const h of S.hull) {
      col(RAPIER.ColliderDesc.cuboid(...h.half).setTranslation(h.at[0], h.at[1] - S.ride, h.at[2] - S.zMid), h.mass);
    }
    // Mass only (the blade has its own collider).
    const bz = D.trunnion.z + D.pin.z;
    col(RAPIER.ColliderDesc.cuboid(D.bladeHalfW * 0.7, 0.5, 0.35).setTranslation(0, D.trunnion.y + D.pin.y + 0.3, bz), S.bladeMass, 0);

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
  /** Going forwards, the tracks clear slumped fill from their way out to the blade. */
  protected frontReach() { return this.D.trunnion.z + this.D.pin.z - this.D.idler.z; }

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
    this.resetTracks();
    this.prevPen = 0;
    this.holdRef = null;
  }
}
