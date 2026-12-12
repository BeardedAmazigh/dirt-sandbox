import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { GROUPS } from './groups';

/**
 * Machine against machine for the tools: a bucket, a blade or an excavator's arm meeting another
 * machine (its hull, cab, tyres, dump body, tracks, hook block).
 *
 * The tools are driven by the machines' hydraulics, not by the physics solver (they are kinematic
 * in Rapier, with infinite mass): left to the solver, a bucket would shove a 12 t truck with
 * unlimited force. So the contact is worked out here instead, as a stiff spring on how far the
 * steel overlaps the other machine, damped on how fast they close, with friction along the face.
 * The force pushes the other machine at the contact point, and its reaction goes back through the
 * arm onto the machine doing the pushing, up to what the rams can give; pressing in harder than that,
 * the arm stalls (the relief valves open), as it does against rock, and the machine's frame takes the
 * rest: driven on its tracks or wheels into the truck, it shoves it bodily rather than passing through.
 */
/**
 * Machines being pushed by another's tool just now (body handle -> steps left). A parked truck
 * lets its brakes off while it is pushed, as its driver would to be pushed out of a hole.
 */
const pushed = new Map<number, number>();
/** Whether a body is being pushed by a tool (counts down once per step it is asked). */
export function beingPushed(handle: number) {
  const n = pushed.get(handle);
  if (!n) return false;
  if (n <= 1) pushed.delete(handle); else pushed.set(handle, n - 1);
  return true;
}

export interface PushShape {
  /** Stable name for the shape (to follow its motion from step to step). */
  key: string;
  shape: RAPIER.Shape;
  pos: THREE.Vector3;
  rot: THREE.Quaternion;
}

export interface PushResult {
  /** Reaction on the pushing machine through its arm (N, world: up to the rams' force), and where it acts. */
  force: THREE.Vector3;
  at: THREE.Vector3;
  /**
   * Beyond what the rams hold, the arm is against its stops and the machine's frame takes the
   * rest: this much more reaction (N, world) has already been applied to `machine` at `at`.
   */
  structural: THREE.Vector3;
  /** Deepest overlap with another machine (m). */
  pen: number;
  /** The rams are pressing in further than they can push: stop the arm. */
  stall: boolean;
}

/** Overlap (m) at which the contact force reaches the rams' limit. */
const FULL_AT = 0.05;
/** Friction of steel on the other machine's paint and steel. */
const MU = 0.45;
/** Overlap past which pressing on stalls the arm. */
const STALL_PEN = 0.07;

export class ToolPush {
  private prev = new Map<string, { pos: THREE.Vector3; rot: THREE.Quaternion }>();
  private prevPen = 0;
  /** Running totals for tests and tuning: impulse given (N·s), steps stalled, steps in contact. */
  readonly stats = { impulse: 0, stalls: 0, steps: 0 };
  private own: Set<number>;
  private exclude: (c: RAPIER.Collider) => boolean;

  /**
   * @param maxForce what the rams can push with (N)
   * @param ownBodies the pushing machine's own bodies (never pushed); the first is its main body
   */
  constructor(private world: RAPIER.World, private maxForce: number, private ownBodies: RAPIER.RigidBody[]) {
    this.own = new Set(ownBodies.map((b) => b.handle));
    this.exclude = (c) => { const b = c.parent(); return !!b && !this.own.has(b.handle) && b.isDynamic(); };
  }

  /** Shapes' poses this step; pushes the machines they overlap. */
  step(shapes: PushShape[], dt: number): PushResult {
    const res: PushResult = { force: new THREE.Vector3(), structural: new THREE.Vector3(), at: new THREE.Vector3(), pen: 0, stall: false };
    const contacts: { body: RAPIER.RigidBody; p: THREE.Vector3; n: THREE.Vector3; depth: number; vRel: THREE.Vector3 }[] = [];
    for (const s of shapes) {
      const last = this.prev.get(s.key);
      this.prev.set(s.key, { pos: s.pos.clone(), rot: s.rot.clone() });
      this.world.intersectionsWithShape(s.pos, s.rot, s.shape, (c) => {
        const body = c.parent()!;
        const hit = c.contactShape(s.shape, s.pos, s.rot, 0);
        if (!hit || hit.distance >= 0) return true;
        const depth = -hit.distance;
        // normal1 points out of the other machine: the tool pushes it the other way.
        const n = new THREE.Vector3(hit.normal1.x, hit.normal1.y, hit.normal1.z).negate();
        const p = new THREE.Vector3(hit.point1.x, hit.point1.y, hit.point1.z);
        // The tool's own velocity at the point, from its motion since the last step.
        const vTool = new THREE.Vector3();
        if (last) {
          vTool.copy(s.pos).sub(last.pos).divideScalar(dt);
          const dq = s.rot.clone().multiply(last.rot.clone().invert());
          const ang = 2 * Math.acos(THREE.MathUtils.clamp(Math.abs(dq.w), 0, 1));
          if (ang > 1e-6) {
            const axis = new THREE.Vector3(dq.x, dq.y, dq.z).normalize().multiplyScalar(Math.sign(dq.w) * ang / dt);
            vTool.add(axis.cross(p.clone().sub(s.pos)));
          }
        }
        const v = body.linvel(), w = body.angvel(), com = body.worldCom();
        const vBody = new THREE.Vector3(v.x, v.y, v.z).add(
          new THREE.Vector3(w.x, w.y, w.z).cross(new THREE.Vector3(p.x - com.x, p.y - com.y, p.z - com.z)));
        contacts.push({ body, p, n, depth, vRel: vTool.sub(vBody) });
        return true;
      }, undefined, GROUPS.machineQuery, undefined, undefined, this.exclude);
    }
    if (!contacts.length) { this.prevPen = 0; return res; }

    const k = this.maxForce / FULL_AT;
    let total = 0;
    const forces = contacts.map((c) => {
      // Steel on steel: stiff, and stiffer once past the rams' share (the arm on its stops and the
      // frame behind it), as stiff as the explicit step stays stable for this body; a light one (a
      // hook block) gets a softer spring.
      const m = c.body.mass(), kMax = m * (0.2 / dt) ** 2;
      const kk = Math.min(k, kMax);
      const over = Math.max(0, c.depth - FULL_AT);
      const closing = c.vRel.dot(c.n);
      const fn = Math.max(0, kk * Math.min(c.depth, FULL_AT) + kMax * over + 1.4 * Math.sqrt(kk * m) * closing);
      const vt = c.vRel.clone().addScaledVector(c.n, -closing);
      const ft = vt.clone().multiplyScalar(Math.sqrt(kk * m));
      if (ft.length() > MU * fn) ft.setLength(MU * fn);
      const f = c.n.clone().multiplyScalar(fn).add(ft);
      total += f.length();
      return f;
    });
    // The rams' share goes back through the arm (the caller). Past it, what's level goes straight
    // into the frame (the machine driven into the other on its tracks or wheels), up to as much
    // again; the rest the arm can't hold and it gives way.
    const ramShare = total > this.maxForce ? this.maxForce / total : 1;
    const level = forces.reduce((a, f) => a + Math.hypot(f.x, f.z), 0) * (1 - ramShare);
    const frameShare = level > this.maxForce ? this.maxForce / level : 1;
    let wsum = 0;
    const own = this.ownBodies[0];
    contacts.forEach((c, i) => {
      const f = forces[i];
      const arm = f.clone().multiplyScalar(ramShare);
      const frame = new THREE.Vector3(f.x, 0, f.z).multiplyScalar((1 - ramShare) * frameShare);
      const given = arm.clone().add(frame);
      c.body.applyImpulseAtPoint(given.clone().multiplyScalar(dt), c.p, true);
      if (given.length() > 2000) pushed.set(c.body.handle, 30);
      res.force.sub(arm);
      if (frame.lengthSq() > 0) { own.applyImpulseAtPoint(frame.clone().multiplyScalar(-dt), c.p, true); res.structural.sub(frame); }
      const w = f.length();
      res.at.addScaledVector(c.p, w);
      wsum += w;
      res.pen = Math.max(res.pen, c.depth);
    });
    if (wsum > 1e-6) res.at.divideScalar(wsum); else res.at.copy(contacts[0].p);
    res.stall = res.pen > STALL_PEN && res.pen > this.prevPen + 1e-4;
    this.stats.impulse += res.force.length() * dt; this.stats.steps++; if (res.stall) this.stats.stalls++;
    this.prevPen = res.pen;
    return res;
  }
}

/** A capsule from `a` to `b` (an arm member), as a pose for its shape. */
export function capsulePose(a: THREE.Vector3, b: THREE.Vector3, pos: THREE.Vector3, rot: THREE.Quaternion) {
  const d = b.clone().sub(a);
  pos.copy(a).add(b).multiplyScalar(0.5);
  rot.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize());
}

/**
 * Effective mass of `body` at world point `p` along unit direction `d` (kg): how much the body,
 * free to turn, resists a push there. A force applied explicitly over one step must stay well under
 * this times the step's rate, or the body overshoots and buzzes back and forth every step.
 */
export function contactMass(body: RAPIER.RigidBody, p: THREE.Vector3, d: THREE.Vector3): number {
  const c = body.worldCom();
  const rx = p.x - c.x, ry = p.y - c.y, rz = p.z - c.z;
  const ax = ry * d.z - rz * d.y, ay = rz * d.x - rx * d.z, az = rx * d.y - ry * d.x;
  const M = body.effectiveWorldInvInertia();
  const ix = M.m11 * ax + M.m12 * ay + M.m13 * az;
  const iy = M.m12 * ax + M.m22 * ay + M.m23 * az;
  const iz = M.m13 * ax + M.m23 * ay + M.m33 * az;
  const inv = body.invMass() + ax * ix + ay * iy + az * iz;
  return inv > 1e-12 ? 1 / inv : Infinity;
}
