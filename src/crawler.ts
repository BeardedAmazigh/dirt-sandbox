import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { GROUPS } from './groups';
import type { ExcavatorInput } from './excavator';
import { beltTargets, rampBelts, plough, rutGround, trackPrint } from './tracks';
import { rng } from './noise';
import { pressProp, surfaceVel, onDeck } from './propLoad';

/**
 * A machine on two crawler tracks (the dozers, the recovery crane): its body, the tracks' contacts
 * with the ground and their drive.
 *
 * Each track is a hydraulic belt gripping through soil shear, with contacts along the bottom run
 * and round the idler and sprocket, driven with the machine's engine power: under a heavy pull it
 * slows and, past what the ground holds, spins. The tracks press ruts and leave prints, scuff up
 * loose fill when they spin, and shove aside fill that slumps into their way; the belly ploughs
 * aside what it would otherwise sit on.
 */
const DEG = Math.PI / 180;
/** Track contacts: suspension per bottom contact per kg of machine (the frame is near-rigid, the soil gives). */
const SUSP_K_PER_KG = 12, SUSP_C_PER_KG = 1.5;
const RAY_LEN = 0.95;
/** A shoe's footprint as felt under the bottom run: points (along, across) and weights. */
const FOOT: [number, number, number][] = [[0, 0, 0.36], [1, 0, 0.16], [-1, 0, 0.16], [0, 1, 0.16], [0, -1, 0.16]];
const ARC_CONTACTS = [35, 60, 82];
const ARC_STIFF = 3, ARC_LATERAL = 0.15;
const SHEAR_SAT = 4;
const SINK_PRESSURE = 80000;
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
interface Contact {
  local: THREE.Vector3; dir: THREE.Vector3; tan: THREE.Vector3; bottom: boolean; side: number;
  jl: number; jt: number; prev: THREE.Vector3 | null; n: number;
}

/** Where a crawler's tracks are (machine frame: +Z forward, +X left; the origin `ride` above the tracks' bottom). */
export interface TrackLayout {
  /** Track contacts' rest length (m). */
  ride: number;
  halfSpan: number; shoeW: number;
  /** Front idler and rear wheel (sprocket or idler): centre height (machine frame), z and radius. */
  idler: { y: number; z: number; r: number };
  sprocket: { y: number; z: number; r: number };
}

/** Travel per track: top speed (m/s), turning speed (m/s each way), pull at a crawl (N), power at the sprocket (W). */
export interface TrackDrive { maxSpeed: number; turnSpeed: number; motorForce: number; power: number }

export abstract class Crawler {
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  readonly totalMass: number;
  readonly shoePitch: number = 0.27;
  readonly slip = [0, 0];
  protected D: TrackLayout;
  protected TRAVEL: TrackDrive & { ramp: number; decel: number; brakeForce: number; stiffness: number;
    hold: number; beltMass: number; internal: number; lateral: number };
  protected suspK: number; protected suspC: number;
  protected contacts: Contact[] = [];
  protected segLen = 0.4;
  protected belt = [0, 0];
  protected beltCmd = [0, 0];
  protected beltTarget = [0, 0];
  protected pl = [0, 0];
  protected beltHold = [0, 0];
  protected beltTravel = [0, 0];
  /** The belly's ploughing points: half its width (m), its height (machine frame) and stations along it. */
  /**
   * Sideways resistance of the bottom run, as a share of the dozers': long tracks on a narrow
   * gauge would barely turn, so their builders let the track ends bear less (and so scrub less).
   */
  protected turnEase = 1;
  protected bellyW = 0.62; protected bellyY = -0.15; protected bellyZ = [-1.6, -0.8, 0, 0.8, 1.6];
  /**
   * What the track rollers stand on: the ground and anything heavy (boulders, logs). Stones and
   * small things are pressed into the soil under the machine rather than lifting it.
   */
  protected rayFilter = (c: RAPIER.Collider) => {
    const b = c.parent();
    return !b || !b.isDynamic() || b.mass() > this.totalMass * 0.1;
  };
  protected r = rng(4242);
  protected v3 = new THREE.Vector3(); protected v3b = new THREE.Vector3(); protected q = new THREE.Quaternion();

  /**
   * The body, with the track frames' solids (`frameMass` between them) and the tracks' contacts.
   * `mass` is the whole machine's: the subclass adds its own solids to make it up.
   */
  constructor(protected world: RAPIER.World, protected terrain: Terrain, D: TrackLayout, travel: TrackDrive,
              mass: number, frameMass: number, x: number, z: number, yaw: number, groups = GROUPS.crawler) {
    this.D = D;
    this.totalMass = mass;
    // Hydraulic/power-shift travel per track; the belt's stiffness and inertia scale with the machine.
    this.TRAVEL = {
      // Heavy: it gathers speed slowly and stops short (the hydrostatic drive brakes as the lever comes back).
      ...travel, ramp: 0.8, decel: 3.5,
      brakeForce: travel.motorForce * 1.6, stiffness: mass * 28, hold: mass * 19, beltMass: mass * 0.08,
      internal: 0.035, lateral: 1.0,
    };
    this.suspK = mass * SUSP_K_PER_KG; this.suspC = mass * SUSP_C_PER_KG;
    const y = terrain.heightAt(x, z) + D.ride + 0.25;
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.05).setAngularDamping(1.5).setCanSleep(false),
    );
    // The tracks touch the ground through the contacts in tracks(); these solids only stop the
    // machine sinking into the ground or what it drives onto. Track frames: long, nearly
    // frictionless capsules just clear of the ground, so on a crest they slide and ride up.
    const frameR = 0.3, frameY = -D.ride + 0.36 + frameR;
    const frameHalf = (D.idler.z - D.sprocket.z) / 2 - 0.25, frameZ = (D.idler.z + D.sprocket.z) / 2;
    for (const side of [-1, 1]) {
      world.createCollider(
        RAPIER.ColliderDesc.capsule(frameHalf, frameR).setRotation({ x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 })
          .setTranslation(side * D.halfSpan, frameY, frameZ).setMass(frameMass / 2)
          .setFriction(0.05).setCollisionGroups(groups), this.body);
    }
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
  }

  get beltSpeeds() { return this.belt; }
  get speed() { const v = this.body.linvel(); return Math.hypot(v.x, v.z); }
  /** Fastest it travels (m/s), in its top gear. */
  get topSpeed() { return this.TRAVEL.maxSpeed; }

  /** How far ahead of the idler the tracks clear slumped fill from their way, going forwards (m). */
  protected frontReach() { return 1.2; }


  protected tracks(dt: number, input: ExcavatorInput) {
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
      // Speed over what it stands on (a moving deck carries it).
      if (hitProp && hitProp.timeOfImpact <= dGround) pv.sub(surfaceVel(hitProp.collider, point, this.v3b));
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
        const lat = c.ct.bottom ? this.TRAVEL.lateral * this.turnEase : ARC_LATERAL;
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
        if (c.ct.bottom) { plough(c.normal, slipL, slipT, this.pl); fl += this.pl[0]; ft += this.pl[1] * this.turnEase; }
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
      if (!c.ct.bottom || onDeck(c.prop)) continue;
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
    const reach = dir > 0 ? Math.max(1.2, this.frontReach()) : 1.2;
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
    const p = this.v3b, carW = this.bellyW;
    for (const lz of this.bellyZ) {
      for (const lx of [-0.5, 0.5]) {
        p.set(lx * carW, this.bellyY, lz).applyQuaternion(rot).add(pos);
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

  /** Forget remembered contacts and drive state (after a teleport, or waking up). */
  protected resetTracks() {
    for (const c of this.contacts) { c.prev = null; c.jl = 0; c.jt = 0; }
    this.belt = [0, 0]; this.beltCmd = [0, 0]; this.beltHold = [0, 0];
  }
}
