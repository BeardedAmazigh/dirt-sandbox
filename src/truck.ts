import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bed } from './granular';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { TruckChassis, ChassisSpec, actuate } from './chassis';
import type { TruckRig, TruckPose } from './truckModel';
import type { ExcavatorInput } from './excavator';

/**
 * Six-wheeled dump truck: the DT-25 is ~12 t empty and carries up to ~13 m³ (over 20 t) of
 * earth; the HT-30 is ~15 t and carries about 20 m³ (see the geometries in truckModel.ts).
 *
 * One rigid body carries the frame, cab and engine on six tyres (see TruckChassis in chassis.ts:
 * tyres, drivetrain, steering and the frame's plough are shared with the truck crane).
 *
 * The body tips about its hinge pin at the back of the frame, lifted by a telescopic ram. Earth
 * dropped into it by a bucket settles into a heap (see Bed in granular.ts) whose weight sits on
 * the frame where the heap is: a loaded truck is heavy, slow to speed up and slow to stop, and
 * leans on its springs in a turn. Tip the body and the heap slides back and pours out over the
 * tail; a load heaped too high spills off the back or the sides on its own.
 */
const DEG = Math.PI / 180;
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
  engineBrake: 900,
  brake: 85000, // N, total brake force (all wheels), full pedal: ~0.7 g empty, ~0.3 g loaded
  /** How firmly the driven wheels are tied together (inter-axle and cross-axle diff locks), N per m/s. */
  lock: 40000,
  stiffness: 300000, hold: 200000, wheelMass: 450,
};
/** Running gear (see ChassisSpec), for a truck `k` times the first one's weight. */
const specFor = (t: TruckRig['spec']): ChassisSpec => {
  const k = t.scale, sc = <T extends { k: number; c: number }>(x: T) => ({ k: x.k * k, c: x.c * k });
  return {
    tyre: { ...TYRE, front: sc(TYRE.front), rear: sc(TYRE.rear) },
    drive: { ...DRIVE, force: DRIVE.force * k, power: DRIVE.power * k, brake: DRIVE.brake * k, engineBrake: DRIVE.engineBrake * k, lock: DRIVE.lock * k },
    frameBottom: t.frameBottom, plough: t.plough, cornerG: 0.25,
  };
};
const TIP = { up: 8 * DEG, down: 12 * DEG, accel: 30 * DEG };

export class DumpTruck extends TruckChassis {
  readonly name: string;
  readonly model: string;
  readonly travelLabel = 'WHEELS';
  readonly loadLabel = 'BODY';
  readonly bed: Bed;
  private rig: TruckRig;
  private bodyCollider: RAPIER.Collider;
  private payload: RAPIER.Collider;
  private payloadMass = 0;
  private payloadAt = new THREE.Vector3();
  readonly emptyMass: number;

  tip = 0; tipVel = 0;
  private pose: TruckPose = { steerL: 0, steerR: 0, tip: 0 };

  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain,
              grains: GranularSim, rig: TruckRig, x: number, z: number, yaw = 0) {
    super(world, terrain, specFor(rig.spec), rig.kingpinX, x, terrain.heightAt(x, z) + rig.wheels[0].radius + 0.15, z, yaw);
    this.rig = rig;
    const t = rig.spec, MASS = t.mass;
    this.name = t.name; this.model = t.model; this.bucketCapacity = t.capacity; this.tipMax = t.tipMax;
    const vg = GROUPS.vehicle;
    // Frame rails and the gear under the body, and the cab and engine over the front axle (their
    // outlines come with the model: see truckModel.ts).
    const hull = (pts: number[][]) => RAPIER.ColliderDesc.convexHull(new Float32Array(pts.flat()))!;
    world.createCollider(hull(t.frameHull).setMass(MASS.frame).setFriction(0.5).setCollisionGroups(vg), this.body);
    world.createCollider(hull(t.cabHull).setMass(MASS.front).setFriction(0.5).setCollisionGroups(vg), this.body);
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

    this.addWheels(rig.wheels);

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
  readonly bucketCapacity: number;
  private tipMax: number;
  /** Earth delivered: poured out of the body (m³). */
  get moved() { return this.bed.poured; }
  /** The truck has no digging tools. */
  readonly tools = [];
  readonly swingSpeed = 0;
  get totalMass() { return this.emptyMass + this.payloadMass; }

  step(dt: number, input: ExcavatorInput) {
    this.steerStep(dt, input);
    // Tipping: the ram lifts slowly against the load, and the body comes down under its weight.
    const up = input.boom >= 0;
    [this.tip, this.tipVel] = actuate(this.tip, this.tipVel, this.tip + input.boom * 10, up ? TIP.up : TIP.down, TIP.accel, dt, 0, this.tipMax);

    this.syncVisual();
    this.root.updateMatrixWorld(true);
    this.updateWheelColliders();
    this.updateBodyColliders();
    this.tyres(dt, input);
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
    this.wheelVisuals();
    this.root.updateMatrixWorld(true);
  }
}
