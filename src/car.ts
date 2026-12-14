import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { TruckChassis, ChassisSpec } from './chassis';
import type { CarRig } from './carModel';
import type { ExcavatorInput } from './excavator';

/** A car's make-up: its name, weight, running gear and the outline of its body (machine frame). */
export interface CarSpec {
  name: string; model: string; mass: number;
  chassis: ChassisSpec;
  /** Side profile of the body, (y, z) points, and its half width. */
  profile: number[][]; halfWidth: number;
}

/**
 * The site car: a big ~2.3 t estate on two axles, for getting about the valley quickly. It
 * drives on the same running gear as the trucks (chassis.ts): four ray-contact wheels on soft
 * springs, rear-wheel drive through a limited-slip differential, an automatic gearbox driven
 * with one pedal per direction, and front wheels that steer with Ackermann geometry. Light and
 * quick, it is fast on firm ground, slithers in loose fill and bounces over spoil; it can't move
 * much earth, but it knocks over fences and saplings and can nudge loose things about.
 */
export const SITE_CAR: CarSpec = {
  name: 'SITE CAR', model: 'SC-4', mass: 2300,
  chassis: {
    // ~5 cm static deflection, damped to settle in a swing or two.
    tyre: { front: { k: 110000, c: 6500 }, rear: { k: 120000, c: 7000 }, rayUp: 0.2, rayExtra: 0.3 },
    drive: {
      maxSpeed: 25, // m/s (90 km/h)
      maxReverse: 4,
      force: 15000, // N at a crawl: ~0.65 g
      power: 95000, // W at the wheels
      spool: 0.45,
      engineBrake: 450,
      brake: 19000, // ~0.85 g, front-biased
      lock: 9000,
      stiffness: 40000, hold: 30000, wheelMass: 80,
    },
    frameBottom: -0.2,
    plough: [-0.6, 3.2],
    cornerG: 0.55,
    // Road tyres: stiff sidewalls that answer the wheel without the long lazy slide of a truck
    // tyre, a touch more grip at the rear so the car understeers at the limit, brakes biased to
    // the front and traction control on the drive.
    tyreKT: 0.035, relax: 0.3, rearGrip: 1.15, brakeFront: 0.65, traction: true, absRecover: 14, absShear: 2.4,
  },
  // Sills ~0.2 m off the ground, bonnet, windscreen, roof and the square tail; the bumpers sit
  // high enough for ~25° of approach and ~20° of departure, so it noses into a bank rather than
  // grounding on it.
  profile: [[-0.2, -0.5], [-0.2, 3.55], [-0.05, 3.85], [0.05, 4.06], [0.6, 4.06], [0.72, 2.75], [1.75, 1.85], [1.78, -1.36], [0.12, -1.43], [-0.05, -1.0]],
  halfWidth: 0.95,
};

/**
 * The crew wagon: an old two-tone estate, ~2.5 t, with four-wheel drive through limited-slip
 * differentials, an older and less powerful engine, softer springs and small tyres. Slower
 * than the site car on the flat, but it pulls through loose fill and up wet banks the site car
 * slithers on; its low sills scrape over spoil.
 */
export const CREW_WAGON: CarSpec = {
  name: 'CREW WAGON', model: 'CW-70', mass: 2500,
  chassis: {
    tyre: { front: { k: 95000, c: 5800 }, rear: { k: 105000, c: 6400 }, rayUp: 0.2, rayExtra: 0.3 },
    drive: {
      maxSpeed: 22, // m/s (80 km/h)
      maxReverse: 3.5,
      force: 19000, // N at a crawl, all four wheels: ~0.75 g
      power: 80000,
      spool: 0.6,
      engineBrake: 550,
      brake: 20000,
      lock: 10000,
      stiffness: 40000, hold: 30000, wheelMass: 75,
      allWheel: true,
    },
    frameBottom: -0.03,
    plough: [-0.9, 3.4],
    cornerG: 0.5,
    // Road tyres: stiff sidewalls that answer the wheel without the long lazy slide of a truck
    // tyre, a touch more grip at the rear so the car understeers at the limit, brakes biased to
    // the front and traction control on the drive.
    tyreKT: 0.035, relax: 0.3, rearGrip: 1.15, brakeFront: 0.65, traction: true, absRecover: 14, absShear: 2.4,
  },
  // Sills ~0.3 m off the ground, the long bonnet, windscreen, a flat roof to the square tail
  // (~25° of approach, ~20° of departure).
  profile: [[-0.03, -0.75], [-0.03, 3.4], [0.05, 3.85], [0.86, 3.83], [0.92, 2.5], [1.42, 1.9], [1.42, -1.0], [0.1, -1.17]],
  halfWidth: 0.98,
};

export class Car extends TruckChassis {
  readonly name: string;
  readonly model: string;
  readonly travelLabel = 'WHEELS';
  readonly noLoad = true;
  readonly movedLabel = 'DRIVEN';
  readonly movedUnit = 'm';
  readonly tools = [];
  readonly swingSpeed = 0;
  readonly load = 0;
  readonly bucketCapacity = 1;
  readonly totalMass: number;
  private rig: CarRig;
  private odometer = 0;

  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain, rig: CarRig, spec: CarSpec, x: number, z: number, yaw = 0) {
    super(world, terrain, spec.chassis, rig.kingpinX, x, terrain.heightAt(x, z) + rig.wheels[0].radius + 0.15, z, yaw);
    this.rig = rig;
    this.name = spec.name; this.model = spec.model; this.totalMass = spec.mass;
    // One hull for the body, from its side profile.
    const h = spec.halfWidth;
    const hull = [-h, h].flatMap((x) => spec.profile.map(([y, z]) => [x, y, z]));
    world.createCollider(RAPIER.ColliderDesc.convexHull(new Float32Array(hull.flat()))!
      .setMass(spec.mass).setFriction(0.35).setCollisionGroups(GROUPS.vehicle), this.body);
    this.addWheels(rig.wheels);
    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
  }

  /** Metres driven. */
  get moved() { return this.odometer; }

  step(dt: number, input: ExcavatorInput) {
    this.steerStep(dt, input);
    this.syncVisual();
    this.updateWheelColliders();
    this.tyres(dt, input);
    this.odometer += this.speed * dt;
  }

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    const [al, ar] = this.wheelAngles(this.steer);
    this.rig.pose(al, ar);
  }

  updateVisual() {
    this.syncVisual();
    this.wheelVisuals();
    this.root.updateMatrixWorld(true);
  }
}
