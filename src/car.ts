import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { TruckChassis, ChassisSpec } from './chassis';
import type { CarRig } from './carModel';
import type { ExcavatorInput } from './excavator';

/**
 * The site car: a big ~2.3 t estate on two axles, for getting about the valley quickly. It
 * drives on the same running gear as the trucks (chassis.ts): four ray-contact wheels on soft
 * springs, rear-wheel drive through a locked differential, an automatic gearbox driven with one
 * pedal per direction, and front wheels that steer with Ackermann geometry. Light and quick, it
 * is fast on firm ground, slithers in loose fill and bounces over spoil; it can't move much
 * earth, but it knocks over fences and saplings and can nudge loose things about.
 */
const MASS = 2300;
const SPEC: ChassisSpec = {
  // ~5 cm static deflection, damped to settle in a swing or two.
  tyre: { front: { k: 110000, c: 6500 }, rear: { k: 120000, c: 7000 }, rayUp: 0.2, rayExtra: 0.3 },
  drive: {
    maxSpeed: 25, // m/s (90 km/h)
    maxReverse: 4,
    force: 15000, // N at a crawl: ~0.65 g
    power: 95000, // W at the wheels
    spool: 0.45,
    engineBrake: 160,
    brake: 19000, // ~0.85 g
    lock: 9000,
    stiffness: 40000, hold: 30000, wheelMass: 80,
  },
  frameBottom: -0.2,
  plough: [-0.6, 3.2],
};

export class SiteCar extends TruckChassis {
  readonly name = 'SITE CAR';
  readonly model = 'SC-4';
  readonly travelLabel = 'WHEELS';
  readonly noLoad = true;
  readonly movedLabel = 'DRIVEN';
  readonly movedUnit = 'm';
  readonly tools = [];
  readonly swingSpeed = 0;
  readonly load = 0;
  readonly bucketCapacity = 1;
  readonly totalMass = MASS;
  private rig: CarRig;
  private odometer = 0;

  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain, rig: CarRig, x: number, z: number, yaw = 0) {
    super(world, terrain, SPEC, rig.kingpinX, x, terrain.heightAt(x, z) + rig.wheels[0].radius + 0.15, z, yaw);
    this.rig = rig;
    // The body: sills ~0.2 m off the ground, bonnet, windscreen, roof and the square tail. Its
    // mass sits a little forward (the engine).
    const sides = (h: number, pts: number[][]) => [-h, h].flatMap((x) => pts.map(([y, z]) => [x, y, z]));
    const hull = sides(0.95, [
      [-0.2, -1.2], [-0.2, 3.7], [0.05, 4.05], [0.6, 4.06], [0.72, 2.75], [1.75, 1.85], [1.78, -1.36], [0.55, -1.43], [0.0, -1.43],
    ]);
    world.createCollider(RAPIER.ColliderDesc.convexHull(new Float32Array(hull.flat()))!
      .setMass(MASS).setFriction(0.5).setCollisionGroups(GROUPS.vehicle), this.body);
    this.addWheels(rig.wheels);
    this.root.add(rig.model);
    this.root.traverse((o) => { if ((o as THREE.Mesh).isMesh) o.layers.enable(LAYER_OUTLINE); });
    scene.add(this.root);
    this.syncVisual();
  }

  /** Kilometres driven. */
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
