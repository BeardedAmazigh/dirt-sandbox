import * as THREE from 'three';
import { beltTargets, rampBelts, plough, rutGround, trackPrint } from './tracks';
import RAPIER from '@dimforge/rapier3d-compat';
import { GranularSim, Bucket } from './granular';
import { Terrain } from './terrain';
import { LAYER_OUTLINE } from './render';
import { GROUPS } from './groups';
import { ToolPush, PushShape, capsulePose } from './machineContact';
import type { ExcavatorRig } from './excavatorModel';
import { WALKER_SCALE, type WalkerRig, type SelfHull, type ArmProbe } from './walkerModel';
import { Legs } from './legs';
import { pressProp, surfaceVel, onDeck } from './propLoad';

const DEG = Math.PI / 180;

export interface ExcavatorInput {
  throttle: number; // -1..1 both tracks
  steer: number; // -1..1 (+ = right)
  swing: number; // -1..1
  boom: number; // -1..1 (+ = raise)
  stick: number; // -1..1 (+ = out)
  bucket: number; // -1..1 (+ = open / dump)
  aux1?: number; // -1..1 front tool (grader push blade, + = raise)
  aux2?: number; // -1..1 rear tool (grader ripper, + = raise)
}

/**
 * Skid-steer and legged machines: steering while backing heads the machine the way it is steered,
 * as in a car (back + right: the rear swings to the right). A pivot or a forward turn is unchanged.
 */
export function travelSteer(input: { throttle: number; steer: number }) {
  return input.throttle < -0.05 ? -input.steer : input.steer;
}

/** What sets one excavator apart from another of a different class. */
export interface ExcavatorSpec {
  name: string; model: string; travelLabel: string;
  /** Operating mass (kg), arm's own mass (kg), what the rams push with (N), swing motor torque (N·m). */
  mass: number; armMass: number; armForce: number; swingTorque: number;
  /** A special machine (unlocked through missions or bought), not part of the standard fleet. */
  special?: boolean;
  /** How far the bucket opens past the stick line (deg): deeper buckets need more to dump. */
  bucketOpen?: number;
}
const STANDARD: ExcavatorSpec = {
  name: 'EXCAVATOR', model: 'EX-22', travelLabel: 'TRACKS', mass: 22000, armMass: 2600, armForce: 150000, swingTorque: 70000,
};

interface Joint { angle: number; vel: number; min: number; max: number; speed: number; accel: number; }

const joint = (angle: number, min: number, max: number, speedDeg: number, accelDeg: number): Joint => ({
  angle: angle * DEG, vel: 0, min: min * DEG, max: max * DEG, speed: speedDeg * DEG, accel: accelDeg * DEG,
});

// Livery (our own): sage-teal body, cream roof, charcoal arm, black undercarriage.
const C_BODY = '#3d8f80';
const C_TRIM = '#efe4c8';
const C_ARM = '#69727a';
const C_DARK = '#1f2326';
const C_STEEL = '#8d949a';
const C_GLASS = '#253a4f';

const TRACK_HALF_SPAN = 1.15; // track centre-line offset from body centre
const TRACK_LEN = 4.2;
const RIDE_HEIGHT = 0.6;
const RAY_LEN = 0.95;
const BUCKET_CAPACITY = 0.9; // m³
/** Boom + stick mass (kg), acting at mid-boom. */
/** Narrowest half-base of the machine: centre to track edge (m). */
const TIP_BASE = 1.45;
/** Most force the rams can put on a boulder or a rock face (N), ~ a 22 t machine's breakout force. */
/** Swing motor torque (N·m): what holds the house when the bucket is pushed sideways. */
/** Firm earth the bucket shoves aside with its back or sides (m³/s): past twice this the rams start to bear, past three times they stall. */
const PUSH_LIMIT = 3.0;
/** Earth the rams cut per second before they slow to half speed (m³/s). */
const CUT_EASE = 7.0;
/** The rams never drop below this share of full speed while cutting. */
const CUT_MIN_SPEED = 0.85;
/** The standard excavator's bucket (m³): PUSH_LIMIT and CUT_EASE are for a bucket this size, and scale with the bucket. */
const STD_BUCKET = 2.1;

export class Excavator {
  readonly name: string;
  readonly model: string;
  readonly travelLabel: string;
  readonly special: boolean;
  private spec: ExcavatorSpec;
  /** Legs in place of tracks (the walking excavator). */
  legs: Legs | null = null;
  /** Centre of the house's collider over the slewing axis (machine frame, at swing 0). */
  private houseOff = new THREE.Vector3(0, 1.0, -0.4);
  readonly root = new THREE.Group();
  readonly body: RAPIER.RigidBody;
  private houseCollider: RAPIER.Collider;
  private bucketBody: RAPIER.RigidBody;
  private bucketCollider: RAPIER.Collider;

  private house: THREE.Group = new THREE.Group();
  private boom: THREE.Group = new THREE.Group();
  private stick: THREE.Group = new THREE.Group();
  private bucket: THREE.Group = new THREE.Group();
  /** The soil in the bucket, simulated as particles. */
  private rams: Ram[] = [];
  private cleats: THREE.InstancedMesh | null = null;
  private rig: ExcavatorRig | null;
  /** Joint angles at which the visual parts are in their modelled pose. */
  private rest = { boom: 0, stick: 0, bucket: 0 };
  // Bucket geometry in bucket-local space (procedural defaults; the rig supplies its own).
  private tipLocal = new THREE.Vector3(0, -0.04, 1.42);
  private mouthLocal = new THREE.Vector3(0, 0.28, 0.65);
  private openingLocal = new THREE.Vector3(0, -1, 0);
  private bucketW = BUCKET_W;

  swing = joint(0, -1e9, 1e9, 24, 22);
  boomJ = joint(28, -45, 62, 18, 36);
  stickJ = joint(-118, -160, -32, 24, 45);
  bucketJ = joint(-110, -175, 12, 40, 80);

  /** The bucket, as the soil grains see it. */
  readonly bucketH: Bucket;
  /** m³ in the bucket (as of the last grain step). */
  get load() { return this.bucketH.load; }
  /** Every tool the grains and trees see. */
  get tools() { return [this.bucketH]; }
  moved = 0; // total m³ dug
  cutting = false;
  /** Seconds left of hydraulic relief: a ram pressed against its stop or a stalled arm (for the sound). */
  relief = 0;
  private cutResist = 1;
  /** This bucket against the standard one: a bigger bucket on stronger rams takes a bigger bite in its stride. */
  private digScale = 1;
  /** Belt travel (m, for animation), belt speed (m/s) and commanded speed, per track: [left (+X), right]. */
  private beltTravel = [0, 0];
  private belt = [0, 0];
  private beltCmd = [0, 0];
  private beltTarget = [0, 0];
  private pl = [0, 0];
  /** Integrated belt position error (m): oil trapped in the travel motor holds the belt. */
  private beltHold = [0, 0];
  /** Mean slip ratio per track over the last step (0 = rolling, 1 = spinning in place). */
  readonly slip = [0, 0];
  private prevTip = new THREE.Vector3(); // root-local
  /**
   * Track ground contacts: one under each bottom roller, idler and sprocket, plus contacts round
   * the front of the idler and the back of the sprocket, where the track curves up. Each is a
   * spring along `dir` (local; straight down on the bottom run, outwards round the curves) and
   * the belt runs along `tan` there, so the curved ends of a track wrap over an edge or the toe
   * of a slope and haul the machine up it, as a real track does. jl/jt: soil shear displacement
   * (m) under that part of the track, along and across it (Janosi-Hanamoto shear model).
   */
  private contacts: { local: THREE.Vector3; dir: THREE.Vector3; tan: THREE.Vector3; bottom: boolean; side: number; jl: number; jt: number; prev: THREE.Vector3 | null; n: number }[] = [];
  /** Centre to the outside edge of a track (m): how far the machine can lean before it tips. */
  private tipBase = TIP_BASE;
  /** Half-width of the carbody between the tracks (m). */
  private carW = 0.9;
  private shoeWidth = 0.6;
  private segLen = 0.4;
  readonly totalMass: number;

  // scratch
  private v3 = new THREE.Vector3();
  private v3b = new THREE.Vector3();
  private q = new THREE.Quaternion();
  /** Walking excavator: its legs as sphere clusters, and points on its stick and bucket (see keepArmClear). */
  private legHulls: SelfHull[] | null = null;
  private armProbes: ArmProbe[] | null = null;
  /** Debug/tests: how often the arm was held off the legs. */
  armHeld = 0;

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain,
              private grains: GranularSim, x: number, z: number, yaw = 0, rig: ExcavatorRig | null = null,
              spec: Partial<ExcavatorSpec> = {}) {
    this.rig = rig;
    this.spec = { ...STANDARD, ...spec };
    this.name = this.spec.name; this.model = this.spec.model; this.travelLabel = this.spec.travelLabel;
    this.special = !!this.spec.special;
    const legRigs = rig && 'legs' in rig ? (rig as WalkerRig).legs : null;
    if (rig) {
      this.house = rig.house; this.boom = rig.boom; this.stick = rig.stick; this.bucket = rig.bucket;
      this.rest = { ...rig.rest };
      this.tipLocal.copy(rig.tipLocal); this.mouthLocal.copy(rig.mouthLocal);
      this.openingLocal.copy(rig.openingLocal).normalize(); this.bucketW = rig.bucketWidth;
    }
    const y = terrain.heightAt(x, z) + (legRigs ? Legs.standHeight + 0.15 : RIDE_HEIGHT + 0.3);
    this.body = world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
        .setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw))
        .setLinearDamping(0.05).setAngularDamping(0.6).setCanSleep(false),
    );
    const vehicleGroups = GROUPS.vehicle;
    const rt = rig?.tracks;
    const halfSpan = rt ? rt.halfSpan : TRACK_HALF_SPAN;
    const shoeW = rt ? rt.shoeWidth : 0.6;
    const idl = rt ? rt.idler : { y: -0.12, z: TRACK_LEN / 2 - 0.38, r: 0.38 };
    const spr = rt ? rt.sprocket : { y: -0.12, z: -(TRACK_LEN / 2 - 0.38), r: 0.38 };
    if (legRigs) {
      // Walking: the frame the legs hang from, high off the ground, and the house over it. The
      // legs carry the machine through their feet (legs.ts); these solids only meet what the
      // body itself runs into, or the ground if the legs fold under it.
      const k = WALKER_SCALE;
      world.createCollider(
        RAPIER.ColliderDesc.roundCuboid(1.0 * k, 0.6 * k, 1.7 * k, 0.1 * k).setTranslation(0, 0.1 * k, -0.05 * k).setMass(this.spec.mass * 0.45)
          .setFriction(0.4).setCollisionGroups(vehicleGroups), this.body);
      this.houseOff.set(-0.3 * k, 2.1 * k, -0.85 * k);
      this.houseCollider = world.createCollider(
        RAPIER.ColliderDesc.cuboid(1.7 * k, 1.25 * k, 2.0 * k).setTranslation(this.houseOff.x, this.houseOff.y, this.houseOff.z)
          .setMass(this.spec.mass * 0.55).setFriction(0.5).setCollisionGroups(vehicleGroups), this.body);
      this.legs = new Legs(world, terrain, this.body, legRigs, this.spec.mass);
      this.legHulls = (rig as WalkerRig).legHulls; this.armProbes = (rig as WalkerRig).armProbes;
      this.tipBase = this.legs.tipBase;
    } else {
    // Undercarriage, 13 t. The tracks touch the ground through the contacts in tracks(); these
    // solids only stop the machine sinking into the ground or something driven onto. The carbody
    // between the tracks has real ground clearance, and each track frame is a long capsule just
    // clear of the ground, nearly frictionless, with rounded ends: on a crest or an edge it slides
    // and rides up rather than catching, while the track contacts do the driving.
    this.tipBase = halfSpan + shoeW / 2;
    // Only touches if the track springs are crushed well past their working range.
    const frameR = 0.3, frameY = -RIDE_HEIGHT + 0.36 + frameR;
    const frameHalf = (idl.z - spr.z) / 2 - 0.25;
    const frameZ = (idl.z + spr.z) / 2;
    for (const side of [-1, 1]) {
      world.createCollider(
        RAPIER.ColliderDesc.capsule(frameHalf, frameR).setRotation({ x: Math.SQRT1_2, y: 0, z: 0, w: Math.SQRT1_2 })
          .setTranslation(side * halfSpan, frameY, frameZ).setMass(4000)
          .setFriction(0.05).setCollisionGroups(vehicleGroups), this.body);
    }
    const carW = Math.max(0.5, halfSpan - shoeW / 2 - 0.08);
    this.carW = carW;
    world.createCollider(
      RAPIER.ColliderDesc.roundCuboid(carW - 0.1, 0.18, 1.2, 0.1).setTranslation(0, 0.23, 0).setMass(5000)
        .setFriction(0.3).setCollisionGroups(vehicleGroups), this.body);
    // Upper house + counterweight: 9 t, offset rearwards (follows swing).
    this.houseCollider = world.createCollider(
      RAPIER.ColliderDesc.cuboid(1.25, 0.6, 1.5).setTranslation(0, 1.0, -0.4).setMass(9000)
        .setFriction(0.5).setCollisionGroups(vehicleGroups), this.body);
    }
    this.totalMass = this.spec.mass;

    // Kinematic bucket collider so the bucket can shove boulders and dirt.
    this.bucketBody = world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
    // A ball behind the cavity (the bucket's back), clear of where dirt pours out.
    const ks = legRigs ? WALKER_SCALE : 1;
    const back = this.mouthLocal.clone().addScaledVector(this.openingLocal, -0.4 * ks);
    this.bucketCollider = world.createCollider(
      RAPIER.ColliderDesc.ball(0.38 * ks).setTranslation(back.x, back.y, back.z).setCollisionGroups(GROUPS.tool),
      this.bucketBody);

    const pts: THREE.Vector3[] = [];
    if (legRigs) {
      // No track contacts.
    } else if (rig?.tracks) {
      pts.push(...rig.tracks.contacts);
      this.shoeWidth = rig.tracks.shoeWidth;
    } else {
      for (const side of [-1, 1]) {
        for (let k = 0; k < 9; k++) pts.push(new THREE.Vector3(side * TRACK_HALF_SPAN, 0, -TRACK_LEN / 2 + 0.3 + (k / 8) * (TRACK_LEN - 0.6)));
      }
    }
    const zs = pts.map((p) => p.z);
    if (pts.length) this.segLen = (Math.max(...zs) - Math.min(...zs)) / (pts.length / 2 - 1);
    const down = new THREE.Vector3(0, -1, 0), along = new THREE.Vector3(0, 0, 1);
    for (const p of pts) {
      this.contacts.push({ local: p.clone().setY(0), dir: down.clone(), tan: along.clone(), bottom: true, side: p.x > 0 ? 1 : -1, jl: 0, jt: 0, prev: null, n: 0 });
    }
    // Round the front of the idler and the back of the sprocket. The spring is unloaded a little
    // proud of the drawn track, so these touch before the steel would.
    for (const side of legRigs ? [] : [-1, 1]) {
      for (const [w, front] of [[idl, 1], [spr, -1]] as const) {
        for (const deg of ARC_CONTACTS) {
          const a = deg * Math.PI / 180;
          const dir = new THREE.Vector3(0, -Math.cos(a), front * Math.sin(a));
          const surf = new THREE.Vector3(side * halfSpan, w.y, w.z).addScaledVector(dir, w.r + 0.05);
          const tan = new THREE.Vector3(0, front * Math.sin(a), Math.cos(a)); // belt direction, driving forward
          this.contacts.push({ local: surf.addScaledVector(dir, -RIDE_HEIGHT), dir, tan, bottom: false, side, jl: 0, jt: 0, prev: null, n: 0 });
        }
      }
    }

    if (rig) this.root.add(rig.model);
    else this.cleats = this.buildMeshes();
    this.bucketH = grains.attachBucket(this.bucket);
    this.digScale = Math.max(1, this.bucketCapacity / STD_BUCKET);
    if (this.spec.bucketOpen !== undefined) this.bucketJ.max = this.spec.bucketOpen * DEG;
    // Boulders and logs meet the bucket's whole outer shell, not just a ball at its back.
    const hull = this.bucketH.hullPoints();
    const hullDesc = hull ? RAPIER.ColliderDesc.convexHull(hull) : null;
    if (hullDesc) {
      world.removeCollider(this.bucketCollider, false);
      this.bucketCollider = world.createCollider(hullDesc.setCollisionGroups(GROUPS.tool), this.bucketBody);
    }
    this.root.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) {
        o.castShadow = true; o.receiveShadow = true; o.layers.enable(LAYER_OUTLINE);
      }
    });
    scene.add(this.root);
    this.syncVisual();
    this.bucket.updateWorldMatrix(true, true);
    this.root.worldToLocal(this.tipWorld(this.prevTip));
  }

  // ------------------------------------------------------------------ meshes

  private buildMeshes(): THREE.InstancedMesh {
    const std = (color: string, rough = 0.6, metal = 0.1) =>
      new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal });
    const body = std(C_BODY, 0.5), trim = std(C_TRIM, 0.6), arm = std(C_ARM, 0.55, 0.2);
    const dark = std(C_DARK, 0.8), steel = std(C_STEEL, 0.35, 0.7), glass = std(C_GLASS, 0.15, 0.3);
    const box = (w: number, h: number, d: number, m: THREE.Material, x = 0, y = 0, z = 0, parent: THREE.Object3D = this.root) => {
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), m);
      mesh.position.set(x, y, z);
      parent.add(mesh);
      return mesh;
    };

    // --- Undercarriage
    const trackShape = new THREE.Shape();
    const r = 0.38, half = TRACK_LEN / 2 - r;
    trackShape.absarc(half, 0, r, -Math.PI / 2, Math.PI / 2, false);
    trackShape.absarc(-half, 0, r, Math.PI / 2, (3 * Math.PI) / 2, false);
    for (const side of [-1, 1]) {
      const g = new THREE.ExtrudeGeometry(trackShape, { depth: 0.6, bevelEnabled: true, bevelSize: 0.03, bevelThickness: 0.03, curveSegments: 8 });
      g.translate(0, 0, -0.3);
      g.rotateY(-Math.PI / 2);
      const t = new THREE.Mesh(g, dark);
      t.position.set(side * TRACK_HALF_SPAN, TRACK_Y, 0);
      this.root.add(t);
      // Sprocket and idler hubs
      for (const zz of [-half, half]) {
        const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.22, 0.66, 10), steel);
        hub.rotation.z = Math.PI / 2;
        hub.position.set(side * TRACK_HALF_SPAN, TRACK_Y, zz);
        this.root.add(hub);
      }
    }
    box(1.3, 0.35, 2.6, dark, 0, 0.05, 0); // car body
    const ring = new THREE.Mesh(new THREE.CylinderGeometry(0.8, 0.85, 0.2, 16), dark);
    ring.position.set(0, 0.3, 0);
    this.root.add(ring);

    // Cleats that scroll with each track
    const cleatGeo = new THREE.BoxGeometry(0.64, 0.07, 0.16);
    const cleats = new THREE.InstancedMesh(cleatGeo, std('#2b3034', 0.7, 0.3), 2 * CLEATS_PER_TRACK);
    this.root.add(cleats);

    // --- Upper house (swings)
    this.house.position.set(0, 0.42, 0);
    this.root.add(this.house);
    box(2.5, 0.85, 3.0, body, 0, 0.55, -0.35, this.house); // main deck
    box(2.5, 0.55, 0.7, dark, 0, 0.62, -1.95, this.house); // counterweight
    box(1.4, 0.75, 1.9, body, 0.5, 1.33, -0.75, this.house); // engine hood
    box(0.12, 0.5, 0.12, dark, 0.9, 1.9, -1.2, this.house); // exhaust stack
    // Cab on the left
    const cab = new THREE.Group();
    cab.position.set(-0.68, 0.98, 0.45);
    this.house.add(cab);
    box(1.0, 1.55, 1.25, body, 0, 0.78, 0, cab);
    box(1.04, 0.1, 1.3, trim, 0, 1.6, 0, cab); // roof
    box(0.92, 0.95, 0.05, glass, 0, 0.95, 0.63, cab); // windscreen
    box(0.05, 0.9, 1.0, glass, -0.51, 0.95, 0, cab); // side glass
    box(0.05, 0.9, 1.0, glass, 0.51, 0.95, 0, cab);
    box(2.52, 0.08, 0.1, trim, 0, 0.98, 1.15, this.house); // trim stripe

    // --- Boom (banana shape) pivot near the front-centre of the house
    this.boom.position.set(0.35, 1.0, 0.9);
    this.house.add(this.boom);
    const kink = new THREE.Vector3(0, 1.05, 2.9), tip = new THREE.Vector3(0, 0, BOOM_LEN);
    const beam = (a: THREE.Vector3, b: THREE.Vector3, w: number, h: number, parent: THREE.Object3D, m = arm) => {
      const len = a.distanceTo(b);
      const g = new THREE.BoxGeometry(w, h, len);
      g.translate(0, 0, len / 2);
      const mesh = new THREE.Mesh(g, m);
      mesh.position.copy(a);
      mesh.lookAt(parent.localToWorld(b.clone()));
      parent.add(mesh);
      return mesh;
    };
    // lookAt needs world matrices; build beams in local space instead.
    const localBeam = (a: THREE.Vector3, b: THREE.Vector3, w: number, h: number, parent: THREE.Object3D, m = arm) => {
      const len = a.distanceTo(b);
      const g = new THREE.BoxGeometry(w, h, len);
      g.translate(0, 0, len / 2);
      const mesh = new THREE.Mesh(g, m);
      mesh.position.copy(a);
      const dir = b.clone().sub(a).normalize();
      mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir);
      parent.add(mesh);
      return mesh;
    };
    void beam;
    localBeam(new THREE.Vector3(0, 0, -0.2), kink, 0.5, 0.6, this.boom);
    localBeam(kink, tip.clone().add(new THREE.Vector3(0, 0, 0.15)), 0.46, 0.52, this.boom);
    const pin = (parent: THREE.Object3D, z: number, y = 0, w = 0.62) => {
      const p = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, w, 8), steel);
      p.rotation.z = Math.PI / 2; p.position.set(0, y, z); parent.add(p);
    };
    pin(this.boom, 0);
    pin(this.boom, BOOM_LEN);

    // --- Stick
    this.stick.position.set(0, 0, BOOM_LEN);
    this.boom.add(this.stick);
    localBeam(new THREE.Vector3(0, 0.25, -0.7), new THREE.Vector3(0, 0, STICK_LEN + 0.1), 0.36, 0.42, this.stick);
    pin(this.stick, STICK_LEN, 0, 0.5);

    // --- Bucket (shell on local +Y, mouth facing local -Y, teeth at +Z)
    this.bucket.position.set(0, 0, STICK_LEN);
    this.stick.add(this.bucket);
    const outer: [number, number][] = [[0, 0], [0.22, 0.58], [0.82, 0.66], [1.22, 0.22], [1.32, -0.04]];
    const inner: [number, number][] = [[1.18, 0.08], [0.82, 0.5], [0.3, 0.44], [0.1, 0.06]];
    const shell = new THREE.Shape(outer.concat(inner).map(([u, v]) => new THREE.Vector2(u, v)));
    const shellGeo = new THREE.ExtrudeGeometry(shell, { depth: BUCKET_W, bevelEnabled: false });
    shellGeo.translate(0, 0, -BUCKET_W / 2);
    shellGeo.rotateY(-Math.PI / 2);
    this.bucket.add(new THREE.Mesh(shellGeo, arm));
    const side = new THREE.Shape(outer.map(([u, v]) => new THREE.Vector2(u, v)));
    for (const sx of [-1, 1]) {
      const sg = new THREE.ExtrudeGeometry(side, { depth: 0.05, bevelEnabled: false });
      sg.translate(0, 0, -0.025);
      sg.rotateY(-Math.PI / 2);
      const m = new THREE.Mesh(sg, arm);
      m.position.x = sx * (BUCKET_W / 2);
      this.bucket.add(m);
    }
    for (let k = 0; k < 5; k++) {
      const tooth = new THREE.Mesh(new THREE.ConeGeometry(0.06, 0.22, 4), steel);
      tooth.rotation.x = Math.PI / 2;
      tooth.position.set(-BUCKET_W / 2 + 0.1 + (k / 4) * (BUCKET_W - 0.2), -0.04, 1.4);
      this.bucket.add(tooth);
    }

    // --- Hydraulic rams (visual only)
    const boomRam = new Ram(steel, arm, 0.13);
    boomRam.attach(this.house, new THREE.Vector3(0.35, 0.5, 1.5), this.boom, new THREE.Vector3(0, -0.05, 2.2));
    const stickRam = new Ram(steel, arm, 0.11);
    stickRam.attach(this.boom, new THREE.Vector3(0, 0.55, 2.6), this.stick, new THREE.Vector3(0, 0.35, -0.65));
    const bucketRam = new Ram(steel, arm, 0.09);
    bucketRam.attach(this.stick, new THREE.Vector3(0, 0.35, 0.3), this.bucket, new THREE.Vector3(0, 0.62, 0.15));
    this.rams = [boomRam, stickRam, bucketRam];
    for (const ram of this.rams) this.root.add(ram.group);

    return cleats;
  }

  // ------------------------------------------------------------------ physics

  step(dt: number, input: ExcavatorInput) {
    const loadFrac = this.load / this.bucketCapacity;
    this.relief = Math.max(0, this.relief - dt);
    // Hydraulic joints: ramp toward commanded speed; slower when loaded or cutting.
    const resist = this.cutResist;
    const saved = [this.swing.angle, this.boomJ.angle, this.stickJ.angle, this.bucketJ.angle];
    this.driveJoint(this.swing, input.swing, dt, 1);
    this.driveJoint(this.boomJ, input.boom, dt, resist * (input.boom > 0 ? 1 - 0.3 * loadFrac : 1));
    this.driveJoint(this.stickJ, input.stick, dt, resist);
    this.driveJoint(this.bucketJ, input.bucket, dt, resist);
    if (this.legHulls) this.keepArmClear(saved);

    // Swing collider follows the house.
    const sq = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), this.swing.angle);
    const off = new THREE.Vector3(this.houseOff.x, 0, this.houseOff.z).applyQuaternion(sq);
    this.houseCollider.setTranslationWrtParent({ x: off.x, y: this.houseOff.y, z: off.z });
    this.houseCollider.setRotationWrtParent(sq);

    this.syncVisual();
    this.root.updateMatrixWorld(true);

    if (this.legs) this.legs.step(dt, input.throttle, travelSteer(input), this.machineCom());
    else this.tracks(dt, input);
    this.armForces(dt);
    const propStall = this.propReaction(dt);
    const machineStall = this.machineReaction(dt);
    if (this.dig(dt, saved) || propStall || machineStall) {
      // Hydraulic stall: the bucket is pressed into something it cannot cut,
      // so the arm stops moving rather than driving through it.
      [this.swing.angle, this.boomJ.angle, this.stickJ.angle, this.bucketJ.angle] = saved;
      this.relief = 0.15;
      for (const j of [this.swing, this.boomJ, this.stickJ, this.bucketJ]) j.vel *= 0.3;
      this.syncVisual();
      this.root.updateMatrixWorld(true);
      // The snap-back is not bucket motion: don't let next step read it as pressing down.
      this.root.worldToLocal(this.tipWorld(this.prevTip));
    }

    // Move the kinematic bucket collider.
    this.bucket.getWorldPosition(this.v3);
    this.bucket.getWorldQuaternion(this.q);
    this.bucketBody.setNextKinematicTranslation(this.v3);
    this.bucketBody.setNextKinematicRotation(this.q);

    // The grains (the earth in motion) are stepped once all machines have moved: see main.ts.
  }

  /**
   * The walking excavator's arm can reach round to its own legs. The legs carry no colliders (they stand on the
   * ground by force, see legs.ts), so the stick and bucket are kept out of them here: a joint whose motion would
   * push the arm further into a leg stops, as the relief valves stop it against rock, while motions that keep
   * clear or back out go on. `saved` holds the joint angles before this step's motion.
   */
  private keepArmClear(saved: number[]) {
    const joints = [this.swing, this.boomJ, this.stickJ, this.bucketJ];
    const now = joints.map((j) => j.angle);
    const pose = (a: number[]) => {
      joints.forEach((j, i) => { j.angle = a[i]; });
      this.syncVisual();
      this.root.updateMatrixWorld(true);
    };
    pose(saved);
    this.legs!.updateVisual(this.root);
    const before = this.armInLegs();
    pose(now);
    if (this.armInLegs() <= before + 1e-4) return;
    // Let through each joint whose own motion doesn't drive the arm into a leg.
    const ok = saved.slice();
    for (let i = 0; i < 4; i++) {
      if (now[i] === saved[i]) continue;
      const a = saved.slice(); a[i] = now[i];
      pose(a);
      if (this.armInLegs() <= before + 1e-4) ok[i] = now[i];
    }
    pose(ok);
    if (this.armInLegs() > before + 1e-4) pose(saved);
    joints.forEach((j, i) => { if (j.angle !== now[i]) j.vel = 0; });
    this.armHeld++;
  }

  /** How deep the arm's probe points are inside the legs (summed over the legs' spheres, m), with a small margin. */
  private armInLegs() {
    const MARGIN = 0.06;
    const inv = new THREE.Matrix4(), m = new THREE.Matrix4(), p = this.v3, hc = this.v3b, pc = new THREE.Vector3();
    let pen = 0;
    for (const pr of this.armProbes!) {
      pc.copy(pr.centre).applyMatrix4(pr.obj.matrixWorld);
      for (const h of this.legHulls!) {
        hc.copy(h.centre).applyMatrix4(h.obj.matrixWorld);
        if (hc.distanceTo(pc) > h.radius + pr.radius + MARGIN) continue;
        m.multiplyMatrices(inv.copy(h.obj.matrixWorld).invert(), pr.obj.matrixWorld);
        for (const q of pr.pts) {
          p.copy(q).applyMatrix4(m);
          if (p.distanceTo(h.centre) > h.radius + MARGIN) continue;
          for (const s of h.spheres) { const e = s.r + MARGIN - p.distanceTo(s.c); if (e > 0) pen += e; }
        }
      }
    }
    return pen;
  }

  private driveJoint(j: Joint, cmd: number, dt: number, factor: number) {
    const target = THREE.MathUtils.clamp(cmd, -1, 1) * j.speed * factor;
    const dv = THREE.MathUtils.clamp(target - j.vel, -j.accel * dt, j.accel * dt);
    j.vel += dv;
    j.angle += j.vel * dt;
    if (j.angle < j.min) { j.angle = j.min; j.vel = 0; if (cmd < -0.3) this.relief = 0.1; }
    if (j.angle > j.max) { j.angle = j.max; j.vel = 0; if (cmd > 0.3) this.relief = 0.1; }
  }

  /**
   * Crawler tracks. Each track is a belt driven by a flow-controlled hydraulic travel motor
   * (speed set by the joystick, force limited by relief pressure) with a holding brake.
   * The belt grips the ground through soil shear (Janosi-Hanamoto: force grows with shear
   * displacement up to cohesion·area + load·tanφ), so tracks hold firmly when parked, pull
   * with realistic drawbar force, and spin, dig in and throw dirt when they cannot move.
   */
  private tracks(dt: number, input: ExcavatorInput) {
    // Commanded belt speeds (left = +X side). Pump flow ramps rather than jumping.
    const target = beltTargets(input, TRAVEL.maxSpeed, TRAVEL.turnSpeed, this.beltTarget);
    const travelling = Math.abs(input.throttle) > 0.02 || Math.abs(input.steer) > 0.02;
    rampBelts(target, this.beltCmd, this.belt, TRAVEL.ramp, TRAVEL.decel, dt);

    const t = this.body.translation(), r = this.body.rotation();
    const pos = this.v3.set(t.x, t.y, t.z);
    const rot = this.q.set(r.x, r.y, r.z, r.w);
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(rot);
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(rot);
    const right = new THREE.Vector3(-1, 0, 0).applyQuaternion(rot); // +X is left when facing +Z
    const nC = this.contacts.filter((c) => c.bottom).length;
    const kN = SUSP_K * 12 / nC, cN = SUSP_C * 12 / nC;
    const area = this.shoeWidth * this.segLen;

    // 1. Normal loads and ground properties at each contact.
    const st = this.contacts.map((ct) => {
      const origin = ct.local.clone().applyQuaternion(rot).add(pos);
      const dir = ct.dir.clone().applyQuaternion(rot), tan = ct.tan.clone().applyQuaternion(rot);
      // Contact-point velocity from how far it actually moved (the body's velocity read
      // mid-step carries the gravity increment, which on a tilt reads as fake slip).
      const pv = ct.prev ? origin.clone().sub(ct.prev).divideScalar(dt) : new THREE.Vector3();
      ct.prev = origin.clone();
      const hit = this.world.castRay(new RAPIER.Ray(origin, dir), RAY_LEN, true, undefined, GROUPS.groundQuery, undefined, this.body);
      const dist = hit ? hit.timeOfImpact : RAY_LEN;
      const point = origin.clone().addScaledVector(dir, dist);
      // Speed over what it stands on (a moving deck carries it).
      if (hit) pv.sub(surfaceVel(hit.collider, point, new THREE.Vector3()));
      const compression = RIDE_HEIGHT - dist;
      // Round the idler and sprocket the track is backed by the wheel itself: stiffer.
      const k = ct.bottom ? 1 : ARC_STIFF;
      const normal = hit && compression > 0 ? Math.max(0, k * (kN * compression + cN * pv.dot(dir))) : 0;
      ct.n = normal;
      const soil = this.groundAt(point);
      return {
        ct, point, normal, dir, tan, vf: pv.dot(tan), vl: pv.dot(right), prop: hit?.collider,
        fmax: soil.c * area + normal * soil.tanPhi, K: soil.K, soil,
        fl: 0, ft: 0,
      };
    });

    // 2. Belts and soil shear, sub-stepped (stiff hydraulic drive against stiff soil).
    const SUB = 8, h = dt / SUB;
    const sideLoad = [0, 0];
    for (const c of st) sideLoad[c.ct.side > 0 ? 0 : 1] += c.normal;
    for (let sub = 0; sub < SUB; sub++) {
      const ground = [0, 0];
      for (const c of st) {
        const si = c.ct.side > 0 ? 0 : 1;
        if (c.normal <= 0) { c.ct.jl = 0; c.ct.jt = 0; continue; }
        const slipL = this.belt[si] - c.vf, slipT = -c.vl;
        c.ct.jl += slipL * h;
        c.ct.jt += slipT * h;
        let m = Math.hypot(c.ct.jl, c.ct.jt) / c.K;
        if (m > SHEAR_SAT) { const k = SHEAR_SAT / m; c.ct.jl *= k; c.ct.jt *= k; m = SHEAR_SAT; }
        let fl = 0, ft = 0;
        // A belt curving round a wheel slides sideways far more easily than the flat run.
        const lat = c.ct.bottom ? TRAVEL.lateral : ARC_LATERAL;
        if (m > 1e-9) {
          const mag = c.fmax * (1 - Math.exp(-m));
          fl = mag * (c.ct.jl / c.K) / m;
          ft = lat * mag * (c.ct.jt / c.K) / m;
          if (m < SHEAR_SAT) { // soil is still elastic here: a little damping keeps it from ringing
            const cd = 0.1 * c.fmax / c.K;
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
        // Travel motor: stiff speed control up to its force limit; the brake holds when idle.
        // Driving, the pump's share of engine power caps force × speed, so a steep climb is slow.
        const fMax = travelling ? Math.min(TRAVEL.motorForce, TRAVEL.power / Math.max(Math.abs(v), 0.4)) : TRAVEL.brakeForce;
        // Flow-controlled: belt position follows the commanded flow (PI), up to the relief force.
        const e = this.beltCmd[si] - v;
        this.beltHold[si] = THREE.MathUtils.clamp(this.beltHold[si] + e * h, -fMax / TRAVEL.hold, fMax / TRAVEL.hold);
        const motor = THREE.MathUtils.clamp(TRAVEL.stiffness * e + TRAVEL.hold * this.beltHold[si], -fMax, fMax);
        // Internal undercarriage resistance (rollers, pins, packed dirt).
        const internal = TRAVEL.internal * sideLoad[si] * Math.tanh(v / 0.05);
        this.belt[si] += ((motor - internal - ground[si]) / TRAVEL.beltMass) * h;
      }
    }
    for (let si = 0; si < 2; si++) this.beltTravel[si] += this.belt[si] * dt;

    // 3. Push the machine, and let the tracks work the ground.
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
        if (c.soil.loose <= 0.06) rutGround(this.terrain, c.point, c.tan, this.shoeWidth, this.segLen, c.normal, dt);
      }
      this.workGround(c.point, c.soil, slipSpeed, vb - c.vf, fwd, right, c.normal, area, dt);
    }
    for (let si = 0; si < 2; si++) this.slip[si] = slipN[si] ? Math.min(1, slipSum[si] / slipN[si]) : 0;
    for (let si = 0; si < 2; si++) if (pn[si]) trackPrint(this.terrain, `${this.body.handle}:t${si}`, px[si] / pn[si], pz[si] / pn[si], this.shoeWidth);
    this.belly(pos, rot, fwd, right, up);
  }

  /**
   * The carbody ploughs loose fill: where the belly between the tracks would sit on a heap of
   * loose soil, the soil is shoved out past the tracks instead of holding the machine up off
   * them. Firm ground still grounds it. Volume is conserved.
   */
  private belly(pos: THREE.Vector3, rot: THREE.Quaternion, fwd: THREE.Vector3, right: THREE.Vector3, up: THREE.Vector3) {
    const tr = this.terrain;
    if (up.y < 0.5) return;
    const p = this.v3b;
    for (const lz of [-1.65, -0.9, 0, 0.9, 1.65]) {
      for (const lx of [-0.5, 0.5]) {
        p.set(lx * this.carW, BELLY_Y, lz).applyQuaternion(rot).add(pos);
        if (!tr.inBounds(p.x, p.z, 3)) continue;
        const ground = tr.heightAt(p.x, p.z);
        if (ground < p.y - 0.02) continue;
        const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
        const loose = tr.loose[i] ?? 0;
        const floor = Math.max(p.y - 0.06, ground - loose);
        if (floor >= ground - 0.005) continue;
        const got = tr.cut(p.x, p.z, fwd.x, fwd.z, this.carW * 0.5, 0.45, floor, 0.4);
        if (got <= 0) continue;
        const off = (this.tipBase + 0.35) * Math.sign(lx || 1);
        tr.depositAt(p.x - right.x * off, p.z - right.z * off, got);
      }
    }
  }

  /** Soil under one track contact: cohesion c (Pa), friction tanφ, shear deformation modulus K (m). */
  private groundAt(p: THREE.Vector3) {
    const tr = this.terrain;
    const i = tr.index(Math.round(tr.toGrid(p.x)), Math.round(tr.toGrid(p.z)));
    const loose = tr.loose[i] ?? 0, soil = tr.soil[i] ?? 0;
    if (loose + soil < 0.03) return { ...GROUND.rock, loose };
    if (loose > 0.12) return { ...GROUND.loose, loose };
    return { ...GROUND.compact, loose };
  }

  /**
   * Ruts and spin-outs: a loaded track presses loose fill out to its sides, and a
   * spinning track shears the soil under it and throws it backwards. Volume is conserved.
   */
  private workGround(p: THREE.Vector3, g: { loose: number; dig: number }, slipSpeed: number, slipDir: number,
                     fwd: THREE.Vector3, right: THREE.Vector3, normal: number, area: number, dt: number) {
    const tr = this.terrain;
    if (!tr.inBounds(p.x, p.z, 3)) return;
    const ground = tr.heightAt(p.x, p.z);
    // Sinkage in loose fill: material squeezes out sideways into low berms.
    if (g.loose > 0.06 && normal > 0) {
      // Sinks by ground pressure: wide shoes spread the weight and float on soft fill.
      const press = Math.min(1, normal / area / SINK_PRESSURE);
      const vol = Math.min((g.loose - 0.06) * area, 0.05 * press * dt * area);
      const got = tr.cut(p.x, p.z, fwd.x, fwd.z, this.shoeWidth / 2, this.segLen / 2, ground - (g.loose - 0.06), vol);
      if (got > 0) {
        const off = this.shoeWidth / 2 + 0.3;
        tr.depositAt(p.x + right.x * off, p.z + right.z * off, got / 2);
        tr.depositAt(p.x - right.x * off, p.z - right.z * off, got / 2);
      }
    }
    // Spinning: grousers dig and fling soil out behind the direction the belt runs.
    if (slipSpeed > 0.35 && g.dig > 0) {
      const vol = g.dig * area * (slipSpeed - 0.35) * dt;
      // Grousers only bite so deep: a spinning track scuffs a shallow trough, it doesn't bury itself.
      const got = tr.cut(p.x, p.z, fwd.x, fwd.z, this.shoeWidth / 2, this.segLen / 2, ground - 0.1, vol);
      if (got > 0) {
        const back = -Math.sign(slipDir) * (0.8 + Math.random() * 0.6);
        tr.depositAt(p.x + fwd.x * back, p.z + fwd.z * back, got);
      }
    }
  }

  /** The whole machine's centre of mass, arm and load included (machine frame, x and z). */
  machineCom() {
    const c = this.body.worldCom();
    const body = this.root.worldToLocal(new THREE.Vector3(c.x, c.y, c.z));
    const boomMid = this.root.worldToLocal(this.boom.getWorldPosition(new THREE.Vector3())
      .add(this.stick.getWorldPosition(new THREE.Vector3())).multiplyScalar(0.5));
    const bucketAt = this.root.worldToLocal(this.bucket.getWorldPosition(new THREE.Vector3()));
    const bucketMass = 1400 + Math.min(this.load, this.bucketCapacity) * 1700;
    const m = this.spec.armMass + bucketMass;
    return body.multiplyScalar(this.totalMass).addScaledVector(boomMid, this.spec.armMass).addScaledVector(bucketAt, bucketMass)
      .divideScalar(this.totalMass + m).setY(0);
  }

  /** Arm, bucket and payload weight act on the chassis where they really are. */
  private armForces(dt: number) {
    const g = 9.81;
    this.stick.getWorldPosition(this.v3); // boom tip
    const boomMid = this.v3.clone();
    this.boom.getWorldPosition(this.v3b);
    boomMid.add(this.v3b).multiplyScalar(0.5);
    const bucketAt = this.bucket.getWorldPosition(new THREE.Vector3());
    // Payload: at most a heaped load for a bucket of this machine's class (the model's bucket is
    // drawn larger than a real 22 t machine's, which carries ~1.4 m³ heaped).
    let bucketMass = 1400 + Math.min(this.load, 1.4) * 1700;
    // A bucket resting on or in the ground is carried by the ground, not by the arm.
    const ground = this.terrain.heightAt(bucketAt.x, bucketAt.z);
    bucketMass *= THREE.MathUtils.clamp((bucketAt.y - ground) / 0.6, 0, 1);
    // The arm and its load never outweigh the machine: their overturning moment about the
    // machine's centre of mass is held below what would tip it over its narrowest base (the
    // track edge), as a machine's rated lift is. Only the arm pushing on something can tilt it.
    const com = this.body.worldCom();
    const lever = (p: THREE.Vector3) => Math.hypot(p.x - com.x, p.z - com.z);
    const moment = this.spec.armMass * lever(boomMid) + bucketMass * lever(bucketAt);
    const limit = 0.7 * this.totalMass * this.tipBase;
    const k = moment > limit ? limit / moment : 1;
    this.body.applyImpulseAtPoint({ x: 0, y: -this.spec.armMass * g * dt * k, z: 0 }, boomMid, true);
    this.body.applyImpulseAtPoint({ x: 0, y: -bucketMass * g * dt * k, z: 0 }, bucketAt, true);
  }

  /**
   * Boulders and other loose props the bucket touched last step push back on the machine with
   * the force it took to move them. Beyond what the rams can give, the arm stalls (relief
   * valve) and the push goes into tilting or shoving the machine instead.
   * Returns true when the arm should stall.
   */
  private propReaction(dt: number): boolean {
    let stall = false;
    const imp = new THREE.Vector3(), at = new THREE.Vector3();
    const one = new THREE.Vector3();
    this.world.contactPairsWith(this.bucketCollider, (other) => {
      one.set(0, 0, 0);
      this.world.contactPair(this.bucketCollider, other, (m, flipped) => {
        const n = m.normal();
        const sgn = flipped ? -1 : 1; // normal from the bucket towards the prop
        for (let i = 0; i < m.numSolverContacts(); i++) {
          const j = m.contactImpulse(i);
          const p = m.solverContactPoint(i);
          if (!p || j <= 0) continue;
          one.add({ x: -n.x * j * sgn, y: -n.y * j * sgn, z: -n.z * j * sgn } as THREE.Vector3);
          at.set(p.x, p.y, p.z);
        }
      });
      // A stone riding in the bucket is load, not an obstacle: it bears on the arm with little
      // more than its weight, however the solver kicked it this step. Heavy things push in full.
      const b = other.parent();
      if (b && b.isDynamic() && b.mass() < this.totalMass * 0.05) {
        const cap = b.mass() * 9.81 * 3 * dt, l = one.length();
        if (l > cap) one.multiplyScalar(cap / l);
      }
      imp.add(one);
    });
    if (imp.lengthSq() < 1e-6) return false;
    return this.armReaction(imp.divideScalar(Math.max(dt, 1e-4)), at, dt) || stall;
  }

  /**
   * Apply a force (N) that something pushes back on the bucket with, at `at`, to the machine,
   * as the hydraulics transmit it: around the swing axis only up to the swing motor's torque,
   * overall only up to the rams' force, and fading out as the machine tilts (relief valves open
   * long before it could flip). Returns true if a limit was reached (the arm stalls).
   */
  private armReaction(force: THREE.Vector3, at: THREE.Vector3, dt: number): boolean {
    let stall = false;
    const com = this.body.worldCom();
    const r = new THREE.Vector3(at.x - com.x, 0, at.z - com.z);
    const lever = Math.max(r.length(), 1);
    const tan = new THREE.Vector3(-r.z, 0, r.x).divideScalar(lever);
    const ft = force.dot(tan), ftMax = this.spec.swingTorque / lever;
    if (Math.abs(ft) > ftMax) { force.addScaledVector(tan, Math.sign(ft) * ftMax - ft); stall = true; }
    const f = force.length();
    if (f > this.spec.armForce) { force.multiplyScalar(this.spec.armForce / f); stall = true; }
    force.multiplyScalar(this.liftable() * dt);
    this.body.applyImpulseAtPoint(force, at, true);
    return stall;
  }

  /**
   * The bucket, stick and boom meeting another machine: they push it (see machineContact.ts), up
   * to what the rams give, and the push comes back on this machine through the arm.
   */
  private machineReaction(dt: number): boolean {
    if (!this.pushShapes) {
      const shape = this.bucketCollider.shape;
      this.pushShapes = [
        { key: 'bucket', shape, pos: new THREE.Vector3(), rot: new THREE.Quaternion() },
        { key: 'boom', shape: new RAPIER.Capsule(1, 0.32), pos: new THREE.Vector3(), rot: new THREE.Quaternion() },
        { key: 'stick', shape: new RAPIER.Capsule(1, 0.24), pos: new THREE.Vector3(), rot: new THREE.Quaternion() },
      ];
      this.push = new ToolPush(this.world, this.spec.armForce, [this.body, this.bucketBody]);
    }
    const [bk, bm, st] = this.pushShapes;
    const off = this.bucketCollider.translationWrtParent() ?? { x: 0, y: 0, z: 0 };
    this.bucket.getWorldQuaternion(bk.rot);
    this.bucket.getWorldPosition(bk.pos).add(new THREE.Vector3(off.x, off.y, off.z).applyQuaternion(bk.rot));
    const a = this.boom.getWorldPosition(new THREE.Vector3()), b = this.stick.getWorldPosition(new THREE.Vector3());
    const c = this.bucket.getWorldPosition(new THREE.Vector3());
    // Arm members: from pin to pin, short of the pins so they don't reach into the house or bucket.
    const seg = (p: PushShape, from: THREE.Vector3, to: THREE.Vector3, r: number) => {
      const d = to.clone().sub(from), len = d.length();
      const inset = Math.min(r + 0.1, len * 0.3);
      const f = from.clone().addScaledVector(d, inset / len), t = to.clone().addScaledVector(d, -inset / len);
      capsulePose(f, t, p.pos, p.rot);
      (p.shape as RAPIER.Capsule).halfHeight = Math.max(0.05, (len - 2 * inset) / 2);
    };
    seg(bm, a, b, 0.32);
    seg(st, b, c, 0.24);
    const r = this.push!.step(this.pushShapes, dt);
    if (r.force.lengthSq() < 1e-6) return false;
    return this.armReaction(r.force, r.at, dt) || r.stall;
  }
  private pushShapes: PushShape[] | null = null;
  private push: ToolPush | null = null;

  private tipWorld(out: THREE.Vector3) { return this.bucket.localToWorld(out.copy(this.tipLocal)); }
  private mouthWorld(out: THREE.Vector3) { return this.bucket.localToWorld(out.copy(this.mouthLocal)); }

  /**
   * How much more the arm may lever the machine: the boom
   * can lift the tracks off the ground, but the relief valves open long before it could flip it.
   * (1 level with the ground under it … 0 at 20° off it)
   */
  private liftable() {
    const r = this.body.rotation(), t = this.body.translation();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(r.x, r.y, r.z, r.w));
    // Relative to the ground under the tracks: on a slope the machine may still lever itself.
    const T = this.terrain, e = 2;
    const n = new THREE.Vector3(T.heightAt(t.x - e, t.z) - T.heightAt(t.x + e, t.z), 2 * e, T.heightAt(t.x, t.z - e) - T.heightAt(t.x, t.z + e)).normalize();
    const tilt = Math.acos(THREE.MathUtils.clamp(up.dot(n), -1, 1));
    return THREE.MathUtils.clamp(1 - tilt / 0.35, 0, 1);
  }

  /** Returns true when the arm should stall this step. */
  private prevPen = 0;
  private dig(dt: number, saved: number[]): boolean {
    const tip = this.tipWorld(new THREE.Vector3());
    // Tip velocity from the arm's own motion (machine frame), so the body rocking on its
    // suspension is not mistaken for the operator driving the bucket somewhere.
    const tipL = this.root.worldToLocal(tip.clone());
    const tipVel = tipL.clone().sub(this.prevTip).divideScalar(Math.max(dt, 1e-4))
      .applyQuaternion(this.root.getWorldQuaternion(new THREE.Quaternion()));
    this.prevTip.copy(tipL);
    const ground = this.terrain.heightAt(tip.x, tip.z);
    const rockY = this.terrain.rockAt(tip.x, tip.z);
    this.cutting = false;

    const bq = this.bucket.getWorldQuaternion(new THREE.Quaternion());
    const opening = this.openingLocal.clone().applyQuaternion(bq); // direction the cavity opens
    const teeth = new THREE.Vector3(0, 0, 1).applyQuaternion(bq);
    // Pushed any way but back-first, the bucket cuts: the earth its steel now overlaps
    // leaves the ground as grains (into the cavity, or heaped over the bucket).
    const speed = tipVel.length();
    const dir = speed > 1e-4 ? tipVel.clone().divideScalar(speed) : new THREE.Vector3();
    const scooping = speed > 0.05 && (dir.dot(opening) > 0.15 || dir.dot(teeth) > 0.6);
    const liftingOut = dir.y > 0.3;
    const pressingDown = !scooping && !liftingOut && dir.y < -0.2 && speed > 0.02;
    // The rams can cut soil into the mouth readily, but pushing earth aside with the back,
    // bottom or sides of the bucket takes far more force: much of that and the arm stalls,
    // the bucket bears on the ground and lifts the machine instead.
    const probe = this.bucketH.excavate(false);
    const pushRate = probe.pushed / Math.max(dt, 1e-4);
    let bearing = 0;
    const pushLimit = PUSH_LIMIT * this.digScale;
    if (pushRate > 2 * pushLimit) bearing = Math.min(1, (pushRate - 2 * pushLimit) / pushLimit);
    // Pulling up out of the ground breaks the earth over the bucket loose: slow, never stalled.
    if (bearing >= 1 && !liftingOut) {
      // Three times the limit: the arm can't shove that, it stalls and bears on the ground.
      [this.swing.angle, this.boomJ.angle, this.stickJ.angle, this.bucketJ.angle] = saved;
      for (const j of [this.swing, this.boomJ, this.stickJ, this.bucketJ]) j.vel *= 0.2;
      this.syncVisual();
      this.root.updateMatrixWorld(true);
      this.root.worldToLocal(this.tipWorld(this.prevTip));
      // The earth pushes back against the way the bucket was driven (relief pressure caps it).
      const at = this.bucket.getWorldPosition(new THREE.Vector3());
      const f = this.totalMass * 9.81 * 0.45;
      if (speed > 1e-3) this.armReaction(new THREE.Vector3(-dir.x * f, -dir.y * f, -dir.z * f), at, dt);
    }
    const dug = this.bucketH.excavate(true);
    this.moved += dug.native;
    // Cutting force: the more earth moved per second, the more the rams slow.
    const rate = (dug.cut + dug.pushed) / Math.max(dt, 1e-4) + bearing * this.digScale;
    this.cutResist = rate > 0.02 * this.digScale ? Math.max(CUT_MIN_SPEED, 1 / (1 + rate / (CUT_EASE * this.digScale))) : 1;
    this.cutting = rate > 0.02 * this.digScale;

    // Reaction: the bucket pressed into rock, or its back pushed down into the ground,
    // lifts the machine (and the arm stalls rather than driving through).
    const solidY = pressingDown ? Math.max(rockY, ground - 0.2) : rockY;
    const pen = solidY - tip.y;
    let stall = false;
    if (pen > 0) {
      // Limited by hydraulic force: enough to lift the front of the machine, never to flip it.
      const f = Math.min(pen * 2000000, this.spec.armForce * (1 - bearing));
      // Into the ground: straight up. Into rock: along the rock face's normal, so pushing
      // against a cliff shoves and tilts the machine back.
      const n = new THREE.Vector3(0, 1, 0);
      if (!pressingDown || rockY > ground - 0.2) {
        const e = 0.35, T = this.terrain;
        n.set(T.rockAt(tip.x - e, tip.z) - T.rockAt(tip.x + e, tip.z), 2 * e, T.rockAt(tip.x, tip.z - e) - T.rockAt(tip.x, tip.z + e)).normalize();
      }
      this.armReaction(n.multiplyScalar(f), tip, dt);
      this.cutting = true;
      // Stall only motion that drives deeper; backing out of rock is always allowed.
      stall = pen > 0.08 && pen > this.prevPen + 1e-4;
    }
    this.prevPen = Math.max(pen, 0);

    return stall;
  }

  // ------------------------------------------------------------------ visuals

  syncVisual() {
    const t = this.body.translation(), r = this.body.rotation();
    this.root.position.set(t.x, t.y, t.z);
    this.root.quaternion.set(r.x, r.y, r.z, r.w);
    this.house.rotation.y = this.swing.angle;
    this.boom.rotation.x = -(this.boomJ.angle - this.rest.boom);
    this.stick.rotation.x = -(this.stickJ.angle - this.rest.stick);
    this.bucket.rotation.x = -(this.bucketJ.angle - this.rest.bucket);
  }

  /** Per-frame visual extras (rams, cleats). */
  updateVisual() {
    this.syncVisual();
    this.root.updateMatrixWorld(true);
    if (this.legs) this.legs.updateVisual(this.root);
    if (this.rig) { this.rig.update(); this.rig.tracks?.update(this.beltTravel[0], this.beltTravel[1]); return; }
    for (const ram of this.rams) ram.update(this.root);
    // Cleats run around a stadium-shaped loop per track.
    const m = new THREE.Matrix4(), p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3(1, 1, 1);
    const r = 0.4, half = TRACK_LEN / 2 - 0.38, straight = 2 * half, loop = 2 * straight + 2 * Math.PI * r;
    let i = 0;
    for (let side = 0; side < 2; side++) {
      const x = (side === 0 ? 1 : -1) * TRACK_HALF_SPAN;
      for (let k = 0; k < CLEATS_PER_TRACK; k++) {
        let d = ((k / CLEATS_PER_TRACK) * loop - this.beltTravel[side]) % loop;
        if (d < 0) d += loop;
        let y: number, z: number, ang: number;
        if (d < straight) { z = -half + d; y = -r; ang = 0; } // bottom run, moving forward
        else if (d < straight + Math.PI * r) { const a = (d - straight) / r; z = half + Math.sin(a) * r; y = -Math.cos(a) * r; ang = a; }
        else if (d < 2 * straight + Math.PI * r) { z = half - (d - straight - Math.PI * r); y = r; ang = Math.PI; }
        else { const a = (d - 2 * straight - Math.PI * r) / r; z = -half - Math.sin(a) * r; y = Math.cos(a) * r; ang = Math.PI + a; }
        p.set(x, y + TRACK_Y, z);
        q.setFromAxisAngle(new THREE.Vector3(1, 0, 0), -ang);
        m.compose(p, q, s);
        this.cleats!.setMatrixAt(i++, m);
      }
    }
    this.cleats!.instanceMatrix.needsUpdate = true;
  }

  get bucketCapacity() { return this.bucketH.volume || BUCKET_CAPACITY; }
  /** Debug/tests: fill the bucket with a settled load of soil taken from nowhere. */
  debugFill(volume: number) { this.bucketH.prefill(volume); this.bucketH.load = volume; }
  /** Belt speeds (m/s), left and right. */
  get beltSpeeds() { return this.legs ? [this.legs.speed, 0] : this.belt; }
  /** Shoe pitch (m), for the clank rate. */
  get shoePitch() { return this.legs ? 0.6 * WALKER_SCALE : this.rig?.tracks ? this.rig.tracks.pitch : TRACK_LEN * 2.4 / CLEATS_PER_TRACK; }
  /** The walking excavator's feet (debug/tests). */
  get feet() { return this.legs?.feet ?? []; }
  /** Forget track contact history (after a teleport or reset). */
  resetContacts() {
    for (const c of this.contacts) { c.prev = null; c.jl = 0; c.jt = 0; }
    this.belt = [0, 0]; this.beltCmd = [0, 0]; this.beltHold = [0, 0];
    this.legs?.reset();
  }
  /** World-space direction the bucket's open face points (debug/tests). */
  openingDir() {
    return this.openingLocal.clone().applyQuaternion(this.bucket.getWorldQuaternion(new THREE.Quaternion()));
  }
  /** Trees: how fast the house is swinging. */
  get swingSpeed() { return this.swing.vel; }
  /** Fastest it travels (m/s), in its top gear: on its tracks, or walking. */
  get topSpeed() { return this.legs ? this.legs.topSpeed : TRAVEL.maxSpeed; }

  get speed() {
    const v = this.body.linvel();
    return Math.hypot(v.x, v.z);
  }
}

const BOOM_LEN = 5.6;
const STICK_LEN = 2.9;
const BUCKET_W = 1.15;
const CLEATS_PER_TRACK = 34;
const TRACK_Y = -0.12;
/** Grip stiffness (1/s², per unit contact mass) and damping (1/s). ~2.2 Hz, near-critical. */
/** Track suspension (per contact, scaled for 12 contacts): the frame is near-rigid, the soil gives. */
const SUSP_K = 160000;
const SUSP_C = 22000;
/** Hydraulic travel drive (per track) for a ~22 t machine: 4.5 km/h top speed, ~100 kN drawbar each side. */
const TRAVEL = {
  maxSpeed: 1.5, turnSpeed: 0.72, ramp: 0.72, decel: 2.5,
  motorForce: 100000, brakeForce: 220000, stiffness: 600000, hold: 400000, beltMass: 1800,
  internal: 0.035, lateral: 1.0,
  power: 66000, // W per track
};
/** Angles (deg from straight down) of the contacts round the front of the idler and back of the sprocket. */
const ARC_CONTACTS = [35, 60, 82];
const ARC_STIFF = 3;
const ARC_LATERAL = 0.15;
/** Underside of the carbody (body frame, m). */
const BELLY_Y = -0.05;
/** Ground pressure (Pa) under one track contact at which loose fill squeezes out fastest. */
const SINK_PRESSURE = 80000;
/** Shear displacement (in units of K) past which the soil is fully sheared and slides. */
const SHEAR_SAT = 4;
/** Ground: cohesion c (Pa), tanφ, shear modulus K (m), dig: how readily a spinning track digs it. */
const GROUND = {
  compact: { c: 9000, tanPhi: 0.65, K: 0.035, dig: 0.02 },
  loose: { c: 2500, tanPhi: 0.62, K: 0.05, dig: 0.06 },
  rock: { c: 0, tanPhi: 0.6, K: 0.01, dig: 0 },
};

/** A hydraulic cylinder drawn between two anchors on different parts. */
class Ram {
  group = new THREE.Group();
  private barrel: THREE.Mesh;
  private rod: THREE.Mesh;
  private a!: { obj: THREE.Object3D; p: THREE.Vector3 };
  private b!: { obj: THREE.Object3D; p: THREE.Vector3 };

  constructor(steel: THREE.Material, body: THREE.Material, radius: number) {
    const bg = new THREE.CylinderGeometry(radius, radius, 1, 10);
    bg.translate(0, 0.5, 0); bg.rotateX(Math.PI / 2);
    const rg = new THREE.CylinderGeometry(radius * 0.55, radius * 0.55, 1, 8);
    rg.translate(0, 0.5, 0); rg.rotateX(Math.PI / 2);
    this.barrel = new THREE.Mesh(bg, body);
    this.rod = new THREE.Mesh(rg, steel);
    this.group.add(this.barrel, this.rod);
  }

  attach(objA: THREE.Object3D, pA: THREE.Vector3, objB: THREE.Object3D, pB: THREE.Vector3) {
    this.a = { obj: objA, p: pA };
    this.b = { obj: objB, p: pB };
  }

  update(root: THREE.Object3D) {
    const wa = this.a.obj.localToWorld(this.a.p.clone());
    const wb = this.b.obj.localToWorld(this.b.p.clone());
    const la = root.worldToLocal(wa), lb = root.worldToLocal(wb);
    const len = la.distanceTo(lb);
    const dir = lb.clone().sub(la).normalize();
    const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir);
    const barrelLen = len * 0.58;
    this.barrel.position.copy(la);
    this.barrel.quaternion.copy(q);
    this.barrel.scale.set(1, 1, barrelLen);
    this.rod.position.copy(lb);
    this.rod.quaternion.copy(q).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI));
    this.rod.scale.set(1, 1, len * 0.5);
  }
}
