import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

/**
 * Rig for the wheel loader model (from "bulldozers" by wzah520, CC BY 4.0; see
 * public/models/CREDITS.txt). tools/prep-loader.mjs has already split the file into its moving
 * parts, as named nodes in the source's coordinates (cm, Y up, bucket towards -X). Pivot pins
 * below were measured in those coordinates.
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin on the articulation hinge at axle height.
 * The rear frame carries cab, engine and rear axle; the front frame turns about the hinge and
 * carries the front axle and the Z-bar loader linkage: lift arm, bellcrank, tilt link, bucket.
 */
export interface LoaderRig {
  model: THREE.Group;
  front: THREE.Group;
  arm: THREE.Group;
  bucket: THREE.Group;
  wheels: LoaderWheel[];
  /** Pins in the machine frame at rest: lift-arm pivot (on the front frame) and bucket hinge. */
  armPivot: THREE.Vector3;
  bucketPin: THREE.Vector3;
  /** In bucket-local space: cutting edge centre. */
  tipLocal: THREE.Vector3;
  /** Lift-arm angle (rad, + raises) at which the arm sits in the model; the bucket rests flat there. */
  armRest: number;
  /** Pose the parts: articulation (rad, + = front turned left), lift-arm angle, bucket angle relative to the arm. */
  pose(articulation: number, arm: number, bucket: number): void;
}

export interface LoaderWheel {
  obj: THREE.Group;
  front: boolean;
  left: boolean;
  /** Wheel centre in the machine frame at rest (front wheels: with the front frame straight). */
  centre: THREE.Vector3;
  radius: number;
  width: number;
}

const S = 0.01; // cm -> m
const HINGE_X = 34;
const AXLE_Y = 89;
// Pins (source x, y), on the machine's centre plane.
const PIN = {
  arm: [-42.5, 222.5], // lift arm on front frame
  bucket: [-298, 54.5], // bucket on arm tips
  bucketLink: [-300, 98], // tilt link on bucket
  bellPivot: [-236, 162], // bellcrank on the arm cross-tube
  bellTop: [-218.4, 220.5], // tilt cylinder rod on bellcrank
  bellBottom: [-219.5, 98.5], // tilt link on bellcrank
  tiltBase: [-85.5, 218.6], // tilt cylinder on front frame
  liftBase: [-35, 168.5], // lift cylinders on front frame
  liftEnd: [-186, 135], // lift cylinders on arm
} as const;
const LIFT_Z = 57; // lift cylinder offset from the centre plane (cm)
const WHEELS = { frontX: -128.6, rearX: 212.5, radius: 89, z: 118, width: 78 };

/** Source (x, y, z) in cm -> machine frame (m). */
const M = (x: number, y: number, z = 0) => new THREE.Vector3(z * S, (y - AXLE_Y) * S, -(x - HINGE_X) * S);
const G = new THREE.Matrix4().makeTranslation(0, -AXLE_Y * S, 0)
  .multiply(new THREE.Matrix4().makeRotationY(Math.PI / 2))
  .multiply(new THREE.Matrix4().makeScale(S, S, S))
  .multiply(new THREE.Matrix4().makeTranslation(-HINGE_X, 0, 0));

export async function loadLoaderRig(url: string): Promise<LoaderRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  const need = ['rear', 'front', 'arm', 'bucket', 'bellcrank', 'link', 'tiltCyl', 'liftCylL', 'liftCylR', 'wheelFL', 'wheelFR', 'wheelRL', 'wheelRR'];
  for (const n of need) if (!parts.has(n)) throw new Error(`loader model is missing part ${n}`);

  const paint = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.72, metalness: 0.08, flatShading: true });
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.6 });
  /** Part geometry in the machine frame, then moved so `origin` (machine frame) is its local origin. */
  const geo = (name: string, origin = new THREE.Vector3()) => {
    let g = parts.get(name)!.geometry.clone();
    g.applyMatrix4(G);
    g.translate(-origin.x, -origin.y, -origin.z);
    if (g.index) g = g.toNonIndexed();
    g.computeVertexNormals();
    return g;
  };
  const mesh = (name: string, origin?: THREE.Vector3) => {
    const m = new THREE.Mesh(geo(name, origin), name === 'glass' ? glassMat : paint);
    m.castShadow = name !== 'glass'; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  const rear = new THREE.Group();
  const front = new THREE.Group();
  model.add(rear, front);
  rear.add(mesh('rear'));
  if (parts.has('glass')) rear.add(mesh('glass'));
  front.add(mesh('front'));

  const armPivot = M(PIN.arm[0], PIN.arm[1]);
  const bucketPin = M(PIN.bucket[0], PIN.bucket[1]);
  const bellPivot = M(PIN.bellPivot[0], PIN.bellPivot[1]);
  const arm = new THREE.Group(); arm.position.copy(armPivot);
  arm.add(mesh('arm', armPivot));
  front.add(arm);
  const bucket = new THREE.Group(); bucket.position.copy(bucketPin).sub(armPivot);
  bucket.add(mesh('bucket', bucketPin));
  arm.add(bucket);
  const bell = new THREE.Group(); bell.position.copy(bellPivot).sub(armPivot);
  bell.add(mesh('bellcrank', bellPivot));
  arm.add(bell);

  // Stretchable links: geometry laid along +Z from its base pin, so a group placed at the base
  // pin, turned to face the far pin and scaled in Z spans the two.
  const along = (name: string, a: THREE.Vector3, b: THREE.Vector3) => {
    const g = geo(name, a);
    const dir = b.clone().sub(a);
    const len0 = dir.length();
    g.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(dir.normalize(), new THREE.Vector3(0, 0, 1)));
    const m = new THREE.Mesh(g, paint);
    m.castShadow = true; m.receiveShadow = true;
    const obj = new THREE.Group();
    obj.add(m);
    return { obj, len0 };
  };
  const link = along('link', M(PIN.bellBottom[0], PIN.bellBottom[1]), M(PIN.bucketLink[0], PIN.bucketLink[1]));
  arm.add(link.obj);
  const tilt = along('tiltCyl', M(PIN.tiltBase[0], PIN.tiltBase[1]), M(PIN.bellTop[0], PIN.bellTop[1]));
  front.add(tilt.obj);
  const lifts = (['liftCylL', 'liftCylR'] as const).map((n) => {
    const z = n === 'liftCylL' ? LIFT_Z : -LIFT_Z;
    const base = M(PIN.liftBase[0], PIN.liftBase[1], z), end = M(PIN.liftEnd[0], PIN.liftEnd[1], z);
    const l = along(n, base, end);
    front.add(l.obj);
    return { ...l, base, endLocal: end.clone().sub(armPivot) };
  });

  const wheels: LoaderWheel[] = [];
  for (const [name, isFront, left] of [['wheelFL', true, true], ['wheelFR', true, false], ['wheelRL', false, true], ['wheelRR', false, false]] as const) {
    const c = M(isFront ? WHEELS.frontX : WHEELS.rearX, AXLE_Y, left ? WHEELS.z : -WHEELS.z);
    const obj = new THREE.Group(); obj.position.copy(c);
    obj.add(mesh(name, c));
    (isFront ? front : rear).add(obj);
    wheels.push({ obj, front: isFront, left, centre: c, radius: WHEELS.radius * S, width: WHEELS.width * S });
  }

  // Z-bar linkage, solved in the arm's frame (y, z): the bucket angle sets where the tilt link
  // meets the bucket; the bellcrank turns until the link's length fits; the tilt cylinder then
  // spans frame to bellcrank top, the lift cylinders frame to arm.
  const loc = (p: readonly number[], origin: THREE.Vector3) => M(p[0], p[1]).sub(origin);
  const bp = bucketPin.clone().sub(armPivot); // bucket pin, arm frame
  const bl0 = loc(PIN.bucketLink, armPivot);
  const cp = bellPivot.clone().sub(armPivot);
  const cb0 = loc(PIN.bellBottom, armPivot), ct0 = loc(PIN.bellTop, armPivot);
  const linkLen = cb0.distanceTo(bl0), rb = cb0.distanceTo(cp);
  const rot = (p: THREE.Vector3, about: THREE.Vector3, a: number) => {
    // rotation.x = a about `about`, in the (y, z) plane
    const y = p.y - about.y, z = p.z - about.z, c = Math.cos(a), s = Math.sin(a);
    return new THREE.Vector3(p.x, about.y + y * c - z * s, about.z + y * s + z * c);
  };
  let bellAngle = 0;
  const tmp = new THREE.Vector3(), q = new THREE.Quaternion(), zAxis = new THREE.Vector3(0, 0, 1);
  const point = (o: THREE.Object3D, from: THREE.Vector3, to: THREE.Vector3, len0: number) => {
    o.position.copy(from);
    const d = tmp.copy(to).sub(from);
    const len = d.length();
    o.quaternion.copy(q.setFromUnitVectors(zAxis, d.divideScalar(len)));
    o.scale.set(1, 1, len / len0);
  };

  const pose = (articulation: number, armAngle: number, bucketAngle: number) => {
    front.rotation.y = articulation;
    arm.rotation.x = -armAngle;
    bucket.rotation.x = -bucketAngle;
    // Where the link meets the bucket now (arm frame).
    const bl = rot(bl0, bp, -bucketAngle);
    // Bellcrank bottom: on the circle about the pivot (radius rb) at linkLen from bl; of the two
    // solutions, the one nearest the last.
    const dy = bl.y - cp.y, dz = bl.z - cp.z, d = Math.max(1e-6, Math.hypot(dy, dz));
    const a = (rb * rb - linkLen * linkLen + d * d) / (2 * d);
    const h = Math.sqrt(Math.max(0, rb * rb - a * a));
    const my = cp.y + (dy * a) / d, mz = cp.z + (dz * a) / d;
    let best = bellAngle, bestErr = Infinity;
    for (const sg of [1, -1]) {
      const y = my + (sg * h * -dz) / d, z = mz + (sg * h * dy) / d;
      const ang = Math.atan2(z - cp.z, y - cp.y) - Math.atan2(cb0.z - cp.z, cb0.y - cp.y);
      const wrapped = Math.atan2(Math.sin(ang), Math.cos(ang));
      const err = Math.abs(wrapped - bellAngle);
      if (err < bestErr) { bestErr = err; best = wrapped; }
    }
    bellAngle = best;
    bell.rotation.x = bellAngle;
    const cb = rot(cb0, cp, bellAngle), ct = rot(ct0, cp, bellAngle);
    point(link.obj, cb, bl, link.len0);
    // Cylinders live on the front frame: take the arm-frame pins into it.
    const toFront = (p: THREE.Vector3) => rot(p, new THREE.Vector3(), -armAngle).add(armPivot);
    point(tilt.obj, M(PIN.tiltBase[0], PIN.tiltBase[1]), toFront(ct), tilt.len0);
    for (const l of lifts) point(l.obj, l.base, toFront(l.endLocal), l.len0);
  };
  pose(0, 0, 0);

  const edge = M(-436, 2).sub(bucketPin);
  return { model, front, arm, bucket, wheels, armPivot, bucketPin, tipLocal: edge, armRest: 0, pose };
}
