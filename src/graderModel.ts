import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

/**
 * Rig for the motor grader model (from "Caterpillar 140H Motor Grader" by Stanz, CC BY 4.0;
 * see public/models/CREDITS.txt). tools/prep-grader.mjs has already split the file into its
 * moving parts, as named nodes in the source's coordinates (x across, front towards -z, Y up;
 * 1 source unit = 0.34 m, so the 18-unit wheelbase is the real machine's 6.1 m). Pins below
 * were measured in source units (raw coordinates / 100).
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin between the tandem axles at axle height.
 *
 * - Frame: one rigid frame (cab, engine, tandems, gooseneck main frame, front axle).
 * - Front wheels steer about their kingpins (knuckles), every wheel spins.
 * - Drawbar: hangs from a ball joint at the front of the main frame. The two lift cylinders,
 *   from the saddle on the main frame down to the drawbar, pitch it (both together: blade up and
 *   down) and roll it (one against the other: blade banked for a cross slope or a ditch).
 * - Circle: turns under the drawbar (blade angle). Moldboard: slides sideways on the circle.
 * - Front push blade on a parallel linkage; rear ripper beam on a parallel linkage.
 */
export interface GraderRig {
  model: THREE.Group;
  wheels: GraderWheel[];
  drawbar: THREE.Group;
  circle: THREE.Group;
  moldboard: THREE.Group;
  pushBlade: THREE.Group;
  ripperBeam: THREE.Group;
  /** Cutting-edge centres, in the tool's own frame. */
  moldTip: THREE.Vector3;
  pushTip: THREE.Vector3;
  /** Ripper shank tips, in the ripper beam's frame. */
  ripperTips: THREE.Vector3[];
  /** Kingpin of each steered wheel, machine frame (x is ± per side). */
  kingpinX: number;
  pose(p: GraderPose): void;
}

export interface GraderPose {
  steerL: number; steerR: number; // front wheel angles (rad, + = towards +X: a left turn)
  lift: number; // drawbar pitch (rad, + raises the blade)
  bank: number; // drawbar roll (rad, + raises the left end)
  circle: number; // circle turn (rad, + turns the blade's left end forward)
  shift: number; // moldboard side shift (m, + = to the left)
  push: number; // push blade arm angle (rad, + lowers)
  ripper: number; // ripper arm angle (rad, + raises)
}

export interface GraderWheel {
  obj: THREE.Group; // spins (rotation.x)
  steer: THREE.Group | null; // front wheels: turns about the kingpin (rotation.y)
  front: boolean;
  left: boolean;
  /** Tandem pair (rear wheels): 0 front pair, 1 rear pair. */
  tandem: number;
  centre: THREE.Vector3;
  radius: number;
  width: number;
}

const K = 0.34; // source unit -> m
const AXLE_Y = 1.8; // wheel centre height (source units)
const Z0 = 2.1; // between the tandem axles
const WHEELS = { x: 3.31, z: [-15.93, -0.07, 4.27], radius: 1.82, width: 1.56, kingpin: 2.45 };
const PIN = {
  ball: [0, 2.8, -15.2], // drawbar ball on the front of the main frame
  circle: [0, 2.4, -8.93], // circle centre
  liftTop: [2.88, 8.45, -9.5], // lift cylinder on the saddle (x: per side)
  liftBottom: [2.0, 3.0, -8.93], // lift cylinder on the drawbar
  push: [0, 1.6, -17.25], // push blade arms on the frame
  pushEnd: [0, 2.15, -19.05], // ...and on the blade
  ripper: [0, 1.5, 7.8], // ripper arms on the frame
  ripperEnd: [0, 1.5, 9.6], // ...and on the beam
} as const;

/** Source (x, y, z) in source units -> machine frame (m). */
const M = (x: number, y: number, z: number) => new THREE.Vector3(-x * K, (y - AXLE_Y) * K, -(z - Z0) * K);
const Mp = (p: readonly number[], side = 1) => M(p[0] * side, p[1], p[2]);
/** Raw model coordinates (source units × 100) -> machine frame. */
const G = new THREE.Matrix4().makeRotationY(Math.PI)
  .multiply(new THREE.Matrix4().makeScale(K / 100, K / 100, K / 100))
  .multiply(new THREE.Matrix4().makeTranslation(0, -AXLE_Y * 100, -Z0 * 100));

export async function loadGraderRig(url: string): Promise<GraderRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  const need = ['frame', 'drawbar', 'circle', 'moldboard', 'liftCylL', 'liftCylR', 'liftRodL', 'liftRodR', 'knuckleL', 'knuckleR',
    'pushArms', 'pushBlade', 'ripperArms', 'ripperBeam', 'wheelFL', 'wheelFR', 'wheelML', 'wheelMR', 'wheelRL', 'wheelRR'];
  for (const n of need) if (!parts.has(n)) throw new Error(`grader model is missing part ${n}`);

  const paint = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.72, metalness: 0.08, flatShading: true });
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.6 });
  /** Part geometry in the machine frame, moved so `origin` (machine frame) is its local origin. */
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
  /** A group at `at` (machine frame) holding the named part. */
  const group = (name: string, at: THREE.Vector3, parentAt = new THREE.Vector3()) => {
    const g = new THREE.Group();
    g.position.copy(at).sub(parentAt);
    g.add(mesh(name, at));
    return g;
  };

  const model = new THREE.Group();
  model.add(mesh('frame'));
  if (parts.has('glass')) model.add(mesh('glass'));

  // Blade: drawbar on its ball, circle under it, moldboard on the circle.
  const ball = Mp(PIN.ball), circleAt = Mp(PIN.circle);
  const drawbar = group('drawbar', ball);
  model.add(drawbar);
  const circle = group('circle', circleAt, ball);
  drawbar.add(circle);
  const moldboard = new THREE.Group();
  moldboard.add(mesh('moldboard', circleAt));
  circle.add(moldboard);

  // Lift cylinders: barrel hangs from the saddle pin and points at the drawbar pin; the rod sits
  // on the drawbar pin and points back up into the barrel, so the pair telescopes.
  const zAxis = new THREE.Vector3(0, 0, 1);
  const axial = (name: string, from: THREE.Vector3, to: THREE.Vector3) => {
    const g = geo(name, from);
    g.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(to.clone().sub(from).normalize(), zAxis));
    const m = new THREE.Mesh(g, paint);
    m.castShadow = true; m.receiveShadow = true;
    const obj = new THREE.Group();
    obj.add(m);
    return obj;
  };
  const lifts = ([['L', -1], ['R', 1]] as const).map(([s, side]) => {
    // Source +x is the machine's right: the left cylinder is at source -x.
    const top = Mp(PIN.liftTop, side), bottom = Mp(PIN.liftBottom, side);
    const barrel = axial('liftCyl' + s, top, bottom), rod = axial('liftRod' + s, bottom, top);
    model.add(barrel, rod);
    return { top, barrel, rod, bottomLocal: bottom.clone().sub(ball) };
  });

  // Push blade and ripper: parallel linkages. The arms turn about their frame pins; the blade
  // and the ripper beam ride on the arm ends without turning.
  const pushPin = Mp(PIN.push), pushEnd = Mp(PIN.pushEnd);
  const pushArms = group('pushArms', pushPin);
  const pushBlade = group('pushBlade', pushEnd);
  const ripPin = Mp(PIN.ripper), ripEnd = Mp(PIN.ripperEnd);
  const ripperArms = group('ripperArms', ripPin);
  const ripperBeam = group('ripperBeam', ripEnd);
  model.add(pushArms, pushBlade, ripperArms, ripperBeam);

  const wheels: GraderWheel[] = [];
  const names = [['wheelFL', 'wheelFR'], ['wheelML', 'wheelMR'], ['wheelRL', 'wheelRR']];
  for (let k = 0; k < 3; k++) for (const left of [true, false]) {
    const side = left ? -1 : 1;
    const c = M(WHEELS.x * side, AXLE_Y, WHEELS.z[k]);
    const obj = new THREE.Group();
    obj.add(mesh(names[k][left ? 0 : 1], c));
    let steer: THREE.Group | null = null;
    if (k === 0) {
      const pin = M(WHEELS.kingpin * side, AXLE_Y, WHEELS.z[0]);
      steer = group(left ? 'knuckleL' : 'knuckleR', pin);
      obj.position.copy(c).sub(pin);
      steer.add(obj);
      model.add(steer);
    } else {
      obj.position.copy(c);
      model.add(obj);
    }
    wheels.push({ obj, steer, front: k === 0, left, tandem: k - 1, centre: c, radius: WHEELS.radius * K, width: WHEELS.width * K });
  }

  const tmp = new THREE.Vector3(), q = new THREE.Quaternion();
  const aim = (o: THREE.Object3D, from: THREE.Vector3, to: THREE.Vector3) => {
    o.position.copy(from);
    o.quaternion.copy(q.setFromUnitVectors(zAxis, tmp.copy(to).sub(from).normalize()));
  };
  const rotX = (v: THREE.Vector3, a: number) => {
    const c = Math.cos(a), s = Math.sin(a);
    return new THREE.Vector3(v.x, v.y * c - v.z * s, v.y * s + v.z * c);
  };
  const pushArm = pushEnd.clone().sub(pushPin), ripArm = ripEnd.clone().sub(ripPin);

  const pose = (p: GraderPose) => {
    for (const w of wheels) if (w.steer) w.steer.rotation.y = w.left ? p.steerL : p.steerR;
    // Drawbar: the circle is behind the ball (−Z), so a positive pitch about +X raises it.
    drawbar.rotation.set(p.lift, 0, p.bank, 'XYZ');
    circle.rotation.y = p.circle;
    moldboard.position.x = p.shift;
    drawbar.updateMatrix();
    for (const l of lifts) {
      const bottom = l.bottomLocal.clone().applyMatrix4(drawbar.matrix);
      aim(l.barrel, l.top, bottom);
      aim(l.rod, bottom, l.top);
    }
    pushArms.rotation.x = p.push;
    pushBlade.position.copy(pushPin).add(rotX(pushArm, p.push));
    ripperArms.rotation.x = p.ripper;
    ripperBeam.position.copy(ripPin).add(rotX(ripArm, p.ripper));
  };
  pose({ steerL: 0, steerR: 0, lift: 0, bank: 0, circle: 0, shift: 0, push: 0, ripper: 0 });

  return {
    model, wheels, drawbar, circle, moldboard, pushBlade, ripperBeam,
    moldTip: M(0, 0.06, -8.6).sub(circleAt),
    pushTip: M(0, 1.7, -20.4).sub(pushEnd),
    ripperTips: [0, 1.69, -1.69, 3.05, -3.05].map((x) => M(x, -0.14, 10.6).sub(ripEnd)),
    kingpinX: WHEELS.kingpin * K,
    pose,
  };
}
