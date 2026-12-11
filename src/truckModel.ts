import * as THREE from 'three';
import { paintMaterial, repaint } from './paint';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import type { BedSpec } from './granular';

/**
 * Rig for the dump truck model (from "Kraz 250 dump truck" by Randonavt, CC BY 4.0; see
 * public/models/CREDITS.txt). tools/prep-truck.mjs has already split the file into its moving
 * parts, as named nodes in metres (x across with +x the truck's left, +z forward, Y up; the
 * ground at y = 0.52). Pins below were measured in those coordinates.
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin between the tandem axles at axle height.
 *
 * - Chassis: frame, cab, engine and everything that does not move.
 * - Front wheels steer about their kingpins; every wheel spins. The rear tandem is two axles of
 *   twin tyres (one node each side per axle).
 * - Body: tips about the hinge pin at the back of the frame, lifted by a two-stage telescopic
 *   ram from the frame to the underside of the body.
 */
export interface TruckRig {
  model: THREE.Group;
  wheels: TruckWheel[];
  /** The tipping body: rotation.x = −tip angle (the front rises). Its origin is the hinge pin. */
  body: THREE.Group;
  /** The body's load space, in the body's frame. */
  bed: BedSpec;
  /** Hinge pin, machine frame. */
  hinge: THREE.Vector3;
  /** Kingpin of each steered wheel, machine frame (x is ± per side). */
  kingpinX: number;
  pose(p: TruckPose): void;
}

export interface TruckPose {
  steerL: number; steerR: number; // front wheel angles (rad, + = towards +X: a left turn)
  tip: number; // body tip angle (rad, + raises the front)
}

export interface TruckWheel {
  obj: THREE.Group; // spins (rotation.x)
  steer: THREE.Group | null; // front wheels: turns about the kingpin (rotation.y)
  front: boolean;
  left: boolean;
  /** Tandem axle (rear wheels): 0 front axle of the pair, 1 rear. */
  tandem: number;
  centre: THREE.Vector3;
  radius: number;
  width: number;
}

const AXLE_Y = 1.155; // wheel centre height (model)
const Z0 = -1.915; // between the tandem axles
const WHEELS = {
  front: { x: 1.26, z: 3.925, width: 0.38 },
  rear: { x: 1.195, z: [-1.075, -2.755], width: 0.79 },
  radius: 0.635, kingpin: 1.0,
};
const PIN = {
  hinge: [0, 1.951, -3.59], // body on the frame
  ramBase: [0, 1.83, -0.81], // tipping ram on the frame
  ramEnd: [0, 2.05, -2.18], // ...and on the body
} as const;

/** Model (x, y, z) -> machine frame (m). */
const M = (x: number, y: number, z: number) => new THREE.Vector3(x, y - AXLE_Y, z - Z0);
const Mp = (p: readonly number[]) => M(p[0], p[1], p[2]);
const G = new THREE.Matrix4().makeTranslation(0, -AXLE_Y, -Z0);
const zAxis = new THREE.Vector3(0, 0, 1);

export async function loadTruckRig(url: string): Promise<TruckRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  const need = ['chassis', 'body', 'ram1', 'ram2', 'wheelFL', 'wheelFR', 'wheelML', 'wheelMR', 'wheelRL', 'wheelRR'];
  for (const n of need) if (!parts.has(n)) throw new Error(`truck model is missing part ${n}`);

  const paint = paintMaterial();
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.6 });
  /** Part geometry in the machine frame, moved so `origin` (machine frame) is its local origin. */
  const geo = (name: string, origin = new THREE.Vector3()) => {
    let g = parts.get(name)!.geometry.clone();
    g.applyMatrix4(G);
    if (g.index) g = g.toNonIndexed();
    // The fleet's worn ochre finish (see paint.ts) in place of the file's orange, soil on the
    // wheels and underside. Done in the machine frame, before the part is moved to its pivot.
    if (name !== 'glass') repaint(g, { paintHue: [0, 30], paintV: 0.8, groundY: 0.52 - AXLE_Y, dirtHeight: 1.2 });
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    return g;
  };
  const mesh = (name: string, origin?: THREE.Vector3) => {
    const m = new THREE.Mesh(geo(name, origin), name === 'glass' ? glassMat : paint);
    m.castShadow = name !== 'glass'; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  model.add(mesh('chassis'));
  if (parts.has('glass')) model.add(mesh('glass'));

  const hinge = Mp(PIN.hinge);
  const body = new THREE.Group();
  body.position.copy(hinge);
  body.add(mesh('body', hinge));
  model.add(body);

  // Tipping ram: the barrel turns about its pin on the frame towards the body pin; the inner
  // stage rides from the body pin back into the barrel.
  const base = Mp(PIN.ramBase), end = Mp(PIN.ramEnd);
  const endLocal = end.clone().sub(hinge); // in the body's frame
  const along = (name: string, a: THREE.Vector3, b: THREE.Vector3) => {
    const g = geo(name, a);
    g.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(b.clone().sub(a).normalize(), zAxis));
    const m = new THREE.Mesh(g, paint);
    m.castShadow = true; m.receiveShadow = true;
    const o = new THREE.Group();
    o.add(m);
    model.add(o);
    return o;
  };
  const barrel = along('ram1', base, end);
  const rod = along('ram2', end, base);

  const wheels: TruckWheel[] = [];
  const names = [['wheelFL', 'wheelFR'], ['wheelML', 'wheelMR'], ['wheelRL', 'wheelRR']];
  for (let k = 0; k < 3; k++) for (const left of [true, false]) {
    const side = left ? 1 : -1;
    const front = k === 0;
    const c = front ? M(WHEELS.front.x * side, AXLE_Y, WHEELS.front.z) : M(WHEELS.rear.x * side, AXLE_Y, WHEELS.rear.z[k - 1]);
    const obj = new THREE.Group();
    obj.add(mesh(names[k][left ? 0 : 1], c));
    let steer: THREE.Group | null = null;
    if (front) {
      const pin = M(WHEELS.kingpin * side, AXLE_Y, WHEELS.front.z);
      steer = new THREE.Group();
      steer.position.copy(pin);
      obj.position.copy(c).sub(pin);
      steer.add(obj);
      model.add(steer);
    } else {
      obj.position.copy(c);
      model.add(obj);
    }
    wheels.push({
      obj, steer, front, left, tandem: k - 1, centre: c, radius: WHEELS.radius,
      width: front ? WHEELS.front.width : WHEELS.rear.width,
    });
  }

  // The load space, measured from the body (model coordinates, then relative to the hinge).
  const hy = PIN.hinge[1], hz = PIN.hinge[2];
  const bed: BedSpec = {
    halfW: 1.4,
    zTail: -4.6 - hz, zRamp: -3.98 - hz, zFront: 0.33 - hz,
    floorY: 2.33 - hy, lipY: 2.52 - hy, bottomY: 2.21 - hy,
    wallTop: 3.3 - hy, frontTop: 3.5 - hy, wall: 0.06,
  };

  const tmp = new THREE.Vector3(), q = new THREE.Quaternion();
  const aim = (o: THREE.Object3D, from: THREE.Vector3, to: THREE.Vector3) => {
    o.position.copy(from);
    o.quaternion.copy(q.setFromUnitVectors(zAxis, tmp.copy(to).sub(from).normalize()));
  };
  const pose = (p: TruckPose) => {
    for (const w of wheels) if (w.steer) w.steer.rotation.y = w.left ? p.steerL : p.steerR;
    body.rotation.x = -p.tip;
    body.updateMatrix();
    const e = endLocal.clone().applyMatrix4(body.matrix);
    aim(barrel, base, e);
    aim(rod, e, base);
  };
  pose({ steerL: 0, steerR: 0, tip: 0 });

  return { model, wheels, body, bed, hinge, kingpinX: WHEELS.kingpin, pose };
}
