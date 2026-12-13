import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { paintMaterial, repaint } from './paint';
import type { TruckWheel } from './truckModel';

/**
 * Rig for the site car (from "1989 Chevrolet Suburban" by Randomness, CC BY 4.0; see
 * public/models/CREDITS.txt; in the game it carries no maker's name or badges).
 * tools/prep-car.mjs has already scaled it to metres, turned it to face +z and split it into the
 * body (with its grille), the seats, the glass and the four wheels, in its own frame (+x the
 * car's left, the ground at y = 0).
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin on the rear axle at axle height.
 */
export interface CarRig {
  model: THREE.Group;
  wheels: TruckWheel[];
  kingpinX: number;
  pose(steerL: number, steerR: number): void;
}

const AXLE_Y = 0.407;
const Z0 = -1.314; // rear axle
const WHEELS = { x: 0.825, front: 1.914, rear: -1.314, radius: 0.4015, width: 0.3, kingpin: 0.7 };

export async function loadCarRig(url: string): Promise<CarRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  for (const n of ['body', 'wheelFL', 'wheelFR', 'wheelRL', 'wheelRR']) if (!parts.has(n)) throw new Error(`car model is missing part ${n}`);

  const M = (x: number, y: number, z: number) => new THREE.Vector3(x, y - AXLE_Y, z - Z0);
  const G = new THREE.Matrix4().makeTranslation(0, -AXLE_Y, -Z0);
  const paint = paintMaterial();
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.65 });
  const mesh = (name: string, origin = new THREE.Vector3()) => {
    let g = parts.get(name)!.geometry.clone();
    g.applyMatrix4(G);
    if (g.index) g = g.toNonIndexed();
    const glass = name === 'glass';
    // Its own white paint, faded and dusty: no paint hue is swapped, only grime near the ground.
    if (!glass) repaint(g, { paintHue: [400, 401], paintV: 0.9, greyScale: 0.9, groundY: -AXLE_Y, dirtHeight: 0.9 });
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, glass ? glassMat : paint);
    m.castShadow = !glass; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  for (const n of ['body', 'grille', 'seats', 'glass']) if (parts.has(n)) model.add(mesh(n));

  const wheels: TruckWheel[] = [];
  for (const front of [true, false]) for (const left of [true, false]) {
    const side = left ? 1 : -1;
    const c = M(WHEELS.x * side, AXLE_Y, front ? WHEELS.front : WHEELS.rear);
    const obj = new THREE.Group();
    obj.add(mesh(`wheel${front ? 'F' : 'R'}${left ? 'L' : 'R'}`, c));
    let steer: THREE.Group | null = null;
    if (front) {
      const pin = M(WHEELS.kingpin * side, AXLE_Y, WHEELS.front);
      steer = new THREE.Group();
      steer.position.copy(pin);
      obj.position.copy(c).sub(pin);
      steer.add(obj);
      model.add(steer);
    } else {
      obj.position.copy(c);
      model.add(obj);
    }
    wheels.push({ obj, steer, front, left, tandem: 0, centre: c, radius: WHEELS.radius, width: WHEELS.width });
  }

  const pose = (steerL: number, steerR: number) => {
    for (const w of wheels) if (w.steer) w.steer.rotation.y = w.left ? steerL : steerR;
  };
  return { model, wheels, kingpinX: WHEELS.kingpin, pose };
}
