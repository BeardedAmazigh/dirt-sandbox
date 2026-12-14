import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { paintMaterial, repaint } from './paint';
import type { TruckWheel } from './truckModel';

/**
 * Rigs for the cars: the site car (from "1989 Chevrolet Suburban" by Randomness) and the crew
 * wagon (from "1970 Truck" by Raphael Escamilla), both CC BY 4.0; see public/models/CREDITS.txt.
 * In the game they carry no maker's name or badges. tools/prep-car.mjs and tools/prep-wagon.mjs
 * have already scaled them to metres, turned them to face +z and split them into the body (and
 * grille), the seats, the glass and the four wheels, in their own frame (+x the car's left, the
 * ground at y = 0).
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin on the rear axle at axle height.
 */
export interface CarRig {
  model: THREE.Group;
  wheels: TruckWheel[];
  kingpinX: number;
  pose(steerL: number, steerR: number): void;
}

/** Where a car model's wheels are (its own frame) and how its paint is weathered. */
export interface CarGeometry {
  axleY: number;
  wheels: { x: number; front: number; rear: number; radius: number; width: number; kingpin: number };
  /** Scale on its unpainted (grey) parts, and how high the soil is thrown up its sides (m). */
  greyScale: number; dirtHeight: number;
  /** Its paint: which hues, their average value, and the colour they become (see paint.ts). */
  paint?: { hue: [number, number]; v: number; target: { h: number; s: number; v: number } };
  /** Warmth on its unpainted body (sRGB factor). */
  greyTint?: [number, number, number];
}
/** The site car: white, on 0.8 m tyres. */
export const CAR_SC4: CarGeometry = {
  axleY: 0.407, wheels: { x: 0.825, front: 1.914, rear: -1.314, radius: 0.4015, width: 0.3, kingpin: 0.7 },
  greyScale: 0.9, dirtHeight: 0.9,
  // A weathered off-white in the same warm light as the fleet's ochre, not a showroom white.
  greyTint: [0.98, 0.94, 0.85],
};
/** The crew wagon: two-tone, on smaller 0.66 m tyres. */
export const CAR_CW: CarGeometry = {
  axleY: 0.335, wheels: { x: 0.891, front: 1.552, rear: -1.551, radius: 0.331, width: 0.23, kingpin: 0.76 },
  greyScale: 0.95, dirtHeight: 0.75,
  // Its orange faded to a terracotta that sits beside the fleet's ochre; the cream stays cream.
  paint: { hue: [0, 32], v: 0.66, target: { h: 16, s: 0.55, v: 0.52 } },
  greyTint: [0.98, 0.94, 0.86],
};

export async function loadCarRig(url: string, geo: CarGeometry = CAR_SC4): Promise<CarRig> {
  const AXLE_Y = geo.axleY, WHEELS = geo.wheels, Z0 = WHEELS.rear;
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  for (const n of ['body', 'wheelFL', 'wheelFR', 'wheelRL', 'wheelRR']) if (!parts.has(n)) throw new Error(`car model is missing part ${n}`);

  const M = (x: number, y: number, z: number) => new THREE.Vector3(x, y - AXLE_Y, z - Z0);
  const G = new THREE.Matrix4().makeTranslation(0, -AXLE_Y, -Z0);
  const paint = paintMaterial();
  // The model is a shell: drawn from both sides, so its inside (seen through the windows, or from
  // below) is solid, and darker, like a cab's trim in its own shade.
  paint.side = THREE.DoubleSide;
  paint.onBeforeCompile = (sh) => {
    sh.fragmentShader = sh.fragmentShader.replace('#include <color_fragment>',
      '#include <color_fragment>\n  if (!gl_FrontFacing) diffuseColor.rgb *= 0.45;');
  };
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.65 });
  const mesh = (name: string, origin = new THREE.Vector3()) => {
    let g = parts.get(name)!.geometry.clone();
    g.applyMatrix4(G);
    if (g.index) g = g.toNonIndexed();
    const glass = name === 'glass';
    // Its own paint, faded and dusty, in the fleet's palette (paint.ts).
    if (!glass) {
      repaint(g, {
        paintHue: geo.paint?.hue ?? [400, 401], paintV: geo.paint?.v ?? 0.9, target: geo.paint?.target,
        greyScale: geo.greyScale, greyTint: geo.greyTint, groundY: -AXLE_Y, dirtHeight: geo.dirtHeight,
      });
    }
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, glass ? glassMat : paint);
    m.castShadow = !glass; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  for (const n of ['body', 'grille', 'seats', 'glass']) if (parts.has(n)) model.add(mesh(n));
  // A floor pan and bulkheads the source model doesn't have: between the wheels, at the sills, so
  // the ground doesn't show through the cabin.
  {
    const body = model.children[0] as THREE.Mesh;
    body.geometry.computeBoundingBox();
    const bb = body.geometry.boundingBox!;
    const inner = WHEELS.x - WHEELS.width / 2 - 0.04, y = bb.min.y + 0.12;
    const z0 = bb.min.z + 0.25, z1 = bb.max.z - 0.25;
    const panMat = new THREE.MeshStandardMaterial({ color: '#2b2824', roughness: 0.9, flatShading: true });
    const pan = new THREE.Mesh(new THREE.BoxGeometry(inner * 2, 0.04, z1 - z0), panMat);
    pan.position.set(0, y, (z0 + z1) / 2);
    pan.receiveShadow = true; pan.castShadow = true;
    model.add(pan);
  }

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
