import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { paintMaterial, repaint } from './paint';
import type { TruckWheel } from './truckModel';

/**
 * Rig for the truck crane model (from "Kraz 250 KS-4562" by Randonavt, CC BY 4.0; see
 * public/models/CREDITS.txt). tools/prep-crane.mjs has already split the file into its moving
 * parts, as named nodes in the source's frame (x across with +x the left, +z forward, Y up, the
 * ground at y = 0.585). The source is drawn a little larger than the dump truck from the same
 * chassis; it is scaled by `S` so the two stand on the same tyres. Pins below were measured in
 * the source's coordinates.
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin between the tandem axles at axle height.
 *
 * - Chassis: frame, cab, engine, the outrigger boxes and the boom rest.
 * - House: slews about the turntable's axis (rotation.y), with the operator's cab, the winches,
 *   the counterweight and the luffing sheaves at its back.
 * - Boom: luffs about its foot pin on the house (rotation.x = −luff, so + raises the tip); it is
 *   drawn at rest on the boom rest, where luff = 0. It carries the head sheaves and the luffing
 *   block the ropes from the back of the house pull on.
 * - Hook block: a body of its own (the game hangs it on its ropes); its origin is where it hangs
 *   from, the falls run up from `hookTop` and loads hang from `hookThroat`.
 * - Outriggers: a beam each side at the front and back of the deck slides out (`beam`, 0..1 of
 *   `stroke`) and a jack at its end presses a pad onto the ground.
 */
export interface CraneRig {
  model: THREE.Group;
  wheels: TruckWheel[];
  kingpinX: number;
  /** Turntable axis (machine frame; only x and z matter). */
  slewAxis: THREE.Vector3;
  /** Boom foot pin, in the house's frame (origin on the slew axis, at the axis' y). */
  boomPivot: THREE.Vector3;
  /** The boom's slope at rest (rad): its box is drawn about this. */
  boomRest: number;
  /** Head sheaves' centre, in the boom's frame (origin at the foot pin, at rest). */
  tip: THREE.Vector3;
  /** Luffing block on the boom (boom frame), and the luffing sheaves at the back of the house (house frame). */
  luffBlock: THREE.Vector3;
  houseSheave: THREE.Vector3;
  /** Size of the house and boom for their colliders (house frame / boom frame): centre and half extents. */
  houseBox: { centre: THREE.Vector3; half: THREE.Vector3 };
  boomBox: { centre: THREE.Vector3; half: THREE.Vector3 };
  hook: THREE.Group;
  hookTop: number;
  hookThroat: number;
  outriggers: CraneOutrigger[];
  stroke: number;
  pose(p: CranePose): void;
}

export interface CraneOutrigger {
  /** Bottom of the jack's barrel, beam stowed (machine frame). */
  jack: THREE.Vector3;
  left: boolean;
  front: boolean;
  /** The beam's end with its jack barrel; moves out along ±x. */
  obj: THREE.Group;
  /** Jack ram and pad (visual), from the barrel down. */
  ram: THREE.Mesh;
  pad: THREE.Mesh;
}

export interface CranePose {
  steerL: number; steerR: number;
  slew: number; // house (rad, + = towards +X: anticlockwise from above)
  luff: number; // boom above its rest (rad)
  beam: number; // outrigger beams out (0..1)
  /** Each jack's ram below its barrel (m), outriggers in `outriggers` order. */
  rams: number[];
}

/** Source -> game scale: the crane's tyres as big as the dump truck's. */
const S = 0.9;
const AXLE_Y = 1.2915; // wheel centre height (source)
const Z0 = -2.918; // between the tandem axles (source)
const WHEELS = {
  front: { x: 1.406, z: 4.3845, width: 0.426 },
  rear: { x: 1.3365, z: [-1.9795, -3.8565], width: 0.875 },
  radius: 0.7065, kingpin: 1.111,
};
const PIN = {
  slew: [0, 2.5, -3.3745], // turntable centre, at the bottom of the house
  boom: [0.013, 4.083, -2.808], // boom foot
  tip: [0.007, 5.17, 9.93], // head sheaves
  luffBlock: [0.013, 5.1, -0.2],
  houseSheave: [-0.25, 5.07, -6.44],
  hook: [0.0065, 3.112, 7.822], // the hook block's origin (it hangs from here)
} as const;
const HOOK = { top: 3.6, throat: 2.33 }; // falls' sheave and the hook's throat (source y)
const OUT = {
  x: 1.577, y: 1.104, z: { front: -0.471, rear: -5.795 },
  stroke: 1.05, // beam travel (source m)
  beamY: [1.55, 1.85], beamW: 0.2,
};

/** Source (x, y, z) -> machine frame (m). */
const M = (x: number, y: number, z: number) => new THREE.Vector3(x * S, (y - AXLE_Y) * S, (z - Z0) * S);
const Mp = (p: readonly number[]) => M(p[0], p[1], p[2]);
const G = new THREE.Matrix4().makeTranslation(0, -AXLE_Y, -Z0).premultiply(new THREE.Matrix4().makeScale(S, S, S));

export async function loadCraneRig(url: string): Promise<CraneRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  const need = ['chassis', 'house', 'boom', 'hook', 'outFL', 'outFR', 'outRL', 'outRR',
    'wheelFL', 'wheelFR', 'wheelML', 'wheelMR', 'wheelRL', 'wheelRR'];
  for (const n of need) if (!parts.has(n)) throw new Error(`crane model is missing part ${n}`);

  const paint = paintMaterial();
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.6 });
  /** Part geometry in the machine frame, moved so `origin` (machine frame) is its local origin. */
  const geo = (name: string, origin = new THREE.Vector3(), pre?: THREE.Matrix4) => {
    let g = parts.get(name)!.geometry.clone();
    if (pre) g.applyMatrix4(pre);
    g.applyMatrix4(G);
    if (g.index) g = g.toNonIndexed();
    // The fleet's worn ochre (paint.ts) in place of the file's yellow; the red warning bands on the
    // boom and the hook stay red. Soil on the wheels and the underside.
    if (!/glass/i.test(name)) repaint(g, { paintHue: [22, 70], paintV: 0.7, greyScale: 0.6, groundY: (0.585 - AXLE_Y) * S, dirtHeight: 1.2 });
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    return g;
  };
  const mesh = (name: string, origin?: THREE.Vector3, pre?: THREE.Matrix4) => {
    const glass = /glass/i.test(name);
    const m = new THREE.Mesh(geo(name, origin, pre), glass ? glassMat : paint);
    m.castShadow = !glass; m.receiveShadow = true;
    return m;
  };

  const model = new THREE.Group();
  model.add(mesh('chassis'));
  if (parts.has('glass')) model.add(mesh('glass'));
  const pads = parts.has('pads') ? mesh('pads') : null;
  if (pads) model.add(pads);

  // House on the slew axis; the boom on its foot pin in the house.
  const axis = Mp(PIN.slew);
  const house = new THREE.Group();
  house.position.copy(axis);
  house.add(mesh('house', axis));
  if (parts.has('houseGlass')) house.add(mesh('houseGlass', axis));
  model.add(house);
  const pivotM = Mp(PIN.boom);
  const boom = new THREE.Group();
  boom.position.copy(pivotM).sub(axis);
  boom.add(mesh('boom', pivotM));
  house.add(boom);
  const local = (p: readonly number[], origin: THREE.Vector3) => Mp(p).sub(origin);

  // The hook block, upright about its own origin; not part of the model (it hangs on its ropes).
  const hookOrigin = Mp(PIN.hook);
  const hook = new THREE.Group();
  hook.add(mesh('hook', hookOrigin));
  hook.traverse((o) => { o.castShadow = true; });

  // Outriggers: the beam's end and jack barrel slide out; a beam joins it to its box, and the
  // jack's ram and pad reach down from the barrel.
  const steel = new THREE.MeshStandardMaterial({ color: '#3b3a37', roughness: 0.6, metalness: 0.3, flatShading: true });
  const chrome = new THREE.MeshStandardMaterial({ color: '#a9aaa6', roughness: 0.3, metalness: 0.8 });
  const outriggers: CraneOutrigger[] = [];
  const names: [string, boolean, boolean][] = [['outFL', true, true], ['outFR', false, true], ['outRL', true, false], ['outRR', false, false]];
  for (const [name, left, front] of names) {
    const side = left ? 1 : -1;
    const jack = M(OUT.x * side, OUT.y, front ? OUT.z.front : OUT.z.rear);
    const obj = new THREE.Group();
    obj.position.copy(jack);
    obj.add(mesh(name, jack));
    // The beam: back from the barrel into its box (hidden inside it when stowed).
    const bl = OUT.stroke * S + 0.15;
    const beam = new THREE.Mesh(new THREE.BoxGeometry(bl, (OUT.beamY[1] - OUT.beamY[0]) * S, OUT.beamW * S), paint.clone());
    (beam.material as THREE.MeshStandardMaterial).vertexColors = false;
    (beam.material as THREE.MeshStandardMaterial).color.setRGB(0.42, 0.29, 0.1);
    beam.position.set(-side * (bl / 2 + 0.05), ((OUT.beamY[0] + OUT.beamY[1]) / 2 - OUT.y) * S, 0);
    beam.castShadow = true;
    obj.add(beam);
    const ram = new THREE.Mesh(new THREE.CylinderGeometry(0.065, 0.065, 1, 10), chrome);
    ram.castShadow = true;
    const pad = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.07, 0.5), steel);
    pad.castShadow = true; pad.receiveShadow = true;
    obj.add(ram, pad);
    model.add(obj);
    outriggers.push({ jack, left, front, obj, ram, pad });
  }

  const wheels: TruckWheel[] = [];
  const wn = [['wheelFL', 'wheelFR'], ['wheelML', 'wheelMR'], ['wheelRL', 'wheelRR']];
  for (let k = 0; k < 3; k++) for (const left of [true, false]) {
    const side = left ? 1 : -1;
    const front = k === 0;
    const c = front ? M(WHEELS.front.x * side, AXLE_Y, WHEELS.front.z) : M(WHEELS.rear.x * side, AXLE_Y, WHEELS.rear.z[k - 1]);
    const obj = new THREE.Group();
    obj.add(mesh(wn[k][left ? 0 : 1], c));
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
      obj, steer, front, left, tandem: k - 1, centre: c, radius: WHEELS.radius * S,
      width: (front ? WHEELS.front.width : WHEELS.rear.width) * S,
    });
  }

  const pose = (p: CranePose) => {
    for (const w of wheels) if (w.steer) w.steer.rotation.y = w.left ? p.steerL : p.steerR;
    house.rotation.y = p.slew;
    boom.rotation.x = -p.luff;
    if (pads) pads.visible = p.rams.every((r) => r < 0.05);
    outriggers.forEach((o, i) => {
      o.obj.position.x = o.jack.x + (o.left ? 1 : -1) * p.beam * OUT.stroke * S;
      const r = Math.max(0.02, p.rams[i] ?? 0);
      o.ram.scale.y = r + 0.1;
      o.ram.position.y = 0.05 - (r + 0.1) / 2;
      o.ram.visible = p.beam > 0.98;
      o.pad.visible = p.beam > 0.98;
      o.pad.position.y = -r - 0.035;
    });
  };
  pose({ steerL: 0, steerR: 0, slew: 0, luff: 0, beam: 0, rams: [0, 0, 0, 0] });

  return {
    model, wheels, kingpinX: WHEELS.kingpin * S,
    slewAxis: axis,
    boomPivot: pivotM.clone().sub(axis),
    boomRest: Math.atan2(PIN.tip[1] - PIN.boom[1], PIN.tip[2] - PIN.boom[2]),
    tip: local(PIN.tip, pivotM),
    luffBlock: local(PIN.luffBlock, pivotM),
    houseSheave: local(PIN.houseSheave, axis),
    // House: from the counterweight to the front of the turntable, the cab's roof; boom: its box
    // section from the foot to the head (at rest it slopes up ~5°, so the box is drawn about that).
    houseBox: { centre: local([0, 3.83, -4.5], axis), half: new THREE.Vector3(1.6, 1.25, 2.4).multiplyScalar(S) },
    boomBox: { centre: local([0, 4.65, 3.7], pivotM), half: new THREE.Vector3(0.42, 0.32, 6.4).multiplyScalar(S) },
    hook, hookTop: (HOOK.top - PIN.hook[1]) * S, hookThroat: (HOOK.throat - PIN.hook[1]) * S,
    outriggers, stroke: OUT.stroke * S,
    pose,
  };
}
