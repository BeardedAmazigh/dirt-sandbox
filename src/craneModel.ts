import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { paintMaterial, repaint } from './paint';
import type { TruckWheel } from './truckModel';

/**
 * Rigs for the cranes: the truck crane (from "Kraz 250 KS-4562") and the mobile crane (from
 * "KS-5363 mobile crane"), both by Randonavt, CC BY 4.0; see public/models/CREDITS.txt. In the
 * game they carry neutral names. tools/prep-crane.mjs and tools/prep-crane2.mjs have already split
 * each file into its moving parts, as named nodes (x across with +x the left, +z forward, Y up).
 * Pins in each CraneGeometry below were measured in its file's coordinates.
 *
 * Machine frame: +Z forward, +X to the left, Y up; origin at axle height between the tandem axles
 * (on the rear axle of a two-axle carrier).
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
  /** What the crane is: name, weights, running gear and rating. */
  spec: CraneGeometry['crane'];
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

type V3 = readonly [number, number, number];
const DEG = Math.PI / 180;
const sides = (h: number, pts: number[][]) => [-h, h].flatMap((x) => pts.map(([y, z]) => [x, y, z]));
const box = (cx: number, cy: number, cz: number, hx: number, hy: number, hz: number) =>
  [-1, 1].flatMap((a) => [-1, 1].flatMap((b) => [-1, 1].map((c) => [cx + a * hx, cy + b * hy, cz + c * hz])));

/** One crane model's measurements: source coordinates (scaled by `scale`) unless noted. */
export interface CraneGeometry {
  scale: number;
  axleY: number; // wheel centre height
  z0: number; // the machine frame's origin: between the tandem axles, or on the rear axle
  groundY: number;
  wheels: {
    front: { x: number; z: number; width: number };
    /** One rear axle, or a tandem (front axle of the pair first). */
    rear: { x: number; z: readonly number[]; width: number };
    radius: number; kingpin: number;
  };
  pin: { slew: V3; boom: V3; tip: V3; luffBlock: V3; houseSheave: V3; hook: V3 };
  hook: { top: number; throat: number };
  out: { x: number; y: number; z: { front: number; rear: number }; stroke: number; beamY: [number, number]; beamW: number };
  /** Colliders' boxes (source): house (about its centre) and boom (as drawn at rest). */
  houseBox: { centre: V3; half: V3 };
  boomBox: { centre: V3; half: V3 };
  paint: { hue: [number, number]; v: number; grey: number };
  /** What it is, and its weights, running gear and rating for the physics (machine frame, m, kg). */
  crane: {
    name: string; model: string;
    /** The fixed solids: carrier frame, deck, cab... each a convex outline with its mass. */
    bodies: { hull: number[][]; mass: number }[];
    house: number; boom: number; hookMass: number;
    tyre: { front: { k: number; c: number }; rear: { k: number; c: number } };
    drive: { maxSpeed: number; maxReverse: number; force: number; power: number; spool: number; engineBrake: number; brake: number; lock: number; wheelMass: number; allWheel?: boolean };
    frameBottom: number; plough: [number, number];
    /** Luffing above the rest (rad): most, and below `clear` the house can't slew. */
    luffMax: number; luffClear: number;
    hoistMax: number;
    /** t, t·m. */
    rating: { max: number; moment: number };
  };
}

/** The truck crane on the six-wheeled truck chassis: ~26 t, rated 16 t. */
export const CRANE_TC16: CraneGeometry = {
  // The source is drawn a little larger than the dump truck from the same chassis: scaled so the
  // two stand on the same tyres.
  scale: 0.9,
  axleY: 1.2915, z0: -2.918, groundY: 0.585,
  wheels: {
    front: { x: 1.406, z: 4.3845, width: 0.426 },
    rear: { x: 1.3365, z: [-1.9795, -3.8565], width: 0.875 },
    radius: 0.7065, kingpin: 1.111,
  },
  pin: {
    slew: [0, 2.5, -3.3745], // turntable centre, at the bottom of the house
    boom: [0.013, 4.083, -2.808], // boom foot
    tip: [0.007, 5.17, 9.93], // head sheaves
    luffBlock: [0.013, 5.1, -0.2],
    houseSheave: [-0.25, 5.07, -6.44],
    hook: [0.0065, 3.112, 7.822], // the hook block's origin (it hangs from here)
  },
  hook: { top: 3.6, throat: 2.33 }, // falls' sheave and the hook's throat (source y)
  out: {
    x: 1.577, y: 1.104, z: { front: -0.471, rear: -5.795 },
    stroke: 1.05, // beam travel (source m)
    beamY: [1.55, 1.85], beamW: 0.2,
  },
  // House: from the counterweight to the front of the turntable, the cab's roof; boom: its box
  // section from the foot to the head (at rest it slopes up ~5°, so the box is drawn about that).
  houseBox: { centre: [0, 3.83, -4.5], half: [1.6, 1.25, 2.4] },
  boomBox: { centre: [0, 4.65, 3.7], half: [0.42, 0.32, 6.4] },
  // The fleet's worn ochre in place of the file's yellow; the red warning bands stay red.
  paint: { hue: [22, 70], v: 0.7, grey: 0.8 },
  crane: {
    name: 'TRUCK CRANE', model: 'TC-16',
    // Frame rails under the deck, swept up at the back; the deck with the outrigger boxes; and
    // the cab and engine over the front axle, the bumper swept up for its approach angle. The
    // superstructure with its counterweight is most of it: ~5 t on the front axle, 16 t on the tandem.
    bodies: [
      { hull: sides(0.55, [[-0.2, 6.6], [-0.2, -1.6], [0.15, -2.75], [0.62, -2.75], [0.62, 6.6]]), mass: 5200 },
      { hull: box(0, 1.0, 0.45, 1.5, 0.22, 2.9), mass: 1600 },
      { hull: sides(1.4, [[0.0, 4.5], [0.0, 7.3], [0.4, 7.9], [2.5, 7.7], [2.5, 4.5]]), mass: 3600 },
    ],
    // The house carries a 5 t counterweight slab at its back.
    house: 14000, boom: 1800, hookMass: 320,
    // Heavier on its springs than the empty dump truck: ~6 cm static deflection.
    tyre: { front: { k: 750000, c: 76000 }, rear: { k: 1000000, c: 100000 } },
    drive: { maxSpeed: 11, maxReverse: 2.5, force: 125000, power: 125000, spool: 1.2, engineBrake: 2200, brake: 150000, lock: 50000, wheelMass: 450 },
    frameBottom: -0.2, plough: [-2.4, 6.4],
    luffMax: 72 * DEG, luffClear: 7 * DEG,
    hoistMax: 26,
    rating: { max: 16, moment: 70 },
  },
};

/**
 * The mobile crane: a lattice-boom crane on its own two-axle carrier with twin tyres all round,
 * driven from the cab on the house; ~76 t with its counterweight, rated 60 t. Its 22 m boom travels lowered forward
 * onto its rest, far out over the front of the carrier. (Source in metres, already turned to face
 * +z and put on the ground by tools/prep-crane2.mjs.)
 */
export const CRANE_MC25: CraneGeometry = {
  scale: 1,
  axleY: 0.69, z0: -2.645, groundY: 0,
  wheels: {
    front: { x: 1.38, z: 2.755, width: 0.82 },
    rear: { x: 1.38, z: [-2.645], width: 0.82 },
    radius: 0.68, kingpin: 0.98,
  },
  pin: {
    slew: [0, 1.72, 0],
    boom: [0, 1.873, 1.086],
    tip: [0, 3.401, 22.932],
    luffBlock: [0, 3.5, 20.0], // where the pendants from the luffing gear meet the boom, near its head
    houseSheave: [0, 4.04, -2.28], // the sheaves on top of the A-frame
    hook: [0, 17.84, 6.58],
  },
  hook: { top: 17.7, throat: 16.5 },
  out: { x: 1.655, y: 0.75, z: { front: 2.12, rear: -1.95 }, stroke: 1.25, beamY: [0.9, 1.4], beamW: 0.3 },
  houseBox: { centre: [0.07, 2.83, -1.41], half: [1.65, 1.42, 2.6] },
  boomBox: { centre: [0, 2.64, 12.0], half: [0.6, 0.4, 11.0] },
  paint: { hue: [22, 70], v: 0.7, grey: 0.6 },
  crane: {
    name: 'MOBILE CRANE', model: 'MC-60',
    // The carrier: one deep frame between the wheels, its underside ~0.45 m off the ground.
    bodies: [
      { hull: sides(1.7, [[-0.25, -1.0], [-0.25, 6.2], [0.0, 6.9], [0.83, 6.9], [0.83, -1.0]]), mass: 10500 },
    ],
    // The house carries 45 t of counterweight slabs behind the slewing ring: what lets it hang a
    // dozer off the hook.
    house: 62000, boom: 3200, hookMass: 650,
    // ~76 t on eight tyres: ~6 cm static deflection.
    tyre: { front: { k: 3.2e6, c: 260000 }, rear: { k: 3.4e6, c: 280000 } },
    drive: { maxSpeed: 5.5, maxReverse: 2, force: 330000, power: 210000, spool: 1.3, engineBrake: 9000, brake: 450000, lock: 130000, wheelMass: 700, allWheel: true },
    frameBottom: -0.25, plough: [-0.9, 5.8],
    luffMax: 72 * DEG, luffClear: 2 * DEG,
    hoistMax: 24,
    rating: { max: 60, moment: 330 },
  },
};

export async function loadCraneRig(url: string, G0: CraneGeometry = CRANE_TC16): Promise<CraneRig> {
  const { scale: S, axleY: AXLE_Y, z0: Z0, wheels: WHEELS, pin: PIN, hook: HOOK, out: OUT } = G0;
  /** Source (x, y, z) -> machine frame (m). */
  const M = (x: number, y: number, z: number) => new THREE.Vector3(x * S, (y - AXLE_Y) * S, (z - Z0) * S);
  const Mp = (p: readonly number[]) => M(p[0], p[1], p[2]);
  const G = new THREE.Matrix4().makeTranslation(0, -AXLE_Y, -Z0).premultiply(new THREE.Matrix4().makeScale(S, S, S));
  const rearNames = G0.wheels.rear.z.length === 2 ? ['M', 'R'] : ['R'];
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  const need = ['chassis', 'house', 'boom', 'hook', 'outFL', 'outFR', 'outRL', 'outRR',
    'wheelFL', 'wheelFR', ...rearNames.flatMap((r) => [`wheel${r}L`, `wheel${r}R`])];
  for (const n of need) if (!parts.has(n)) throw new Error(`crane model is missing part ${n}`);

  const paint = paintMaterial();
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.6 });
  /** Part geometry in the machine frame, moved so `origin` (machine frame) is its local origin. */
  const geo = (name: string, origin = new THREE.Vector3(), pre?: THREE.Matrix4) => {
    let g = parts.get(name)!.geometry.clone();
    if (pre) g.applyMatrix4(pre);
    g.applyMatrix4(G);
    if (g.index) g = g.toNonIndexed();
    // The fleet's worn ochre (paint.ts) in place of the file's yellow. Soil on the wheels and the underside.
    if (!/glass/i.test(name)) repaint(g, { paintHue: G0.paint.hue, paintV: G0.paint.v, greyScale: G0.paint.grey, groundY: (G0.groundY - AXLE_Y) * S, dirtHeight: 1.2 });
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
  const axles = [{ z: WHEELS.front.z, n: 'F', front: true }, ...WHEELS.rear.z.map((z, k) => ({ z, n: rearNames[k], front: false }))];
  axles.forEach((ax, k) => {
    for (const left of [true, false]) {
      const side = left ? 1 : -1;
      const wx = ax.front ? WHEELS.front.x : WHEELS.rear.x;
      const c = M(wx * side, AXLE_Y, ax.z);
      const obj = new THREE.Group();
      obj.add(mesh(`wheel${ax.n}${left ? 'L' : 'R'}`, c));
      let steer: THREE.Group | null = null;
      if (ax.front) {
        const pin = M(WHEELS.kingpin * side, AXLE_Y, ax.z);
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
        obj, steer, front: ax.front, left, tandem: k - 1, centre: c, radius: WHEELS.radius * S,
        width: (ax.front ? WHEELS.front.width : WHEELS.rear.width) * S,
      });
    }
  });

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
    houseBox: { centre: local(G0.houseBox.centre, axis), half: new THREE.Vector3(...G0.houseBox.half).multiplyScalar(S) },
    boomBox: { centre: local(G0.boomBox.centre, pivotM), half: new THREE.Vector3(...G0.boomBox.half).multiplyScalar(S) },
    hook, hookTop: (HOOK.top - PIN.hook[1]) * S, hookThroat: (HOOK.throat - PIN.hook[1]) * S,
    outriggers, stroke: OUT.stroke * S,
    spec: G0.crane,
    pose,
  };
}
