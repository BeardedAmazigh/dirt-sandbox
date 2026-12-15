import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { paintMaterial, repaint } from './paint';
import type { RigWheel } from './chassis';

/**
 * Rig for the machine transporter: an 8x8 tractor (cab, engine bay, winch and a folded loader
 * crane) and a six-axle low trailer with two folding ramps at the back, towed on a drawbar.
 *
 * The model file (tools/prep-transporter.mjs) is in metres, x across with +x the rig's left, +z
 * forward, y up from the ground, z = 0 between the tractor's tandem axles. It carries one wheel
 * each side and one trailer axle; the others are drawn as copies at the centres the file records.
 *
 * Machine frame (the tractor's, as for the other trucks): the same, but with the origin at axle
 * height. The trailer is its own body, laid out in that same frame when the rig is built.
 *
 * Model: "STL56_ Trailer" by ALI1388, CC BY 4.0; see public/models/CREDITS.txt. In the game it is
 * the TL-60 transporter (no maker's names or badges).
 */
export interface TransporterSpec {
  name: string; model: string;
  /** Wheel centre height above the ground (m). */
  axleY: number;
  kingpinX: number;
  /** kg: the tractor's frame and running gear; the cab and engine; the winch, crane and boxes behind. */
  tractor: { frame: number; front: number; gear: number };
  /** kg: the trailer's frame and deck; its running gear (twelve twin tyres on six axles). */
  trailer: { frame: number; axles: number };
  /** Model frame: the tractor's tow hitch, where the drawbar's eye pins (x, y, z). */
  hitch: [number, number, number];
  /** Model frame: the deck's top (y), its front and back ends (z) and half width. */
  deck: { y: number; zFront: number; zBack: number; halfW: number };
  /** Model frame: the ramps' hinge (the bottom of their back faces, stowed), board length and thickness, centres across and half width. */
  ramp: { y: number; z: number; length: number; thick: number; x: number; halfW: number };
  /** Payload the deck is rated for (t). */
  rating: number;
}

/**
 * The model's ramps are 2.15 m: down, from the 0.92 m hinge, that is a 30° climb, shorter than a
 * loader's wheelbase, and a machine high-centres on the crest. Half as long again they meet the
 * ground at about 18°, which machines drive up.
 */
const RAMP_STRETCH = 1.5;
/**
 * The model's ramps are 0.84 m boards at 0.72–1.56 m either side: narrow-tracked machines (the crawler
 * dozer) ride them on their tracks' outer edges and roll off. Widened inwards to 0.32 m, every
 * machine's wheels or tracks bear on them squarely.
 */
const RAMP_OUTER = 1.56, RAMP_INNER = 0.32, RAMP_WIDEN = (RAMP_OUTER - RAMP_INNER) / 0.84;

export const TRANSPORTER_TL60: TransporterSpec = {
  name: 'TRANSPORTER', model: 'TL-60',
  axleY: 0.595,
  kingpinX: 1.0,
  tractor: { frame: 13000, front: 7000, gear: 6000 },
  trailer: { frame: 11500, axles: 3600 },
  hitch: [0, 0.74, -1.85],
  deck: { y: 1.176, zFront: -3.30, zBack: -13.30, halfW: 1.5 },
  ramp: { y: 0.92, z: -13.59, length: 2.15 * RAMP_STRETCH, thick: 0.17, x: (RAMP_OUTER + RAMP_INNER) / 2, halfW: (RAMP_OUTER - RAMP_INNER) / 2 },
  rating: 60,
};

export interface AxleInfo { z: number; y: number; r: number }

export interface TransporterRig {
  /** The tractor (in the machine frame). */
  model: THREE.Group;
  /** The trailer (in the machine frame as built: its body starts where the tractor's is). */
  trailer: THREE.Group;
  wheels: RigWheel[];
  /** Trailer axles, machine frame. */
  axles: AxleInfo[];
  spec: TransporterSpec;
  /** Ramps: groups at their hinges, turned back by the angle (rad) from upright. */
  pose(p: { rampL: number; rampR: number; axleSpin: number }): void;
  /** After the wheels' groups have moved: copy them into the wheel copies. */
  syncWheels(): void;
}

export async function loadTransporterRig(url: string, spec = TRANSPORTER_TL60): Promise<TransporterRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const parts = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) parts.set(o.name || o.parent?.name || '', o as THREE.Mesh); });
  for (const n of ['tractor', 'glass', 'trailer', 'rampL', 'rampR', 'a1', 'w1L', 'w1R']) if (!parts.has(n)) throw new Error(`transporter model is missing part ${n}`);
  const extras = (gltf.parser.json.asset?.extras ?? {}) as {
    wheels: { name: string; x: number; y: number; z: number; r: number; w: number }[];
    axles: { name: string; y: number; z: number; r: number }[];
  };
  if (!extras.wheels || !extras.axles) throw new Error('transporter model has no wheel layout');

  const Y = spec.axleY;
  const paint = paintMaterial();
  const glassMat = new THREE.MeshStandardMaterial({ color: '#2a3c4e', roughness: 0.15, metalness: 0.3, transparent: true, opacity: 0.6 });
  // The fleet's worn ochre over the yellow; timber, rubber and steel kept (the timber's saturation
  // is under the paint's floor), soil on the wheels and underside.
  const finish = (g: THREE.BufferGeometry) => repaint(g, { paintHue: [25, 60], paintSat: 0.6, paintV: 0.86, greyScale: 0.95, groundY: -Y, dirtHeight: 1.1 });
  /** A part's geometry in the machine frame, moved so `origin` is its local origin. */
  const geo = (name: string, origin = new THREE.Vector3()) => {
    let g = parts.get(name)!.geometry.clone();
    g.translate(0, -Y, 0);
    if (g.index) g = g.toNonIndexed();
    if (name !== 'glass') finish(g);
    g.translate(-origin.x, -origin.y, -origin.z);
    g.computeVertexNormals();
    return g;
  };
  const mesh = (g: THREE.BufferGeometry, glass = false) => {
    const m = new THREE.Mesh(g, glass ? glassMat : paint);
    m.castShadow = !glass; m.receiveShadow = true;
    return m;
  };

  // ---- tractor ------------------------------------------------------------------------------
  const model = new THREE.Group();
  model.add(mesh(geo('tractor')), mesh(geo('glass'), true));
  // Its eight wheels: empty groups the chassis turns and spins, drawn as copies of the two in the file.
  const wheels: RigWheel[] = [];
  const steers: (THREE.Group | null)[] = [];
  const byName = new Map(extras.wheels.map((w) => [w.name, w]));
  const wl = byName.get('w1L')!, wr = byName.get('w1R')!;
  const wheelGeo = { L: geo('w1L', new THREE.Vector3(wl.x, wl.y - Y, wl.z)), R: geo('w1R', new THREE.Vector3(wr.x, wr.y - Y, wr.z)) };
  const copiesL = new THREE.InstancedMesh(wheelGeo.L, paint, 4), copiesR = new THREE.InstancedMesh(wheelGeo.R, paint, 4);
  for (const c of [copiesL, copiesR]) { c.castShadow = true; c.receiveShadow = true; c.frustumCulled = false; model.add(c); }
  const order: { obj: THREE.Group; left: boolean; k: number }[] = [];
  for (let axle = 1; axle <= 4; axle++) for (const left of [true, false]) {
    const w = byName.get(`w${axle}${left ? 'L' : 'R'}`)!;
    const c = new THREE.Vector3(w.x, w.y - Y, w.z);
    const front = axle <= 2;
    const obj = new THREE.Group();
    let steer: THREE.Group | null = null;
    if (front) {
      steer = new THREE.Group();
      steer.position.set(left ? spec.kingpinX : -spec.kingpinX, c.y, c.z);
      obj.position.copy(c).sub(steer.position);
      steer.add(obj);
      model.add(steer);
    } else {
      obj.position.copy(c);
      model.add(obj);
    }
    steers.push(steer);
    wheels.push({ obj, front, left, tandem: front ? -1 : axle - 3, centre: c, radius: w.r, width: w.w });
    order.push({ obj, left, k: axle - 1 });
  }
  const m4 = new THREE.Matrix4();
  const syncWheels = () => {
    wheels.forEach((w, i) => {
      const s = steers[i];
      w.obj.updateMatrix();
      if (s) { s.updateMatrix(); m4.multiplyMatrices(s.matrix, w.obj.matrix); } else m4.copy(w.obj.matrix);
      const o = order[i];
      (o.left ? copiesL : copiesR).setMatrixAt(o.k, m4);
    });
    copiesL.instanceMatrix.needsUpdate = true; copiesR.instanceMatrix.needsUpdate = true;
  };

  // ---- trailer ------------------------------------------------------------------------------
  const trailer = new THREE.Group();
  trailer.add(mesh(geo('trailer')));
  trailer.add(deckPlanks(spec, finish));
  trailer.add(drawbar(spec, finish));
  // Axles: copies of the one in the file, each spinning about its own centre.
  const a1 = extras.axles.find((a) => a.name === 'a1')!;
  const axleGeo = geo('a1', new THREE.Vector3(0, a1.y - Y, a1.z));
  const axleCopies = new THREE.InstancedMesh(axleGeo, paint, extras.axles.length);
  axleCopies.castShadow = true; axleCopies.receiveShadow = true; axleCopies.frustumCulled = false;
  trailer.add(axleCopies);
  const axles: AxleInfo[] = extras.axles.map((a) => ({ z: a.z, y: a.y - Y, r: a.r }));
  // Ramps: at their hinges.
  const ramps = (['rampL', 'rampR'] as const).map((n) => {
    const g = new THREE.Group();
    g.position.set(0, spec.ramp.y - Y, spec.ramp.z);
    // Stretched along their length from the model's (see RAMP_STRETCH).
    const m = mesh(geo(n, g.position));
    m.scale.y = RAMP_STRETCH;
    // and widened inwards (see RAMP_WIDEN), their outer edge kept.
    const side = n === 'rampL' ? 1 : -1;
    m.scale.x = RAMP_WIDEN;
    m.position.x = side * RAMP_OUTER * (1 - RAMP_WIDEN);
    g.add(m);
    trailer.add(g);
    return g;
  });
  const q = new THREE.Quaternion(), X = new THREE.Vector3(1, 0, 0), p = new THREE.Vector3(), one = new THREE.Vector3(1, 1, 1);
  const pose = (s: { rampL: number; rampR: number; axleSpin: number }) => {
    ramps[0].rotation.x = -s.rampL;
    ramps[1].rotation.x = -s.rampR;
    q.setFromAxisAngle(X, s.axleSpin);
    axles.forEach((a, i) => { p.set(0, a.y, a.z); axleCopies.setMatrixAt(i, m4.compose(p, q, one)); });
    axleCopies.instanceMatrix.needsUpdate = true;
  };
  pose({ rampL: 0, rampR: 0, axleSpin: 0 });
  syncWheels();
  return { model, trailer, wheels, axles, spec, pose, syncWheels };
}

/** Rows of boards along the deck, with steel cross plates every metre or so (the colour study's deck). */
function deckPlanks(spec: TransporterSpec, finish: (g: THREE.BufferGeometry) => void) {
  const P: number[] = [], C: number[] = [];
  const lin = (c: number) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);
  const box = (x0: number, x1: number, y0: number, y1: number, z0: number, z1: number, rgb: number[]) => {
    const c = rgb.map(lin);
    const v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
    // top, and the four sides (the underside is never seen)
    const faces = [[3, 7, 6, 2], [0, 3, 2, 1], [4, 5, 6, 7], [0, 4, 7, 3], [1, 2, 6, 5]];
    for (const f of faces) for (const k of [0, 1, 2, 0, 2, 3]) { P.push(...v[f[k]]); C.push(...c); }
  };
  const D = spec.deck, y = D.y - spec.axleY;
  // A random but fixed grain to the boards.
  let seed = 7;
  const rnd = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  const W = 0.2, n = Math.floor((2 * (D.halfW - 0.08)) / W);
  const x0 = -n * W / 2;
  for (let i = 0; i < n; i++) {
    let z = D.zBack + 0.02;
    while (z < D.zFront - 0.05) {
      const len = Math.min(D.zFront - 0.02 - z, 2.2 + rnd() * 1.6);
      const t = 0.85 + rnd() * 0.3;
      box(x0 + i * W + 0.008, x0 + (i + 1) * W - 0.008, y, y + 0.025, z, z + len - 0.01, [0.42 * t, 0.31 * t, 0.21 * t]);
      z += len;
    }
  }
  for (let z = D.zBack + 0.6; z < D.zFront - 0.3; z += 1.25) box(-D.halfW + 0.06, D.halfW - 0.06, y + 0.012, y + 0.03, z, z + 0.09, [0.36, 0.35, 0.33]);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(P, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(C, 3));
  finish(g);
  g.computeVertexNormals();
  const m = new THREE.Mesh(g, paintMaterial());
  m.receiveShadow = true;
  return m;
}

/** The drawbar: an A-frame from the trailer's front to the eye on the tractor's hitch. */
function drawbar(spec: TransporterSpec, finish: (g: THREE.BufferGeometry) => void) {
  const Y = spec.axleY, [hx, hy, hz] = spec.hitch;
  const eye = new THREE.Vector3(hx, hy - Y, hz);
  const parts: THREE.BufferGeometry[] = [];
  const beam = (a: THREE.Vector3, b: THREE.Vector3, w: number, h: number) => {
    const g = new THREE.BoxGeometry(w, h, a.distanceTo(b));
    g.lookAt(b.clone().sub(a));
    g.translate((a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2);
    parts.push(g.toNonIndexed());
  };
  const zt = spec.deck.zFront + 0.25, yt = 0.86 - Y;
  for (const s of [1, -1]) beam(new THREE.Vector3(0.75 * s, yt, zt), eye.clone().add(new THREE.Vector3(0.06 * s, 0, -0.35)), 0.12, 0.14);
  beam(new THREE.Vector3(0, yt, zt), eye.clone().add(new THREE.Vector3(0, 0, -0.12)), 0.16, 0.16); // the tongue
  beam(new THREE.Vector3(0.8, yt, zt + 0.02), new THREE.Vector3(-0.8, yt, zt + 0.02), 0.12, 0.16); // cross member
  const ring = new THREE.TorusGeometry(0.09, 0.03, 6, 10).rotateX(Math.PI / 2).translate(eye.x, eye.y, eye.z);
  parts.push(ring.toNonIndexed());
  // One geometry, dark steel.
  let count = 0;
  for (const g of parts) count += g.attributes.position.count;
  const P = new Float32Array(count * 3), C = new Float32Array(count * 3);
  let o = 0;
  for (const g of parts) { P.set(g.attributes.position.array as Float32Array, o * 3); o += g.attributes.position.count; }
  C.fill(0.075);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(P, 3));
  g.setAttribute('color', new THREE.BufferAttribute(C, 3));
  finish(g);
  g.computeVertexNormals();
  const m = new THREE.Mesh(g, paintMaterial());
  m.castShadow = true; m.receiveShadow = true;
  return m;
}
