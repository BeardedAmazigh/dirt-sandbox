import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { paintMaterial, repaint } from './paint';

/**
 * Rig for the backhoe loader, from "JCB Backhoe Loader 3CX Tractor" by Kyle Burton (CC BY 4.0, see
 * public/models/CREDITS.txt; the maker's markings were removed), split into its moving parts by
 * tools/prep-backhoe.mjs. The file is in metres with the ground at y = 0, +X the machine's left and
 * +Z forward (the loader end); the backhoe is at the back. Pins below were measured in that frame,
 * as (y, z) on the machine's centre plane unless an x is given.
 *
 * Machine frame: the file's, lowered so its origin is at front-axle height.
 */
const OY = 0.51;
const PIN = {
  // Loader: lift arms on the frame, bucket on the arm tips; the tilt ram runs from a lever on the
  // arms (taken as part of the arm) to the joint J of the dog link (on the arm) and the bucket link.
  arm: [1.697, 0.465],
  ldrBucket: [0.2, 2.777],
  ldrBucketLink: [0.508, 2.893],
  dogLink: [0.556, 2.351],
  J: [0.957, 2.54],
  tiltBase: [1.897, 1.268],
  liftBase: [1.095, 0.485],
  liftEnd: [0.94, 1.535],
  levelBase: [1.504, 0.554],
  levelEnd: [1.147, 1.261],
  // Backhoe: the swing post turns about a vertical axis at z = SWING_Z; boom on the post, dipper
  // on the boom, bucket on the dipper, with a rocker and link between the bucket ram and the bucket.
  boom: [0.568, -2.468],
  dipper: [2.989, -2.742],
  dipperRamBase: [1.635, -2.055],
  dipperRamEnd: [3.417, -2.618],
  hoeBucket: [1.195, -3.423],
  hoeBucketLink: [0.994, -3.155],
  rocker: [1.474, -3.356],
  rockerRam: [1.214, -3.628],
  rockerLink: [1.03, -3.561],
  bucketRamBase: [2.94, -3.215],
} as const;
const SWING_Z = -2.13;
/** Stabilisers (left side, (x, y); the right mirrors it): they swing down about a fore-aft pin. */
const STAB = { pivot: [0.48, 0.46], ramBase: [0.51, 0.765], ramEnd: [0.777, 1.511], z: -1.925 } as const;
const WHEELS = {
  front: { z: 1.321, y: 0.514, x: 1.005, r: 0.505, width: 0.33 },
  rear: { z: -0.811, y: 0.701, x: 0.945, r: 0.695, width: 0.43 },
};

export interface BackhoeWheel {
  /** Spins about its axle (rotation.x). */
  obj: THREE.Group;
  /** Turns about a vertical axis (front wheels). */
  steer: THREE.Group | null;
  front: boolean; left: boolean;
  centre: THREE.Vector3; radius: number; width: number;
}

export interface BackhoePose {
  steerL: number; steerR: number;
  /** Lift arm (rad, + raises) and loader bucket relative to the arm (+ rolls back). */
  arm: number; tilt: number;
  /** Swing (rad, + swings the backhoe to the machine's right: the operator's left, facing it), boom (+ raises), dipper (+ out), bucket (+ curls in). */
  swing: number; boom: number; dipper: number; bucket: number;
  /** Stabiliser legs: 0 stowed upright, + swung out and down (rad). */
  stabL: number; stabR: number;
}

export interface BackhoeRig {
  model: THREE.Group;
  wheels: BackhoeWheel[];
  arm: THREE.Group; ldrBucket: THREE.Group;
  kingpost: THREE.Group; boom: THREE.Group; dipper: THREE.Group; hoeBucket: THREE.Group;
  stabs: THREE.Group[];
  /** Cutting edges, in their bucket's frame. */
  ldrTipLocal: THREE.Vector3; hoeTipLocal: THREE.Vector3;
  /** Each stabiliser's pad (the end of the leg), in the leg's frame. */
  padLocal: THREE.Vector3[];
  pose(p: BackhoePose): void;
}

/** Point in the (y, z) plane turned by `a` about `c` (as rotation.x = a turns it). */
const rotX = (p: THREE.Vector3, c: THREE.Vector3, a: number, out = new THREE.Vector3()) => {
  const y = p.y - c.y, z = p.z - c.z, co = Math.cos(a), s = Math.sin(a);
  return out.set(p.x, c.y + y * co - z * s, c.z + y * s + z * co);
};
/** Point in the (x, y) plane turned by `a` about `c` (as rotation.z = a turns it). */
const rotZ = (p: THREE.Vector3, c: THREE.Vector3, a: number, out = new THREE.Vector3()) => {
  const x = p.x - c.x, y = p.y - c.y, co = Math.cos(a), s = Math.sin(a);
  return out.set(c.x + x * co - y * s, c.y + x * s + y * co, p.z);
};

/**
 * Four-bar: a rocker turning about `pivot` whose end (at `end0` at rest) is joined by a link of fixed length to
 * `far`. Returns the rocker's angle (rotation.x), the solution nearest `prev`.
 */
function rockerAngle(pivot: THREE.Vector3, end0: THREE.Vector3, far: THREE.Vector3, linkLen: number, prev: number) {
  const rb = Math.hypot(end0.y - pivot.y, end0.z - pivot.z);
  const dy = far.y - pivot.y, dz = far.z - pivot.z, d = Math.max(1e-6, Math.hypot(dy, dz));
  const a = (rb * rb - linkLen * linkLen + d * d) / (2 * d);
  const h = Math.sqrt(Math.max(0, rb * rb - a * a));
  const my = pivot.y + (dy * a) / d, mz = pivot.z + (dz * a) / d;
  const a0 = Math.atan2(end0.z - pivot.z, end0.y - pivot.y);
  let best = prev, bestErr = Infinity;
  for (const sg of [1, -1]) {
    const y = my + (sg * h * -dz) / d, z = mz + (sg * h * dy) / d;
    const ang = Math.atan2(z - pivot.z, y - pivot.y) - a0;
    const w = Math.atan2(Math.sin(ang), Math.cos(ang));
    const err = Math.abs(Math.atan2(Math.sin(w - prev), Math.cos(w - prev)));
    if (err < bestErr) { bestErr = err; best = w; }
  }
  return best;
}

export async function loadBackhoeRig(url: string): Promise<BackhoeRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const meshes = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) meshes.set(o.name || o.parent!.name, o as THREE.Mesh); });
  const need = ['frame', 'arm', 'ldrBucket', 'ldrRocker', 'ldrLink', 'liftRam', 'levelLink', 'tiltRamA', 'tiltRamB',
    'kingpost', 'boom', 'dipper', 'hoeBucket', 'hoeRocker', 'hoeLink', 'dipperRamA', 'dipperRamB', 'bucketRamA', 'bucketRamB',
    'stabL', 'stabR', 'stabRamAL', 'stabRamBL', 'stabRamAR', 'stabRamBR', 'wheelFL', 'wheelFR', 'wheelRL', 'wheelRR'];
  for (const n of need) if (!meshes.has(n)) throw new Error(`backhoe model is missing part ${n}`);

  const P = (yz: readonly number[], x = 0) => new THREE.Vector3(x, yz[0] - OY, yz[1]);
  const paint = paintMaterial();
  paint.flatShading = false;
  const CREASE = THREE.MathUtils.degToRad(32);
  /** A part's geometry, repainted to the fleet's finish, with `origin` (machine frame) as its local origin. */
  const geo = (name: string, origin: THREE.Vector3) => {
    const m = meshes.get(name)!;
    let g = m.geometry.clone();
    g.applyMatrix4(m.matrixWorld);
    for (const a of Object.keys(g.attributes)) if (!['position', 'color'].includes(a)) g.deleteAttribute(a);
    if (g.index) g = g.toNonIndexed();
    if (name !== 'glass') repaint(g, { paintHue: [22, 66], paintV: 0.53, greyScale: 0.8, groundY: 0, dirtHeight: 0.9 });
    g.translate(-origin.x, -OY - origin.y, -origin.z);
    const s = toCreasedNormals(g, CREASE);
    s.computeBoundingSphere();
    return s;
  };
  // Cab windows: tinted, see-through glass (the cab's frame, seat and controls show through it).
  const glass = new THREE.MeshStandardMaterial({ color: '#a9bccb', roughness: 0.08, metalness: 0.2, transparent: true, opacity: 0.32, depthWrite: false, side: THREE.DoubleSide });
  const mesh = (name: string, origin: THREE.Vector3) => {
    const isGlass = name === 'glass';
    const m = new THREE.Mesh(geo(name, origin), isGlass ? glass : paint);
    m.castShadow = !isGlass; m.receiveShadow = !isGlass;
    return m;
  };
  /** A group at `pivot` (machine frame, at rest) inside `parent` (whose own pivot is `parentPivot`), holding the part. */
  const part = (name: string | null, parent: THREE.Object3D, pivot: THREE.Vector3, parentPivot: THREE.Vector3) => {
    const g = new THREE.Group();
    g.position.copy(pivot).sub(parentPivot);
    if (name) g.add(mesh(name, pivot));
    parent.add(g);
    return g;
  };
  /**
   * A ram or link between two pins: placed at pin `a`, turned (the least turn from its rest direction) to face pin b,
   * and stretched to reach it if `stretch`. Pins are given in the parent's frame relative to `parentPivot`.
   */
  const strut = (name: string, parent: THREE.Object3D, a0: THREE.Vector3, b0: THREE.Vector3, parentPivot: THREE.Vector3, stretch = false) => {
    const outer = new THREE.Group(), mid = new THREE.Group();
    const dir0 = b0.clone().sub(a0), len0 = dir0.length();
    dir0.normalize();
    const q0 = new THREE.Quaternion().setFromUnitVectors(dir0, new THREE.Vector3(0, 0, 1));
    const g = geo(name, a0);
    g.applyQuaternion(q0);
    const m = new THREE.Mesh(g, paint);
    m.castShadow = true; m.receiveShadow = true;
    mid.quaternion.copy(q0).invert();
    mid.add(m); outer.add(mid); parent.add(outer);
    const d = new THREE.Vector3(), q = new THREE.Quaternion();
    return (a: THREE.Vector3, b: THREE.Vector3) => {
      outer.position.copy(a).sub(parentPivot);
      d.copy(b).sub(a);
      const len = d.length();
      outer.quaternion.copy(q.setFromUnitVectors(dir0, d.divideScalar(len)));
      if (stretch) mid.scale.set(1, 1, len / len0);
    };
  };

  const O = new THREE.Vector3();
  const model = new THREE.Group();
  model.add(mesh('frame', O));
  if (meshes.has('glass')) model.add(mesh('glass', O));

  // Wheels.
  const wheels: BackhoeWheel[] = [];
  for (const [name, front, left] of [['wheelFL', true, true], ['wheelFR', true, false], ['wheelRL', false, true], ['wheelRR', false, false]] as const) {
    const w = front ? WHEELS.front : WHEELS.rear;
    const c = new THREE.Vector3(left ? w.x : -w.x, w.y - OY, w.z);
    const obj = new THREE.Group();
    obj.add(mesh(name, c));
    let steer: THREE.Group | null = null;
    if (front) { steer = new THREE.Group(); steer.position.copy(c); steer.add(obj); model.add(steer); }
    else { obj.position.copy(c); model.add(obj); }
    wheels.push({ obj, steer, front, left, centre: c, radius: w.r, width: w.width });
  }

  // Loader.
  const A = P(PIN.arm), BH = P(PIN.ldrBucket), R = P(PIN.dogLink), J0 = P(PIN.J), BL0 = P(PIN.ldrBucketLink), T = P(PIN.tiltBase);
  const arm = part('arm', model, A, O);
  const ldrBucket = part('ldrBucket', arm, BH, A);
  const ldrRocker = part('ldrRocker', arm, R, A);
  const ldrLink = strut('ldrLink', arm, J0, BL0, A);
  const tiltBarrel = strut('tiltRamA', arm, T, J0, A);
  const tiltRod = strut('tiltRamB', arm, J0, T, A);
  const liftRam = strut('liftRam', model, P(PIN.liftBase), P(PIN.liftEnd), O, true);
  const levelLink = strut('levelLink', model, P(PIN.levelBase), P(PIN.levelEnd), O, true);
  const ldrLinkLen = J0.distanceTo(BL0);

  // Backhoe.
  const K = new THREE.Vector3(0, P(PIN.boom).y, SWING_Z);
  const BF = P(PIN.boom), DP = P(PIN.dipper), HB = P(PIN.hoeBucket), RP = P(PIN.rocker);
  const RL0 = P(PIN.rockerLink), RR0 = P(PIN.rockerRam), HL0 = P(PIN.hoeBucketLink), BRB = P(PIN.bucketRamBase);
  const kingpost = part('kingpost', model, K, O);
  const boom = part('boom', kingpost, BF, K);
  const dipper = part('dipper', boom, DP, BF);
  const hoeBucket = part('hoeBucket', dipper, HB, DP);
  const hoeRocker = part('hoeRocker', dipper, RP, DP);
  const hoeLink = strut('hoeLink', dipper, RL0, HL0, DP);
  const bucketBarrel = strut('bucketRamA', dipper, BRB, RR0, DP);
  const bucketRod = strut('bucketRamB', dipper, RR0, BRB, DP);
  const DRB = P(PIN.dipperRamBase), DRE = P(PIN.dipperRamEnd);
  const dipperBarrel = strut('dipperRamA', boom, DRB, DRE, BF);
  const dipperRod = strut('dipperRamB', boom, DRE, DRB, BF);
  const hoeLinkLen = RL0.distanceTo(HL0);

  // Stabilisers.
  const stabs: THREE.Group[] = [];
  const stabRams: ((a: number) => void)[] = [];
  for (const side of [1, -1]) {
    const s = side > 0 ? 'L' : 'R';
    const pv = new THREE.Vector3(side * STAB.pivot[0], STAB.pivot[1] - OY, STAB.z);
    const leg = part(`stab${s}`, model, pv, O);
    stabs.push(leg);
    const rb = new THREE.Vector3(side * STAB.ramBase[0], STAB.ramBase[1] - OY, STAB.z);
    const re0 = new THREE.Vector3(side * STAB.ramEnd[0], STAB.ramEnd[1] - OY, STAB.z);
    const barrel = strut(`stabRamA${s}`, model, rb, re0, O);
    const rod = strut(`stabRamB${s}`, model, re0, rb, O);
    const re = new THREE.Vector3();
    stabRams.push((a) => { rotZ(re0, pv, a, re); barrel(rb, re); rod(re, rb); });
  }
  // The pad: the far end of each leg from its pin.
  const padLocal = stabs.map((leg) => {
    const g = (leg.children[0] as THREE.Mesh).geometry;
    const pa = g.attributes.position as THREE.BufferAttribute;
    const v = new THREE.Vector3(), best = new THREE.Vector3();
    let bd = -1;
    for (let i = 0; i < pa.count; i++) { v.fromBufferAttribute(pa, i); const d = v.x * v.x + v.y * v.y; if (d > bd) { bd = d; best.copy(v); } }
    best.z = STAB.z - leg.position.z; // across the pad's middle
    return best;
  });

  /** The point of a bucket farthest from its hinge, along `dir` if given (its cutting edge), on the centre plane. */
  const tipOf = (g: THREE.Group, score: (v: THREE.Vector3) => number) => {
    const geom = (g.children[0] as THREE.Mesh).geometry, pa = geom.attributes.position as THREE.BufferAttribute;
    const v = new THREE.Vector3(), best = new THREE.Vector3();
    let bs = -Infinity;
    for (let i = 0; i < pa.count; i++) { v.fromBufferAttribute(pa, i); const s = score(v); if (s > bs) { bs = s; best.copy(v); } }
    best.x = 0;
    return best;
  };
  const ldrTipLocal = tipOf(ldrBucket, (v) => v.z - 2 * Math.abs(v.y - (0.01 - OY - ldrBucket.position.y - A.y)));
  const hoeTipLocal = tipOf(hoeBucket, (v) => v.lengthSq());

  // Pose.
  let ldrRock = 0, hoeRock = 0;
  const tmp = new THREE.Vector3(), tmp2 = new THREE.Vector3(), tmp3 = new THREE.Vector3();
  const pose = (p: BackhoePose) => {
    for (const w of wheels) if (w.steer) w.steer.rotation.y = w.left ? p.steerL : p.steerR;
    // Loader (pins in the arm's rest frame, machine coordinates).
    arm.rotation.x = -p.arm;
    ldrBucket.rotation.x = -p.tilt;
    const bl = rotX(BL0, BH, -p.tilt, tmp);
    ldrRock = rockerAngle(R, J0, bl, ldrLinkLen, ldrRock);
    ldrRocker.rotation.x = ldrRock;
    const j = rotX(J0, R, ldrRock, tmp2);
    ldrLink(j, bl);
    tiltBarrel(T, j); tiltRod(j, T);
    liftRam(P(PIN.liftBase), rotX(P(PIN.liftEnd), A, -p.arm, tmp3));
    levelLink(P(PIN.levelBase), rotX(P(PIN.levelEnd), A, -p.arm, tmp3));
    // Backhoe.
    kingpost.rotation.y = p.swing;
    boom.rotation.x = p.boom;
    dipper.rotation.x = p.dipper;
    hoeBucket.rotation.x = p.bucket;
    const hl = rotX(HL0, HB, p.bucket, tmp);
    hoeRock = rockerAngle(RP, RL0, hl, hoeLinkLen, hoeRock);
    hoeRocker.rotation.x = hoeRock;
    hoeLink(rotX(RL0, RP, hoeRock, tmp2), hl);
    const rr = rotX(RR0, RP, hoeRock, tmp2);
    bucketBarrel(BRB, rr); bucketRod(rr, BRB);
    const de = rotX(DRE, DP, p.dipper, tmp3);
    dipperBarrel(DRB, de); dipperRod(de, DRB);
    // Stabilisers: + swings each leg outwards.
    stabs[0].rotation.z = -p.stabL; stabs[1].rotation.z = p.stabR;
    stabRams[0](-p.stabL); stabRams[1](p.stabR);
  };
  pose({ steerL: 0, steerR: 0, arm: 0, tilt: 0, swing: 0, boom: 0, dipper: 0, bucket: 0, stabL: 0, stabR: 0 });

  return { model, wheels, arm, ldrBucket, kingpost, boom, dipper, hoeBucket, stabs, ldrTipLocal, hoeTipLocal, padLocal, pose };
}
