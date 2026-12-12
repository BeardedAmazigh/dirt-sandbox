import * as THREE from 'three';
import { paintMaterial, repaint } from './paint';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';

/**
 * Rig for the "Excavator 1" model (CC BY-NC 4.0, see public/models/CREDITS.txt).
 *
 * The file is a flat list of 267 unnamed meshes, so parts are assigned by index
 * (from inspecting the file) and by position. Pivot pins were measured in the
 * file's own coordinates (Y up, arm pointing toward -Z).
 */

export interface ExcavatorRig {
  /** Add this to the excavator's root. */
  model: THREE.Group;
  house: THREE.Group;
  boom: THREE.Group;
  stick: THREE.Group;
  bucket: THREE.Group;
  /** Joint angles (excavator conventions, radians) at which the parts are in their modelled pose. */
  rest: { boom: number; stick: number; bucket: number };
  /** In bucket-local space: teeth tip, cavity centre, and the direction the open face points. */
  tipLocal: THREE.Vector3;
  mouthLocal: THREE.Vector3;
  openingLocal: THREE.Vector3;
  bucketWidth: number;
  /** Re-solve bucket linkage and hydraulic cylinders after joint angles change. */
  update(): void;
  /** Crawler tracks (absent on a machine that walks). */
  tracks?: RigTracks;
}

export interface RigTracks {
  /** Ground contact points (machine space; y unused): under each bottom roller, idler and sprocket. */
  contacts: THREE.Vector3[];
  /** Track centre-line offset from the machine centre (m), shoe width (m), shoe pitch (m). */
  halfSpan: number;
  shoeWidth: number;
  pitch: number;
  /** Idler (front) and sprocket (rear) centres (machine space, y and z) and the track's outer radius round them. */
  idler: { y: number; z: number; r: number };
  sprocket: { y: number; z: number; r: number };
  /** Move the chains and spin the wheels: belt travel (m) of the left (+X) and right track. */
  update(phaseLeft: number, phaseRight: number): void;
}

// ---- measurements in the file's coordinates (y, z) -------------------------------
const PIN = {
  swing: { x: -0.06, z: 8.15 },
  boomFoot: [5.5, 7.4],
  boomStick: [19.51, -16.51],
  bucket: [4.45, -15.29],
  rocker: [8.26, -15.99],
  linkJ: [6.73, -18.15],
  linkB: [3.62, -17.45],
  boomCylBase: [3.11, 3.95],
  boomCylEnd: [15.81, -0.5],
  stickCylBase: [18.92, -2.91],
  stickCylEnd: [23.11, -18.47],
  bucketCylBase: [19.49, -19.43],
} as const;

const BOOM = [2, 26, 28, 84, 27, 41, 42, 51, 52, 46, 34, 35, 92, 93, 222, 265, 266];
const STICK = [30, 37, 38, 96, 95, 53, 223, 224, 54, 57, 58, 60, 94];
const BUCKET = [33, 59];
const ROCKER = [29, 39];
const HLINK = [40, 55, 56];
const CYL = {
  cylBoomL: { meshes: [31, 99, 167], x: 1.85 },
  cylBoomR: { meshes: [49, 98, 166], x: -0.79 },
  cylStick: { meshes: [36, 97], x: 0.52 },
  cylBucket: { meshes: [32, 100], x: 0.39 },
};

// Undercarriage (file indices). Shoes are replaced by an animated chain; wheels spin.
const SHOES = [...range(62, 83), ...range(101, 128), ...range(170, 219)];
const SHOE_TEMPLATE = 110; // a flat shoe on the bottom run
const WHEELS: { ids: number[]; kind: 'sprocket' | 'idler' | 'roller' | 'carrier' }[] = [
  { ids: [130, 131, ...range(154, 161), 231], kind: 'sprocket' },
  { ids: [221, 246, ...range(249, 256), 262], kind: 'sprocket' },
  { ids: [129, 261], kind: 'idler' },
  { ids: [220, 232], kind: 'idler' },
  ...[...range(145, 151), ...range(236, 242)].map((i) => ({ ids: [i], kind: 'roller' as const })),
  ...[4, 233, 234, 235].map((i) => ({ ids: [i], kind: 'carrier' as const })),
];
function range(a: number, b: number) { const r: number[] = []; for (let i = a; i <= b; i++) r.push(i); return r; }

const TRACK_LENGTH_M = 4.45; // real length the model is scaled to (before the undercarriage is enlarged)
const TRACK_BOTTOM_Y = -0.5; // in the physics body's frame
/**
 * The undercarriage is enlarged from the model's standard one to a long, wide, low-ground-
 * pressure crawler: the tracks are pushed outwards and their shoes widened (everything outboard
 * of the carbody is stretched sideways by UC_WIDEN), and the whole undercarriage is made longer
 * and taller about the ground. The house rides up on the taller carbody.
 */
const UC_INNER = 0.85; // half-width of the carbody, left as it is (m)
const UC_WIDEN = 1.3;
const UC_LONG = 1.12;
const UC_TALL = 1.12;
/** Undercarriage transform, machine space. */
function enlargeUC(v: THREE.Vector3) {
  const ax = Math.abs(v.x);
  if (ax > UC_INNER) v.x = Math.sign(v.x) * (UC_INNER + (ax - UC_INNER) * UC_WIDEN);
  v.y = TRACK_BOTTOM_Y + (v.y - TRACK_BOTTOM_Y) * UC_TALL;
  v.z *= UC_LONG;
  return v;
}
function enlargeGeo(g: THREE.BufferGeometry) {
  const p = g.attributes.position as THREE.BufferAttribute, v = new THREE.Vector3();
  for (let i = 0; i < p.count; i++) { enlargeUC(v.fromBufferAttribute(p, i)); p.setXYZ(i, v.x, v.y, v.z); }
  p.needsUpdate = true;
  g.computeBoundingBox(); g.computeBoundingSphere();
  return g;
}

type Part = 'under' | 'house' | 'boom' | 'stick' | 'bucket' | 'rocker' | 'hlink' | keyof typeof CYL;

const pitch = (v: THREE.Vector3) => Math.atan2(v.y, v.z);

export async function loadExcavatorRig(url: string): Promise<ExcavatorRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const src = gltf.scene;
  src.updateMatrixWorld(true);
  const meshes: THREE.Mesh[] = [];
  src.traverse((o) => { if ((o as THREE.Mesh).isMesh) meshes.push(o as THREE.Mesh); });
  if (meshes.length !== 267) throw new Error(`unexpected excavator model (${meshes.length} meshes)`);

  // Classify every mesh.
  const partOf = new Map<number, Part>();
  const set = (ids: number[], p: Part) => ids.forEach((i) => partOf.set(i, p));
  set(BOOM, 'boom'); set(STICK, 'stick'); set(BUCKET, 'bucket'); set(ROCKER, 'rocker'); set(HLINK, 'hlink');
  for (const [k, c] of Object.entries(CYL)) set(c.meshes, k as Part);
  const box = new THREE.Box3(), c = new THREE.Vector3();
  const underBox = new THREE.Box3();
  meshes.forEach((m, i) => {
    box.setFromObject(m).getCenter(c);
    if (!partOf.has(i)) {
      if (c.z < -12 && c.y < 3.3) partOf.set(i, 'bucket');
      else if (c.z < -13.5) partOf.set(i, 'stick');
      else if (c.y < 1.0) partOf.set(i, 'under');
      else partOf.set(i, 'house');
    }
    if (partOf.get(i) === 'under') underBox.union(box.setFromObject(m));
  });

  // File space -> machine space: scale, turn to face +Z, centre on the undercarriage.
  const s = TRACK_LENGTH_M / (underBox.max.z - underBox.min.z);
  const cx = (underBox.min.x + underBox.max.x) / 2, cz = (underBox.min.z + underBox.max.z) / 2;
  const yOff = TRACK_BOTTOM_Y - s * underBox.min.y;
  const G = new THREE.Matrix4().makeTranslation(0, yOff, 0)
    .multiply(new THREE.Matrix4().makeRotationY(Math.PI))
    .multiply(new THREE.Matrix4().makeScale(s, s, s))
    .multiply(new THREE.Matrix4().makeTranslation(-cx, 0, -cz));
  const P = (yz: readonly number[], x = 0) => new THREE.Vector3(x, yz[0], yz[1]).applyMatrix4(G);

  const swingPivot = new THREE.Vector3(PIN.swing.x, 1.38, PIN.swing.z).applyMatrix4(G);
  const foot = P(PIN.boomFoot), bs = P(PIN.boomStick), pb = P(PIN.bucket);
  const R = P(PIN.rocker), J0 = P(PIN.linkJ), B0 = P(PIN.linkB);

  // Groups (identity rotation at rest, so local offset = machine-space difference).
  const model = new THREE.Group();
  const under = new THREE.Group();
  const house = new THREE.Group(); house.position.copy(swingPivot);
  house.position.y += (UC_TALL - 1) * (swingPivot.y - TRACK_BOTTOM_Y); // on the taller undercarriage
  const boom = new THREE.Group(); boom.position.copy(foot).sub(swingPivot);
  const stick = new THREE.Group(); stick.position.copy(bs).sub(foot);
  const bucket = new THREE.Group(); bucket.position.copy(pb).sub(bs);
  const rocker = new THREE.Group(); rocker.position.copy(R).sub(bs);
  const hlink = new THREE.Group(); hlink.position.copy(B0).sub(bs);
  model.add(under, house); house.add(boom); boom.add(stick); stick.add(bucket, rocker, hlink);
  const pivotOf: Record<'under' | 'house' | 'boom' | 'stick' | 'bucket' | 'rocker' | 'hlink', THREE.Vector3> = {
    under: new THREE.Vector3(), house: swingPivot, boom: foot, stick: bs, bucket: pb, rocker: R, hlink: B0,
  };
  const groupOf = { under, house, boom, stick, bucket, rocker, hlink };

  // Geometry baked into machine space (normalised attributes so it can be merged).
  const baked = (m: THREE.Mesh) => {
    let g = m.geometry.clone();
    g.applyMatrix4(m.matrixWorld).applyMatrix4(G);
    if (g.index) g = g.toNonIndexed();
    for (const name of Object.keys(g.attributes)) if (!['position', 'normal', 'color'].includes(name)) g.deleteAttribute(name);
    if (!g.attributes.normal) g.computeVertexNormals();
    const n = g.attributes.position.count;
    const col = g.attributes.color as THREE.BufferAttribute | undefined;
    const rgb = new Float32Array(n * 3);
    for (let i = 0; i < n; i++) {
      rgb[i * 3] = col ? col.getX(i) : 1; rgb[i * 3 + 1] = col ? col.getY(i) : 1; rgb[i * 3 + 2] = col ? col.getZ(i) : 1;
    }
    g.setAttribute('color', new THREE.BufferAttribute(rgb, 3));
    // The fleet's worn ochre finish (see paint.ts): the file's bright yellow and pale greys
    // become the loader and grader's paint and dark metal, with grime and soil baked in.
    repaint(g, {
      paintHue: [30, 70], paintV: 0.95, greyScale: 0.55, groundY: TRACK_BOTTOM_Y, dirtHeight: 1.4,
      tint: (m.material as THREE.MeshStandardMaterial).color,
    });
    return g;
  };
  const paint = paintMaterial();
  const matFor = (_m: THREE.Mesh): THREE.Material => paint;
  const addMerged = (parent: THREE.Object3D, list: { g: THREE.BufferGeometry; mat: THREE.Material }[]) => {
    const byMat = new Map<THREE.Material, THREE.BufferGeometry[]>();
    for (const { g, mat } of list) byMat.set(mat, [...(byMat.get(mat) ?? []), g]);
    for (const [mat, gs] of byMat) {
      const merged = mergeGeometries(gs)!;
      merged.computeBoundingSphere();
      parent.add(new THREE.Mesh(merged, mat));
    }
  };

  // Rigid parts.
  const lists = new Map<Part, { g: THREE.BufferGeometry; mat: THREE.Material }[]>();
  const trackOnly = new Set([...SHOES, ...WHEELS.flatMap((w) => w.ids)]);
  meshes.forEach((m, i) => {
    if (trackOnly.has(i)) return;
    const part = partOf.get(i)!;
    lists.set(part, [...(lists.get(part) ?? []), { g: part === 'under' ? enlargeGeo(baked(m)) : baked(m), mat: matFor(m) }]);
  });
  for (const part of ['under', 'house', 'boom', 'stick', 'bucket', 'rocker', 'hlink'] as const) {
    const pv = pivotOf[part];
    const list = lists.get(part) ?? [];
    for (const { g } of list) g.translate(-pv.x, -pv.y, -pv.z);
    addMerged(groupOf[part], list);
  }

  // Bucket measurements (bucket-local).
  const bucketGeo = new THREE.Box3();
  let tipLocal = new THREE.Vector3(), far = -1;
  for (const { g } of lists.get('bucket') ?? []) {
    g.computeBoundingBox(); bucketGeo.union(g.boundingBox!);
    const p = g.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < p.count; i++) {
      const d = p.getY(i) ** 2 + p.getZ(i) ** 2;
      if (d > far) { far = d; tipLocal = new THREE.Vector3(0, p.getY(i), p.getZ(i)); }
    }
  }
  const mouthLocal = bucketGeo.getCenter(new THREE.Vector3()); mouthLocal.x = 0;
  // The open face is perpendicular to the pivot→tip chord, on the side away from the shell.
  const chord = tipLocal.clone().normalize();
  let openingLocal = new THREE.Vector3(0, chord.z, -chord.y);
  const mid = tipLocal.clone().multiplyScalar(0.5);
  if (openingLocal.dot(mouthLocal.clone().sub(mid)) > 0) openingLocal.negate();
  // Move the cavity centre a little toward the opening so dirt pours from the lip.
  mouthLocal.lerp(mid, 0.4);
  const bucketWidth = bucketGeo.max.x - bucketGeo.min.x;

  // Hydraulic cylinders: each spans two anchors on different parts and stretches between them.
  interface Cyl { obj: THREE.Group; parent: THREE.Object3D; base: THREE.Vector3; endObj: THREE.Object3D; endLocal: THREE.Vector3; len0: number; }
  const cyls: Cyl[] = [];
  const makeCyl = (key: keyof typeof CYL, parent: THREE.Group, parentPivot: THREE.Vector3,
                   baseYZ: readonly number[], endObj: THREE.Group, endPivot: THREE.Vector3, endYZ: readonly number[]) => {
    const x = CYL[key].x;
    const a = P(baseYZ, x), e = P(endYZ, x);
    const d0 = e.clone().sub(a);
    const len0 = d0.length();
    const q0inv = new THREE.Quaternion().setFromUnitVectors(d0.clone().normalize(), new THREE.Vector3(0, 0, 1));
    const list = lists.get(key) ?? [];
    for (const { g } of list) { g.translate(-a.x, -a.y, -a.z); g.applyQuaternion(q0inv); }
    const obj = new THREE.Group();
    addMerged(obj, list);
    parent.add(obj);
    cyls.push({ obj, parent, base: a.clone().sub(parentPivot), endObj, endLocal: e.clone().sub(endPivot), len0 });
  };
  makeCyl('cylBoomL', house, swingPivot, PIN.boomCylBase, boom, foot, PIN.boomCylEnd);
  makeCyl('cylBoomR', house, swingPivot, PIN.boomCylBase, boom, foot, PIN.boomCylEnd);
  makeCyl('cylStick', boom, foot, PIN.stickCylBase, stick, bs, PIN.stickCylEnd);
  makeCyl('cylBucket', stick, bs, PIN.bucketCylBase, rocker, R, PIN.linkJ);

  // Rest angles in the excavator's joint conventions.
  const boomVec = bs.clone().sub(foot), stickVec = pb.clone().sub(bs);
  const rest = {
    boom: pitch(boomVec),
    stick: pitch(stickVec) - pitch(boomVec),
    bucket: pitch(tipLocal) - pitch(stickVec),
  };

  // Bucket four-bar linkage, solved in stick space (all motion is in the Y-Z plane).
  const pS = pb.clone().sub(bs), rS = R.clone().sub(bs), b0Local = B0.clone().sub(pb);
  const j0S = J0.clone().sub(bs), b0S = B0.clone().sub(bs);
  const rRock = j0S.distanceTo(rS), rLink = j0S.distanceTo(b0S);
  const rockAng0 = pitch(j0S.clone().sub(rS)), linkAng0 = pitch(j0S.clone().sub(b0S));
  let jPrev = j0S.clone();
  const tmp = new THREE.Vector3(), tmp2 = new THREE.Vector3(), up = new THREE.Vector3(0, 0, 1), q = new THREE.Quaternion();

  const update = () => {
    const bS = b0Local.clone().applyAxisAngle(new THREE.Vector3(1, 0, 0), bucket.rotation.x).add(pS);
    // Intersect circle(rS, rRock) with circle(bS, rLink) in (z, y).
    const dz = bS.z - rS.z, dy = bS.y - rS.y, d = Math.hypot(dz, dy);
    if (d > 1e-6 && d < rRock + rLink && d > Math.abs(rRock - rLink)) {
      const a = (rRock * rRock - rLink * rLink + d * d) / (2 * d);
      const h = Math.sqrt(Math.max(0, rRock * rRock - a * a));
      const mz = rS.z + (a * dz) / d, my = rS.y + (a * dy) / d;
      const c1 = new THREE.Vector3(0, my + (h * dz) / d, mz - (h * dy) / d);
      const c2 = new THREE.Vector3(0, my - (h * dz) / d, mz + (h * dy) / d);
      const j = c1.distanceToSquared(jPrev) < c2.distanceToSquared(jPrev) ? c1 : c2;
      jPrev = j;
      rocker.rotation.x = -(pitch(j.clone().sub(rS)) - rockAng0);
      hlink.position.copy(bS);
      hlink.rotation.x = -(pitch(j.clone().sub(bS)) - linkAng0);
    }
    model.updateMatrixWorld(true);
    for (const cy of cyls) {
      cy.endObj.localToWorld(tmp.copy(cy.endLocal));
      cy.parent.worldToLocal(tmp);
      tmp2.copy(tmp).sub(cy.base);
      const len = tmp2.length();
      cy.obj.position.copy(cy.base);
      cy.obj.quaternion.copy(q.setFromUnitVectors(up, tmp2.normalize()));
      cy.obj.scale.set(1, 1, len / cy.len0);
    }
  };

  const tracks = buildTracks(meshes, G, s, under, (m) => enlargeGeo(baked(m)), matFor, addMerged);

  model.traverse((o) => {
    if ((o as THREE.Mesh).isMesh) { o.castShadow = true; o.receiveShadow = true; }
  });
  update();
  return { model, house, boom, stick, bucket, rest, tipLocal, mouthLocal, openingLocal, bucketWidth, update, tracks };
}

type Baked = (m: THREE.Mesh) => THREE.BufferGeometry;
type MatFor = (m: THREE.Mesh) => THREE.Material;
type AddMerged = (parent: THREE.Object3D, list: { g: THREE.BufferGeometry; mat: THREE.Material }[]) => void;

/**
 * Animated undercarriage: a chain of shoes running round sprocket (rear), bottom run,
 * idler (front) and over the carrier rollers, plus spinning wheels.
 * Built in machine space from the file's own wheel and shoe positions.
 */
function buildTracks(meshes: THREE.Mesh[], G: THREE.Matrix4, s: number, under: THREE.Group,
                     baked: Baked, matFor: MatFor, addMerged: AddMerged): RigTracks {
  const centreOf = (ids: number[]) => {
    const b = new THREE.Box3();
    for (const i of ids) b.union(new THREE.Box3().setFromObject(meshes[i]));
    return { c: enlargeUC(b.getCenter(new THREE.Vector3()).applyMatrix4(G)), r: (b.max.y - b.min.y) * s / 2 * UC_TALL };
  };

  // Wheels, each in its own group pivoting about its axle.
  const wheels: { obj: THREE.Group; r: number; left: boolean }[] = [];
  const geo: Record<string, { z: number; y: number; r: number; x: number }[]> = { sprocket: [], idler: [], roller: [], carrier: [] };
  for (const w of WHEELS) {
    const { c, r } = centreOf(w.ids.slice(0, 1));
    const obj = new THREE.Group();
    obj.position.copy(c);
    const list = w.ids.map((i) => ({ g: baked(meshes[i]), mat: matFor(meshes[i]) }));
    for (const { g } of list) g.translate(-c.x, -c.y, -c.z);
    addMerged(obj, list);
    under.add(obj);
    wheels.push({ obj, r, left: c.x > 0 });
    geo[w.kind].push({ x: c.x, y: c.y, z: c.z, r });
  }

  // Shoe template, centred on its own middle; on the bottom run as modelled.
  const tm = meshes[SHOE_TEMPLATE];
  const shoeGeo = baked(tm);
  shoeGeo.computeBoundingBox();
  const sc = shoeGeo.boundingBox!.getCenter(new THREE.Vector3());
  shoeGeo.translate(-sc.x, -sc.y, -sc.z);
  const shoeSize = shoeGeo.boundingBox!.getSize(new THREE.Vector3());
  const halfThick = (shoeSize.y) / 2;
  const shoeY = sc.y; // centre height of shoes on the bottom run
  const halfSpan = Math.abs(sc.x);

  // The loop (y, z) for one side, in the direction shoes travel when the machine drives
  // forward: bottom run front→rear, round the sprocket, top run rear→front, round the idler.
  const side = (left: boolean) => (o: { x: number }) => (o.x > 0) === left;
  const L = side(true);
  const spr = geo.sprocket.find(L)!, idl = geo.idler.find(L)!;
  const carriers = geo.carrier.filter(L).sort((a, b) => a.z - b.z);
  const R = (spr.y + idl.y) / 2 - shoeY; // shoe-centre radius round sprocket and idler
  const pts: THREE.Vector2[] = []; // (z, y)
  const arc = (cz: number, cy: number, a0: number, a1: number) => {
    const n = 28;
    for (let k = 0; k <= n; k++) {
      const a = a0 + (a1 - a0) * (k / n);
      pts.push(new THREE.Vector2(cz + Math.sin(a) * R, cy - Math.cos(a) * R));
    }
  };
  // Bottom run: idler bottom → sprocket bottom (front is +Z).
  arc(spr.z, spr.y, -0.0001, -Math.PI); // sprocket (rear) from bottom, round the back, to the top
  pts.reverse(); // now goes top → back → bottom; rebuild in travel order below
  const sprArc = pts.splice(0).reverse();
  const loop: THREE.Vector2[] = [];
  loop.push(new THREE.Vector2(idl.z, idl.y - R));
  for (const p of sprArc) loop.push(p);
  for (const c of carriers) loop.push(new THREE.Vector2(c.z, c.y + c.r + halfThick));
  arc(idl.z, idl.y, Math.PI, 0); // idler: top → front → bottom
  for (const p of pts) loop.push(p);

  // Arc-length table.
  const cum = [0];
  for (let k = 1; k < loop.length; k++) cum.push(cum[k - 1] + loop[k].distanceTo(loop[k - 1]));
  const loopLen = cum[cum.length - 1] + loop[loop.length - 1].distanceTo(loop[0]);
  loop.push(loop[0].clone()); cum.push(loopLen);
  const nShoes = Math.round(loopLen / (0.82 * s));
  const pitch = loopLen / nShoes;
  const sample = (u: number, out: THREE.Vector2, tan: THREE.Vector2) => {
    u = ((u % loopLen) + loopLen) % loopLen;
    let lo = 0, hi = cum.length - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (cum[mid] <= u) lo = mid; else hi = mid; }
    const f = (u - cum[lo]) / Math.max(1e-9, cum[hi] - cum[lo]);
    out.copy(loop[lo]).lerp(loop[hi], f);
    tan.copy(loop[hi]).sub(loop[lo]).normalize();
  };

  const chain = new THREE.InstancedMesh(shoeGeo, matFor(tm), nShoes * 2);
  chain.castShadow = true; chain.receiveShadow = true;
  chain.frustumCulled = false;
  under.add(chain);

  const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), pos = new THREE.Vector3(), one = new THREE.Vector3(1, 1, 1);
  const p2 = new THREE.Vector2(), t2 = new THREE.Vector2(), xAxis = new THREE.Vector3(1, 0, 0);
  const update = (phaseLeft: number, phaseRight: number) => {
    let i = 0;
    for (const left of [true, false]) {
      const ph = left ? phaseLeft : phaseRight;
      const x = left ? halfSpan : -halfSpan;
      for (let k = 0; k < nShoes; k++) {
        sample(k * pitch + ph, p2, t2);
        // Shoe frame: on the bottom run the tangent is -Z (rearward). Rotate about X to match.
        const ang = Math.atan2(t2.y, -t2.x); // 0 on the bottom run
        q.setFromAxisAngle(xAxis, ang);
        pos.set(x, p2.y, p2.x);
        chain.setMatrixAt(i++, m4.compose(pos, q, one));
      }
      for (const w of wheels) if (w.left === left) w.obj.rotation.x = ph / w.r;
    }
    chain.instanceMatrix.needsUpdate = true;
  };
  update(0, 0);

  const contacts: THREE.Vector3[] = [];
  for (const o of [...geo.roller, ...geo.idler, ...geo.sprocket]) contacts.push(new THREE.Vector3(o.x, 0, o.z));
  const outer = (o: { y: number; z: number }) => ({ y: o.y, z: o.z, r: o.y - (shoeY - halfThick) });
  return { contacts, halfSpan, shoeWidth: shoeSize.x, pitch, update, idler: outer(idl), sprocket: outer(spr) };
}
