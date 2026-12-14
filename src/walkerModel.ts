import * as THREE from 'three';
import { paintMaterial, repaint } from './paint';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import type { ExcavatorRig } from './excavatorModel';

/**
 * Rig for the walking excavator, from "Interplanetary Excavator" by Nordban (CC BY-NC 4.0, see
 * public/models/CREDITS.txt), prepared by tools/prep-walker.mjs into named parts in the file's
 * own frame (Y up, the arm pointing -Z, file units). Pins were measured in that frame.
 */

/**
 * How big the walker is built: 1.5 times the size the model was first fitted at. A special
 * machine, it towers over the fleet: its feet span ~11.7 m and its arm reaches ~14 m.
 */
export const WALKER_SCALE = 1.5;
/** File units to metres. */
const S = 0.2 * WALKER_SCALE;
const SWING = { x: 0.03, y: 3.0, z: -0.97 };
/** Pins in the file's (y, z); the arm's centre plane is at x = ARM_X. */
const ARM_X = -2.3;
const PIN = {
  boomFoot: [6.0, -0.8],
  boomStick: [18.59, -22.67],
  bucket: [17.85, -38.7],
  rocker: [18.33, -36.1],
  linkJ: [22.77, -35.34],
  linkB: [20.63, -38.72],
  boomCylBase: [4.13, -4.74],
  boomCylEnd: [13.93, -10.03],
  stickCylBase: [17.9, -5.6],
  stickCylEnd: [21.65, -17.2],
  bucketCylBase: [23.12, -24.12],
} as const;
const CYL_X = { cylBoomA: 0.59, cylBoomB: -5.13, cylStickA: -3.46, cylStickB: -1.05, cylBucketA: -3.47, cylBucketB: -1.11 } as const;
/** The legs are laid out symmetrically about z = LEG_Z0 (file). */
const LEG_Z0 = -0.75;
/**
 * One leg's joints, in the file's frame, for the back right leg (+x, +z): the hip turns about a
 * vertical axis at Y, the thigh pitches at H, the shin at the knee K, the foot at the ankle A.
 * The soles are at SOLE_Y.
 */
const LEG = { Y: [3.4, -0.3, 4.15], H: [6.0, -0.2, 5.55], K: [11.56, -6.44, 8.5], A: [12.7, -11.4, 9.1] } as const;
const SOLE_Y = -15.4;

export type LegName = 'FL' | 'FR' | 'BL' | 'BR';

/** One leg, in machine space (metres, +Z forward, +X left, Y up from the body's origin). */
export interface LegRig {
  name: LegName;
  /** Groups: the hip yaws about its vertical axis; thigh, shin and foot pitch about `axis`. */
  yaw: THREE.Group; thigh: THREE.Group; shin: THREE.Group; foot: THREE.Group;
  /** Rest pose: yaw pivot, hip, knee and ankle pins. */
  Y: THREE.Vector3; H: THREE.Vector3; K: THREE.Vector3; A: THREE.Vector3;
  /** Height of the sole below the ankle (m). */
  soleBelowAnkle: number;
  /** Pitch axis at rest (horizontal, across the leg; rotating about it by + raises the leg's far end). */
  axis: THREE.Vector3;
}

/** Spheres covering one part's mesh, in the local frame of `obj` (the part's group). */
export interface SelfHull { obj: THREE.Object3D; centre: THREE.Vector3; radius: number; spheres: { c: THREE.Vector3; r: number }[]; }
/** Points sampled over one moving part's surface, in the local frame of `obj`. */
export interface ArmProbe { obj: THREE.Object3D; pts: THREE.Vector3[]; centre: THREE.Vector3; radius: number; }

export interface WalkerRig extends ExcavatorRig {
  legs: LegRig[];
  /** The legs as clusters of spheres, and points on the stick and bucket: the arm is kept out of the legs. */
  legHulls: SelfHull[];
  armProbes: ArmProbe[];
}

/** Vertices of a mesh (in its parent's frame; the meshes here sit at their group's origin) grouped into cells. */
function cells(mesh: THREE.Mesh, size: number) {
  const pa = mesh.geometry.attributes.position as THREE.BufferAttribute;
  const map = new Map<string, THREE.Vector3[]>();
  for (let i = 0; i < pa.count; i++) {
    const v = new THREE.Vector3(pa.getX(i), pa.getY(i), pa.getZ(i));
    const k = `${Math.floor(v.x / size)},${Math.floor(v.y / size)},${Math.floor(v.z / size)}`;
    (map.get(k) ?? map.set(k, []).get(k)!).push(v);
  }
  return [...map.values()];
}
function hullOf(obj: THREE.Object3D, mesh: THREE.Mesh): SelfHull {
  const spheres = cells(mesh, 0.3 * WALKER_SCALE).map((vs) => {
    const c = vs.reduce((a, v) => a.add(v), new THREE.Vector3()).divideScalar(vs.length);
    return { c, r: Math.max(0.08, ...vs.map((v) => v.distanceTo(c))) };
  });
  const box = new THREE.Box3();
  for (const s of spheres) box.expandByPoint(s.c);
  const centre = box.getCenter(new THREE.Vector3());
  const radius = Math.max(...spheres.map((s) => s.c.distanceTo(centre) + s.r));
  return { obj, centre, radius, spheres };
}
function probeOf(obj: THREE.Object3D, mesh: THREE.Mesh, size: number): ArmProbe {
  // Each cell's vertex farthest from the cell's centre of mass: points on the outer skin, not inside it.
  const pts = cells(mesh, size).map((vs) => {
    const c = vs.reduce((a, v) => a.add(v), new THREE.Vector3()).divideScalar(vs.length);
    return vs.reduce((b, v) => (v.distanceToSquared(c) > b.distanceToSquared(c) ? v : b), vs[0]).clone();
  });
  const centre = new THREE.Box3().setFromPoints(pts).getCenter(new THREE.Vector3());
  return { obj, pts, centre, radius: Math.max(...pts.map((p) => p.distanceTo(centre))) };
}

const pitch = (v: THREE.Vector3) => Math.atan2(v.y, v.z);

export async function loadWalkerRig(url: string): Promise<WalkerRig> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const meshes = new Map<string, THREE.Mesh>();
  gltf.scene.traverse((o) => { if ((o as THREE.Mesh).isMesh) meshes.set(o.name || o.parent!.name, o as THREE.Mesh); });
  const part = (name: string) => {
    const m = meshes.get(name);
    if (!m) throw new Error(`walker model: no part ${name}`);
    return m;
  };
  if (meshes.size !== 29) throw new Error(`unexpected walker model (${meshes.size} parts)`);

  // File space -> machine space: centre on the slewing axis, scale, turn the arm to face +Z.
  const G = new THREE.Matrix4().makeRotationY(Math.PI)
    .multiply(new THREE.Matrix4().makeScale(S, S, S))
    .multiply(new THREE.Matrix4().makeTranslation(-SWING.x, 0, -SWING.z));
  const P3 = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z).applyMatrix4(G);
  const P = (yz: readonly number[], x = ARM_X) => P3(x, yz[0], yz[1]);
  const soleY = SOLE_Y * S;

  // The simplified model's flat panels are made of many long, slightly bent triangles. Shaded one facet at a time
  // they caught the light one by one and blinked as the machine moved, so the walker is shaded with normals smoothed
  // across each panel and kept sharp at its edges (creases over 32°).
  const paint = paintMaterial();
  paint.flatShading = false;
  const CREASE = THREE.MathUtils.degToRad(32);
  // At each joint the model has matching rings (eye inside fork, pin bosses) on both parts, faceted differently, so
  // their surfaces cross in stripes that crawl as the joint turns. Pull each part's own joint end in a little
  // (about 2 cm at most, fading out away from the pin) so the two sets of rings sit apart.
  const JOINT_R = 0.55 * WALKER_SCALE, JOINT_SHRINK = 0.035 * WALKER_SCALE;
  const baked = (name: string, pivot: THREE.Vector3, joint = false) => {
    const m = part(name);
    const g = m.geometry.clone();
    g.applyMatrix4(m.matrixWorld).applyMatrix4(G);
    const n = g.attributes.position.count;
    if (!g.attributes.color) g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(n * 3).fill(1), 3));
    for (const a of Object.keys(g.attributes)) if (!['position', 'color'].includes(a)) g.deleteAttribute(a);
    const flat = g.index ? g.toNonIndexed() : g;
    flat.computeVertexNormals();
    repaint(flat, { paintHue: [25, 65], paintV: 0.6, greyScale: 0.75, groundY: soleY, dirtHeight: 1.6 });
    flat.translate(-pivot.x, -pivot.y, -pivot.z);
    if (joint) {
      const pa = flat.attributes.position as THREE.BufferAttribute;
      for (let i = 0; i < pa.count; i++) {
        const d = Math.hypot(pa.getX(i), pa.getY(i), pa.getZ(i));
        if (d >= JOINT_R) continue;
        const t = Math.min(1, (JOINT_R - d) / (JOINT_R * 0.4));
        const k = 1 - JOINT_SHRINK * t * t * (3 - 2 * t);
        pa.setXYZ(i, pa.getX(i) * k, pa.getY(i) * k, pa.getZ(i) * k);
      }
    }
    const shaded = toCreasedNormals(flat, CREASE);
    shaded.computeBoundingSphere();
    const mesh = new THREE.Mesh(shaded, paint);
    mesh.castShadow = true; mesh.receiveShadow = true;
    return mesh;
  };

  const model = new THREE.Group();
  const swingPivot = P3(SWING.x, SWING.y, SWING.z);
  const foot = P(PIN.boomFoot), bs = P(PIN.boomStick), pb = P(PIN.bucket);
  const R = P(PIN.rocker), J0 = P(PIN.linkJ), B0 = P(PIN.linkB);
  const house = new THREE.Group(); house.position.copy(swingPivot);
  const boom = new THREE.Group(); boom.position.copy(foot).sub(swingPivot);
  const stick = new THREE.Group(); stick.position.copy(bs).sub(foot);
  const bucket = new THREE.Group(); bucket.position.copy(pb).sub(bs);
  const rocker = new THREE.Group(); rocker.position.copy(R).sub(bs);
  const hlink = new THREE.Group(); hlink.position.copy(B0).sub(bs);
  model.add(house); house.add(boom); boom.add(stick); stick.add(bucket, rocker, hlink);
  const origin = new THREE.Vector3();
  model.add(baked('base', origin));
  house.add(baked('house', swingPivot, true));
  boom.add(baked('boom', foot, true));
  stick.add(baked('stick', bs, true));
  const bucketMesh = baked('bucket', pb, true);
  bucket.add(bucketMesh);
  rocker.add(baked('rocker', R, true));
  hlink.add(baked('hlink', B0, true));

  // Bucket measurements (bucket-local): the teeth are the point farthest from the hinge.
  const bg = bucketMesh.geometry;
  bg.computeBoundingBox();
  const bucketBox = bg.boundingBox!;
  let tipLocal = new THREE.Vector3(), far = -1;
  const bp = bg.attributes.position as THREE.BufferAttribute;
  for (let i = 0; i < bp.count; i++) {
    const d = bp.getY(i) ** 2 + bp.getZ(i) ** 2;
    if (d > far) { far = d; tipLocal = new THREE.Vector3(0, bp.getY(i), bp.getZ(i)); }
  }
  const armX = foot.x;
  const mouthLocal = bucketBox.getCenter(new THREE.Vector3()); mouthLocal.x = 0;
  const chord = tipLocal.clone().normalize();
  let openingLocal = new THREE.Vector3(0, chord.z, -chord.y);
  const mid = tipLocal.clone().multiplyScalar(0.5);
  if (openingLocal.dot(mouthLocal.clone().sub(mid)) > 0) openingLocal.negate();
  mouthLocal.lerp(mid, 0.4);
  // The shell itself (not the side ears) is about 7.8 file units wide.
  const bucketWidth = 7.8 * S;
  void armX;

  // Hydraulic cylinders: each spans two anchors on different parts and stretches between them.
  interface Cyl { obj: THREE.Group; parent: THREE.Object3D; base: THREE.Vector3; endObj: THREE.Object3D; endLocal: THREE.Vector3; len0: number; }
  const cyls: Cyl[] = [];
  const makeCyl = (key: keyof typeof CYL_X, parent: THREE.Group, parentPivot: THREE.Vector3,
                   baseYZ: readonly number[], endObj: THREE.Group, endPivot: THREE.Vector3, endYZ: readonly number[]) => {
    const x = CYL_X[key];
    const a = P(baseYZ, x), e = P(endYZ, x);
    const d0 = e.clone().sub(a);
    const len0 = d0.length();
    const mesh = baked(key, a);
    mesh.geometry.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(d0.clone().normalize(), new THREE.Vector3(0, 0, 1)));
    const obj = new THREE.Group();
    obj.add(mesh);
    parent.add(obj);
    cyls.push({ obj, parent, base: a.clone().sub(parentPivot), endObj, endLocal: e.clone().sub(endPivot), len0 });
  };
  makeCyl('cylBoomA', house, swingPivot, PIN.boomCylBase, boom, foot, PIN.boomCylEnd);
  makeCyl('cylBoomB', house, swingPivot, PIN.boomCylBase, boom, foot, PIN.boomCylEnd);
  makeCyl('cylStickA', boom, foot, PIN.stickCylBase, stick, bs, PIN.stickCylEnd);
  makeCyl('cylStickB', boom, foot, PIN.stickCylBase, stick, bs, PIN.stickCylEnd);
  makeCyl('cylBucketA', stick, bs, PIN.bucketCylBase, rocker, R, PIN.linkJ);
  makeCyl('cylBucketB', stick, bs, PIN.bucketCylBase, rocker, R, PIN.linkJ);

  const boomVec = bs.clone().sub(foot), stickVec = pb.clone().sub(bs);
  const rest = { boom: pitch(boomVec), stick: pitch(stickVec) - pitch(boomVec), bucket: pitch(tipLocal) - pitch(stickVec) };

  // Bucket four-bar linkage, solved in stick space (all motion is in the Y-Z plane).
  const pS = pb.clone().sub(bs), rS = R.clone().sub(bs), b0Local = B0.clone().sub(pb);
  const j0S = J0.clone().sub(bs), b0S = B0.clone().sub(bs);
  const rRock = j0S.distanceTo(rS), rLink = j0S.distanceTo(b0S);
  const rockAng0 = pitch(j0S.clone().sub(rS)), linkAng0 = pitch(j0S.clone().sub(b0S));
  let jPrev = j0S.clone();
  const tmp = new THREE.Vector3(), tmp2 = new THREE.Vector3(), up = new THREE.Vector3(0, 0, 1), q = new THREE.Quaternion();
  const update = () => {
    const bS = b0Local.clone().applyAxisAngle(new THREE.Vector3(1, 0, 0), bucket.rotation.x).add(pS);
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

  // Legs: hip (yaws), thigh, shin and foot, each about its own pin.
  const legs: LegRig[] = [];
  const legHulls: SelfHull[] = [];
  for (const name of ['FL', 'FR', 'BL', 'BR'] as const) {
    // The template is the back right leg (+x, +z in the file); mirror it.
    const fx = name[1] === 'R' ? 1 : -1;
    const fz = (z: number) => (name[0] === 'B' ? z : 2 * LEG_Z0 - z);
    const at = (p: readonly number[]) => P3(fx * p[0], p[1], fz(p[2]));
    const Y = at(LEG.Y), H = at(LEG.H), K = at(LEG.K), A = at(LEG.A);
    const yaw = new THREE.Group(); yaw.position.copy(Y);
    const thigh = new THREE.Group(); thigh.position.copy(H).sub(Y);
    const shin = new THREE.Group(); shin.position.copy(K).sub(H);
    const footG = new THREE.Group(); footG.position.copy(A).sub(K);
    model.add(yaw); yaw.add(thigh); thigh.add(shin); shin.add(footG);
    for (const [g, seg, pin] of [[yaw, 'hip', Y], [thigh, 'thigh', H], [shin, 'shin', K], [footG, 'foot', A]] as const) {
      const mesh = baked(seg + name, pin, true);
      g.add(mesh);
      legHulls.push(hullOf(g, mesh));
    }
    const out = new THREE.Vector3(A.x - Y.x, 0, A.z - Y.z).normalize();
    const axis = out.clone().cross(new THREE.Vector3(0, 1, 0)).normalize();
    legs.push({ name, yaw, thigh, shin, foot: footG, Y, H, K, A, soleBelowAnkle: A.y - soleY, axis });
  }

  const stickMesh = stick.children.find((o) => (o as THREE.Mesh).isMesh) as THREE.Mesh;
  const armProbes = [probeOf(bucket, bucketMesh, 0.22 * WALKER_SCALE), probeOf(stick, stickMesh, 0.3 * WALKER_SCALE)];

  update();
  return { model, house, boom, stick, bucket, rest, tipLocal, mouthLocal, openingLocal, bucketWidth, update, legs, legHulls, armProbes };
}
