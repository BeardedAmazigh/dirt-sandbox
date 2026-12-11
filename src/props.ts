import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { Terrain, HALF, CELL, N } from './terrain';
import { roadPath, riverAt, PADS, FIELDS, ROAD_HALF, surfaceAt } from './mapgen';
import { LAYER_OUTLINE } from './render';
import { rng, hash2 } from './noise';
import { GROUPS_EXTRA } from './groups';

/**
 * What people have built: the contractor's yard by the start meadow, the farm across the river,
 * the road's bridge, fences and the power line, and the loose things a machine can shove about
 * (cones, concrete barriers, round bales). Everything is low-poly, vertex coloured and merged
 * into a few meshes; solid things get static colliders, loose things are rigid bodies.
 */

type Paint = THREE.ColorRepresentation;
const C = (c: Paint) => new THREE.Color(c);

/** Collects coloured geometry in a movable local frame, and the colliders that go with it. */
class Kit {
  parts: THREE.BufferGeometry[] = [];
  m = new THREE.Matrix4();
  /** When set, `solid` records the boxes here (in the kit's frame) instead of making static colliders. */
  collect: { hx: number; hy: number; hz: number; m: THREE.Matrix4 }[] | null = null;
  private stack: THREE.Matrix4[] = [];
  constructor(private world: RAPIER.World, readonly fixed: RAPIER.RigidBody) {}

  push(x: number, y: number, z: number, yaw = 0) {
    this.stack.push(this.m.clone());
    this.m.multiply(new THREE.Matrix4().makeRotationY(yaw).setPosition(x, y, z));
  }
  pop() { this.m = this.stack.pop()!; }

  add(g: THREE.BufferGeometry, col: Paint | ((x: number, y: number, z: number) => THREE.Color), local?: THREE.Matrix4) {
    let geo = g.index ? g.toNonIndexed() : g;
    for (const k of Object.keys(geo.attributes)) if (k !== 'position' && k !== 'normal') geo.deleteAttribute(k);
    if (!geo.getAttribute('normal')) geo.computeVertexNormals();
    if (local) geo.applyMatrix4(local);
    const p = geo.getAttribute('position') as THREE.BufferAttribute;
    const cols = new Float32Array(p.count * 3);
    const fixedCol = typeof col === 'function' ? null : C(col);
    for (let i = 0; i < p.count; i++) {
      const c = fixedCol ?? (col as (x: number, y: number, z: number) => THREE.Color)(p.getX(i), p.getY(i), p.getZ(i));
      cols[i * 3] = c.r; cols[i * 3 + 1] = c.g; cols[i * 3 + 2] = c.b;
    }
    geo.setAttribute('color', new THREE.BufferAttribute(cols, 3));
    geo.applyMatrix4(this.m);
    this.parts.push(geo);
    geo = null as unknown as THREE.BufferGeometry;
  }

  /** Box of size w×h×d centred at (x, y, z) in the local frame, turned by (rx, ry, rz). */
  box(w: number, h: number, d: number, col: Paint, x: number, y: number, z: number, rx = 0, ry = 0, rz = 0) {
    this.add(new THREE.BoxGeometry(w, h, d), col, local(x, y, z, rx, ry, rz));
  }
  cyl(rTop: number, rBot: number, h: number, seg: number, col: Paint, x: number, y: number, z: number, rx = 0, ry = 0, rz = 0, open = false) {
    this.add(new THREE.CylinderGeometry(rTop, rBot, h, seg, 1, open), col, local(x, y, z, rx, ry, rz));
  }
  /** A static collider box (half extents) at a local position and yaw. */
  solid(hx: number, hy: number, hz: number, x: number, y: number, z: number, yaw = 0, groups = GROUPS_EXTRA.prop) {
    const w = this.m.clone().multiply(new THREE.Matrix4().makeRotationY(yaw).setPosition(x, y, z));
    if (this.collect) { this.collect.push({ hx, hy, hz, m: w }); return; }
    const p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3();
    w.decompose(p, q, s);
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(hx, hy, hz).setTranslation(p.x, p.y, p.z).setRotation(q)
        .setCollisionGroups(groups).setFriction(0.7),
      this.fixed,
    );
  }
  /** World position of a local point. */
  world3(x: number, y: number, z: number) { return new THREE.Vector3(x, y, z).applyMatrix4(this.m); }
}

function local(x: number, y: number, z: number, rx = 0, ry = 0, rz = 0) {
  return new THREE.Matrix4().compose(new THREE.Vector3(x, y, z), new THREE.Quaternion().setFromEuler(new THREE.Euler(rx, ry, rz, 'YXZ')), new THREE.Vector3(1, 1, 1));
}

// ---------------------------------------------------------------- textures

function canvasTexture(w: number, h: number, draw: (g: CanvasRenderingContext2D) => void) {
  const cv = document.createElement('canvas');
  cv.width = w; cv.height = h;
  draw(cv.getContext('2d')!);
  const t = new THREE.CanvasTexture(cv);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

/** Welded mesh of a temporary fence panel: wires on a transparent ground. */
function fenceMeshTexture() {
  const t = canvasTexture(128, 128, (g) => {
    g.clearRect(0, 0, 128, 128);
    g.strokeStyle = '#c9ccd0';
    g.lineWidth = 3;
    for (let i = 0; i <= 128; i += 16) {
      g.beginPath(); g.moveTo(i, 0); g.lineTo(i, 128); g.stroke();
    }
    for (let i = 0; i <= 128; i += 32) {
      g.beginPath(); g.moveTo(0, i); g.lineTo(128, i); g.stroke();
    }
  });
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  return t;
}

function signTexture() {
  return canvasTexture(512, 256, (g) => {
    g.fillStyle = '#f4f2ea'; g.fillRect(0, 0, 512, 256);
    g.fillStyle = '#1f4e8c'; g.fillRect(0, 0, 512, 70);
    g.fillStyle = '#ffffff'; g.font = 'bold 44px sans-serif'; g.textAlign = 'center';
    g.fillText('SITE 7 · EARTHWORKS', 256, 50);
    g.fillStyle = '#c0392b'; g.font = 'bold 34px sans-serif';
    g.fillText('AUTHORISED VEHICLES ONLY', 256, 125);
    g.fillStyle = '#222'; g.font = '28px sans-serif';
    g.fillText('Hard hats & hi-vis beyond this point', 256, 175);
    g.fillText('Report to the site office', 256, 215);
    g.strokeStyle = '#333'; g.lineWidth = 8; g.strokeRect(4, 4, 504, 248);
  });
}

// ---------------------------------------------------------------- yard pieces

const STEEL = '#3b4652';
function officeCabin(k: Kit, col: Paint, doorSide = 1) {
  // 6.06 × 2.6 × 2.44 m, long axis along x, standing on y = 0.
  k.box(6.0, 2.5, 2.38, col, 0, 1.3, 0);
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) k.box(0.16, 2.6, 0.16, STEEL, sx * 2.95, 1.3, sz * 1.14);
  for (const y of [0.09, 2.51]) for (const sz of [-1, 1]) k.box(6.06, 0.18, 0.14, STEEL, 0, y, sz * 1.15);
  for (const y of [0.09, 2.51]) for (const sx of [-1, 1]) k.box(0.14, 0.18, 2.44, STEEL, sx * 2.96, y, 0);
  const glass = '#2c3e50', frame = '#f2f2f0';
  for (const wx of [-1.9, 1.7]) {
    k.box(1.2, 1.0, 0.06, frame, wx, 1.55, doorSide * 1.2);
    k.box(1.06, 0.86, 0.08, glass, wx, 1.55, doorSide * 1.2);
  }
  k.box(0.95, 2.05, 0.08, '#56606b', 0.1, 1.12, doorSide * 1.2);
  k.box(0.06, 0.06, 0.06, '#d8d8d8', 0.45, 1.1, doorSide * 1.25);
  for (const wx of [-1.5, 1.5]) k.box(1.06, 0.6, 0.08, glass, wx, 1.75, -doorSide * 1.2);
  k.box(0.8, 0.55, 0.35, '#d9d9d6', -2.0, 2.0, -doorSide * 1.38); // air conditioner
  k.box(0.7, 0.04, 0.04, '#9aa', -2.0, 1.82, -doorSide * 1.55);
}

function shippingContainer(k: Kit, col: Paint) {
  const c = C(col), dark = c.clone().multiplyScalar(0.72);
  k.box(6.0, 2.45, 2.36, col, 0, 1.3, 0);
  for (let i = 0; i < 22; i++) {
    const x = -2.8 + i * (5.6 / 21);
    for (const sz of [-1, 1]) k.box(0.1, 2.25, 0.05, dark, x, 1.3, sz * 1.2);
  }
  for (let i = 0; i < 9; i++) k.box(5.9, 0.04, 0.12, dark, 0, 2.55, -1.0 + i * 0.25);
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) k.box(0.18, 2.6, 0.18, dark, sx * 2.95, 1.3, sz * 1.13);
  for (const y of [0.1, 2.5]) for (const sz of [-1, 1]) k.box(6.06, 0.2, 0.15, dark, 0, y, sz * 1.15);
  for (const z of [-0.75, -0.3, 0.3, 0.75]) k.box(0.05, 2.3, 0.05, '#777', 3.03, 1.3, z); // door bars
}

function portaloo(k: Kit, col: Paint) {
  k.box(1.12, 2.15, 1.12, col, 0, 1.12, 0);
  k.box(1.22, 0.14, 1.22, '#eeeeec', 0, 2.25, 0);
  k.box(0.85, 1.85, 0.05, C(col).multiplyScalar(0.85), 0, 1.05, 0.58);
  k.box(0.12, 0.05, 0.05, '#ddd', 0.3, 1.05, 0.62);
  k.cyl(0.05, 0.05, 0.5, 6, '#444', -0.35, 2.45, -0.35);
  k.box(1.2, 0.08, 1.2, '#5a5a5a', 0, 0.04, 0);
}

function fuelTank(k: Kit) {
  k.box(3.6, 0.55, 1.8, '#5b6b55', 0, 0.28, 0); // bund
  k.cyl(0.78, 0.78, 3.2, 16, '#3f6b45', 0, 1.35, 0, 0, 0, Math.PI / 2);
  for (const sx of [-1, 1]) k.cyl(0.8, 0.8, 0.08, 16, '#2f5235', sx * 1.6, 1.35, 0, 0, 0, Math.PI / 2);
  for (const sx of [-1, 1]) k.box(0.2, 0.6, 1.4, '#59615a', sx * 1.0, 0.75, 0);
  k.box(0.7, 1.0, 0.5, '#d9d6cc', 1.3, 1.05, 1.15); // pump cabinet
  k.cyl(0.03, 0.03, 1.4, 6, '#222', 1.3, 0.8, 1.45, Math.PI / 2.4, 0, 0);
  k.cyl(0.18, 0.18, 0.2, 10, '#2f5235', -0.6, 2.18, 0);
}

function lightTower(k: Kit) {
  k.box(2.6, 0.9, 1.3, '#e0b52a', 0, 1.0, 0);
  k.box(2.6, 0.12, 1.36, '#333', 0, 0.55, 0);
  for (const sz of [-1, 1]) k.cyl(0.34, 0.34, 0.2, 12, '#222', 0, 0.34, sz * 0.75, Math.PI / 2, 0, 0);
  k.box(1.4, 0.08, 0.08, '#555', 1.9, 0.5, 0); // drawbar
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
    k.box(0.08, 0.08, 1.0, '#e0b52a', sx * 1.1, 0.6, sz * 1.1);
    k.box(0.12, 0.6, 0.12, '#666', sx * 1.1, 0.3, sz * 1.6);
  }
  k.cyl(0.08, 0.12, 7.5, 8, '#9aa0a6', -0.6, 5.2, 0);
  k.box(0.2, 0.2, 2.0, '#555', -0.6, 8.9, 0);
  for (const z of [-0.7, -0.25, 0.25, 0.7]) k.box(0.3, 0.38, 0.38, '#f5f5f0', -0.5, 8.9, z, 0, 0, -0.35);
}

function pipe(k: Kit, x: number, y: number, z: number, len: number, r: number) {
  const inner = r * 0.82, conc = '#b6b1a6';
  k.cyl(r, r, len, 18, conc, x, y, z, 0, 0, Math.PI / 2, true);
  const g = new THREE.CylinderGeometry(inner, inner, len, 18, 1, true);
  g.scale(-1, 1, 1); // inside faces point inwards
  k.add(g, '#8f8a80', local(x, y, z, 0, 0, Math.PI / 2));
  for (const sx of [-1, 1]) k.add(new THREE.RingGeometry(inner, r, 18), conc, local(x + sx * len / 2, y, z, 0, sx * Math.PI / 2, 0));
}

function pallet(k: Kit, x: number, z: number, load: Paint, h: number, yaw = 0) {
  k.push(x, 0, z, yaw);
  k.box(1.2, 0.14, 1.0, '#a07a4a', 0, 0.07, 0);
  k.box(1.1, h, 0.95, load, 0, 0.14 + h / 2, 0);
  for (let i = 1; i < Math.round(h / 0.2); i++) k.box(1.12, 0.012, 0.97, C(load).multiplyScalar(0.8), 0, 0.14 + i * 0.2, 0);
  k.solid(0.6, (h + 0.14) / 2, 0.5, 0, (h + 0.14) / 2, 0);
  k.pop();
}



// ---------------------------------------------------------------- farm pieces

function gableWall(w: number, h0: number, h1: number, t: number) {
  const s = new THREE.Shape();
  s.moveTo(-w / 2, 0); s.lineTo(w / 2, 0); s.lineTo(w / 2, h0); s.lineTo(0, h1); s.lineTo(-w / 2, h0); s.closePath();
  const g = new THREE.ExtrudeGeometry(s, { depth: t, bevelEnabled: false });
  g.translate(0, 0, -t / 2);
  return g;
}

function gambrelWall(pts: [number, number][], t: number) {
  const s = new THREE.Shape();
  s.moveTo(pts[0][0], 0);
  for (const [x, y] of pts) s.lineTo(x, y);
  s.lineTo(pts[pts.length - 1][0], 0);
  s.closePath();
  const g = new THREE.ExtrudeGeometry(s, { depth: t, bevelEnabled: false });
  g.translate(0, 0, -t / 2);
  return g;
}

/** Roof panels along a profile (x, y) extruded along z for `len`. */
function roofPanels(k: Kit, pts: [number, number][], len: number, col: Paint, t = 0.16) {
  for (let i = 0; i < pts.length - 1; i++) {
    const [x0, y0] = pts[i], [x1, y1] = pts[i + 1];
    const L = Math.hypot(x1 - x0, y1 - y0), a = Math.atan2(y1 - y0, x1 - x0);
    const nx = -Math.sin(a), ny = Math.cos(a);
    k.box(L + 0.12, t, len, col, (x0 + x1) / 2 + nx * t / 2, (y0 + y1) / 2 + ny * t / 2, 0, 0, 0, a);
  }
}

function barn(k: Kit) {
  // Long axis along z (16 m), 11 m wide, big doors at the −z end.
  const W = 11, L = 16, H = 4.4, red = '#9e3426', trim = '#f1ede4';
  const plank = (x: number, _y: number, z: number) => C(red).multiplyScalar(0.9 + hash2(Math.round((x + z) * 2.2), 7) * 0.18);
  k.add(new THREE.BoxGeometry(W, H, L, 22, 1, 32), plank, local(0, H / 2, 0));
  const prof: [number, number][] = [[-W / 2 - 0.35, H - 0.1], [-W / 2 + 1.6, H + 2.5], [0, H + 4.2], [W / 2 - 1.6, H + 2.5], [W / 2 + 0.35, H - 0.1]];
  for (const sz of [-1, 1]) k.add(gambrelWall(prof.slice(0).map(([x, y]) => [x * 0.94, y]) as [number, number][], 0.2), red, local(0, 0, sz * (L / 2 - 0.1)));
  roofPanels(k, prof, L + 0.8, '#4b4f54');
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) k.box(0.22, H, 0.22, trim, sx * (W / 2 + 0.02), H / 2, sz * (L / 2 + 0.02));
  // Main doors with white X-bracing.
  for (const sx of [-1, 1]) {
    const cx = sx * 1.25;
    k.box(2.4, 3.6, 0.1, '#8c2d21', cx, 1.8, -L / 2 - 0.06);
    k.box(2.4, 0.16, 0.14, trim, cx, 0.1, -L / 2 - 0.1); k.box(2.4, 0.16, 0.14, trim, cx, 3.52, -L / 2 - 0.1);
    k.box(0.16, 3.6, 0.14, trim, cx - 1.12, 1.8, -L / 2 - 0.1); k.box(0.16, 3.6, 0.14, trim, cx + 1.12, 1.8, -L / 2 - 0.1);
    const diag = Math.hypot(2.2, 3.4), ang = Math.atan2(3.4, 2.2);
    k.box(diag, 0.14, 0.12, trim, cx, 1.8, -L / 2 - 0.12, 0, 0, ang);
    k.box(diag, 0.14, 0.12, trim, cx, 1.8, -L / 2 - 0.12, 0, 0, -ang);
  }
  k.box(2.0, 1.6, 0.1, '#8c2d21', 0, H + 1.5, -L / 2 - 0.02); // hay loft door
  k.box(2.2, 0.14, 0.14, trim, 0, H + 2.35, -L / 2 - 0.05); k.box(2.2, 0.14, 0.14, trim, 0, H + 0.65, -L / 2 - 0.05);
  k.box(0.2, 0.2, 1.2, '#555', 0, H + 2.7, -L / 2 - 0.6); // hay hook beam
  for (const sx of [-1, 1]) for (const z of [-4, 0, 4]) {
    k.box(0.06, 0.9, 1.0, trim, sx * (W / 2 + 0.03), 2.6, z);
    k.box(0.07, 0.75, 0.85, '#2d3640', sx * (W / 2 + 0.04), 2.6, z);
  }
  k.solid(W / 2, H / 2 + 1.5, L / 2, 0, H / 2 + 1.5, 0);
}

function silo(k: Kit) {
  const R = 2.3, H = 11.5;
  k.add(new THREE.CylinderGeometry(R, R, H, 20, 8, true), (_x, y) => C('#b9bdbf').multiplyScalar(0.92 + ((Math.round(y * 1.2) % 2) * 0.08)), local(0, H / 2, 0));
  const dome = new THREE.SphereGeometry(R * 1.02, 20, 6, 0, Math.PI * 2, 0, Math.PI / 2);
  dome.scale(1, 0.55, 1);
  k.add(dome, '#d4d7d9', local(0, H, 0));
  for (let y = 1.4; y < H; y += 2.2) k.cyl(R + 0.05, R + 0.05, 0.12, 20, '#8e9396', 0, y, 0, 0, 0, 0, true);
  k.box(0.5, H, 0.06, '#666', 0, H / 2, R + 0.12);
  for (let y = 0.4; y < H; y += 0.5) k.box(0.5, 0.04, 0.12, '#888', 0, y, R + 0.18);
  k.cyl(R + 0.3, R + 0.3, 0.3, 20, '#9b968c', 0, 0.15, 0);
  k.solid(R * 0.72, H / 2, R * 0.72, 0, H / 2, 0);
  k.solid(R * 0.72, H / 2, R * 0.72, 0, H / 2, 0, Math.PI / 4);
}

function farmhouse(k: Kit) {
  // 10 × 7.5 m, two storeys, ridge along x, front door at −z.
  const W = 10, D = 7.5, H = 5.6, wall = '#e6dbc2', trim = '#fbfaf5', roof = '#3e434a';
  k.box(W, H, D, wall, 0, H / 2, 0);
  k.box(W + 0.1, 0.4, D + 0.1, '#9a8f80', 0, 0.2, 0); // plinth
  const rise = 3.0;
  for (const sx of [-1, 1]) k.add(gableWall(D, H, H + rise, 0.2), wall, local(sx * (W / 2 - 0.1), 0, 0, 0, Math.PI / 2, 0));
  k.push(0, 0, 0, Math.PI / 2);
  roofPanels(k, [[-D / 2 - 0.5, H - 0.35], [0, H + rise], [D / 2 + 0.5, H - 0.35]], W + 0.9, roof, 0.18);
  k.pop();
  k.box(0.9, 2.4, 0.9, '#8a4a3a', W / 2 - 2.0, H + rise - 0.2, 1.0); // chimney
  k.box(1.05, 0.16, 1.05, '#6b3a2e', W / 2 - 2.0, H + rise + 1.0, 1.0);
  const glass = '#33424f';
  for (const side of [-1, 1]) for (const fl of [1.6, 4.2]) for (const wx of [-3.4, -1.3, 1.6, 3.6]) {
    if (side === -1 && fl < 2 && Math.abs(wx + 1.3) < 0.1) continue; // door goes here
    k.box(1.1, 1.35, 0.08, trim, wx, fl, side * (D / 2 + 0.02));
    k.box(0.92, 1.17, 0.1, glass, wx, fl, side * (D / 2 + 0.03));
    k.box(0.04, 1.17, 0.12, trim, wx, fl, side * (D / 2 + 0.04));
    k.box(0.35, 1.4, 0.06, '#3f5e4a', wx - 0.75, fl, side * (D / 2 + 0.05)); // shutters
    k.box(0.35, 1.4, 0.06, '#3f5e4a', wx + 0.75, fl, side * (D / 2 + 0.05));
  }
  k.box(1.2, 2.3, 0.1, '#6a3d2a', -1.3, 1.35, -D / 2 - 0.03);
  // Porch.
  k.box(4.4, 0.25, 2.0, '#9b8a74', -1.3, 0.3, -D / 2 - 1.0);
  for (const px of [-3.3, 0.7]) k.box(0.16, 2.5, 0.16, trim, px, 1.6, -D / 2 - 1.85);
  k.box(4.8, 0.14, 2.4, roof, -1.3, 2.95, -D / 2 - 1.05, -0.18, 0, 0);
  k.solid(W / 2, H / 2, D / 2, 0, H / 2, 0);
}


// ---------------------------------------------------------------- loose props

interface Loose { body: RAPIER.RigidBody; mesh: THREE.InstancedMesh; slot: number; }

function painted(g: THREE.BufferGeometry, f: (x: number, y: number, z: number) => THREE.Color) {
  const geo = g.index ? g.toNonIndexed() : g;
  for (const k of Object.keys(geo.attributes)) if (k !== 'position' && k !== 'normal') geo.deleteAttribute(k);
  const p = geo.getAttribute('position') as THREE.BufferAttribute;
  const cols = new Float32Array(p.count * 3);
  for (let i = 0; i < p.count; i++) { const c = f(p.getX(i), p.getY(i), p.getZ(i)); cols.set([c.r, c.g, c.b], i * 3); }
  geo.setAttribute('color', new THREE.BufferAttribute(cols, 3));
  return geo;
}

function coneGeometry() {
  const orange = C('#ef5a1c'), white = C('#f4f4f0'), black = C('#222');
  const body = new THREE.CylinderGeometry(0.035, 0.16, 0.66, 12, 6);
  body.translate(0, 0.37, 0);
  const b = painted(body, (_x, y) => (y > 0.42 && y < 0.5) || (y > 0.56 && y < 0.62) ? white : orange);
  const base = painted(new THREE.BoxGeometry(0.4, 0.04, 0.4).translate(0, 0.02, 0), () => black);
  return mergeGeometries([b, base])!;
}

function baleGeometry() {
  const straw = C('#d8bd6a'), dark = C('#b39a50'), t = new THREE.Color();
  const g = new THREE.CylinderGeometry(0.75, 0.75, 1.2, 16, 4);
  return painted(g, (x, y, z) => {
    const ring = Math.hypot(x, z);
    if (Math.abs(y) > 0.59) return t.copy(dark).lerp(straw, Math.abs(Math.sin(ring * 9)) * 0.6); // the rolled end
    return t.copy(straw).lerp(dark, hash2(Math.round(Math.atan2(z, x) * 8), Math.round(y * 6)) * 0.4);
  });
}

/** Jersey barrier: 3 m long, profile in the (z, y) plane. */
function barrierPoints() {
  const prof: [number, number][] = [[-0.3, 0], [0.3, 0], [0.3, 0.08], [0.18, 0.33], [0.08, 0.81], [-0.08, 0.81], [-0.18, 0.33], [-0.3, 0.08]];
  return prof;
}
function barrierGeometry() {
  const s = new THREE.Shape();
  const prof = barrierPoints();
  s.moveTo(prof[0][0], prof[0][1]);
  for (const [x, y] of prof.slice(1)) s.lineTo(x, y);
  s.closePath();
  const g = new THREE.ExtrudeGeometry(s, { depth: 3.0, bevelEnabled: false });
  g.translate(0, 0, -1.5);
  g.rotateY(Math.PI / 2); // length along x
  const a = C('#c9c5bb'), b = C('#a9a59b'), t = new THREE.Color();
  return painted(g, (x, y) => t.copy(a).lerp(b, hash2(Math.round(x * 3), Math.round(y * 9)) * 0.5));
}

function blockGeometry() {
  const a = C('#b1ada4'), b = C('#9d998f'), t = new THREE.Color();
  const g = new THREE.BoxGeometry(1.58, 0.78, 0.78, 4, 2, 2);
  const parts = [painted(g, (x, y, z) => t.copy(a).lerp(b, hash2(Math.round(x * 6), Math.round(y * 6 + z * 3)) * 0.6))];
  for (const sx of [-0.4, 0.4]) {
    const knob = new THREE.CylinderGeometry(0.17, 0.17, 0.1, 8);
    knob.translate(sx, 0.44, 0);
    parts.push(painted(knob, () => b));
  }
  return mergeGeometries(parts)!;
}

/** Tip a cone of loose earth onto the ground (it is real, diggable soil, and slumps to its angle of repose). */
function depositHeap(terrain: Terrain, x: number, z: number, r: number, h: number) {
  for (let gz = -r; gz <= r; gz += CELL) for (let gx = -r; gx <= r; gx += CELL) {
    const d = Math.hypot(gx, gz);
    if (d >= r) continue;
    const hh = h * (1 - d / r) * (0.92 + hash2(Math.round(gx * 8), Math.round(gz * 8)) * 0.16);
    terrain.depositAt(x + gx, z + gz, hh * CELL * CELL);
  }
}

// ---------------------------------------------------------------- crops

/** Rows of corn and wheat over the fields, hidden where a machine drives or digs. */
class Crops {
  private meshes: THREE.InstancedMesh[] = [];
  private pts: { x: number; z: number; i: number; mesh: number; slot: number }[] = [];
  private grid = new Map<number, number[]>();
  constructor(scene: THREE.Scene, private terrain: Terrain) {
    const corn = this.cornGeometry(), wheat = this.wheatGeometry();
    const V = N + 1;
    const lists: THREE.Matrix4[][] = [[], []];
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0);
    for (const f of FIELDS) {
      const kind = f.crop === 'corn' ? 0 : 1;
      const row = 0.75, along = kind === 0 ? 0.32 : 0.22;
      for (let z = f.z0 + 0.6; z < f.z1 - 0.4; z += kind === 0 ? row : row / 2) {
        for (let x = f.x0 + 0.5; x < f.x1 - 0.5; x += along) {
          const jx = x + (hash2(Math.round(x * 10), Math.round(z * 10)) - 0.5) * 0.12;
          const ix = Math.round(terrain.toGrid(jx)), iz = Math.round(terrain.toGrid(z)), i = iz * V + ix;
          if (terrain.paved[i] < 4) continue;
          const y = terrain.heightAt(jx, z);
          const s = kind === 0 ? 0.85 + hash2(ix, iz) * 0.3 : 0.85 + hash2(ix, iz) * 0.35;
          q.setFromAxisAngle(up, hash2(iz, ix) * 6.28);
          m.compose(new THREE.Vector3(jx, y - 0.03, z), q, new THREE.Vector3(s, s, s));
          const slot = lists[kind].length;
          lists[kind].push(m.clone());
          this.pts.push({ x: jx, z, i, mesh: kind, slot });
        }
      }
    }
    const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.9, flatShading: true, side: THREE.DoubleSide });
    [corn, wheat].forEach((g, k) => {
      const im = new THREE.InstancedMesh(g, mat, Math.max(1, lists[k].length));
      lists[k].forEach((mm, j) => im.setMatrixAt(j, mm));
      im.count = lists[k].length;
      im.castShadow = k === 0;
      im.receiveShadow = true;
      scene.add(im);
      this.meshes.push(im);
    });
    this.pts.forEach((p, j) => {
      const key = Math.floor(p.x / 8) * 4096 + Math.floor(p.z / 8);
      let l = this.grid.get(key);
      if (!l) this.grid.set(key, l = []);
      l.push(j);
    });
  }
  private cornGeometry() {
    const parts: THREE.BufferGeometry[] = [];
    const stalk = new THREE.CylinderGeometry(0.015, 0.03, 1.9, 4);
    stalk.translate(0, 0.95, 0);
    parts.push(painted(stalk, (_x, y) => C('#7f9a3c').lerp(C('#a7b45a'), y / 1.9)));
    for (let i = 0; i < 6; i++) {
      const leaf = new THREE.PlaneGeometry(0.7, 0.09, 3, 1);
      const p = leaf.getAttribute('position') as THREE.BufferAttribute;
      for (let v = 0; v < p.count; v++) { const x = p.getX(v) + 0.35; p.setX(v, x); p.setY(v, p.getY(v) - x * x * 0.45); }
      leaf.rotateZ(0.5);
      leaf.rotateY(i * 2.4);
      leaf.translate(0, 0.4 + i * 0.22, 0);
      parts.push(painted(leaf, () => C(i % 2 ? '#6d8f35' : '#83a443')));
    }
    const tassel = new THREE.ConeGeometry(0.06, 0.3, 4);
    tassel.translate(0, 2.0, 0);
    parts.push(painted(tassel, () => C('#c9b565')));
    const cob = new THREE.CylinderGeometry(0.04, 0.05, 0.22, 5);
    cob.rotateZ(0.4); cob.translate(0.06, 1.05, 0);
    parts.push(painted(cob, () => C('#a9b765')));
    return mergeGeometries(parts.map((g) => { for (const k of Object.keys(g.attributes)) if (!['position', 'normal', 'color'].includes(k)) g.deleteAttribute(k); return g; }))!;
  }
  private wheatGeometry() {
    const parts: THREE.BufferGeometry[] = [];
    for (let i = 0; i < 5; i++) {
      const g = new THREE.PlaneGeometry(0.03, 0.85, 1, 2);
      g.translate(0, 0.42, 0);
      const ear = new THREE.PlaneGeometry(0.06, 0.13);
      ear.translate(0, 0.9, 0);
      const a = i * 1.26, tilt = 0.12 + (i % 3) * 0.06;
      for (const p of [g, ear]) { p.rotateZ(tilt); p.rotateY(a); p.translate(Math.cos(a) * 0.04, 0, Math.sin(a) * 0.04); }
      parts.push(painted(g, (_x, y) => C('#b9a253').lerp(C('#d9c47a'), y)));
      parts.push(painted(ear, () => C('#e3c873')));
    }
    return mergeGeometries(parts)!;
  }
  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const wx0 = x0 * CELL - HALF, wx1 = x1 * CELL - HALF, wz0 = z0 * CELL - HALF, wz1 = z1 * CELL - HALF;
    const zero = new THREE.Matrix4().makeScale(0, 0, 0);
    const touched = new Set<number>();
    for (let gx = Math.floor(wx0 / 8); gx <= Math.floor(wx1 / 8); gx++) for (let gz = Math.floor(wz0 / 8); gz <= Math.floor(wz1 / 8); gz++) {
      for (const j of this.grid.get(gx * 4096 + gz) ?? []) {
        const p = this.pts[j];
        if (p.x < wx0 || p.x > wx1 || p.z < wz0 || p.z > wz1) continue;
        if (this.terrain.disturbed[p.i] > 60) { this.meshes[p.mesh].setMatrixAt(p.slot, zero); touched.add(p.mesh); }
      }
    }
    for (const k of touched) this.meshes[k].instanceMatrix.needsUpdate = true;
  }
}

// ---------------------------------------------------------------- the whole lot

/** A rigid object that starts free: shoved, tipped and stacked by the machines. */
interface Mover { body: RAPIER.RigidBody; obj: THREE.Object3D; }
/** One piece of something breakable, drawn by an instanced box (slot ≥ 0) or its own object. */
interface Part {
  obj: THREE.Object3D; slot: number;
  /** Pose in the world (rotation and position), and the instanced box's size. */
  pose: THREE.Matrix4; size: THREE.Vector3;
  colliders: () => RAPIER.ColliderDesc[];
}
/** Something anchored in the ground (a fence bay, a pole, a sign) until it is hit hard enough. */
interface Breakable {
  x: number; z: number; base: number; height: number; r: number;
  probes: THREE.Vector3[];
  sensor: RAPIER.Collider;
  parts: Part[];
  broken: boolean;
  /** How it goes when broken: snapping boards fly apart, a pole topples from its base. */
  topple: boolean;
  onBreak?: () => void;
}
interface Debris { body: RAPIER.RigidBody; part: Part; }

const WOOD = 600; // kg/m³, seasoned softwood
const CONCRETE = 2400;

export class Props {
  private loose: Loose[] = [];
  private movers: Mover[] = [];
  private breakables: Breakable[] = [];
  private bgrid = new Map<number, number[]>();
  private debris: Debris[] = [];
  private boxes: THREE.InstancedMesh;
  private crops: Crops;
  private m = new THREE.Matrix4();
  private vcMat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.8, flatShading: true });
  private fenceMat = new THREE.MeshStandardMaterial({ map: fenceMeshTexture(), alphaTest: 0.4, side: THREE.DoubleSide, roughness: 0.6, metalness: 0.3 });
  private fixed: RAPIER.RigidBody;
  private prevBucket = new Map<unknown, THREE.Vector3>();
  /** Pieces broken so far (for the HUD / tests). */
  broken = 0;

  constructor(private scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain) {
    const fixed = this.fixed = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
    const k = new Kit(world, fixed);
    const ground = (x: number, z: number) => terrain.heightAt(x, z);
    const yard = PADS.find((p) => p.kind === 'yard')!, farm = PADS.find((p) => p.kind === 'farm')!;
    this.boxes = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial({ roughness: 0.85, flatShading: true }), 1600);
    this.boxes.count = 0;
    this.boxes.castShadow = this.boxes.receiveShadow = true;
    this.boxes.frustumCulled = false;
    this.boxes.layers.enable(LAYER_OUTLINE);
    this.boxes.setColorAt(0, C('#fff'));
    scene.add(this.boxes);

    // ---- Contractor's yard: everything in it stands free and can be shoved.
    {
      const { cx, cz, hx, hz } = yard;
      const y0 = ground(cx, cz);
      const at = (lx: number, ly: number, lz: number): [number, number, number] => [cx + lx, y0 + ly + 0.02, cz + lz];
      const box = (hx_: number, hy: number, hz_: number, y: number) => (k2: Kit) => k2.solid(hx_, hy, hz_, 0, y, 0);
      // Site cabins (~3.5 t each): two side by side and one stacked, and a free-standing steel stair.
      const cabin = (col: string) => (k2: Kit) => { officeCabin(k2, col); box(3.03, 1.3, 1.22, 1.3)(k2); };
      this.movable(cabin('#e8e5da'), 3500, ...at(-hx + 4.5, 0, -hz + 3.2), 0);
      this.movable(cabin('#e8e5da'), 3500, ...at(-hx + 4.5, 2.62, -hz + 3.2), 0);
      this.movable(cabin('#dfe6ea'), 3500, ...at(-hx + 11.2, 0, -hz + 3.2), 0);
      this.movable((k2) => {
        for (let i = 0; i < 13; i++) k2.box(1.0, 0.06, 0.3, '#5c6670', -i * 0.27, 0.2 * (i + 1), 0);
        k2.box(1.6, 0.08, 1.3, '#5c6670', -3.9, 2.62, -0.25);
        const len = Math.hypot(3.6, 2.6), a = Math.atan2(2.6, 3.6);
        for (const dz of [-0.5, 0.5]) {
          k2.box(len, 0.06, 0.05, '#f2c230', -1.75, 1.95, dz, 0, 0, -a);
          k2.box(0.05, 1.0, 0.05, '#f2c230', 0, 0.7, dz);
          k2.box(0.1, 2.6, 0.1, '#5c6670', -3.4, 1.3, dz * 0.9);
        }
        k2.box(1.6, 0.05, 0.05, '#f2c230', -3.9, 3.6, 0.4);
        k2.solid(1.9, 0.75, 0.48, -1.8, 0.75, 0);
        k2.solid(0.7, 1.3, 0.48, -3.9, 1.3, 0);
      }, 450, ...at(-hx + 9.2, 0, -hz + 5.05), 0);
      // Storage containers (with contents, ~3.8 t).
      const cont = (col: string) => (k2: Kit) => { shippingContainer(k2, col); box(3.03, 1.3, 1.22, 1.3)(k2); };
      this.movable(cont('#9a3d2b'), 3800, ...at(1.5, 0, hz - 2.2), 0);
      this.movable(cont('#3d6a52'), 3800, ...at(8.5, 0, hz - 2.2), 0);
      // Toilets: light (~90 kg) and top-heavy, so they topple easily.
      for (const [i, col] of (['#2f6fb3', '#2f6fb3', '#3f8d4a'] as const).entries()) {
        this.movable((k2) => { portaloo(k2, col); k2.solid(0.56, 1.12, 0.56, 0, 1.13, 0); }, 90, ...at(-hx + 15.5 + i * 1.3, 0, -hz + 1.6), 0);
      }
      // Bunded fuel tank, part full (~2.5 t); light tower (~1.1 t).
      this.movable((k2) => { fuelTank(k2); k2.solid(1.8, 0.28, 0.9, 0, 0.28, 0); k2.solid(1.6, 0.78, 0.78, 0, 1.35, 0); }, 2500, ...at(hx - 4.5, 0, -hz + 2.6), 0);
      this.movable((k2) => { lightTower(k2); k2.solid(1.3, 0.72, 0.7, 0, 0.72, 0); k2.solid(0.12, 3.8, 0.12, -0.6, 5.2, 0); }, 1100, ...at(hx - 3.5, 0, hz - 5.5), -0.4);
      // Concrete pipes, 1.3 m across, 2.5 m long, ~2.7 t each, stacked and chocked.
      for (const [px, py, pz] of [[-3, 0.66, 0.66], [-3, 0.66, 2.34], [-3, 1.83, 1.5], [0, 0.66, 1.5]]) {
        this.movable((k2) => pipe(k2, 0, 0, 0, 2.5, 0.65), 2700, ...at(px, py, pz), 0, [
          RAPIER.ColliderDesc.cylinder(1.25, 0.65).setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2)),
        ], 0.6);
        // Pipes in a yard are chocked: they roll only when really shoved.
        this.movers[this.movers.length - 1].body.setAngularDamping(2.5);
      }
      // Pallets of blocks (~1.2 t) and of bricks.
      for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) this.movable((k2) => pallet(k2, 0, 0, '#9e9b95', 0.8), 1200, ...at(-8 + i * 1.5, 0, 3.2 + j * 1.3), hash2(i, j) * 0.1);
      this.movable((k2) => pallet(k2, 0, 0, '#b5683e', 0.9), 1300, ...at(-12.5, 0, 3.2), 0);
      this.movable((k2) => pallet(k2, 0, 0, '#b5683e', 0.6), 900, ...at(-12.5, 0, 4.5), 0);
      // Aggregate bays of loose interlocking concrete blocks (2.4 t each), holding real heaps of
      // loose earth that can be dug.
      for (const bx of [-hx + 3.8, -hx + 10.4]) this.bay(cx + bx, y0, cz + hz - 3.2, 6.2, 5.2);
      depositHeap(terrain, cx - hx + 3.8, cz + hz - 3.9, 2.0, 1.4);
      depositHeap(terrain, cx - hx + 10.4, cz + hz - 3.9, 2.0, 1.2);
      // Perimeter: free-standing mesh panels on heavy feet, with the gate facing the road.
      const runs: [number, number, number, number][] = [
        [-hx + 0.4, -hz + 0.4, hx - 0.4, -hz + 0.4], [hx - 0.4, -hz + 0.4, hx - 0.4, -4.5],
        [hx - 0.4, 4.5, hx - 0.4, hz - 0.4], [hx - 0.4, hz - 0.4, -hx + 0.4, hz - 0.4], [-hx + 0.4, hz - 0.4, -hx + 0.4, -hz + 0.4],
      ];
      for (const [ax, az, bx, bz] of runs) {
        const L = Math.hypot(bx - ax, bz - az), n = Math.max(1, Math.round(L / 3.45));
        const yaw = Math.atan2(-(bz - az), bx - ax), seg = L / n;
        for (let i = 0; i < n; i++) {
          const t = (i + 0.5) / n, x = cx + ax + (bx - ax) * t, z = cz + az + (bz - az) * t;
          this.fencePanel(x, ground(x, z) + 0.01, z, yaw, seg);
        }
      }
      // Sign at the gate, on two posts sunk in the ground.
      this.sign(cx + hx - 1.6, cz - 6.6, Math.PI / 2);

      // Loose: cones along the gate and across the yard, a line of concrete barriers.
      for (let i = 0; i < 4; i++) for (const sz of [-1, 1]) this.addCone(cx + hx - 1.4 - i * 1.6, cz + sz * 5.3, scene);
      for (let i = 0; i < 6; i++) this.addCone(cx - 4 + i * 1.6, cz - 3.5, scene);
      for (let i = 0; i < 5; i++) this.addBarrier(cx - 3 + i * 3.1, cz + 7, 0, scene);
    }

    // ---- Farm: buildings on foundations; fences in the ground break when hit.
    {
      const { cx, cz, hx, hz } = farm;
      const y0 = ground(cx, cz);
      k.push(cx + 8, y0, cz + 2); barn(k); k.pop();
      k.push(cx + hx - 3.5, y0, cz + hz - 3.5); silo(k); k.pop();
      k.push(cx - hx + 6.5, y0, cz + 2.5); farmhouse(k); k.pop();
      const fence = (ax: number, az: number, bx: number, bz: number) => this.woodFence(ax, az, bx, bz);
      fence(cx - hx, cz - hz + 2, cx - hx, cz + hz); fence(cx - hx, cz + hz, cx + hx, cz + hz); fence(cx + hx, cz + hz, cx + hx, cz - hz + 2);
      for (const f of FIELDS) {
        const g0 = (f.x0 + f.x1) / 2 - 3, g1 = g0 + 6;
        fence(f.x0 - 1, f.z0 - 1, g0, f.z0 - 1); fence(g1, f.z0 - 1, f.x1 + 1, f.z0 - 1);
        fence(f.x1 + 1, f.z0 - 1, f.x1 + 1, f.z1 + 1); fence(f.x1 + 1, f.z1 + 1, f.x0 - 1, f.z1 + 1); fence(f.x0 - 1, f.z1 + 1, f.x0 - 1, f.z0 - 1);
      }
      for (let i = 0; i < 6; i++) this.addBale(cx - 6 + i * 1.6, cz - 5.5, 0, scene);
      const wheat = FIELDS.find((f) => f.crop === 'wheat')!;
      const r = rng(19);
      for (let i = 0; i < 7; i++) this.addBale(wheat.x0 + 4 + r() * (wheat.x1 - wheat.x0 - 8), wheat.z0 + 3 + r() * (wheat.z1 - wheat.z0 - 6), r() * 3, scene);
    }

    this.powerLine();
    this.bridge(k);

    const mesh = new THREE.Mesh(mergeGeometries(k.parts)!, this.vcMat);
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.layers.enable(LAYER_OUTLINE);
    scene.add(mesh);
    this.boxes.instanceMatrix.needsUpdate = true;
    if (this.boxes.instanceColor) this.boxes.instanceColor.needsUpdate = true;
    this.crops = new Crops(scene, terrain);
    this.sync(true);
  }

  // ---- free objects

  /**
   * A free rigid object built with a Kit at its own origin. Its colliders are the boxes the
   * builder declares (or `colliders`), sharing `mass` by volume.
   */
  private movable(build: (k: Kit) => void, mass: number, x: number, y: number, z: number, yaw: number,
    colliders?: RAPIER.ColliderDesc[], friction = 0.65) {
    const k = new Kit(this.world, this.fixed);
    k.collect = [];
    build(k);
    const mesh = new THREE.Mesh(mergeGeometries(k.parts)!, this.vcMat);
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.layers.enable(LAYER_OUTLINE);
    mesh.matrixAutoUpdate = false;
    this.scene.add(mesh);
    this.addMover(mesh, mass, x, y, z, yaw, colliders ?? k.collect.map((b) => {
      const p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3();
      b.m.decompose(p, q, s);
      return RAPIER.ColliderDesc.cuboid(b.hx, b.hy, b.hz).setTranslation(p.x, p.y, p.z).setRotation(q);
    }), friction);
  }

  private addMover(obj: THREE.Object3D, mass: number, x: number, y: number, z: number, yaw: number, cols: RAPIER.ColliderDesc[], friction: number) {
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw);
    const body = this.world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z).setRotation(q)
      .setLinearDamping(0.05).setAngularDamping(0.25));
    const vol = (c: RAPIER.ColliderDesc) => {
      const sh = c.shape as unknown as { halfExtents?: { x: number; y: number; z: number }; radius?: number; halfHeight?: number };
      if (sh.halfExtents) return sh.halfExtents.x * sh.halfExtents.y * sh.halfExtents.z * 8;
      if (sh.radius !== undefined && sh.halfHeight !== undefined) return Math.PI * sh.radius * sh.radius * sh.halfHeight * 2;
      return 1;
    };
    const total = cols.reduce((s, c) => s + vol(c), 0);
    for (const c of cols) {
      this.world.createCollider(c.setMass(mass * vol(c) / total).setFriction(friction).setRestitution(0.05)
        .setCollisionGroups(GROUPS_EXTRA.prop), body);
    }
    this.movers.push({ body, obj });
    return body;
  }

  /** A free-standing temporary fence panel: welded mesh in a tube frame on two concrete feet. */
  private fencePanel(x: number, y: number, z: number, yaw: number, seg: number) {
    const key = seg.toFixed(2);
    const store = this as unknown as Record<string, THREE.BufferGeometry>;
    if (!store['_panel' + key]) {
      const k = new Kit(this.world, this.fixed);
      const w = seg - 0.06, fx = w / 2 - 0.3;
      for (const s of [-1, 1]) {
        k.box(0.045, 2.0, 0.045, '#b4b8bc', s * w / 2, 1.05, 0);
        k.box(0.22, 0.14, 0.7, '#a8a49c', s * fx, 0.07, 0);
      }
      k.box(w, 0.04, 0.04, '#b4b8bc', 0, 2.04, 0); k.box(w, 0.04, 0.04, '#b4b8bc', 0, 0.12, 0);
      store['_panel' + key] = mergeGeometries(k.parts)!;
      const quad = new THREE.PlaneGeometry(w - 0.05, 1.9);
      const uv = quad.getAttribute('uv') as THREE.BufferAttribute;
      for (let v = 0; v < uv.count; v++) uv.setXY(v, uv.getX(v) * w, uv.getY(v) * 1.9);
      quad.translate(0, 1.08, 0);
      store['_quad' + key] = quad;
    }
    const g = new THREE.Group();
    const frame = new THREE.Mesh(store['_panel' + key], this.vcMat);
    frame.castShadow = true;
    frame.layers.enable(LAYER_OUTLINE);
    const mesh = new THREE.Mesh(store['_quad' + key], this.fenceMat);
    mesh.castShadow = true;
    g.add(frame, mesh);
    g.matrixAutoUpdate = false;
    this.scene.add(g);
    const w = seg - 0.06, fx = w / 2 - 0.3;
    this.addMover(g, 18 + 2 * 28, x, y, z, yaw, [
      RAPIER.ColliderDesc.cuboid(w / 2, 0.97, 0.03).setTranslation(0, 1.07, 0).setDensity(1),
      RAPIER.ColliderDesc.cuboid(0.11, 0.07, 0.35).setTranslation(-fx, 0.07, 0),
      RAPIER.ColliderDesc.cuboid(0.11, 0.07, 0.35).setTranslation(fx, 0.07, 0),
    ], 0.7);
    // The feet carry most of the weight: put it there, so a panel stands until it is shoved.
    const body = this.movers[this.movers.length - 1].body;
    for (let i = 0; i < body.numColliders(); i++) body.collider(i).setMass(i === 0 ? 18 : 28);
  }

  /** Three-sided bay of loose interlocking blocks, open towards −z. */
  private bay(x: number, y: number, z: number, w: number, d: number) {
    const put = (bx: number, by: number, bz: number, along: boolean) => {
      const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), along ? 0 : Math.PI / 2);
      this.addLoose(this.looseMesh('_blocks', this.scene, blockGeometry, 48),
        RAPIER.RigidBodyDesc.dynamic().setTranslation(bx, by, bz).setRotation(q).setAngularDamping(0.3), [
          RAPIER.ColliderDesc.cuboid(0.79, 0.39, 0.39).setMass(1.58 * 0.78 * 0.78 * CONCRETE).setFriction(0.75),
        ]);
    };
    for (let row = 0; row < 2; row++) {
      const yy = y + 0.4 + row * 0.8 + 0.01;
      for (let i = 0; i * 1.6 < w - 0.1; i++) put(x - w / 2 + 0.8 + i * 1.6, yy, z + d / 2 - 0.4, true);
      for (const sx of [-1, 1]) for (let i = 0; i * 1.6 < d - 1.0; i++) put(x + sx * (w / 2 - 0.4), yy, z + d / 2 - 1.6 - i * 1.6, false);
    }
  }

  // ---- breakable things

  private addBox(pose: THREE.Matrix4, size: THREE.Vector3, col: Paint): Part {
    const slot = this.boxes.count++;
    const m = pose.clone().scale(size);
    this.boxes.setMatrixAt(slot, m);
    this.boxes.setColorAt(slot, C(col));
    return {
      obj: this.boxes, slot, pose, size,
      colliders: () => [RAPIER.ColliderDesc.cuboid(size.x / 2, size.y / 2, size.z / 2).setDensity(WOOD)],
    };
  }

  private addBreakable(b: Omit<Breakable, 'broken' | 'sensor'>, sensor: RAPIER.ColliderDesc) {
    const s = this.world.createCollider(sensor.setSensor(true).setCollisionGroups(GROUPS_EXTRA.prop), this.fixed);
    const br: Breakable = { ...b, sensor: s, broken: false };
    const i = this.breakables.push(br) - 1;
    const key = Math.floor(b.x / 8) * 4096 + Math.floor(b.z / 8);
    let l = this.bgrid.get(key);
    if (!l) this.bgrid.set(key, l = []);
    l.push(i);
    return br;
  }

  /** Post-and-rail fence: each bay (a post and its two rails) breaks on its own. */
  private woodFence(x0: number, z0: number, x1: number, z1: number) {
    const ground = (x: number, z: number) => this.terrain.heightAt(x, z);
    const L = Math.hypot(x1 - x0, z1 - z0), n = Math.max(1, Math.round(L / 2.4));
    const dx = (x1 - x0) / L, dz = (z1 - z0) / L, yaw = Math.atan2(-dz, dx), seg = L / n;
    const post = (x: number, z: number, i: number) => this.addBox(
      local(x, ground(x, z) + 0.5, z, 0, yaw + (hash2(Math.round(x * 3), Math.round(z * 3)) - 0.5) * 0.3, 0),
      new THREE.Vector3(0.14, 1.4, 0.14), i % 3 ? '#7d5f40' : '#735638');
    for (let i = 0; i < n; i++) {
      const xa = x0 + dx * seg * i, za = z0 + dz * seg * i, xb = xa + dx * seg, zb = za + dz * seg;
      const ya = ground(xa, za), yb = ground(xb, zb), pitch = Math.atan2(yb - ya, seg);
      const parts: Part[] = [post(xa, za, i)];
      if (i === n - 1) parts.push(post(xb, zb, i + 1));
      for (const h of [0.5, 1.0]) {
        parts.push(this.addBox(local((xa + xb) / 2, (ya + yb) / 2 + h, (za + zb) / 2, 0, yaw, pitch), new THREE.Vector3(seg + 0.1, 0.1, 0.05), '#9a7a55'));
      }
      const mx = (xa + xb) / 2, mz = (za + zb) / 2, my = (ya + yb) / 2;
      this.addBreakable({
        x: mx, z: mz, base: my, height: 1.3, r: 0.12, topple: false, parts,
        probes: [new THREE.Vector3(xa, my, za), new THREE.Vector3(mx, my, mz), new THREE.Vector3(xb, my, zb)],
      }, RAPIER.ColliderDesc.cuboid(seg / 2 + 0.08, 0.68, 0.1).setTranslation(mx, my + 0.62, mz)
        .setRotation(new THREE.Quaternion().setFromEuler(new THREE.Euler(0, yaw, pitch, 'YXZ'))));
    }
  }

  private sign(x: number, z: number, yaw: number) {
    const y = this.terrain.heightAt(x, z);
    const k = new Kit(this.world, this.fixed);
    for (const s of [-1, 1]) k.box(0.1, 2.6, 0.1, '#666', s * 1.1, 1.3, 0);
    k.box(2.5, 1.3, 0.06, '#f4f2ea', 0, 1.95, -0.05);
    const g = new THREE.Group();
    const frame = new THREE.Mesh(mergeGeometries(k.parts)!, this.vcMat);
    frame.castShadow = true;
    frame.layers.enable(LAYER_OUTLINE);
    const board = new THREE.Mesh(new THREE.PlaneGeometry(2.4, 1.2), new THREE.MeshStandardMaterial({ map: signTexture(), roughness: 0.7 }));
    board.position.set(0, 1.95, 0);
    g.add(frame, board);
    const pose = local(x, y - 0.3, z, 0, yaw, 0);
    g.matrixAutoUpdate = false;
    g.matrix.copy(pose);
    this.scene.add(g);
    const fwd = new THREE.Vector3(1.1, 0, 0).applyAxisAngle(new THREE.Vector3(0, 1, 0), yaw);
    this.addBreakable({
      x, z, base: y, height: 2.6, r: 0.1, topple: true,
      probes: [new THREE.Vector3(x + fwd.x, y, z + fwd.z), new THREE.Vector3(x - fwd.x, y, z - fwd.z)],
      parts: [{
        obj: g, slot: -1, pose, size: new THREE.Vector3(1, 1, 1),
        colliders: () => [
          RAPIER.ColliderDesc.cuboid(0.05, 1.3, 0.05).setTranslation(1.1, 1.3, 0).setMass(12),
          RAPIER.ColliderDesc.cuboid(0.05, 1.3, 0.05).setTranslation(-1.1, 1.3, 0).setMass(12),
          RAPIER.ColliderDesc.cuboid(1.25, 0.65, 0.03).setTranslation(0, 1.95, -0.05).setMass(25),
        ],
      }],
    }, RAPIER.ColliderDesc.cuboid(1.3, 1.3, 0.12).setTranslation(x, y + 1.3, z).setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw)));
  }

  /** Power line on wooden poles along the road from the yard to the farm. A pole hit by a machine snaps and falls, and its wires part. */
  private powerLine() {
    const pts = roadPath();
    const poles: THREE.Vector3[] = [];
    let next = 0;
    for (const p of pts) {
      if (p.z < 8 || p.x > 64) continue;
      if (p.s < next) continue;
      const r = riverAt(p.x, p.z);
      if (Math.abs(r.sd) < r.halfW + 7) continue;
      const side = 6.8;
      const x = p.x + p.dz * side, z = p.z - p.dx * side;
      if (Math.abs(x) > HALF - 2 || Math.abs(z) > HALF - 2) continue;
      poles.push(new THREE.Vector3(x, this.terrain.heightAt(x, z), z));
      next = p.s + 34;
    }
    const wood = '#6e5238';
    const arm = 1.1, top = 9.0;
    const tips: THREE.Vector3[][] = [];
    const spans: THREE.Mesh[] = [];
    const wireMat = new THREE.MeshStandardMaterial({ color: '#2a2a2a', roughness: 0.6 });
    const poleBreaks: Breakable[] = [];
    poles.forEach((q, i) => {
      const nb = poles[Math.min(poles.length - 1, i + 1)], pb = poles[Math.max(0, i - 1)];
      const yaw = Math.atan2(-(nb.z - pb.z), nb.x - pb.x) + Math.PI / 2;
      const k = new Kit(this.world, this.fixed);
      k.cyl(0.11, 0.16, top + 0.6, 7, wood, 0, (top + 0.6) / 2 - 0.6, 0);
      k.box(arm * 2 + 0.3, 0.12, 0.12, wood, 0, top - 0.5, 0);
      k.box(0.06, 0.9, 0.06, wood, 0.55, top - 0.85, 0, 0, 0, 0.7);
      k.box(0.06, 0.9, 0.06, wood, -0.55, top - 0.85, 0, 0, 0, -0.7);
      const pose = local(q.x, q.y, q.z, 0, yaw, 0);
      const t: THREE.Vector3[] = [];
      for (const ax of [-arm, 0.0, arm]) {
        const y = ax === 0 ? top + 0.1 : top - 0.3;
        k.cyl(0.05, 0.07, 0.22, 6, '#cfd6d8', ax, y, 0);
        t.push(new THREE.Vector3(ax, y + 0.12, 0).applyMatrix4(pose));
      }
      tips.push(t);
      const mesh = new THREE.Mesh(mergeGeometries(k.parts)!, this.vcMat);
      mesh.castShadow = true;
      mesh.layers.enable(LAYER_OUTLINE);
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(pose);
      this.scene.add(mesh);
      poleBreaks.push(this.addBreakable({
        x: q.x, z: q.z, base: q.y, height: top, r: 0.16, topple: true,
        probes: [q.clone()],
        parts: [{
          obj: mesh, slot: -1, pose, size: new THREE.Vector3(1, 1, 1),
          colliders: () => [
            // Snapped off at the ground: the buried butt stays behind.
            RAPIER.ColliderDesc.cylinder(top / 2, 0.14).setTranslation(0, top / 2 + 0.03, 0).setMass(400),
            RAPIER.ColliderDesc.cuboid(arm + 0.15, 0.06, 0.06).setTranslation(0, top - 0.5, 0).setMass(30),
          ],
        }],
      }, RAPIER.ColliderDesc.cylinder(1.6, 0.17).setTranslation(q.x, q.y + 1.6, q.z)));
    });
    for (let i = 0; i + 1 < tips.length; i++) {
      const tubes: THREE.BufferGeometry[] = [];
      for (let w = 0; w < 3; w++) {
        const a = tips[i][w], b = tips[i + 1][w];
        const L = a.distanceTo(b), sag = 0.012 * L + 0.2;
        const curve: THREE.Vector3[] = [];
        for (let s = 0; s <= 12; s++) {
          const t = s / 12;
          curve.push(new THREE.Vector3().lerpVectors(a, b, t).add(new THREE.Vector3(0, -sag * 4 * t * (1 - t), 0)));
        }
        tubes.push(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(curve), 12, 0.022, 3, false));
      }
      const span = new THREE.Mesh(mergeGeometries(tubes)!, wireMat);
      this.scene.add(span);
      spans.push(span);
    }
    poleBreaks.forEach((b, i) => { b.onBreak = () => { if (spans[i - 1]) spans[i - 1].visible = false; if (spans[i]) spans[i].visible = false; }; });
  }

  /** Free a breakable: its parts become rigid bodies, sent off the way it was hit. */
  private breakPiece(b: Breakable, vx: number, vz: number, speed: number) {
    if (b.broken) return;
    b.broken = true;
    this.broken++;
    this.world.removeCollider(b.sensor, false);
    const l = Math.hypot(vx, vz) || 1;
    const dx = vx / l, dz = vz / l;
    const r = rng(this.broken * 7919);
    for (const part of b.parts) {
      const p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3();
      part.pose.decompose(p, q, s);
      const body = this.world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(p.x, p.y, p.z).setRotation(q)
        .setLinearDamping(0.1).setAngularDamping(0.3).setCcdEnabled(part.slot >= 0));
      const heavy = b.height > 5; // a pole falls like a log; boards and signs are small wreckage
      for (const c of part.colliders()) this.world.createCollider(c.setFriction(0.7).setCollisionGroups(heavy ? GROUPS_EXTRA.prop : GROUPS_EXTRA.debris), body);
      if (b.topple) {
        // Snaps at the ground and goes over away from the blow: a turn about the base.
        // The centre of mass moves as w × (its height over the snap), and the snapped butt is
        // shoved on ahead with the blow, so the stump end never kicks back under the machine.
        const w = Math.min(1.2, 0.35 + speed * 0.5);
        const v = w * Math.max(0, body.worldCom().y - b.base) + speed * 0.8;
        body.setAngvel({ x: dz * w, y: 0, z: -dx * w }, true);
        body.setLinvel({ x: dx * v, y: 0, z: dz * v }, true);
      } else {
        // Splintered boards and a sheared post thrown ahead of the blow, tumbling.
        const v = speed * (0.9 + r() * 0.5);
        body.setLinvel({ x: dx * v + (r() - 0.5) * 0.8, y: 0.6 + r() * 1.2 + speed * 0.2, z: dz * v + (r() - 0.5) * 0.8 }, true);
        body.setAngvel({ x: (r() - 0.5) * 6, y: (r() - 0.5) * 6, z: (r() - 0.5) * 6 }, true);
      }
      this.debris.push({ body, part });
    }
    b.onBreak?.();
  }

  /**
   * Check what the machines are hitting. A breakable goes when a moving machine (hull, tracks,
   * tyres, body) runs into it, when a moving bucket or blade strikes it, or when a heavy loose
   * object crashes into it.
   */
  step(dt: number, hitters: { bucketTouches(x: number, z: number, r: number, y0: number, y1: number): boolean; bucketPos(out: THREE.Vector3): THREE.Vector3; body: RAPIER.RigidBody; swingSpeed: number }[]) {
    const bodiesDone = new Set<number>();
    for (const h of hitters) {
      const bp = h.bucketPos(new THREE.Vector3());
      let prev = this.prevBucket.get(h);
      if (!prev) { prev = bp.clone(); this.prevBucket.set(h, prev); }
      const bv = bp.clone().sub(prev).divideScalar(Math.max(dt, 1e-4));
      prev.copy(bp);
      const mp = h.body.translation(), mv = h.body.linvel();
      const mSpeed = Math.hypot(mv.x, mv.z);
      const moving = mSpeed > 0.12 || Math.abs(h.swingSpeed) > 0.1;
      const bSpeed = Math.hypot(bv.x, bv.y, bv.z);
      const firstForBody = !bodiesDone.has(h.body.handle);
      bodiesDone.add(h.body.handle);
      for (const b of this.near(mp.x, mp.z, 16)) {
        if (b.broken) continue;
        // The bucket or blade, by its real shape.
        if (bSpeed > 0.25 && Math.hypot(b.x - bp.x, b.z - bp.z) < 6) {
          let hit = false;
          for (const p of b.probes) if (h.bucketTouches(p.x, p.z, b.r + 0.05, p.y, p.y + b.height)) { hit = true; break; }
          if (hit) { this.breakPiece(b, bv.x, bv.z, Math.max(bSpeed, 0.5)); continue; }
        }
        if (!firstForBody || !moving) continue;
        // The machine itself.
        let hit = false;
        for (let c = 0; c < h.body.numColliders() && !hit; c++) hit = this.world.intersectionPair(b.sensor, h.body.collider(c));
        if (hit) {
          const vx = mSpeed > 0.12 ? mv.x : b.x - mp.x, vz = mSpeed > 0.12 ? mv.z : b.z - mp.z;
          this.breakPiece(b, vx, vz, Math.max(mSpeed, 0.6));
        }
      }
    }
    // Heavy loose things (barriers, bales, pipes, cabins, boulders, logs) crashing into them.
    for (const b of this.near(0, 0, 0, true)) {
      if (b.broken) continue;
      let vx = 0, vz = 0, sp = 0;
      this.world.intersectionPairsWith(b.sensor, (o) => {
        const body = o.parent();
        if (!body || !body.isDynamic() || body.isSleeping() || body.mass() < 40) return;
        const v = body.linvel(), s = Math.hypot(v.x, v.y, v.z);
        if (s > Math.max(sp, 1.2)) {
          sp = s; vx = v.x; vz = v.z;
          // Dropped onto it rather than driven into it: it goes over away from the body.
          if (Math.hypot(vx, vz) < 0.3) { const t = body.translation(); vx = b.x - t.x; vz = b.z - t.z; }
        }
      });
      if (sp > 0) this.breakPiece(b, vx, vz, sp);
    }
  }

  private nearList: Breakable[] = [];
  /** Breakables within r of (x, z); with `all`, every unbroken one with something awake inside it. */
  private near(x: number, z: number, r: number, all = false) {
    const out = this.nearList; out.length = 0;
    if (all) {
      // Cheap: only those whose sensor has any intersecting pair at all.
      for (const b of this.breakables) if (!b.broken) out.push(b);
      return out;
    }
    for (let gx = Math.floor((x - r) / 8); gx <= Math.floor((x + r) / 8); gx++) {
      for (let gz = Math.floor((z - r) / 8); gz <= Math.floor((z + r) / 8); gz++) {
        for (const i of this.bgrid.get(gx * 4096 + gz) ?? []) out.push(this.breakables[i]);
      }
    }
    return out;
  }

  private bridge(k: Kit) {
    const pts = roadPath();
    let i0 = -1, i1 = -1;
    for (let i = 0; i < pts.length; i++) {
      const p = pts[i];
      if (Math.abs(p.x) > HALF || Math.abs(p.z) > HALF) continue;
      if (surfaceAt(p.x, p.z) < p.y - 0.08) { if (i0 < 0) i0 = i; i1 = i; }
      else if (i0 >= 0 && i - i1 > 6) break;
    }
    if (i0 < 0) return;
    const a = pts[Math.max(0, i0 - 2)], b = pts[Math.min(pts.length - 1, i1 + 2)];
    const L = Math.hypot(b.x - a.x, b.z - a.z), yaw = Math.atan2(-(b.z - a.z), b.x - a.x);
    const deck = Math.max(a.y, b.y) + 0.12, W = 7.4;
    const mid = new THREE.Vector3((a.x + b.x) / 2, deck, (a.z + b.z) / 2);
    const r = riverAt(mid.x, mid.z);
    k.push(mid.x, deck, mid.z, yaw);
    const conc = '#b9b4aa', steel = '#5d6b73';
    k.box(L, 0.4, W, conc, 0, -0.2, 0); // deck slab
    k.box(L, 0.02, W - 1.4, '#7d7a74', 0, 0.01, 0); // asphalt strip
    for (const sz of [-1, 1]) {
      k.box(L, 0.3, 0.5, conc, 0, 0.15, sz * (W / 2 - 0.25)); // kerbs
      for (let x = -L / 2 + 0.2; x <= L / 2; x += 2.0) k.box(0.12, 1.0, 0.12, steel, x, 0.8, sz * (W / 2 - 0.15));
      k.box(L, 0.12, 0.1, steel, 0, 1.25, sz * (W / 2 - 0.15));
      k.box(L, 0.08, 0.08, steel, 0, 0.75, sz * (W / 2 - 0.15));
      k.box(L, 0.9, 0.35, steel, 0, -0.85, sz * 2.2); // girders
    }
    for (const t of [-0.22, 0.22]) {
      const px = t * L, py = r.level - 1.4;
      const h = deck - 0.4 - py;
      k.box(1.2, h, W - 1.2, conc, px, -0.4 - h / 2, 0);
      k.box(1.8, 0.4, W - 0.4, conc, px, -0.6, 0);
    }
    for (const sx of [-1, 1]) k.box(1.0, 1.6, W, conc, sx * (L / 2 - 0.5), -1.0, 0); // abutments
    // The deck and its ramps are driven on like the ground: wheels and tracks feel them through
    // their ground rays, and a tyre's own collider (meant for boulders) does not catch their edges.
    k.solid(L / 2, 0.2, W / 2, 0, -0.2, 0, 0, GROUPS_EXTRA.terrain);
    for (const sz of [-1, 1]) k.solid(L / 2, 0.65, 0.15, 0, 0.65, sz * (W / 2 - 0.15));
    // Approach slabs: from the road surface 4 m out up (or down) to the deck, so nothing catches its edge.
    for (const sx of [-1, 1]) {
      const run = 4;
      const fp = k.world3(sx * (L / 2 + run), 0, 0);
      const drop = deck - (this.terrain.heightAt(fp.x, fp.z) + 0.02);
      const len = Math.hypot(run, drop), pitch = Math.atan2(drop, run) * sx;
      k.push(sx * (L / 2 + run / 2), -drop / 2, 0);
      k.add(new THREE.BoxGeometry(len + 0.1, 0.3, W - 0.6), '#a7a297', local(0, -0.15, 0, 0, 0, pitch));
      k.pop();
      const w = k.m.clone().multiply(local(sx * (L / 2 + run / 2), -drop / 2 - 0.15, 0, 0, 0, pitch));
      const p = new THREE.Vector3(), q = new THREE.Quaternion(), sc = new THREE.Vector3();
      w.decompose(p, q, sc);
      this.world.createCollider(RAPIER.ColliderDesc.cuboid((len + 0.1) / 2, 0.15, (W - 0.6) / 2).setTranslation(p.x, p.y, p.z).setRotation(q)
        .setCollisionGroups(GROUPS_EXTRA.terrain).setFriction(0.8), k.fixed);
    }
    k.pop();
  }

  private addLoose(mesh: THREE.InstancedMesh, desc: RAPIER.RigidBodyDesc, colliders: RAPIER.ColliderDesc[]) {
    const body = this.world.createRigidBody(desc);
    for (const c of colliders) this.world.createCollider(c.setCollisionGroups(GROUPS_EXTRA.prop), body);
    const slot = mesh.count++;
    this.loose.push({ body, mesh, slot });
  }

  private looseMesh(key: string, scene: THREE.Scene, make: () => THREE.BufferGeometry, cap: number) {
    const store = this as unknown as Record<string, THREE.InstancedMesh>;
    if (!store[key]) {
      const im = new THREE.InstancedMesh(make(), new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.75, flatShading: true }), cap);
      im.count = 0;
      im.castShadow = im.receiveShadow = true;
      im.frustumCulled = false;
      im.layers.enable(LAYER_OUTLINE);
      scene.add(im);
      store[key] = im;
    }
    return store[key];
  }

  private addCone(x: number, z: number, scene: THREE.Scene) {
    const y = this.terrain.heightAt(x, z);
    this.addLoose(this.looseMesh('_cones', scene, coneGeometry, 40), RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y + 0.02, z).setAngularDamping(0.3), [
      RAPIER.ColliderDesc.cone(0.33, 0.16).setTranslation(0, 0.37, 0).setMass(2.5).setFriction(0.6),
      RAPIER.ColliderDesc.cuboid(0.2, 0.02, 0.2).setTranslation(0, 0.02, 0).setMass(1.5).setFriction(0.8),
    ]);
  }

  private addBarrier(x: number, z: number, yaw: number, scene: THREE.Scene) {
    const y = this.terrain.heightAt(x, z);
    const pts: number[] = [];
    for (const [pz, py] of barrierPoints()) for (const px of [-1.5, 1.5]) pts.push(px, py, pz);
    const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw);
    this.addLoose(this.looseMesh('_barriers', scene, barrierGeometry, 12), RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y + 0.02, z).setRotation(q).setAngularDamping(0.5).setLinearDamping(0.2), [
      RAPIER.ColliderDesc.convexHull(new Float32Array(pts))!.setMass(1800).setFriction(0.8),
    ]);
  }

  private addBale(x: number, z: number, yaw: number, scene: THREE.Scene) {
    const y = this.terrain.heightAt(x, z);
    const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(0, yaw, Math.PI / 2, 'YXZ'));
    this.addLoose(this.looseMesh('_bales', scene, baleGeometry, 20), RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y + 0.77, z).setRotation(q).setAngularDamping(1.5).setLinearDamping(0.3), [
      RAPIER.ColliderDesc.cylinder(0.6, 0.75).setMass(280).setFriction(0.9),
    ]);
  }

  /** Copy the loose props' poses to their meshes. */
  sync(all = false) {
    const dirty = new Set<THREE.InstancedMesh>();
    for (const l of this.loose) {
      if (!all && l.body.isSleeping()) continue;
      const t = l.body.translation(), r = l.body.rotation();
      this.m.compose(new THREE.Vector3(t.x, t.y, t.z), new THREE.Quaternion(r.x, r.y, r.z, r.w), new THREE.Vector3(1, 1, 1));
      l.mesh.setMatrixAt(l.slot, this.m);
      dirty.add(l.mesh);
    }
    for (const mv of this.movers) {
      if (!all && mv.body.isSleeping()) continue;
      const t = mv.body.translation(), r = mv.body.rotation();
      mv.obj.matrix.compose(new THREE.Vector3(t.x, t.y, t.z), new THREE.Quaternion(r.x, r.y, r.z, r.w), new THREE.Vector3(1, 1, 1));
    }
    for (const d of this.debris) {
      if (d.body.isSleeping()) continue;
      const t = d.body.translation(), r = d.body.rotation();
      this.m.compose(new THREE.Vector3(t.x, t.y, t.z), new THREE.Quaternion(r.x, r.y, r.z, r.w), d.part.slot >= 0 ? d.part.size : new THREE.Vector3(1, 1, 1));
      if (d.part.slot >= 0) { (d.part.obj as THREE.InstancedMesh).setMatrixAt(d.part.slot, this.m); dirty.add(d.part.obj as THREE.InstancedMesh); }
      else d.part.obj.matrix.copy(this.m);
    }
    for (const m of dirty) m.instanceMatrix.needsUpdate = true;
  }

  /** Crops flatten where the ground is disturbed; a post or pole whose ground is dug away (or buried) goes over. */
  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    this.crops.onSurfaceChanged(x0, z0, x1, z1);
    const wx0 = x0 * CELL - HALF, wx1 = x1 * CELL - HALF, wz0 = z0 * CELL - HALF, wz1 = z1 * CELL - HALF;
    for (const b of this.near((wx0 + wx1) / 2, (wz0 + wz1) / 2, Math.max(wx1 - wx0, wz1 - wz0) / 2 + 8).slice()) {
      if (b.broken) continue;
      for (const p of b.probes) {
        if (p.x < wx0 - 0.5 || p.x > wx1 + 0.5 || p.z < wz0 - 0.5 || p.z > wz1 + 0.5) continue;
        const h = this.terrain.heightAt(p.x, p.z);
        if (h < p.y - 0.35 || h > p.y + 0.8) {
          const a = hash2(Math.round(p.x * 10), Math.round(p.z * 10)) * Math.PI * 2;
          this.breakPiece(b, Math.cos(a), Math.sin(a), 0.2);
          break;
        }
      }
    }
  }
}

export { ROAD_HALF };
