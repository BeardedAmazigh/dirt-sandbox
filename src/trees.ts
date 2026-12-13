import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { Terrain, HALF, CELL } from './terrain';
import { MAP_HALF, surfaceAt, fertile, riverAt } from './mapgen';
import { LAYER_OUTLINE } from './render';
import { fbm, rng, hash2 } from './noise';
import { GROUPS_EXTRA } from './groups';
import type { Vegetation } from './vegetation';

/**
 * Trees: three low-poly species, each in a few shapes, drawn as instanced meshes with a
 * detailed and a distant level of detail. Every tree on the map has a trunk collider; the
 * bucket, the machine or a rolling boulder knocks it over, and it falls as a rigid body
 * (heavy trunk, light crown) that can then be pushed around or driven over.
 */

type Species = 'pine' | 'broad' | 'birch';

/** Dimensions at scale 1 (m). */
const DIM: Record<Species, { trunkR: number; trunkH: number; crownY: number; crownR: number; crownH: number; top: number }> = {
  pine: { trunkR: 0.24, trunkH: 9.5, crownY: 5.6, crownR: 2.0, crownH: 8.0, top: 10.2 },
  broad: { trunkR: 0.3, trunkH: 4.2, crownY: 5.6, crownR: 2.7, crownH: 4.6, top: 8.0 },
  birch: { trunkR: 0.17, trunkH: 8.0, crownY: 6.4, crownR: 1.5, crownH: 4.6, top: 9.0 },
};

const VARIANTS = 3;

// ---------------------------------------------------------------- geometry

function paint(g: THREE.BufferGeometry, f: (x: number, y: number, z: number, ny: number, out: THREE.Color) => void) {
  const ni = g.index ? g.toNonIndexed() : g;
  ni.computeVertexNormals();
  const p = ni.getAttribute('position') as THREE.BufferAttribute;
  const n = ni.getAttribute('normal') as THREE.BufferAttribute;
  const col = new Float32Array(p.count * 3);
  const c = new THREE.Color();
  for (let i = 0; i < p.count; i++) {
    f(p.getX(i), p.getY(i), p.getZ(i), n.getY(i), c);
    col[i * 3] = c.r; col[i * 3 + 1] = c.g; col[i * 3 + 2] = c.b;
  }
  ni.setAttribute('color', new THREE.BufferAttribute(col, 3));
  for (const k of Object.keys(ni.attributes)) if (k !== 'position' && k !== 'normal' && k !== 'color') ni.deleteAttribute(k);
  return ni;
}

/** Push each vertex in or out by a random amount, keeping shared vertices together. */
function lumpy(g: THREE.BufferGeometry, r: () => number, amount: number, sx = 1, sy = 1, sz = 1) {
  const p = g.getAttribute('position') as THREE.BufferAttribute;
  const seen = new Map<string, number>();
  for (let i = 0; i < p.count; i++) {
    const key = `${p.getX(i).toFixed(3)},${p.getY(i).toFixed(3)},${p.getZ(i).toFixed(3)}`;
    let k = seen.get(key);
    if (k === undefined) { k = 1 + (r() * 2 - 1) * amount; seen.set(key, k); }
    p.setXYZ(i, p.getX(i) * k * sx, p.getY(i) * k * sy, p.getZ(i) * k * sz);
  }
  return g;
}

const BARK = new THREE.Color('#7a4a26'), BARK_D = new THREE.Color('#5c3519');
const PINE_D = new THREE.Color('#1f5634'), PINE_L = new THREE.Color('#3f9150');
const LEAF_D = new THREE.Color('#2f6b2c'), LEAF_L = new THREE.Color('#77b347');
const BIRCH_W = new THREE.Color('#ece7da'), BIRCH_K = new THREE.Color('#3a3530');
const BIRCH_D = new THREE.Color('#5f9a3a'), BIRCH_L = new THREE.Color('#a6cf5c');

function trunk(rBot: number, rTop: number, h: number, seg = 6) {
  const g = new THREE.CylinderGeometry(rTop, rBot, h, seg, 3);
  g.translate(0, h / 2 - 0.15, 0);
  return paint(g, (_x, y, _z, _ny, c) => c.copy(BARK).lerp(BARK_D, THREE.MathUtils.clamp(0.6 - y * 0.15, 0, 1)));
}

function pine(seed: number, far: boolean) {
  const r = rng(seed);
  const d = DIM.pine;
  const parts: THREE.BufferGeometry[] = [];
  if (far) {
    const c = new THREE.ConeGeometry(d.crownR, d.crownH + 1, 7, 1);
    c.translate(0, 1.6 + (d.crownH + 1) / 2, 0);
    parts.push(paint(c, (_x, y, _z, _ny, col) => col.copy(PINE_D).lerp(PINE_L, THREE.MathUtils.clamp((y - 2) / 9, 0, 1))));
    parts.push(trunk(d.trunkR, d.trunkR * 0.8, 2.2, 5));
    return mergeGeometries(parts)!;
  }
  parts.push(trunk(d.trunkR, 0.05, d.trunkH, 7));
  const tiers = 6;
  for (let t = 0; t < tiers; t++) {
    const f = t / (tiers - 1);
    const radius = THREE.MathUtils.lerp(d.crownR, 0.5, f) * (0.9 + r() * 0.2);
    const height = THREE.MathUtils.lerp(2.3, 1.4, f);
    const cone = new THREE.ConeGeometry(radius, height, 8, 2, true);
    const p = cone.getAttribute('position') as THREE.BufferAttribute;
    for (let i = 0; i < p.count; i++) {
      if (p.getY(i) < -height * 0.4) { // droop and ruffle the skirt
        p.setY(i, p.getY(i) - 0.2 - r() * 0.35);
        p.setX(i, p.getX(i) * (0.85 + r() * 0.35));
        p.setZ(i, p.getZ(i) * (0.85 + r() * 0.35));
      }
    }
    cone.rotateY(r() * Math.PI);
    cone.rotateX((r() - 0.5) * 0.08); cone.rotateZ((r() - 0.5) * 0.08);
    cone.translate(0, 2.3 + t * 1.32, 0);
    const y0 = 2.3 + t * 1.32 - height / 2, y1 = y0 + height;
    parts.push(paint(cone, (_x, y, _z, ny, c) => {
      const up = THREE.MathUtils.clamp((y - y0) / (y1 - y0), 0, 1);
      c.copy(PINE_D).lerp(PINE_L, up * 0.75 + (ny > 0.3 ? 0.15 : 0) + f * 0.1);
    }));
  }
  const g = mergeGeometries(parts)!;
  return g;
}

/**
 * A crown of many clumps of leaves: one in the middle, the rest scattered through an ellipsoid
 * (more towards its surface), so the outline is broken and cauliflower-like, not a ball.
 */
function crown(r: () => number, n: number, cy: number, rx: number, ry: number, size: number, dark: THREE.Color, light: THREE.Color, fine: number, flatBottom = 0.3) {
  const parts: THREE.BufferGeometry[] = [];
  for (let b = 0; b < n; b++) {
    let x = 0, y = 0, z = 0;
    if (b > 0) {
      const u = r() * Math.PI * 2, v = Math.acos(THREE.MathUtils.lerp(-1 + flatBottom, 1, r()));
      const k = 0.55 + Math.sqrt(r()) * 0.45;
      x = Math.sin(v) * Math.cos(u) * rx * k; z = Math.sin(v) * Math.sin(u) * rx * k; y = Math.cos(v) * ry * k;
    }
    const s = size * (b === 0 ? 1.35 : 0.7 + r() * 0.5) * (1 - Math.max(0, y / ry) * 0.25);
    const g = lumpy(new THREE.IcosahedronGeometry(s, b < fine ? 1 : 0), r, b < fine ? 0.16 : 0.12, 1, 0.82, 1);
    g.rotateY(r() * 3); g.translate(x, cy + y, z);
    const shade = r() * 0.25 - 0.1;
    parts.push(paint(g, (_x, py, _z, ny, c) => {
      c.copy(dark).lerp(light, THREE.MathUtils.clamp(0.35 + ny * 0.4 + (py - cy) / (ry * 4) + shade, 0, 1));
    }));
  }
  return parts;
}

function bough(len: number, r0: number, tilt: number, yaw: number, y: number, parts: THREE.BufferGeometry[]) {
  const b = new THREE.CylinderGeometry(r0 * 0.45, r0, len, 5);
  b.translate(0, len / 2, 0);
  b.rotateZ(tilt);
  b.rotateY(yaw);
  b.translate(0, y, 0);
  parts.push(paint(b, (_x, py, _z, _ny, c) => c.copy(BARK).lerp(BARK_D, THREE.MathUtils.clamp(0.4 - py * 0.05, 0, 1))));
}

function broadleaf(seed: number, far: boolean) {
  const r = rng(seed);
  const d = DIM.broad;
  const parts: THREE.BufferGeometry[] = [trunk(d.trunkR, d.trunkR * 0.6, d.trunkH, far ? 5 : 7)];
  if (far) {
    const g = lumpy(new THREE.IcosahedronGeometry(d.crownR, 0), r, 0.12, 1, 0.85, 1);
    g.translate(0, d.crownY, 0);
    parts.push(paint(g, (_x, _y, _z, ny, c) => c.copy(LEAF_D).lerp(LEAF_L, 0.4 + ny * 0.4)));
    return mergeGeometries(parts)!;
  }
  // Three shapes: a broad spreading oak, a taller rounded lime, and a lopsided two-lobed one.
  const kind = seed % 3;
  const nb = kind === 0 ? 5 : 4;
  for (let k = 0; k < nb; k++) bough(kind === 0 ? 2.6 : 2.0, 0.14, 0.55 + r() * 0.35, (k / nb) * Math.PI * 2 + r() * 0.6, d.trunkH - 1.6 - r() * 0.6, parts);
  if (kind === 0) parts.push(...crown(r, 15, d.crownY - 0.2, 3.0, 1.9, 1.05, LEAF_D, LEAF_L, 3, 0.5));
  else if (kind === 1) parts.push(...crown(r, 14, d.crownY + 0.4, 2.2, 2.6, 1.0, LEAF_D, LEAF_L, 3, 0.4));
  else {
    parts.push(...crown(r, 9, d.crownY + 0.3, 2.0, 1.8, 1.0, LEAF_D, LEAF_L, 2, 0.4).map((g) => g.translate(0.9, 0, 0.3)));
    parts.push(...crown(r, 7, d.crownY - 0.5, 1.7, 1.5, 0.95, LEAF_D, LEAF_L, 1, 0.4).map((g) => g.translate(-1.2, 0, -0.5)));
  }
  return mergeGeometries(parts)!;
}

function birch(seed: number, far: boolean) {
  const r = rng(seed);
  const d = DIM.birch;
  const t = new THREE.CylinderGeometry(0.06, d.trunkR, d.trunkH, far ? 5 : 6, far ? 1 : 7);
  t.translate(0, d.trunkH / 2 - 0.15, 0);
  const bands = Array.from({ length: 12 }, () => r());
  const parts: THREE.BufferGeometry[] = [paint(t, (x, y, z, _ny, c) => {
    const k = Math.floor((y + 0.15) / (d.trunkH / 7));
    const dark = bands[k % 12] > 0.62 && Math.atan2(z, x) > (bands[(k + 3) % 12] - 0.5) * 4;
    c.copy(dark ? BIRCH_K : BIRCH_W);
  })];
  if (far) {
    const g = lumpy(new THREE.IcosahedronGeometry(d.crownR, 0), r, 0.12, 1, 1.5, 1);
    g.translate(0, d.crownY, 0);
    parts.push(paint(g, (_x, _y, _z, ny, c) => c.copy(BIRCH_D).lerp(BIRCH_L, 0.4 + ny * 0.4)));
    return mergeGeometries(parts)!;
  }
  // Light, open crown hanging off the upper half of the stem.
  for (let k = 0; k < 4; k++) bough(1.5, 0.06, 0.7 + r() * 0.3, k * 1.7 + r(), d.trunkH * (0.45 + k * 0.1), parts);
  parts.push(...crown(r, 11, d.crownY - 0.4, 1.35, 2.4, 0.72, BIRCH_D, BIRCH_L, 2, 0.2));
  return mergeGeometries(parts)!;
}

const BUILD: Record<Species, (seed: number, far: boolean) => THREE.BufferGeometry> = { pine, broad: broadleaf, birch };
const SPECIES: Species[] = ['pine', 'broad', 'birch'];

// ---------------------------------------------------------------- forest

interface Tree {
  x: number; z: number; base: number; yaw: number; s: number;
  species: number; variant: number; tint: THREE.Color;
  /** Standing trunk collider (null outside the map, or once fallen). */
  collider: RAPIER.Collider | null;
  body: RAPIER.RigidBody | null;
  fallen: boolean;
  /** Slot in its mesh, and which tier (0 near with shadows, 1 near, 2 far, 3 distant). */
  slot: number;
  tier: number;
}

const NEAR = 80;
const SHADOW = 48;
/** Beyond this, the coarsest models (only the scenery past the mountains, mostly). */
const LO = 160;
const CELLW = 16;

export interface TreeHitters {
  /** Whether the bucket's steel reaches into a vertical cylinder. */
  bucketTouches(x: number, z: number, r: number, y0: number, y1: number): boolean;
  /** Bucket position (world) now, for its motion. */
  bucketPos(out: THREE.Vector3): THREE.Vector3;
  /** The machine's rigid body (hull, tracks, house). */
  body: RAPIER.RigidBody;
  swingSpeed: number;
}

export class Forest {
  trees: Tree[] = [];
  /** Detailed, casting shadows (close), detailed, and distant meshes per species/variant. */
  private nearS: THREE.InstancedMesh[] = [];
  private near: THREE.InstancedMesh[] = [];
  private far: THREE.InstancedMesh[] = [];
  private lo: THREE.InstancedMesh[] = [];
  private grid = new Map<number, number[]>();
  private m = new THREE.Matrix4();
  private q = new THREE.Quaternion();
  private v = new THREE.Vector3();
  private sc = new THREE.Vector3();
  private lodAt = new THREE.Vector3(1e9, 0, 0);
  private lodTimer = 0;
  private falling: Tree[] = [];
  private prevBucket = new Map<TreeHitters, THREE.Vector3>();
  private bucketVel = new THREE.Vector3();
  private fixedBody: RAPIER.RigidBody;
  knocked = 0;

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain, veg?: Vegetation | null) {
    // With the loaded models, colliders and felling follow their measured sizes.
    const loaded = (sp: Species, v: number, far: boolean, lo = false) => veg?.geo.get(`${sp}${v}${lo ? '_lo' : far ? '_far' : ''}`);
    const useVeg = !!veg && SPECIES.every((sp) => veg.dims[sp] && [0, 1, 2].every((v) => loaded(sp, v, false) && loaded(sp, v, true)));
    if (useVeg) for (const sp of SPECIES) Object.assign(DIM[sp], veg!.dims[sp]);
    this.fixedBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
    const r = rng(42);
    const tints = ['#ffffff', '#e3efd2', '#f6f3d8', '#d3e4cc', '#fff3d6', '#e9f5e0', '#f0e6c8', '#cfdcc6'].map((c) => new THREE.Color(c));
    const add = (x: number, z: number, inMap: boolean) => {
      const surf = inMap ? terrain.heightAt(x, z) : surfaceAt(x, z);
      const e = 1.2;
      const sl = inMap
        ? Math.hypot(terrain.heightAt(x + e, z) - terrain.heightAt(x - e, z), terrain.heightAt(x, z + e) - terrain.heightAt(x, z - e)) / (2 * e)
        : Math.hypot(surfaceAt(x + e, z) - surfaceAt(x - e, z), surfaceAt(x, z + e) - surfaceAt(x, z - e)) / (2 * e);
      if (!fertile(x, z, surf, sl)) return;
      if (inMap && terrain.rockAt(x, z) > surf - 0.25) return; // roots need soil
      // Species: pines on the heights and in the north, broadleaf in the lowlands, birch near water.
      const riv = Math.abs(riverAt(x, z).sd);
      const pPine = THREE.MathUtils.clamp(0.35 + (surf - 4) * 0.04 + fbm(x * 0.01 + 7, z * 0.01, 2) * 0.5, 0.05, 0.95);
      const pBirch = riv < 30 ? 0.45 : 0.12;
      const u = r();
      const species = u < pBirch ? 2 : r() < pPine ? 0 : 1;
      const s = (species === 2 ? 0.8 : 0.75) + r() * 0.55;
      this.trees.push({
        x, z, base: surf, yaw: r() * Math.PI * 2, s, species, variant: Math.floor(r() * VARIANTS),
        tint: tints[Math.floor(r() * tints.length)], collider: null, body: null, fallen: false, slot: -1, tier: 2,
      });
    };
    // In the map: forests where the density field is high, scattered trees elsewhere.
    for (let gz = -MAP_HALF + 2; gz < MAP_HALF - 2; gz += 3.6) {
      for (let gx = -MAP_HALF + 2; gx < MAP_HALF - 2; gx += 3.6) {
        const x = gx + (r() - 0.5) * 3.2, z = gz + (r() - 0.5) * 3.2;
        if (Math.hypot(x - 4, z - 6) < 30) continue; // keep the start site clear
        const dens = fbm(x * 0.018 + 9, z * 0.018 - 4, 3);
        if (dens > 0.1 ? r() < 0.55 : r() < 0.015) add(x, z, true);
      }
    }
    // Beyond the mountains: scenery only.
    for (let i = 0; i < 9000; i++) {
      const x = (r() * 2 - 1) * 700, z = (r() * 2 - 1) * 700;
      if (Math.abs(x) < MAP_HALF + 4 && Math.abs(z) < MAP_HALF + 4) continue;
      if (fbm(x * 0.012 + 9, z * 0.012 - 4, 3) < -0.05) continue;
      add(x, z, false);
    }

    for (let ti = 0; ti < this.trees.length; ti++) {
      const t = this.trees[ti];
      if (Math.abs(t.x) < HALF - 1 && Math.abs(t.z) < HALF - 1) {
        const d = DIM[SPECIES[t.species]];
        // Trunk collider up into the crown, where the arm or the house would meet it.
        const hh = Math.min(d.trunkH, 6) * t.s * 0.5;
        t.collider = world.createCollider(
          RAPIER.ColliderDesc.cylinder(hh, d.trunkR * t.s).setTranslation(t.x, t.base + hh, t.z)
            .setCollisionGroups(GROUPS_EXTRA.prop).setFriction(0.8)
            .setActiveHooks(RAPIER.ActiveHooks.FILTER_CONTACT_PAIRS),
          this.fixedBody,
        );
        this.byCollider.set(t.collider.handle, t);
        const key = this.cellKey(t.x, t.z);
        let list = this.grid.get(key);
        if (!list) { list = []; this.grid.set(key, list); }
        list.push(ti);
      }
    }

    const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.85, flatShading: true });
    const counts = new Array(SPECIES.length * VARIANTS).fill(0);
    for (const t of this.trees) counts[t.species * VARIANTS + t.variant]++;
    for (let sp = 0; sp < SPECIES.length; sp++) {
      for (let v = 0; v < VARIANTS; v++) {
        const k = sp * VARIANTS + v, cap = Math.max(1, counts[k]);
        const seed = 1000 + sp * 31 + v * 7;
        const detailed = useVeg ? loaded(SPECIES[sp], v, false)! : BUILD[SPECIES[sp]](seed, false);
        const sm = new THREE.InstancedMesh(detailed, mat, cap);
        const nm = new THREE.InstancedMesh(detailed, mat, cap);
        const farGeo = useVeg ? loaded(SPECIES[sp], v, true)! : BUILD[SPECIES[sp]](seed, true);
        const fm = new THREE.InstancedMesh(farGeo, mat, cap);
        const lm = new THREE.InstancedMesh((useVeg && loaded(SPECIES[sp], v, true, true)) || farGeo, mat, cap);
        sm.castShadow = sm.receiveShadow = true;
        nm.receiveShadow = true;
        fm.receiveShadow = true;
        for (const im of [sm, nm, fm, lm]) {
          im.count = 0;
          im.layers.enable(LAYER_OUTLINE);
          im.frustumCulled = false;
          im.setColorAt(0, new THREE.Color(1, 1, 1));
          scene.add(im);
        }
        this.nearS.push(sm); this.near.push(nm); this.far.push(fm); this.lo.push(lm);
      }
    }
  }

  private cellKey(x: number, z: number) {
    return (Math.floor((x + 1000) / CELLW) << 12) | Math.floor((z + 1000) / CELLW);
  }

  private matrixOf(t: Tree, out: THREE.Matrix4) {
    this.sc.set(t.s, t.s, t.s);
    if (t.body) {
      const p = t.body.translation(), q = t.body.rotation();
      return out.compose(this.v.set(p.x, p.y, p.z), this.q.set(q.x, q.y, q.z, q.w), this.sc);
    }
    this.q.setFromAxisAngle(UP, t.yaw);
    return out.compose(this.v.set(t.x, t.base - 0.12, t.z), this.q, this.sc);
  }

  /** Redistribute trees between the detailed and the distant meshes around the viewer. */
  private relod(view: THREE.Vector3) {
    this.lodAt.copy(view);
    const tiers = [this.nearS, this.near, this.far, this.lo];
    const n = tiers.map((t) => t.map(() => 0));
    for (const t of this.trees) {
      const k = t.species * VARIANTS + t.variant;
      const d = Math.hypot(t.x - view.x, t.z - view.z);
      const tier = t.body !== null || d < SHADOW ? 0 : d < NEAR ? 1 : d < LO ? 2 : 3;
      const im = tiers[tier][k];
      const slot = n[tier][k]++;
      im.setMatrixAt(slot, this.matrixOf(t, this.m));
      im.setColorAt(slot, t.tint);
      t.slot = slot; t.tier = tier;
    }
    tiers.forEach((list, ti) => list.forEach((im, k) => {
      im.count = n[ti][k]; im.instanceMatrix.needsUpdate = true; if (im.instanceColor) im.instanceColor.needsUpdate = true;
    }));
  }

  private meshOf(t: Tree) { return [this.nearS, this.near, this.far, this.lo][t.tier][t.species * VARIANTS + t.variant]; }

  private hidden = new Set<Tree>();

  /** Trees whose crown is between the camera and what it looks at are left out, so they never block the view. */
  private unblock(cam: THREE.Vector3, view: THREE.Vector3) {
    const now = new Set<Tree>();
    const dx = view.x - cam.x, dy = view.y - cam.y, dz = view.z - cam.z;
    const len2 = dx * dx + dy * dy + dz * dz;
    const L = Math.sqrt(len2), steps = Math.ceil(L / 10);
    const seen = new Set<number>();
    for (let k = 0; k <= steps; k++) {
      const f = k / Math.max(steps, 1);
      const cx = Math.floor((cam.x + dx * f + 1000) / CELLW), cz = Math.floor((cam.z + dz * f + 1000) / CELLW);
      for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) {
        const key = ((cx + a) << 12) | (cz + b);
        if (seen.has(key)) continue;
        seen.add(key);
        for (const idx of this.grid.get(key) ?? []) {
          const t = this.trees[idx];
          if (t.fallen || t.tier >= 2) continue;
          const d = DIM[SPECIES[t.species]];
          const px = t.x - cam.x, py = t.base + d.crownY * t.s - cam.y, pz = t.z - cam.z;
          const u = (px * dx + py * dy + pz * dz) / len2;
          if (u < -0.05 || u > 0.9) continue;
          const qx = px - dx * u, qy = py - dy * u, qz = pz - dz * u;
          const rr = d.crownR * t.s + 1.0;
          if (qx * qx + qz * qz < rr * rr && Math.abs(qy) < d.crownH * t.s * 0.5 + 1.5) now.add(t);
        }
      }
    }
    const zero = ZERO;
    for (const t of now) if (!this.hidden.has(t)) { const im = this.meshOf(t); im.setMatrixAt(t.slot, zero); im.instanceMatrix.needsUpdate = true; }
    for (const t of this.hidden) if (!now.has(t)) { const im = this.meshOf(t); im.setMatrixAt(t.slot, this.matrixOf(t, this.m)); im.instanceMatrix.needsUpdate = true; }
    this.hidden = now;
  }

  /** Per frame: level of detail, view blockers, and falling trees follow their bodies. */
  update(dt: number, view: THREE.Vector3, cam?: THREE.Vector3) {
    this.lodTimer -= dt;
    if (this.lodTimer <= 0 && this.lodAt.distanceTo(view) > 6) { this.relod(view); this.hidden.clear(); this.lodTimer = 0.3; }
    if (cam) this.unblock(cam, view);
    let any = false;
    for (let i = this.falling.length - 1; i >= 0; i--) {
      const t = this.falling[i];
      if (!t.body || t.tier !== 0) continue;
      const im = this.meshOf(t);
      im.setMatrixAt(t.slot, this.matrixOf(t, this.m));
      im.instanceMatrix.needsUpdate = true;
      any = true;
      if (t.body.isSleeping()) this.falling.splice(i, 1);
    }
    void any;
  }

  /** Per physics step: knock over trees the machine pushes into. */
  /** Knock down trees the machines hit. */
  /** Standing trees by their trunk collider. */
  private byCollider = new Map<number, Tree>();
  /** Machines' motion as the physics step starts (by body handle). */
  private motion = new Map<number, { vx: number; vz: number; mass: number }>();
  /** Trees a machine is driving through this step, and the machine. */
  private smashed = new Map<Tree, number>();
  /** Trunks just snapped by a machine driving through: they don't catch on it for a moment. */
  private passing = new Map<number, { body: number; until: number }>();
  private stepNo = 0;

  /** Work to snap a standing trunk (J), growing with its section: ~40 kJ for a 30 cm trunk. */
  private breakWork(t: Tree) {
    const r = DIM[SPECIES[t.species]].trunkR * t.s;
    return 1.5e6 * r * r * r;
  }

  /**
   * Before the physics step: each machine's motion, for the contact filter below. A machine
   * driven into a trunk with more than the work it takes to snap it goes on through: the trunk
   * puts up no wall for it (no contact impulse), the tree goes over, and the machine loses the
   * energy it took. One too slow or too light to snap it meets it as a wall, and pushes it over
   * only by leaning on it.
   */
  beforeStep(hitters: TreeHitters[]) {
    this.motion.clear();
    for (const h of hitters) {
      const v = h.body.linvel();
      this.motion.set(h.body.handle, { vx: v.x, vz: v.z, mass: h.body.mass() });
    }
  }

  readonly hooks: RAPIER.PhysicsHooks = {
    filterContactPair: (c1, c2, b1, b2) => {
      const pass = this.passing.get(c1) ?? this.passing.get(c2);
      if (pass) return pass.body === b1 || pass.body === b2 ? RAPIER.SolverFlags.EMPTY : RAPIER.SolverFlags.COMPUTE_IMPULSE;
      let t = this.byCollider.get(c1), other = b2;
      if (!t) { t = this.byCollider.get(c2); other = b1; }
      if (!t || t.fallen) return RAPIER.SolverFlags.COMPUTE_IMPULSE;
      const m = this.motion.get(other);
      if (!m) return RAPIER.SolverFlags.COMPUTE_IMPULSE;
      const energy = 0.5 * m.mass * (m.vx * m.vx + m.vz * m.vz);
      if (energy < 1.3 * this.breakWork(t)) return RAPIER.SolverFlags.COMPUTE_IMPULSE;
      this.smashed.set(t, other);
      return RAPIER.SolverFlags.EMPTY;
    },
    filterIntersectionPair: () => true,
  };

  step(dt: number, hitters: TreeHitters[]) {
    // Trees driven through this step: over they go, and the machine pays the work of snapping them.
    for (const [t, handle] of this.smashed) {
      const h = hitters.find((x) => x.body.handle === handle), m = this.motion.get(handle);
      if (!h || !m || t.fallen) continue;
      this.fell(t, m.vx, m.vz, { speed: Math.hypot(m.vx, m.vz), body: handle });
      const v = h.body.linvel(), v2 = v.x * v.x + v.z * v.z;
      if (v2 > 1e-6) {
        const k = Math.sqrt(Math.max(0, v2 - (2 * this.breakWork(t)) / m.mass) / v2);
        h.body.setLinvel({ x: v.x * k, y: v.y, z: v.z * k }, true);
      }
    }
    this.smashed.clear();
    this.stepNo++;
    for (const [c, p] of this.passing) if (p.until < this.stepNo) this.passing.delete(c);
    for (const h of hitters) this.stepOne(dt, h);
  }



  private stepOne(dt: number, h: TreeHitters) {
    const bp = h.bucketPos(this.v);
    let prev = this.prevBucket.get(h);
    if (!prev) { prev = bp.clone(); this.prevBucket.set(h, prev); }
    this.bucketVel.copy(bp).sub(prev).divideScalar(Math.max(dt, 1e-4));
    prev.copy(bp);
    const mp = h.body.translation(), mv = h.body.linvel();
    const machineMoving = Math.hypot(mv.x, mv.z) > 0.2 || Math.abs(h.swingSpeed) > 0.12;
    const cx = Math.floor((mp.x + 1000) / CELLW), cz = Math.floor((mp.z + 1000) / CELLW);
    for (let dz = -1; dz <= 1; dz++) for (let dx = -1; dx <= 1; dx++) {
      const list = this.grid.get(((cx + dx) << 12) | (cz + dz));
      if (!list) continue;
      for (const idx of list) {
        const t = this.trees[idx];
        if (t.fallen || !t.collider) continue;
        if (Math.hypot(t.x - mp.x, t.z - mp.z) > 14) continue;
        const d = DIM[SPECIES[t.species]];
        // The bucket's steel (its real shape) swung or pushed into the trunk.
        const bv = this.bucketVel;
        if (Math.hypot(bv.x, bv.z) > 0.15 && Math.hypot(t.x - bp.x, t.z - bp.z) < 3.5
          && h.bucketTouches(t.x, t.z, d.trunkR * t.s + 0.05, t.base, t.base + d.top * t.s)) {
          this.fell(t, bv.x, bv.z);
          continue;
        }
        // The machine itself (tracks, hull, house) driven or swung into it.
        let hit = false;
        for (let c = 0; c < h.body.numColliders() && !hit; c++) {
          this.world.contactPair(t.collider, h.body.collider(c), (m) => { if (m.numContacts() > 0) hit = true; });
        }
        if (hit && machineMoving) {
          this.fell(t, t.x - mp.x + mv.x, t.z - mp.z + mv.z);
          continue;
        }
        // A boulder or a falling log crashing into it.
        let vx = 0, vz = 0, crash = false;
        this.world.contactPairsWith(t.collider, (o) => {
          const b = o.parent();
          if (!b || !b.isDynamic() || b.handle === h.body.handle) return;
          const v = b.linvel();
          if (Math.hypot(v.x, v.y, v.z) > 1.5) { crash = true; vx = v.x; vz = v.z; }
        });
        if (crash) this.fell(t, vx, vz);
      }
    }
  }

  /** Topple a standing tree towards (dx, dz). */
  fell(t: Tree, dx: number, dz: number, crash?: { speed: number; body: number }) {
    if (t.fallen || !t.collider) return;
    t.fallen = true;
    this.knocked++;
    this.byCollider.delete(t.collider.handle);
    this.world.removeCollider(t.collider, false);
    t.collider = null;
    let l = Math.hypot(dx, dz);
    if (l < 1e-3) { const a = hash2(t.x * 10, t.z * 10) * Math.PI * 2; dx = Math.cos(a); dz = Math.sin(a); l = 1; }
    dx /= l; dz /= l;
    const d = DIM[SPECIES[t.species]], s = t.s;
    const rot = new THREE.Quaternion().setFromAxisAngle(UP, t.yaw);
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(t.x, t.base - 0.1, t.z).setRotation(rot)
        .setLinearDamping(0.15).setAngularDamping(0.6),
    );
    const th = d.trunkH * s * 0.5;
    const log = this.world.createCollider(
      RAPIER.ColliderDesc.cylinder(th, d.trunkR * s * 0.85).setTranslation(0, th, 0).setDensity(650).setFriction(0.9)
        .setCollisionGroups(GROUPS_EXTRA.prop).setActiveHooks(RAPIER.ActiveHooks.FILTER_CONTACT_PAIRS), body,
    );
    const crown = t.species === 0
      ? RAPIER.ColliderDesc.cone(d.crownH * s * 0.5, d.crownR * s * 0.8)
      : RAPIER.ColliderDesc.ball(d.crownR * s * 0.75);
    this.world.createCollider(
      crown.setTranslation(0, d.crownY * s, 0).setDensity(45).setFriction(0.7).setCollisionGroups(GROUPS_EXTRA.foliage), body,
    );
    // Starts to tip away from the push; gravity does the rest. Driven through, the trunk snaps at
    // the bumper and is flung over ahead of the machine, which passes over the stump and the butt
    // for a moment without catching on them.
    const kick = crash ? crash.speed : 0;
    const tip = 0.55 + kick / Math.max(1, th);
    body.setAngvel({ x: dz * tip, y: 0, z: -dx * tip }, true);
    body.setLinvel({ x: dx * (0.4 + 0.6 * kick), y: 0, z: dz * (0.4 + 0.6 * kick) }, true);
    if (crash) this.passing.set(log.handle, { body: crash.body, until: this.stepNo + 60 });
    t.body = body;
    this.falling.push(t);
    this.lodAt.set(1e9, 0, 0); // fallen trees always draw detailed
  }

  /** Trees whose ground was dug out from under them, or buried, fall. */
  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const wx0 = x0 * CELL - HALF, wx1 = x1 * CELL - HALF, wz0 = z0 * CELL - HALF, wz1 = z1 * CELL - HALF;
    for (let cz = Math.floor((wz0 + 1000) / CELLW); cz <= Math.floor((wz1 + 1000) / CELLW); cz++) {
      for (let cx = Math.floor((wx0 + 1000) / CELLW); cx <= Math.floor((wx1 + 1000) / CELLW); cx++) {
        const list = this.grid.get((cx << 12) | cz);
        if (!list) continue;
        for (const idx of list) {
          const t = this.trees[idx];
          if (t.fallen || t.x < wx0 || t.x > wx1 || t.z < wz0 || t.z > wz1) continue;
          const h = this.terrain.heightAt(t.x, t.z);
          if (t.base - h > 0.5) {
            // Undermined: falls into the hole.
            const e = 1;
            this.fell(t, this.terrain.heightAt(t.x - e, t.z) - this.terrain.heightAt(t.x + e, t.z),
              this.terrain.heightAt(t.x, t.z - e) - this.terrain.heightAt(t.x, t.z + e));
          }
        }
      }
    }
  }
}

const UP = new THREE.Vector3(0, 1, 0);
const ZERO = new THREE.Matrix4().makeScale(0, 0, 0);
