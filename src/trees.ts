import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { Terrain, HALF, CELL } from './terrain';
import { MAP_HALF, surfaceAt, fertile, riverAt, heathAt, oldForestAt } from './mapgen';
import { LAYER_OUTLINE } from './render';
import { fbm, rng, hash2 } from './noise';
import { GROUPS_EXTRA } from './groups';
import type { Vegetation } from './vegetation';
import { takePropLoads } from './propLoad';
import { breakFace, clipModel, trunkProfile, woodMaterial, Chips } from './woodcut';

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
  fallen: boolean;
  /** Push the trunk has taken beyond what it holds (N·s), for a machine leaning on it. */
  strain: number;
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
  /** Logs on the ground: the pieces of fallen trees, each its own body, and the stumps. */
  private pieces: Piece[] = [];
  private pieceByCollider = new Map<number, Piece>();
  private chips: Chips;
  private mat!: THREE.MeshStandardMaterial;
  private profiles = new Map<number, (y: number) => number>();
  private prevBucket = new Map<TreeHitters, THREE.Vector3>();
  private bucketVel = new THREE.Vector3();
  private fixedBody: RAPIER.RigidBody;
  knocked = 0;

  constructor(private scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain, veg?: Vegetation | null) {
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
      const heath = heathAt(x, z), old = oldForestAt(x, z);
      // Heath: scattered pines on the sand. Old forest: big broadleaf and pines, few birches.
      const species = heath > 0.4 ? 0 : u < pBirch * (1 - old) ? 2 : r() < pPine * (1 - 0.4 * old) ? 0 : 1;
      const s = (species === 2 ? 0.8 : 0.75) + r() * 0.55 + old * (0.25 + r() * 0.3);
      this.trees.push({
        x, z, base: surf, yaw: r() * Math.PI * 2, s, species, variant: Math.floor(r() * VARIANTS),
        tint: tints[Math.floor(r() * tints.length)], collider: null, fallen: false, strain: 0, slot: -1, tier: 2,
      });
    };
    // In the map: forests where the density field is high, scattered trees elsewhere.
    for (let gz = -MAP_HALF + 2; gz < MAP_HALF - 2; gz += 3.6) {
      for (let gx = -MAP_HALF + 2; gx < MAP_HALF - 2; gx += 3.6) {
        const x = gx + (r() - 0.5) * 3.2, z = gz + (r() - 0.5) * 3.2;
        if (Math.hypot(x - 4, z - 6) < 30) continue; // keep the start site clear
        const old = oldForestAt(x, z), heath = heathAt(x, z);
        const dens = fbm(x * 0.018 + 9, z * 0.018 - 4, 3) + old * 0.8 - heath * 0.6;
        if (dens > 0.1 ? r() < 0.55 + old * 0.3 : r() < 0.015 * (1 - heath * 0.5)) add(x, z, true);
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

    const mat = this.mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.85, flatShading: true });
    this.chips = new Chips(scene, (x, z) => terrain.heightAt(x, z));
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
    if (t.fallen) return out.copy(ZERO); // drawn as pieces now
    this.sc.set(t.s, t.s, t.s);
    this.q.setFromAxisAngle(UP, t.yaw);
    return out.compose(this.v.set(t.x, t.base - 0.12, t.z), this.q, this.sc);
  }

  /** How far round the viewer trees cast shadows (m; a graphics setting). */
  private shadowReach = SHADOW;
  setShadowReach(m: number) {
    if (m === this.shadowReach) return;
    this.shadowReach = m;
    this.lodAt.set(1e9, 0, 1e9); // redistribute at the next update
  }

  /** Redistribute trees between the detailed and the distant meshes around the viewer. */
  private relod(view: THREE.Vector3) {
    this.lodAt.copy(view);
    const tiers = [this.nearS, this.near, this.far, this.lo];
    const n = tiers.map((t) => t.map(() => 0));
    for (const t of this.trees) {
      const k = t.species * VARIANTS + t.variant;
      const d = Math.hypot(t.x - view.x, t.z - view.z);
      const tier = d < this.shadowReach ? 0 : d < NEAR ? 1 : d < LO ? 2 : 3;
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
    for (const pc of this.pieces) {
      if (!pc.body || pc.body.isSleeping()) continue;
      const p = pc.body.translation(), q = pc.body.rotation();
      pc.mesh.position.set(p.x, p.y, p.z);
      pc.mesh.quaternion.set(q.x, q.y, q.z, q.w);
    }
    this.chips.update(dt);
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

  /** Work to snap a standing trunk (J), growing with its section: ~70 kJ for a 30 cm trunk. */
  private breakWork(t: Tree) {
    const r = DIM[SPECIES[t.species]].trunkR * t.s;
    return 2.6e6 * r * r * r;
  }

  /** Steady push a standing trunk holds (N) before its roots give: ~30 kN for a 30 cm trunk, ~100 kN for 45 cm. */
  private holdForce(t: Tree) {
    const r = DIM[SPECIES[t.species]].trunkR * t.s;
    return 1.2e6 * r * r * r;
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
    this.breakLogs(dt);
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
          // Leaning on it takes a second or so; a hard swing snaps it at once.
          t.strain += this.holdForce(t) * dt * Math.min(6, Math.hypot(bv.x, bv.z) / 1.5);
          if (t.strain > this.holdForce(t) * 0.35) { this.fell(t, bv.x, bv.z); continue; }
        }
        // The machine itself (tracks, hull, house) driven or swung into it: the trunk holds a
        // steady push up to its strength, and goes over once the machine leans on it harder, for
        // long enough. A light machine can push all day.
        let imp = 0;
        for (let c = 0; c < h.body.numColliders(); c++) {
          this.world.contactPair(t.collider, h.body.collider(c), (m) => {
            for (let i = 0; i < m.numContacts(); i++) imp += m.contactImpulse(i);
          });
        }
        const hold = this.holdForce(t);
        if (imp > 0 && machineMoving) t.strain = Math.max(0, t.strain + imp - hold * dt);
        else t.strain *= 0.97;
        if (t.strain > hold * 0.35) {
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

  /** Topple a standing tree towards (dx, dz). Snapped by a push, it leaves a stump; undermined, it goes over roots and all. */
  fell(t: Tree, dx: number, dz: number, crash?: { speed: number; body: number }, uproot = false) {
    if (t.fallen || !t.collider) return;
    t.fallen = true;
    this.knocked++;
    this.byCollider.delete(t.collider.handle);
    this.world.removeCollider(t.collider, false);
    t.collider = null;
    const im = this.meshOf(t);
    if (t.slot >= 0 && t.slot < im.count) { im.setMatrixAt(t.slot, ZERO); im.instanceMatrix.needsUpdate = true; }
    let l = Math.hypot(dx, dz);
    if (l < 1e-3) { const a = hash2(t.x * 10, t.z * 10) * Math.PI * 2; dx = Math.cos(a); dz = Math.sin(a); l = 1; }
    dx /= l; dz /= l;
    const d = DIM[SPECIES[t.species]], s = t.s;
    const rot = new THREE.Quaternion().setFromAxisAngle(UP, t.yaw);
    const origin = new THREE.Vector3(t.x, t.base - 0.12, t.z);
    // Snapped trunks leave a stump with the torn end grain showing; the rest falls from there.
    const stump = uproot ? 0 : Math.min(0.45, d.trunkH * 0.15 * s) / s;
    if (stump > 0) {
      this.addPiece(t, 0, stump, origin, rot, null, false, true);
      this.chips.burst(new THREE.Vector3(t.x, t.base + stump * s, t.z), 14, 1);
    }
    const pc = this.addPiece(t, stump, d.top * 1.2, origin, rot, null, stump > 0, false);
    const body = pc.body!;
    // Starts to tip away from the push; gravity does the rest. Driven through, the trunk snaps at
    // the bumper and is flung over ahead of the machine, which passes over the stump and the butt
    // for a moment without catching on them.
    const th = d.trunkH * s * 0.5;
    const kick = crash ? crash.speed : 0;
    const tip = 0.55 + kick / Math.max(1, th);
    body.setAngvel({ x: dz * tip, y: 0, z: -dx * tip }, true);
    body.setLinvel({ x: dx * (0.4 + 0.6 * kick), y: 0, z: dz * (0.4 + 0.6 * kick) }, true);
    if (crash && pc.log) this.passing.set(pc.log.handle, { body: crash.body, until: this.stepNo + 60 });
  }

  private profileOf(t: Tree) {
    const k = t.species * VARIANTS + t.variant;
    let f = this.profiles.get(k);
    if (!f) {
      const d = DIM[SPECIES[t.species]];
      f = trunkProfile(this.nearS[k].geometry, d.trunkR, d.trunkH);
      this.profiles.set(k, f);
    }
    return f;
  }

  /**
   * One piece of a tree, the part of its model between heights y0 and y1 (at scale 1), posed
   * in the tree's frame: a body of its own with a log (and the crown, on the top piece) unless
   * it is the stump, and the torn end grain at either end where it broke.
   */
  private addPiece(t: Tree, y0: number, y1: number, pos: THREE.Vector3, rot: THREE.Quaternion,
    from: RAPIER.RigidBody | null, capLow: boolean, capHigh: boolean, isStump = capHigh && y0 === 0): Piece {
    const d = DIM[SPECIES[t.species]], s = t.s, k = t.species * VARIANTS + t.variant;
    const mesh = new THREE.Mesh(clipModel(this.nearS[k].geometry, y0, y1, t.tint), this.mat);
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.layers.enable(LAYER_OUTLINE);
    mesh.position.copy(pos); mesh.quaternion.copy(rot); mesh.scale.setScalar(s);
    const prof = this.profileOf(t), seed = (t.x * 13.1 + t.z * 7.7 + y0 * 31 + y1 * 17) | 0;
    for (const [y, up] of [[y0, false], [y1, true]] as const) {
      if (up ? !capHigh : !capLow) continue;
      const face = new THREE.Mesh(breakFace(prof(y) * 0.97, seed + (up ? 1 : 0)), woodMaterial());
      face.position.y = y;
      if (!up) face.rotation.x = Math.PI;
      face.castShadow = true;
      face.layers.enable(LAYER_OUTLINE);
      mesh.add(face);
    }
    this.scene.add(mesh);
    const pc: Piece = { t, y0, y1, body: null, log: null, mesh, strain: 0, quiet: 30, age: from ? 150 : 0 };
    this.pieces.push(pc);
    if (isStump) {
      mesh.matrixAutoUpdate = false; mesh.updateMatrix();
      return pc;
    }
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(pos.x, pos.y, pos.z).setRotation(rot)
        .setLinearDamping(from ? 0.5 : 0.15).setAngularDamping(from ? 3 : 0.6),
    );
    if (from) {
      const v = from.linvel(), w = from.angvel();
      body.setLinvel(v, true); body.setAngvel(w, true);
    }
    const ya = y0, yb = Math.min(y1, d.trunkH);
    if (yb - ya > 0.1) {
      const hh = (yb - ya) * s * 0.5, r = prof((ya + yb) / 2) * s * 0.9;
      pc.log = this.world.createCollider(
        RAPIER.ColliderDesc.cylinder(hh, Math.max(0.06, r)).setTranslation(0, (ya + yb) * 0.5 * s, 0).setDensity(650).setFriction(0.9)
          .setCollisionGroups(GROUPS_EXTRA.prop).setActiveHooks(RAPIER.ActiveHooks.FILTER_CONTACT_PAIRS), body,
      );
      this.pieceByCollider.set(pc.log.handle, pc);
    }
    if (y1 >= d.top) {
      const crown = t.species === 0
        ? RAPIER.ColliderDesc.cone(d.crownH * s * 0.5, d.crownR * s * 0.8)
        : RAPIER.ColliderDesc.ball(d.crownR * s * 0.75);
      this.world.createCollider(
        crown.setTranslation(0, d.crownY * s, 0).setDensity(45).setFriction(0.7).setCollisionGroups(GROUPS_EXTRA.foliage), body,
      );
    }
    pc.body = body;
    return pc;
  }

  /**
   * Logs on the ground snap under a heavy load or a hard blow: a machine driving over one, a
   * bucket or a blade striking it, a boulder landing on it. Each half is a log of its own, with
   * the torn end grain at the break, and can break again while it is long enough.
   */
  private breakLogs(dt: number) {
    const MIN = 1.1;
    // What the machines' wheels and tracks put on the logs: the log takes it, and bears it into the ground.
    const pressed = takePropLoads();
    for (const [h, l] of pressed) {
      const pc = this.pieceByCollider.get(h);
      if (!pc?.body) continue;
      pc.body.applyImpulseAtPoint({ x: -l.fx * dt, y: -l.fy * dt, z: -l.fz * dt }, { x: l.px / l.n, y: l.py / l.n, z: l.pz / l.n }, true);
    }
    for (let i = this.pieces.length - 1; i >= 0; i--) {
      const pc = this.pieces[i];
      if (!pc.body || !pc.log) continue;
      const load = pressed.get(pc.log.handle);
      if (pc.body.isSleeping() && !load) { pc.strain = 0; continue; }
      // Once down, a log rolls only as far as a rough round trunk would (Rapier has no rolling resistance).
      if (++pc.age === 150) { pc.body.setAngularDamping(3); pc.body.setLinearDamping(0.5); }
      if (pc.quiet > 0) { pc.quiet--; continue; }
      const t = pc.t, d = DIM[SPECIES[t.species]], s = t.s;
      const lo = pc.y0 + MIN / s, hi = Math.min(pc.y1, d.trunkH * 0.92) - MIN / s;
      if (hi <= lo) continue;
      // Loads along the log, weighted by where they bear: a log snaps where it is bent, between
      // its supports, not when it is shoved end-on or pressed at its very ends.
      const bp = pc.body.translation(), bq = pc.body.rotation();
      this.sc.set(bp.x, bp.y, bp.z); this.q.set(bq.x, bq.y, bq.z, bq.w).invert();
      let imp = 0, ysum = 0;
      const bear = (j: number, x: number, y: number, z: number) => {
        const ly = this.v.set(x, y, z).sub(this.sc).applyQuaternion(this.q).y / s;
        if (ly < lo - 0.3 / s || ly > hi + 0.3 / s) return;
        imp += j; ysum += j * ly;
      };
      this.world.contactPairsWith(pc.log, (o) => {
        const b = o.parent();
        // Machines, their buckets and blades (kinematic), boulders; not the ground or other logs.
        if (!b || b.isFixed() || b.handle === pc.body!.handle || this.pieceByCollider.has(o.handle)) return;
        // A loose body bends a log by its weight, not by the spike of its impact; a bucket or a
        // blade (kinematic, driven by its cylinders) by all it has.
        let cap = b.isDynamic() ? b.mass() * 9.81 * 0.8 * dt : Infinity;
        this.world.contactPair(pc.log!, o, (m) => {
          for (let c = 0; c < m.numSolverContacts(); c++) {
            const p = m.solverContactPoint(c), j = Math.min(m.contactImpulse(c), cap);
            if (p && j > 0) { bear(j, p.x, p.y, p.z); cap -= j; }
          }
        });
      });
      if (load) bear(Math.hypot(load.fx, load.fy, load.fz) * dt, load.px / load.n, load.py / load.n, load.pz / load.n);
      const r = this.profileOf(t)((lo + hi) / 2) * s;
      const strength = 0.25e6 * r * r * r;
      pc.strain = pc.strain * 0.95 + imp / dt;
      if (pc.strain * 0.05 < strength || imp <= 0) continue;
      const yb = THREE.MathUtils.clamp(ysum / imp, lo, hi);
      this.splitPiece(i, yb);
    }
  }

  private splitPiece(i: number, yb: number) {
    const pc = this.pieces[i], body = pc.body!;
    const p = body.translation(), q = body.rotation();
    const pos = new THREE.Vector3(p.x, p.y, p.z), rot = new THREE.Quaternion(q.x, q.y, q.z, q.w);
    const capLow = pc.mesh.children.some((c) => c.rotation.x !== 0);
    const capHigh = pc.mesh.children.some((c) => c.rotation.x === 0);
    this.removePiece(i);
    this.addPiece(pc.t, pc.y0, yb, pos, rot, body, capLow, true, false);
    this.addPiece(pc.t, yb, pc.y1, pos, rot, body, true, capHigh, false);
    this.world.removeRigidBody(body);
    const at = new THREE.Vector3(0, yb * pc.t.s, 0).applyQuaternion(rot).add(pos);
    this.chips.burst(at, 18, 1.3);
    this.broken++;
  }

  private removePiece(i: number) {
    const pc = this.pieces[i];
    this.pieces.splice(i, 1);
    if (pc.log) { this.pieceByCollider.delete(pc.log.handle); this.passing.delete(pc.log.handle); }
    pc.mesh.removeFromParent();
    pc.mesh.geometry.dispose();
    for (const c of pc.mesh.children) (c as THREE.Mesh).geometry.dispose();
  }

  /** Logs broken so far. */
  broken = 0;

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
              this.terrain.heightAt(t.x, t.z - e) - this.terrain.heightAt(t.x, t.z + e), undefined, true);
          }
        }
      }
    }
  }
}

interface Piece {
  t: Tree; y0: number; y1: number;
  /** Null for a stump, which stays where it is. */
  body: RAPIER.RigidBody | null;
  log: RAPIER.Collider | null;
  mesh: THREE.Mesh;
  /** Smoothed load on the log (N), and steps left before a new piece can break. */
  strain: number; quiet: number;
  /** Steps since it came down. */
  age: number;
}

const UP = new THREE.Vector3(0, 1, 0);
const ZERO = new THREE.Matrix4().makeScale(0, 0, 0);
