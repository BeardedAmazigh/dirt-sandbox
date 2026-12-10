import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { Terrain, surfaceAt, HALF, N, CELL } from './terrain';
import { LAYER_OUTLINE } from './render';
import { fbm, rng } from './noise';
import { GROUPS_EXTRA } from './groups';

// ---------------------------------------------------------------- sky & light

export function createSky(scene: THREE.Scene) {
  const geo = new THREE.SphereGeometry(900, 32, 16);
  const mat = new THREE.ShaderMaterial({
    side: THREE.BackSide,
    depthWrite: false,
    fog: false,
    uniforms: {
      top: { value: new THREE.Color('#3f7fd6') },
      horizon: { value: new THREE.Color('#cfe3f2') },
    },
    vertexShader: `varying vec3 vP; void main(){ vP = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }`,
    fragmentShader: `uniform vec3 top; uniform vec3 horizon; varying vec3 vP;
      void main(){ float t = pow(clamp(vP.y, 0.0, 1.0), 0.55); gl_FragColor = vec4(mix(horizon, top, t), 1.0); }`,
  });
  const sky = new THREE.Mesh(geo, mat);
  sky.frustumCulled = false;
  scene.add(sky);
  scene.fog = new THREE.Fog(new THREE.Color('#c4d9e8'), 120, 650);
  return sky;
}

export function createLights(scene: THREE.Scene) {
  const hemi = new THREE.HemisphereLight('#bcd8ff', '#5a6b3a', 1.1);
  scene.add(hemi);
  const sun = new THREE.DirectionalLight('#fff1d6', 3.2);
  sun.position.set(-40, 70, 30);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  const s = 45;
  Object.assign(sun.shadow.camera, { left: -s, right: s, top: s, bottom: -s, near: 1, far: 220 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.04;
  scene.add(sun, sun.target);
  return sun;
}

// ---------------------------------------------------------------- far terrain

export function createFarTerrain(scene: THREE.Scene) {
  const size = 1200, seg = 300;
  const geo = new THREE.PlaneGeometry(size, size, seg, seg);
  geo.rotateX(-Math.PI / 2);
  const pos = geo.getAttribute('position') as THREE.BufferAttribute;
  const colors = new Float32Array(pos.count * 3);
  const a = new THREE.Color('#4c8733'), b = new THREE.Color('#72a245'), rock = new THREE.Color('#a9a49a');
  const c = new THREE.Color();
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i), z = pos.getZ(i);
    let y = surfaceAt(x, z);
    const inside = Math.abs(x) < HALF - 0.01 && Math.abs(z) < HALF - 0.01;
    if (inside) y -= 4; // hidden under the detailed play area
    else if (Math.abs(x) <= HALF + 0.01 && Math.abs(z) <= HALF + 0.01) y -= 0.15;
    pos.setY(i, y);
    const n = fbm(x * 0.02, z * 0.02, 3) * 0.5 + 0.5;
    c.copy(a).lerp(b, n);
    const slope = Math.abs(surfaceAt(x + 2, z) - surfaceAt(x - 2, z)) + Math.abs(surfaceAt(x, z + 2) - surfaceAt(x, z - 2));
    if (slope > 4.5) c.copy(rock);
    colors.set([c.r, c.g, c.b], i * 3);
  }
  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1 }));
  mesh.receiveShadow = true;
  scene.add(mesh);
  return mesh;
}

// ---------------------------------------------------------------- pines

function pineGeometry() {
  const r = rng(7);
  const tiers: THREE.BufferGeometry[] = [];
  const levels = 5;
  for (let t = 0; t < levels; t++) {
    const f = t / (levels - 1);
    const radius = THREE.MathUtils.lerp(2.0, 0.55, f);
    const height = THREE.MathUtils.lerp(2.6, 1.6, f);
    const cone = new THREE.ConeGeometry(radius, height, 7, 1, true);
    // Droop the skirt and jitter it so silhouettes look hand-made.
    const p = cone.getAttribute('position') as THREE.BufferAttribute;
    for (let i = 0; i < p.count; i++) {
      if (p.getY(i) < 0) {
        p.setY(i, p.getY(i) - 0.25 - r() * 0.35);
        p.setX(i, p.getX(i) * (0.9 + r() * 0.3));
        p.setZ(i, p.getZ(i) * (0.9 + r() * 0.3));
      }
    }
    cone.rotateY(r() * Math.PI);
    cone.translate(0, 2.2 + t * 1.45, 0);
    tiers.push(cone.toNonIndexed());
  }
  const g = mergeGeometries(tiers)!;
  g.computeVertexNormals();
  return g;
}

interface TreeRef { x: number; z: number; base: number; inst: number; collider: RAPIER.Collider | null; alive: boolean; }

export class Forest {
  trees: TreeRef[] = [];
  private trunks: THREE.InstancedMesh;
  private crowns: THREE.InstancedMesh;
  private m = new THREE.Matrix4();

  constructor(scene: THREE.Scene, private world: RAPIER.World, terrain: Terrain) {
    const r = rng(42);
    const spots: { x: number; z: number; s: number; play: boolean }[] = [];
    const tryPlace = (x: number, z: number, play: boolean) => {
      // Keep the starting work site clear.
      if (Math.hypot(x - 4, z - 6) < 30) return;
      const density = fbm(x * 0.025 + 9, z * 0.025 - 4, 3);
      if (density < -0.05) return;
      const slope = Math.abs(surfaceAt(x + 1.5, z) - surfaceAt(x - 1.5, z)) + Math.abs(surfaceAt(x, z + 1.5) - surfaceAt(x, z - 1.5));
      if (slope > 2.2) return; // no trees on the rock face
      spots.push({ x, z, s: 0.75 + r() * 0.6, play });
    };
    for (let i = 0; i < 2600; i++) tryPlace((r() * 2 - 1) * (HALF - 3), (r() * 2 - 1) * (HALF - 3), true);
    for (let i = 0; i < 9000; i++) {
      const x = (r() * 2 - 1) * 520, z = (r() * 2 - 1) * 520;
      if (Math.abs(x) < HALF + 2 && Math.abs(z) < HALF + 2) continue;
      tryPlace(x, z, false);
    }

    const trunkGeo = new THREE.CylinderGeometry(0.14, 0.26, 3.2, 6);
    trunkGeo.translate(0, 1.5, 0);
    const trunkMat = new THREE.MeshStandardMaterial({ color: '#8a4f25', roughness: 0.9, flatShading: true });
    const crownMat = new THREE.MeshStandardMaterial({ color: '#ffffff', roughness: 0.85, flatShading: true });
    this.trunks = new THREE.InstancedMesh(trunkGeo, trunkMat, spots.length);
    this.crowns = new THREE.InstancedMesh(pineGeometry(), crownMat, spots.length);
    const greens = ['#2e7d3c', '#25683a', '#3a8f45', '#2b7434'].map((c) => new THREE.Color(c));
    const q = new THREE.Quaternion(), sc = new THREE.Vector3(), p = new THREE.Vector3();
    spots.forEach((s, i) => {
      const base = s.play ? terrain.heightAt(s.x, s.z) : surfaceAt(s.x, s.z);
      q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), r() * Math.PI * 2);
      sc.set(s.s, s.s * (0.9 + r() * 0.35), s.s);
      p.set(s.x, base - 0.1, s.z);
      this.m.compose(p, q, sc);
      this.trunks.setMatrixAt(i, this.m);
      this.crowns.setMatrixAt(i, this.m);
      this.crowns.setColorAt(i, greens[Math.floor(r() * greens.length)]);
      let collider: RAPIER.Collider | null = null;
      if (s.play) {
        collider = world.createCollider(
          RAPIER.ColliderDesc.cylinder(2, 0.25 * s.s).setTranslation(s.x, base + 2, s.z)
            .setCollisionGroups(GROUPS_EXTRA.prop),
        );
      }
      this.trees.push({ x: s.x, z: s.z, base, inst: i, collider, alive: true });
    });
    for (const im of [this.trunks, this.crowns]) {
      im.castShadow = true;
      im.receiveShadow = true;
      im.layers.enable(LAYER_OUTLINE);
      im.instanceMatrix.needsUpdate = true;
      scene.add(im);
    }
  }

  /** Remove trees whose ground was dug out from under them. */
  onSurfaceChanged(terrain: Terrain, x0: number, z0: number, x1: number, z1: number) {
    const wx0 = x0 * CELL - HALF, wx1 = x1 * CELL - HALF, wz0 = z0 * CELL - HALF, wz1 = z1 * CELL - HALF;
    let changed = false;
    for (const t of this.trees) {
      if (!t.alive || !t.collider) continue;
      if (t.x < wx0 || t.x > wx1 || t.z < wz0 || t.z > wz1) continue;
      const h = terrain.heightAt(t.x, t.z);
      if (Math.abs(h - t.base) > 0.6) {
        t.alive = false;
        this.world.removeCollider(t.collider, false);
        this.m.makeScale(0, 0, 0);
        this.trunks.setMatrixAt(t.inst, this.m);
        this.crowns.setMatrixAt(t.inst, this.m);
        changed = true;
      }
    }
    if (changed) {
      this.trunks.instanceMatrix.needsUpdate = true;
      this.crowns.instanceMatrix.needsUpdate = true;
    }
  }
}

// ---------------------------------------------------------------- grass

export class Grass {
  private mesh: THREE.InstancedMesh;
  private cellOf: Int32Array;
  private byCellStart: Int32Array;
  private byCell: Int32Array;
  private baseMatrices: Float32Array;
  private time = { value: 0 };

  constructor(scene: THREE.Scene, private terrain: Terrain, count = 70000) {
    // A tuft = 3 crossed blades, coloured dark at the root and light at the tip.
    // Each blade is built with both windings (instead of DoubleSide) so back faces
    // keep the upward normal and light like the ground.
    const blades: THREE.BufferGeometry[] = [];
    const H = 0.3;
    for (let b = 0; b < 3; b++) {
      for (const flip of [false, true]) {
        const g = new THREE.PlaneGeometry(0.22, H, 1, 2);
        const p = g.getAttribute('position') as THREE.BufferAttribute;
        for (let i = 0; i < p.count; i++) if (p.getY(i) > 0.01) p.setX(i, p.getX(i) * 0.3);
        g.translate(0, H / 2, 0);
        if (flip) g.rotateY(Math.PI);
        g.rotateY((b / 3) * Math.PI);
        blades.push(g);
      }
    }
    const geo = mergeGeometries(blades)!;
    const cols = new Float32Array(geo.getAttribute('position').count * 3);
    const dark = new THREE.Color('#3f7a2c'), light = new THREE.Color('#86b34e');
    const pp = geo.getAttribute('position') as THREE.BufferAttribute;
    const c = new THREE.Color();
    for (let i = 0; i < pp.count; i++) {
      c.copy(dark).lerp(light, THREE.MathUtils.clamp(pp.getY(i) / H, 0, 1));
      cols.set([c.r, c.g, c.b], i * 3);
    }
    geo.setAttribute('color', new THREE.BufferAttribute(cols, 3));
    const nrm = geo.getAttribute('normal') as THREE.BufferAttribute;
    for (let i = 0; i < nrm.count; i++) nrm.setXYZ(i, 0, 1, 0);

    const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1 });
    const time = this.time;
    mat.onBeforeCompile = (sh) => {
      sh.uniforms.uTime = time;
      sh.vertexShader = 'uniform float uTime;\n' + sh.vertexShader.replace(
        '#include <begin_vertex>',
        `#include <begin_vertex>
         vec3 ip = instanceMatrix[3].xyz;
         float sway = sin(uTime * 1.7 + ip.x * 0.35 + ip.z * 0.21) * 0.5 + sin(uTime * 3.1 + ip.x * 1.3) * 0.2;
         transformed.x += sway * 0.08 * smoothstep(0.0, 0.3, position.y);`,
      );
    };

    this.mesh = new THREE.InstancedMesh(geo, mat, count);
    this.mesh.receiveShadow = true;
    this.cellOf = new Int32Array(count);
    this.baseMatrices = new Float32Array(count * 16);
    const r = rng(99);
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), p = new THREE.Vector3();
    const V = N + 1;
    let placed = 0;
    for (let tries = 0; placed < count && tries < count * 4; tries++) {
      const x = (r() * 2 - 1) * (HALF - 1), z = (r() * 2 - 1) * (HALF - 1);
      const ix = Math.round(terrain.toGrid(x)), iz = Math.round(terrain.toGrid(z));
      const i = iz * V + ix;
      if (terrain.soil[i] < 0.2) continue;
      const patchy = fbm(x * 0.08, z * 0.08, 2);
      if (patchy < -0.35) continue;
      const sc = 0.6 + r() * 0.7;
      q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), r() * Math.PI * 2);
      s.set(sc, sc * (0.8 + r() * 0.6), sc);
      p.set(x, terrain.heightAt(x, z) - 0.02, z);
      m.compose(p, q, s);
      m.toArray(this.baseMatrices, placed * 16);
      this.mesh.setMatrixAt(placed, m);
      this.cellOf[placed] = i;
      placed++;
    }
    this.mesh.count = placed;
    // Bucket tufts by cell (CSR) so terrain edits only touch nearby grass.
    const counts = new Int32Array(V * V + 1);
    for (let k = 0; k < placed; k++) counts[this.cellOf[k] + 1]++;
    for (let i = 0; i < V * V; i++) counts[i + 1] += counts[i];
    this.byCellStart = counts;
    this.byCell = new Int32Array(placed);
    const fill = counts.slice();
    for (let k = 0; k < placed; k++) this.byCell[fill[this.cellOf[k]]++] = k;
    scene.add(this.mesh);
  }

  update(dt: number) { this.time.value += dt; }

  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const V = N + 1;
    const m = new THREE.Matrix4();
    const zero = new THREE.Matrix4().makeScale(0, 0, 0);
    let any = false;
    for (let iz = z0; iz <= z1; iz++) {
      for (let ix = x0; ix <= x1; ix++) {
        const i = iz * V + ix;
        for (let k = this.byCellStart[i]; k < this.byCellStart[i + 1]; k++) {
          const t = this.byCell[k];
          if (this.terrain.disturbed[i] > 100) {
            this.mesh.setMatrixAt(t, zero);
          } else {
            m.fromArray(this.baseMatrices, t * 16);
            const e = m.elements;
            e[13] = this.terrain.heightAt(e[12], e[14]) - 0.02;
            this.mesh.setMatrixAt(t, m);
          }
          any = true;
        }
      }
    }
    if (any) this.mesh.instanceMatrix.needsUpdate = true;
  }
}

// ---------------------------------------------------------------- boulders

export function rockGeometry(seed: number, radius: number, detail = 0) {
  const r = rng(seed);
  const g = new THREE.IcosahedronGeometry(radius, detail);
  const p = g.getAttribute('position') as THREE.BufferAttribute;
  // Jitter shared vertices consistently so the hull stays closed.
  const map = new Map<string, THREE.Vector3>();
  for (let i = 0; i < p.count; i++) {
    const key = `${p.getX(i).toFixed(3)},${p.getY(i).toFixed(3)},${p.getZ(i).toFixed(3)}`;
    let v = map.get(key);
    if (!v) {
      const k = 0.7 + r() * 0.5;
      v = new THREE.Vector3(p.getX(i) * k * 1.15, p.getY(i) * k * 0.8, p.getZ(i) * k);
      map.set(key, v);
    }
    p.setXYZ(i, v.x, v.y, v.z);
  }
  const ni = g.index ? g.toNonIndexed() : g;
  ni.computeVertexNormals();
  return ni;
}

export class Boulders {
  items: { body: RAPIER.RigidBody; mesh: THREE.Mesh }[] = [];

  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain) {
    const r = rng(5);
    const mat = new THREE.MeshStandardMaterial({ color: '#c9c5bb', roughness: 0.9, flatShading: true });
    const place = (x: number, z: number, size: number, seed: number) => {
      const geo = rockGeometry(seed, size);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.castShadow = mesh.receiveShadow = true;
      mesh.layers.enable(LAYER_OUTLINE);
      scene.add(mesh);
      const y = terrain.heightAt(x, z) + size * 0.9;
      const body = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z).setLinearDamping(0.1).setAngularDamping(0.4)
          .setRotation(new THREE.Quaternion().setFromEuler(new THREE.Euler(r() * 3, r() * 3, r() * 3))),
      );
      const verts = geo.getAttribute('position').array as Float32Array;
      const desc = RAPIER.ColliderDesc.convexHull(verts)!.setDensity(2600).setFriction(0.9)
        .setCollisionGroups(GROUPS_EXTRA.prop);
      world.createCollider(desc, body);
      this.items.push({ body, mesh });
    };
    // A rubble pile at the foot of the quarry face, plus a few meadow erratics.
    for (let i = 0; i < 26; i++) {
      const x = -6 + (r() * 2 - 1) * 14;
      const z = -30 + r() * 5;
      place(x, z, 0.35 + r() * 0.6, 100 + i);
    }
    for (let i = 0; i < 6; i++) place(10 + (r() * 2 - 1) * 20, 14 + (r() * 2 - 1) * 14, 0.5 + r() * 0.5, 200 + i);
  }

  sync() {
    for (const { body, mesh } of this.items) {
      const t = body.translation(), q = body.rotation();
      mesh.position.set(t.x, t.y, t.z);
      mesh.quaternion.set(q.x, q.y, q.z, q.w);
    }
  }
}
