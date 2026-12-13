import * as THREE from 'three';
import { Terrain, N, CELL, HALF } from './terrain';
import { hash2 } from './noise';

/**
 * Rubble: small faceted clods of earth lying on dug and dumped ground, and a few strays thrown onto
 * the turf round a dig, so worked ground reads as rubbly rather than smooth. They fill a window
 * that follows the camera, are placed deterministically per spot (nothing jumps when the window
 * moves), and are re-placed where the ground is edited (dug away, buried, or newly disturbed).
 */
const WIN = 56, STEP = 0.3, CAP = 9000, VARIANTS = 4;
const PALETTE = ['#4e2918', '#6e3a22', '#8a4a2c', '#8a4a2c', '#9c5733', '#b06a3e'].map((c) => new THREE.Color(c));

interface Lump { x: number; z: number; i: number; s: number; v: number; rx: number; ry: number; rz: number; c: number; b: number }

export class Rubble {
  private meshes: THREE.InstancedMesh[] = [];
  private list: Lump[] = [];
  private centre = new THREE.Vector2(1e9, 1e9);
  private pend = [Infinity, Infinity, -Infinity, -Infinity];
  private timer = 0;
  private m = new THREE.Matrix4(); private q = new THREE.Quaternion(); private e = new THREE.Euler();
  private p = new THREE.Vector3(); private sc = new THREE.Vector3(); private col = new THREE.Color();

  constructor(scene: THREE.Scene, private terrain: Terrain) {
    const mat = new THREE.MeshStandardMaterial({ roughness: 1, flatShading: true });
    for (let v = 0; v < VARIANTS; v++) {
      const mesh = new THREE.InstancedMesh(Rubble.shape(v), mat, Math.ceil(CAP / VARIANTS));
      mesh.count = 0;
      mesh.frustumCulled = false;
      mesh.castShadow = false;
      mesh.receiveShadow = true;
      mesh.setColorAt(0, this.col.setRGB(1, 1, 1));
      scene.add(mesh);
      this.meshes.push(mesh);
    }
  }

  /** A lump: a squashed, jittered icosahedron, flat-shaded. */
  private static shape(seed: number) {
    const g = new THREE.IcosahedronGeometry(1, 0);
    const pos = g.getAttribute('position') as THREE.BufferAttribute;
    // Shared corners must move together: jitter by position, not by vertex index.
    for (let k = 0; k < pos.count; k++) {
      const x = pos.getX(k), y = pos.getY(k), z = pos.getZ(k);
      const r = 0.84 + hash2(Math.round(x * 97) + seed * 31, Math.round(y * 89) * 7 + Math.round(z * 83)) * 0.32;
      pos.setXYZ(k, x * r * (1 + seed * 0.08), y * r * 0.72, z * r);
    }
    g.deleteAttribute('uv');
    g.computeVertexNormals();
    return g;
  }

  /** Clod (if any) for grid spot (gx, gz). */
  private candidate(gx: number, gz: number): Lump | null {
    const T = this.terrain, V = N + 1;
    const h1 = hash2(gx * 3 + 11, gz * 5 - 7), h2 = hash2(gx - 919, gz + 4271), h3 = hash2(gx * 13, gz * 17 + 5);
    const x = (gx + h2 - 0.5) * STEP, z = (gz + h1 - 0.5) * STEP;
    if (!T.inBounds(x, z, 1)) return null;
    const ix = Math.round(T.toGrid(x)), iz = Math.round(T.toGrid(z)), i = iz * V + ix;
    const loose = T.loose[i], dist = T.disturbed[i];
    let p: number, s0: number, s1: number;
    if (T.soil[i] + loose < 0.06) return null; // bare rock
    if (loose > 0.35) { p = 0.8; s0 = 0.09; s1 = 0.26; } // a shoved heap or spoil pile: chunky
    else if (loose > 0.03) { p = 0.55; s0 = 0.07; s1 = 0.2; } // dumped: rubbly
    else if (dist > 150) { p = 0.3; s0 = 0.05; s1 = 0.13; } // cut: crumbs
    else if (dist > 25) { p = 0.07; s0 = 0.045; s1 = 0.1; } // turf by a dig: strays
    else return null;
    if (h3 > p) return null;
    const y = T.heightAt(x, z);
    if (y < T.water[i]) return null;
    // Not on steep walls: they would hang in the air.
    if (Math.abs(T.heightAt(x + 0.3, z) - y) + Math.abs(T.heightAt(x, z + 0.3) - y) > 0.42) return null;
    const hs = hash2(gx * 7 + 3, gz * 11 - 2);
    let s = s0 + (s1 - s0) * hs * hs;
    if (loose > 0.03 && hash2(gx + 77, gz * 3) < 0.05) s *= 1.6; // the odd big one
    const pc = hash2(gx * 19, gz * 23 + 1);
    return {
      x, z, i, s, v: Math.floor(hash2(gx * 29 + 5, gz) * VARIANTS) % VARIANTS,
      rx: h1 * 6.28, ry: h2 * 6.28, rz: h3 * 31.4, c: Math.min(PALETTE.length - 1, Math.floor(pc * PALETTE.length)),
      b: 0.85 + hash2(gx * 31, gz * 37) * 0.25,
    };
  }

  /** Add the clods of all grid spots in a world rectangle. */
  private fillRect(x0: number, z0: number, x1: number, z1: number) {
    const W = WIN / 2, cx = this.centre.x, cz = this.centre.y;
    const gx0 = Math.ceil(Math.max(x0, cx - W) / STEP), gx1 = Math.floor(Math.min(x1, cx + W) / STEP);
    const gz0 = Math.ceil(Math.max(z0, cz - W) / STEP), gz1 = Math.floor(Math.min(z1, cz + W) / STEP);
    for (let gz = gz0; gz <= gz1; gz++) for (let gx = gx0; gx <= gx1; gx++) {
      if (this.list.length >= CAP) return;
      const c = this.candidate(gx, gz);
      if (c) this.list.push(c);
    }
  }

  /** Write the instances. */
  private draw() {
    const T = this.terrain, counts = new Array(VARIANTS).fill(0);
    for (const c of this.list) {
      const mesh = this.meshes[c.v], k = counts[c.v];
      if (k >= mesh.instanceMatrix.count) continue;
      counts[c.v]++;
      this.q.setFromEuler(this.e.set(c.rx, c.ry, c.rz * 0.1));
      this.p.set(c.x, T.heightAt(c.x, c.z) - c.s * 0.3, c.z);
      this.m.compose(this.p, this.q, this.sc.setScalar(c.s));
      mesh.setMatrixAt(k, this.m);
      mesh.setColorAt(k, this.col.copy(PALETTE[c.c]).multiplyScalar(c.b));
    }
    this.meshes.forEach((mesh, v) => {
      mesh.count = counts[v];
      mesh.instanceMatrix.needsUpdate = true;
      if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
    });
  }

  update(dt: number, view: THREE.Vector3) {
    if (Math.hypot(view.x - this.centre.x, view.z - this.centre.y) > 10) {
      this.centre.set(view.x, view.z);
      this.list.length = 0;
      this.fillRect(-Infinity, -Infinity, Infinity, Infinity);
      this.pend[0] = Infinity; this.pend[1] = Infinity; this.pend[2] = -Infinity; this.pend[3] = -Infinity;
      this.draw();
      return;
    }
    // Edited ground: at most four times a second, re-place the clods there.
    this.timer -= dt;
    if (this.pend[0] === Infinity || this.timer > 0) return;
    this.timer = 0.25;
    const [x0, z0, x1, z1] = this.pend;
    this.pend[0] = Infinity; this.pend[1] = Infinity; this.pend[2] = -Infinity; this.pend[3] = -Infinity;
    this.list = this.list.filter((c) => c.x < x0 || c.x > x1 || c.z < z0 || c.z > z1);
    this.fillRect(x0, z0, x1, z1);
    this.draw();
  }

  /** Terrain changed in the vertex rect (x0, z0)-(x1, z1). */
  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const P = this.pend;
    P[0] = Math.min(P[0], x0 * CELL - HALF - 0.5); P[1] = Math.min(P[1], z0 * CELL - HALF - 0.5);
    P[2] = Math.max(P[2], x1 * CELL - HALF + 0.5); P[3] = Math.max(P[3], z1 * CELL - HALF + 0.5);
  }
}
