import * as THREE from 'three';
import { valueNoise, rng } from './noise';
import { rockGeometry } from './scenery';

const CLODS = 26;

const NX = 20, NY = 18;
const TINTS = ['#9a4f2a', '#8a4426', '#ad5d32', '#7a3c21', '#b56a3e'].map((c) => new THREE.Color(c));

/**
 * The soil inside the bucket: a lumpy surface fitted to the bucket's own opening.
 * Empty, it sits deep in the cavity and small; as the load grows it rises to the rim,
 * widens to the walls, and above ~60 % it heaps over the rim like a real full bucket.
 */
export class BucketFill {
  readonly mesh: THREE.Mesh;
  private geo: THREE.BufferGeometry;
  private centre = new THREE.Vector3();
  private n = new THREE.Vector3();
  private a = new THREE.Vector3(1, 0, 0);
  private b = new THREE.Vector3();
  private ha = 0.5; private hb = 0.5; private depth = 0.6;
  private bump: Float32Array;
  private last = -1;
  private clods: THREE.InstancedMesh;
  private clodAt: { i: number; s: number; rot: THREE.Quaternion }[] = [];

  constructor(bucket: THREE.Object3D, opening: THREE.Vector3, tip: THREE.Vector3) {
    this.n.copy(opening).normalize();
    this.b.crossVectors(this.a, this.n).normalize();
    // Measure the bucket shell in bucket space.
    bucket.updateWorldMatrix(true, true);
    const inv = bucket.matrixWorld.clone().invert();
    const rim = tip.dot(this.n);
    let minN = Infinity, a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
    const v = new THREE.Vector3(), m = new THREE.Matrix4();
    bucket.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (!mesh.isMesh) return;
      m.multiplyMatrices(inv, mesh.matrixWorld);
      const pos = mesh.geometry.attributes.position as THREE.BufferAttribute;
      for (let i = 0; i < pos.count; i++) {
        v.fromBufferAttribute(pos, i).applyMatrix4(m);
        const pn = v.dot(this.n);
        minN = Math.min(minN, pn);
        a0 = Math.min(a0, v.x); a1 = Math.max(a1, v.x);
        if (pn > rim - 0.2) { const pb = v.dot(this.b); b0 = Math.min(b0, pb); b1 = Math.max(b1, pb); }
      }
    });
    this.ha = ((a1 - a0) / 2) * 0.86;
    this.hb = ((b1 - b0) / 2) * 0.82;
    this.depth = Math.max(0.2, (rim - minN) * 0.7);
    this.centre.copy(this.n).multiplyScalar(rim - 0.04)
      .addScaledVector(this.a, (a0 + a1) / 2).addScaledVector(this.b, (b0 + b1) / 2);

    // Grid over the opening; per-vertex lumps and tints.
    this.geo = new THREE.PlaneGeometry(2, 2, NX, NY);
    const count = this.geo.attributes.position.count;
    this.bump = new Float32Array(count);
    const col = new Float32Array(count * 3);
    const p = this.geo.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < count; i++) {
      const s = p.getX(i), t = p.getY(i);
      this.bump[i] = valueNoise(s * 3.1 + 7, t * 3.1 + 3) * 0.7 + valueNoise(s * 7.3, t * 7.3 + 11) * 0.3 - 0.5;
      const c = TINTS[Math.floor(valueNoise(s * 5 + 2, t * 5 + 9) * TINTS.length) % TINTS.length];
      col[i * 3] = c.r; col[i * 3 + 1] = c.g; col[i * 3 + 2] = c.b;
    }
    this.geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
    this.mesh = new THREE.Mesh(this.geo, new THREE.MeshStandardMaterial({
      vertexColors: true, roughness: 1, flatShading: true, side: THREE.DoubleSide,
    }));
    this.mesh.castShadow = true;
    this.mesh.receiveShadow = true;
    bucket.add(this.mesh);

    // Loose clods lying on top of the heap.
    this.clods = new THREE.InstancedMesh(rockGeometry(5, 1, 0),
      new THREE.MeshStandardMaterial({ color: '#ffffff', roughness: 1, flatShading: true }), CLODS);
    this.clods.castShadow = true;
    const r = rng(17);
    for (let k = 0; k < CLODS; k++) {
      const gx = 2 + Math.floor(r() * (NX - 3)), gy = 2 + Math.floor(r() * (NY - 3));
      this.clodAt.push({
        i: gy * (NX + 1) + gx, s: 0.05 + r() * 0.07,
        rot: new THREE.Quaternion().setFromEuler(new THREE.Euler(r() * 6, r() * 6, r() * 6)),
      });
      this.clods.setColorAt(k, TINTS[k % TINTS.length]);
    }
    bucket.add(this.clods);
    this.set(0);
  }

  /** frac: load as a fraction of capacity (0..1). */
  set(frac: number) {
    frac = THREE.MathUtils.clamp(frac, 0, 1);
    this.mesh.visible = frac > 0.01;
    if (Math.abs(frac - this.last) < 0.004) return;
    this.last = frac;
    const lf = Math.cbrt(frac); // fill height grows faster than volume near the bottom
    const level = -this.depth * Math.pow(1 - lf, 1.3); // below the rim until full
    const shrink = 0.5 + 0.5 * lf; // the cavity narrows toward its bottom
    const heap = 0.42 * Math.max(0, (frac - 0.55) / 0.45); // heaped above the rim
    const lump = 0.05 + 0.07 * frac;
    const p = this.geo.attributes.position as THREE.BufferAttribute;
    const src = new THREE.Vector3();
    for (let i = 0; i < p.count; i++) {
      // Square grid → rounded-rectangle opening (superellipse, n = 4).
      const sx = ((i % (NX + 1)) / NX) * 2 - 1, ty = 1 - (Math.floor(i / (NX + 1)) / NY) * 2;
      const sq = Math.max(Math.abs(sx), Math.abs(ty));
      const se = Math.pow(sx ** 4 + ty ** 4, 0.25) || 1;
      const k = sq / se;
      const s = sx * k, t = ty * k;
      const r2 = Math.min(1, s * s + t * t);
      const edge = 1 - sq; // 0 on the rim of the patch
      const h = level + heap * Math.pow(1 - r2, 0.8) + lump * this.bump[i] * Math.min(1, edge * 4);
      src.copy(this.centre)
        .addScaledVector(this.a, s * this.ha * shrink)
        .addScaledVector(this.b, t * this.hb * shrink)
        .addScaledVector(this.n, h);
      p.setXYZ(i, src.x, src.y, src.z);
    }
    p.needsUpdate = true;
    const m = new THREE.Matrix4(), at = new THREE.Vector3(), sc = new THREE.Vector3();
    this.clods.visible = this.mesh.visible;
    this.clodAt.forEach((c, k) => {
      at.fromBufferAttribute(p, c.i).addScaledVector(this.n, c.s * 0.3);
      const sz = c.s * (0.4 + 0.6 * lf);
      this.clods.setMatrixAt(k, m.compose(at, c.rot, sc.set(sz, sz * 0.75, sz)));
    });
    this.clods.instanceMatrix.needsUpdate = true;
    this.geo.computeVertexNormals();
    this.geo.computeBoundingSphere();
  }
}
