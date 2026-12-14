import * as THREE from 'three';
import { LAYER_OUTLINE } from './render';

/**
 * Broken wood: the cross-section left where a trunk snaps (bark, sapwood, growth rings and a
 * darker heart, torn into splinters at the rim), the pieces of a tree's model on each side of
 * a break, and the chips that fly when it goes.
 */

let ringTex: THREE.CanvasTexture | null = null;

/** End grain: bark, a pale cambium line, sapwood with growth rings, a darker heart, a few checks. */
function ringTexture() {
  if (ringTex) return ringTex;
  const S = 256, c = document.createElement('canvas');
  c.width = c.height = S;
  const g = c.getContext('2d')!;
  const cx = S / 2, cy = S / 2, R = S / 2;
  const wob = (a: number, k: number) => 1 + 0.025 * Math.sin(a * 3 + k) + 0.015 * Math.sin(a * 7 + k * 2.3);
  const ring = (r: number, k: number, style: string, width: number) => {
    g.beginPath();
    for (let i = 0; i <= 96; i++) {
      const a = (i / 96) * Math.PI * 2, rr = r * wob(a, k);
      // the pith sits a little off centre, as it does in most trunks
      const x = cx + 6 + Math.cos(a) * rr - (6 * rr) / R, y = cy - 4 + Math.sin(a) * rr + (4 * rr) / R;
      if (i) g.lineTo(x, y); else g.moveTo(x, y);
    }
    g.strokeStyle = style; g.lineWidth = width; g.stroke();
  };
  g.fillStyle = '#3a2a1e'; g.fillRect(0, 0, S, S); // bark
  const wood = g.createRadialGradient(cx + 4, cy - 3, 2, cx, cy, R * 0.88);
  wood.addColorStop(0, '#a4703f');
  wood.addColorStop(0.42, '#b98a55');
  wood.addColorStop(0.5, '#d6b583');
  wood.addColorStop(1, '#e2c796');
  g.beginPath(); g.arc(cx, cy, R * 0.88, 0, Math.PI * 2); g.fillStyle = wood; g.fill();
  for (let k = 1; k <= 16; k++) {
    const r = R * 0.86 * Math.pow(k / 16, 0.9);
    ring(r, k * 1.7, k < 7 ? 'rgba(92,58,30,0.45)' : 'rgba(132,92,52,0.4)', k % 4 === 0 ? 2.2 : 1.2);
  }
  ring(R * 0.885, 0, 'rgba(240,226,190,0.9)', 2.5); // cambium
  g.beginPath(); g.arc(cx + 5, cy - 4, 3, 0, Math.PI * 2); g.fillStyle = '#5a3a22'; g.fill(); // pith
  g.strokeStyle = 'rgba(70,42,22,0.55)'; g.lineWidth = 1.5;
  for (const a of [0.6, 2.4, 4.3]) { // drying checks
    g.beginPath(); g.moveTo(cx + Math.cos(a) * R * 0.12, cy + Math.sin(a) * R * 0.12);
    g.lineTo(cx + Math.cos(a + 0.05) * R * 0.5, cy + Math.sin(a + 0.05) * R * 0.5); g.stroke();
  }
  ringTex = new THREE.CanvasTexture(c);
  ringTex.colorSpace = THREE.SRGBColorSpace;
  ringTex.anisotropy = 4;
  return ringTex;
}

let capMat: THREE.MeshStandardMaterial | null = null;
export function woodMaterial() {
  return capMat ??= new THREE.MeshStandardMaterial({ map: ringTexture(), roughness: 0.92, side: THREE.DoubleSide });
}

/**
 * The torn face of a break, facing +y, radius r: end grain with a rough, raised rim and a few
 * splinters standing out of it. UVs map the end-grain texture across the section.
 */
export function breakFace(r: number, seed: number) {
  let s = seed * 9301 + 49297;
  const rnd = () => { s = (s * 9301 + 49297) % 233280; return s / 233280; };
  const pos: number[] = [], uv: number[] = [];
  let uvk = 1;
  const v = (x: number, y: number, z: number) => { pos.push(x, y, z); uv.push(0.5 + (uvk * x) / (2 * r * 1.02), 0.5 - (uvk * z) / (2 * r * 1.02)); };
  const N = 16;
  const inner: [number, number, number][] = [], outer: [number, number, number][] = [];
  for (let i = 0; i < N; i++) {
    const a = (i / N) * Math.PI * 2;
    inner.push([Math.cos(a) * r * 0.55, (rnd() - 0.3) * r * 0.25, Math.sin(a) * r * 0.55]);
    outer.push([Math.cos(a) * r, (rnd() - 0.2) * r * 0.6, Math.sin(a) * r]);
  }
  const centre: [number, number, number] = [0, r * 0.05, 0];
  const tri = (a: number[], b: number[], c: number[]) => { v(a[0], a[1], a[2]); v(b[0], b[1], b[2]); v(c[0], c[1], c[2]); };
  for (let i = 0; i < N; i++) {
    const j = (i + 1) % N;
    tri(centre, inner[j], inner[i]);
    tri(inner[i], inner[j], outer[i]);
    tri(inner[j], outer[j], outer[i]);
  }
  // Splinters: long thin slivers of sapwood torn out of the rim (pale wood, not bark).
  uvk = 0.75;
  const n = 4 + Math.floor(rnd() * 3);
  for (let k = 0; k < n; k++) {
    const a = rnd() * Math.PI * 2, w = 0.18 + rnd() * 0.2, rr = r * (0.7 + rnd() * 0.25);
    const h = r * (0.8 + rnd() * 1.6);
    const p0 = [Math.cos(a - w / 2) * rr, 0, Math.sin(a - w / 2) * rr];
    const p1 = [Math.cos(a + w / 2) * rr, 0, Math.sin(a + w / 2) * rr];
    const pi = [Math.cos(a) * rr * 0.8, 0, Math.sin(a) * rr * 0.8];
    const tip = [Math.cos(a + (rnd() - 0.5) * 0.2) * rr * (0.9 + rnd() * 0.15), h, Math.sin(a) * rr * (0.9 + rnd() * 0.15)];
    tri(p0, p1, tip); tri(p1, pi, tip); tri(pi, p0, tip);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.computeVertexNormals();
  return g;
}

/** The faces of a (non-indexed) plant model whose centre lies in [y0, y1), tinted. */
export function clipModel(src: THREE.BufferGeometry, y0: number, y1: number, tint: THREE.Color) {
  const p = src.getAttribute('position') as THREE.BufferAttribute, c = src.getAttribute('color') as THREE.BufferAttribute | undefined;
  const pos: number[] = [], col: number[] = [];
  for (let i = 0; i + 2 < p.count; i += 3) {
    const cy = (p.getY(i) + p.getY(i + 1) + p.getY(i + 2)) / 3;
    if (cy < y0 || cy >= y1) continue;
    for (let k = i; k < i + 3; k++) {
      pos.push(p.getX(k), p.getY(k), p.getZ(k));
      if (c) col.push(c.getX(k) * tint.r, c.getY(k) * tint.g, c.getZ(k) * tint.b);
      else col.push(tint.r, tint.g, tint.b);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
  g.computeVertexNormals();
  g.computeBoundingSphere();
  return g;
}

/** Trunk radius up a model, in 0.25 m steps (at scale 1): the widest bark near the axis at each height. */
export function trunkProfile(src: THREE.BufferGeometry, trunkR: number, trunkH: number) {
  const n = Math.ceil(trunkH / 0.25) + 1, prof = new Array(n).fill(0);
  const p = src.getAttribute('position') as THREE.BufferAttribute;
  for (let i = 0; i < p.count; i++) {
    const y = p.getY(i), r = Math.hypot(p.getX(i), p.getZ(i));
    if (y < 0 || y > trunkH || r > trunkR * 1.25) continue;
    const b = Math.round(y / 0.25);
    prof[b] = Math.max(prof[b], r);
  }
  return (y: number) => {
    const b = THREE.MathUtils.clamp(Math.round(y / 0.25), 0, n - 1);
    let r = 0;
    for (let k = Math.max(0, b - 1); k <= Math.min(n - 1, b + 1); k++) r = Math.max(r, prof[k]);
    const taper = trunkR * (1 - 0.35 * Math.min(1, y / trunkH));
    return r > 0 ? THREE.MathUtils.clamp(r, taper * 0.6, trunkR * 1.1) : taper;
  };
}

/** Wood chips and bark flying off a break: a few short-lived flakes. */
export class Chips {
  private mesh: THREE.InstancedMesh;
  private parts: { p: THREE.Vector3; v: THREE.Vector3; r: THREE.Euler; w: THREE.Vector3; life: number; s: number }[] = [];
  private m = new THREE.Matrix4();
  private q = new THREE.Quaternion();
  private sc = new THREE.Vector3();
  private static MAX = 160;

  constructor(scene: THREE.Scene, private ground: (x: number, z: number) => number) {
    const g = new THREE.BoxGeometry(1, 0.25, 0.5);
    const mat = new THREE.MeshStandardMaterial({ roughness: 0.9 });
    this.mesh = new THREE.InstancedMesh(g, mat, Chips.MAX);
    this.mesh.count = 0;
    this.mesh.frustumCulled = false;
    this.mesh.castShadow = true;
    this.mesh.layers.enable(LAYER_OUTLINE);
    const pale = new THREE.Color('#e0c48f'), bark = new THREE.Color('#4a3524');
    for (let i = 0; i < Chips.MAX; i++) this.mesh.setColorAt(i, i % 4 === 0 ? bark : pale);
    scene.add(this.mesh);
  }

  burst(at: THREE.Vector3, n: number, power = 1) {
    for (let i = 0; i < n && this.parts.length < Chips.MAX; i++) {
      const a = Math.random() * Math.PI * 2, up = 1.5 + Math.random() * 3 * power;
      this.parts.push({
        p: at.clone(),
        v: new THREE.Vector3(Math.cos(a) * (1 + Math.random() * 2.5) * power, up, Math.sin(a) * (1 + Math.random() * 2.5) * power),
        r: new THREE.Euler(Math.random() * 6, Math.random() * 6, Math.random() * 6),
        w: new THREE.Vector3((Math.random() - 0.5) * 20, (Math.random() - 0.5) * 20, (Math.random() - 0.5) * 20),
        life: 2.5 + Math.random() * 2, s: 0.05 + Math.random() * 0.09,
      });
    }
  }

  update(dt: number) {
    if (!this.parts.length && !this.mesh.count) return;
    let n = 0;
    for (let i = this.parts.length - 1; i >= 0; i--) {
      const c = this.parts[i];
      c.life -= dt;
      if (c.life <= 0) { this.parts.splice(i, 1); continue; }
      const gy = this.ground(c.p.x, c.p.z);
      if (c.p.y > gy + 0.02 || c.v.y > 0) {
        c.v.y -= 9.8 * dt;
        c.v.multiplyScalar(1 - 0.6 * dt);
        c.p.addScaledVector(c.v, dt);
        c.r.x += c.w.x * dt; c.r.y += c.w.y * dt; c.r.z += c.w.z * dt;
        if (c.p.y < gy + 0.02) { c.p.y = gy + 0.02; c.v.set(c.v.x * 0.3, 0, c.v.z * 0.3); c.w.multiplyScalar(0.2); c.r.x = 0; c.r.z = 0; }
      }
      const shrink = Math.min(1, c.life / 0.6);
      this.sc.setScalar(c.s * shrink);
      this.mesh.setMatrixAt(n++, this.m.compose(c.p, this.q.setFromEuler(c.r), this.sc));
    }
    this.mesh.count = n;
    this.mesh.instanceMatrix.needsUpdate = true;
  }
}
