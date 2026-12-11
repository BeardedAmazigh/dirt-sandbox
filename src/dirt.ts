import * as THREE from 'three';
import { Terrain, CELL, HALF } from './terrain';
import { rockGeometry } from './scenery';

const DIRT_TINTS = ['#a9592f', '#94492a', '#bb6a3a', '#7d3f22', '#c27a48'].map((c) => new THREE.Color(c));

/** Static decorative clods resting on disturbed ground (ring buffer). */
export class Clods {
  private mesh: THREE.InstancedMesh;
  private xs: Float32Array; private zs: Float32Array; private sc: Float32Array; private rot: Float32Array;
  private next = 0;
  private used = 0;
  private m = new THREE.Matrix4();

  constructor(scene: THREE.Scene, private terrain: Terrain, private cap = 12000) {
    const geo = rockGeometry(21, 1, 0);
    const mat = new THREE.MeshStandardMaterial({ color: '#ffffff', roughness: 1, flatShading: true });
    this.mesh = new THREE.InstancedMesh(geo, mat, cap);
    this.mesh.count = 0;
    this.mesh.receiveShadow = true;
    this.mesh.castShadow = true;
    this.mesh.frustumCulled = false;
    this.xs = new Float32Array(cap); this.zs = new Float32Array(cap);
    this.sc = new Float32Array(cap); this.rot = new Float32Array(cap);
    this.mesh.setColorAt(0, DIRT_TINTS[0]);
    scene.add(this.mesh);
  }

  add(x: number, z: number, scale: number, tint: number) {
    const i = this.next;
    this.xs[i] = x; this.zs[i] = z; this.sc[i] = scale; this.rot[i] = (x * 13.1 + z * 7.7) % 6.28;
    this.mesh.setColorAt(i, DIRT_TINTS[tint % DIRT_TINTS.length]);
    this.place(i);
    this.next = (this.next + 1) % this.cap;
    this.used = Math.min(this.cap, this.used + 1);
    this.mesh.count = this.used;
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
  }

  private place(i: number) {
    const y = this.terrain.heightAt(this.xs[i], this.zs[i]);
    const s = this.sc[i];
    this.m.makeRotationY(this.rot[i]);
    this.m.scale(new THREE.Vector3(s, s * 0.7, s));
    this.m.setPosition(this.xs[i], y - s * 0.25, this.zs[i]);
    this.mesh.setMatrixAt(i, this.m);
  }

  /** Re-seat clods on the changed surface. */
  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const toW = (g: number) => g * CELL - HALF;
    const wx0 = toW(x0) - 0.5, wx1 = toW(x1) + 0.5, wz0 = toW(z0) - 0.5, wz1 = toW(z1) + 0.5;
    let any = false;
    for (let i = 0; i < this.used; i++) {
      const x = this.xs[i], z = this.zs[i];
      if (x < wx0 || x > wx1 || z < wz0 || z > wz1) continue;
      this.place(i);
      any = true;
    }
    if (any) this.mesh.instanceMatrix.needsUpdate = true;
  }
}
