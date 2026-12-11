import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { Terrain, CELL, HALF } from './terrain';
import { rockGeometry } from './scenery';
import { rng } from './noise';
import { GROUPS_EXTRA } from './groups';

const MAX = 1600;
const RADIUS = 0.14;

interface P {
  body: RAPIER.RigidBody;
  volume: number;
  age: number;
  still: number;
  scale: number;
  tint: number;
}

const DIRT_TINTS = ['#a9592f', '#94492a', '#bb6a3a', '#7d3f22', '#c27a48'].map((c) => new THREE.Color(c));

/**
 * Loose material in motion. Cut soil becomes rigid-body particles while it is
 * being carried or poured, then merges back into the heightfield once at rest.
 * Volume is tracked exactly so nothing is created or lost.
 */
export class DirtParticles {
  private items: P[] = [];
  private mesh: THREE.InstancedMesh;
  private m = new THREE.Matrix4();
  private q = new THREE.Quaternion();
  private v = new THREE.Vector3();
  private s = new THREE.Vector3();
  private r = rng(3);
  /** Volume currently airborne (m³). */
  inFlight = 0;

  constructor(scene: THREE.Scene, private world: RAPIER.World, private terrain: Terrain, private clods: Clods) {
    const geo = rockGeometry(11, 1, 0);
    const mat = new THREE.MeshStandardMaterial({ color: '#ffffff', roughness: 0.95, flatShading: true });
    this.mesh = new THREE.InstancedMesh(geo, mat, MAX);
    this.mesh.count = 0;
    this.mesh.castShadow = true;
    this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
    this.mesh.setColorAt(0, DIRT_TINTS[0]);
    scene.add(this.mesh);
  }

  get count() { return this.items.length; }

  spawn(pos: THREE.Vector3, vel: THREE.Vector3, volume: number) {
    if (this.items.length >= MAX) {
      // Out of particles: retire the oldest one into the ground to make room.
      let oldest = 0;
      for (let k = 1; k < this.items.length; k++) if (this.items[k].age > this.items[oldest].age) oldest = k;
      this.retire(oldest);
    }
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(pos.x, pos.y, pos.z)
        .setLinvel(vel.x, vel.y, vel.z)
        .setAngvel({ x: this.r() * 6 - 3, y: this.r() * 6 - 3, z: this.r() * 6 - 3 })
        .setLinearDamping(0.3)
        .setAngularDamping(1.5)
        .setCcdEnabled(false),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.ball(RADIUS).setDensity(1600).setFriction(1.1).setRestitution(0.05)
        .setCollisionGroups(GROUPS_EXTRA.particle),
      body,
    );
    this.items.push({ body, volume, age: 0, still: 0, scale: RADIUS * (0.9 + this.r() * 0.5), tint: Math.floor(this.r() * DIRT_TINTS.length) });
    this.inFlight += volume;
  }

  update(dt: number) {
    for (let k = this.items.length - 1; k >= 0; k--) {
      const p = this.items[k];
      p.age += dt;
      const t = p.body.translation();
      const lv = p.body.linvel();
      const speed = Math.hypot(lv.x, lv.y, lv.z);
      p.still = speed < 0.2 ? p.still + dt : 0;
      const ground = this.terrain.heightAt(t.x, t.z);
      const outOfWorld = !this.terrain.inBounds(t.x, t.z, 0.5) || t.y < ground - 1.5;
      const nearGround = t.y - ground < 0.6;
      if ((p.still > 1.5 && nearGround) || p.age > 25 || outOfWorld) {
        this.retire(k);
      }
    }
  }

  /** Merge particle k into the terrain (exact volume) and free it. */
  private retire(k: number) {
    const p = this.items[k];
    const t = p.body.translation();
    if (this.terrain.inBounds(t.x, t.z, 1)) {
      this.terrain.depositAt(t.x, t.z, p.volume);
      if (this.r() < 0.85) this.clods.add(t.x, t.z, p.scale * (0.6 + this.r() * 0.6), p.tint);
    } else {
      // Fell outside the plot: return it to the nearest edge so nothing is lost.
      const lim = 62;
      this.terrain.depositAt(Math.max(-lim, Math.min(lim, t.x)), Math.max(-lim, Math.min(lim, t.z)), p.volume);
    }
    this.world.removeRigidBody(p.body);
    this.inFlight -= p.volume;
    this.items[k] = this.items[this.items.length - 1];
    this.items.pop();
  }

  sync() {
    const n = this.items.length;
    for (let k = 0; k < n; k++) {
      const p = this.items[k];
      const t = p.body.translation(), r = p.body.rotation();
      this.v.set(t.x, t.y, t.z);
      this.q.set(r.x, r.y, r.z, r.w);
      this.s.setScalar(p.scale);
      this.m.compose(this.v, this.q, this.s);
      this.mesh.setMatrixAt(k, this.m);
      this.mesh.setColorAt(k, DIRT_TINTS[p.tint]);
    }
    this.mesh.count = n;
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
  }
}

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
