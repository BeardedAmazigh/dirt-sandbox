import * as THREE from 'three';
import type { Terrain } from './terrain';

/**
 * Tyre and track prints left on the ground. Each wheel or track that bears on the ground lays a
 * strip behind it along the path it actually took: a tyre leaves its tread's chevron lugs, a
 * crawler track the bars of its grousers. The prints are lit relief (a normal map from the
 * tread's height), darker pressed soil, sitting in the shallow ruts the machines press into the
 * ground (Terrain.press). They fade over a few minutes, and a print whose ground has since been
 * dug, filled or washed away disappears with it.
 */

export type TraceKind = 'tyre' | 'track';

/** Segments kept per kind (a ring: the oldest is reused first). */
const CAP = 6000;
/** How long a print lasts (s) before it has faded out, and when the fade starts. */
const LIFE = 360, FADE_FROM = 200;
/** Height above the ground the print floats (m): enough to clear the terrain mesh's facets. */
const LIFT = 0.035;
/** A print whose ground has moved this much (m) since it was laid is gone. */
const MOVED = 0.09;
/** Columns across a print: the edges and the middle, so it follows a rut's dip. */
const COLS = 3;

interface Emitter { x: number; z: number; v: number; l: THREE.Vector3; c: THREE.Vector3; r: THREE.Vector3; seen: number }

/** A tread pattern as heights 0..1 (1 = soil pressed deepest, a lug's groove) over one pitch. */
function treadHeight(kind: TraceKind, u: number, v: number) {
  const edge = Math.min(1, u / 0.1, (1 - u) / 0.1);
  if (kind === 'track') {
    // Grouser bars across the shoe, the gap between shoes, and the shoe plate pressed flat between.
    const f = v - Math.floor(v);
    const bar = Math.max(0, 1 - Math.abs(f - 0.12) / 0.09);
    return Math.min(1, 0.45 + 0.55 * Math.min(1, bar * 1.6)) * edge;
  }
  // A directional lug tread: lugs run in from each shoulder at an angle, staggered side to side,
  // with a plain rib down the middle.
  const side = u < 0.5 ? 0 : 0.5, d = Math.abs(u - 0.5);
  const f = 2 * v + d * 2.4 + side;
  const lug = d > 0.06 ? Math.max(0, 1 - Math.abs(f - Math.floor(f) - 0.25) / 0.13) * Math.min(1, (0.5 - d) / 0.06 + 0.4) : 0;
  return Math.min(1, 0.35 + 0.65 * Math.min(1, lug * 1.8)) * edge;
}

function treadTextures(kind: TraceKind) {
  const W = 64, H = 64;
  const h = new Float32Array(W * H);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) h[y * W + x] = treadHeight(kind, (x + 0.5) / W, (y + 0.5) / H);
  const col = new Uint8Array(W * H * 4), nrm = new Uint8Array(W * H * 4);
  const at = (x: number, y: number) => h[((y + H) % H) * W + Math.min(W - 1, Math.max(0, x))];
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const i = (y * W + x) * 4, d = h[y * W + x];
    const u = (x + 0.5) / W, edge = Math.min(1, u / 0.12, (1 - u) / 0.12);
    // Pressed soil: dark, smeared and damp-looking in the grooves; the soil squeezed up between
    // the lugs lighter and drier.
    const t = Math.min(1, Math.max(0, (d - 0.35) / 0.65));
    col[i] = 140 + (64 - 140) * t; col[i + 1] = 94 + (37 - 94) * t; col[i + 2] = 64 + (24 - 64) * t;
    col[i + 3] = 255 * Math.min(1, edge * (0.5 + 0.42 * t));
    // Normal of the pressed surface: the grooves are low (d high).
    const k = 3;
    const dx = (at(x + 1, y) - at(x - 1, y)) * k, dy = (at(x, y + 1) - at(x, y - 1)) * k;
    const n = new THREE.Vector3(dx, dy, 1).normalize();
    nrm[i] = (n.x * 0.5 + 0.5) * 255; nrm[i + 1] = (n.y * 0.5 + 0.5) * 255; nrm[i + 2] = (n.z * 0.5 + 0.5) * 255; nrm[i + 3] = 255;
  }
  const mk = (data: Uint8Array, srgb: boolean) => {
    const t = new THREE.DataTexture(data, W, H, THREE.RGBAFormat);
    t.wrapS = THREE.ClampToEdgeWrapping; t.wrapT = THREE.RepeatWrapping;
    t.magFilter = THREE.LinearFilter; t.minFilter = THREE.LinearMipmapLinearFilter; t.generateMipmaps = true;
    t.anisotropy = 4;
    if (srgb) t.colorSpace = THREE.SRGBColorSpace;
    t.needsUpdate = true;
    return t;
  };
  return { map: mk(col, true), normal: mk(nrm, false) };
}

class Strip {
  readonly mesh: THREE.Mesh;
  private pos: Float32Array; private uv: Float32Array; private born: Float32Array;
  /** Per segment: the ground height it was laid on at its middle, and where (for the check). */
  private ground: Float32Array; private where: Float32Array;
  private next = 0; private count = 0; private check = 0;
  private dirtyLo = Infinity; private dirtyHi = -1;
  private geo = new THREE.BufferGeometry();
  readonly time = { value: 0 };

  constructor(kind: TraceKind) {
    const vps = COLS * 2;
    this.pos = new Float32Array(CAP * vps * 3);
    this.uv = new Float32Array(CAP * vps * 2);
    this.born = new Float32Array(CAP * vps).fill(-1e9);
    this.ground = new Float32Array(CAP);
    this.where = new Float32Array(CAP * 2);
    const idx = new Uint32Array(CAP * (COLS - 1) * 6);
    for (let s = 0, k = 0; s < CAP; s++) {
      const b = s * vps;
      for (let c = 0; c < COLS - 1; c++) {
        const a0 = b + c, a1 = b + c + 1, b0 = b + COLS + c, b1 = b + COLS + c + 1;
        // Wound to face up (the columns run left to right across the direction of travel).
        idx[k++] = a0; idx[k++] = a1; idx[k++] = b0;
        idx[k++] = a1; idx[k++] = b1; idx[k++] = b0;
      }
    }
    const g = this.geo;
    g.setAttribute('position', new THREE.BufferAttribute(this.pos, 3).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('uv', new THREE.BufferAttribute(this.uv, 2).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('aBorn', new THREE.BufferAttribute(this.born, 1).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('normal', new THREE.BufferAttribute(new Float32Array(CAP * vps * 3).map((_, i) => (i % 3 === 1 ? 1 : 0)), 3));
    g.setIndex(new THREE.BufferAttribute(idx, 1));
    g.setDrawRange(0, 0);
    const tex = treadTextures(kind);
    const mat = new THREE.MeshStandardMaterial({
      map: tex.map, normalMap: tex.normal, normalScale: new THREE.Vector2(2, 2),
      roughness: 1, metalness: 0, transparent: true, depthWrite: false,
      polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -4,
    });
    mat.onBeforeCompile = (sh) => {
      sh.uniforms.uTime = this.time;
      sh.vertexShader = sh.vertexShader
        .replace('#include <common>', `#include <common>
attribute float aBorn;
uniform float uTime;
varying float vFade;`)
        .replace('#include <begin_vertex>', `#include <begin_vertex>
vFade = 1.0 - smoothstep(${FADE_FROM.toFixed(1)}, ${LIFE.toFixed(1)}, uTime - aBorn);`);
      sh.fragmentShader = sh.fragmentShader
        .replace('#include <common>', `#include <common>
varying float vFade;`)
        .replace('#include <alphamap_fragment>', `#include <alphamap_fragment>
diffuseColor.a *= vFade;`);
    };
    // Each segment's tangent frame is its own (the normal map is in uv space): with flat ground
    // the default derivative-based frame is right.
    this.mesh = new THREE.Mesh(g, mat);
    this.mesh.frustumCulled = false;
    this.mesh.receiveShadow = true;
    this.mesh.renderOrder = 1;
  }

  /** Lay one segment from the emitter's last edge to the new one. */
  add(e: Emitter, l: THREE.Vector3, c: THREE.Vector3, r: THREE.Vector3, v1: number, now: number) {
    const s = this.next, vps = COLS * 2;
    const rows = [[e.l, e.c, e.r, e.v], [l, c, r, v1]] as const;
    for (let row = 0; row < 2; row++) {
      for (let col = 0; col < COLS; col++) {
        const p = rows[row][col] as THREE.Vector3, k = s * vps + row * COLS + col;
        this.pos[k * 3] = p.x; this.pos[k * 3 + 1] = p.y; this.pos[k * 3 + 2] = p.z;
        this.uv[k * 2] = col / (COLS - 1); this.uv[k * 2 + 1] = rows[row][3] as number;
        this.born[k] = now;
      }
    }
    this.ground[s] = (e.c.y + c.y) / 2 - LIFT;
    this.where[s * 2] = (e.c.x + c.x) / 2; this.where[s * 2 + 1] = (e.c.z + c.z) / 2;
    this.dirty(s);
    this.next = (s + 1) % CAP;
    this.count = Math.min(CAP, this.count + 1);
    this.geo.setDrawRange(0, this.count * (COLS - 1) * 6);
  }

  private dirty(s: number) { this.dirtyLo = Math.min(this.dirtyLo, s); this.dirtyHi = Math.max(this.dirtyHi, s); }

  /** Check a share of the prints against the ground under them; push the changes to the GPU. */
  update(T: Terrain, now: number) {
    this.time.value = now;
    const vps = COLS * 2, n = Math.min(this.count, 400);
    for (let i = 0; i < n; i++) {
      const s = this.check = (this.check + 1) % Math.max(1, this.count);
      if (this.born[s * vps] < -1e8) continue;
      const y = T.heightAt(this.where[s * 2], this.where[s * 2 + 1]);
      const dy = y - this.ground[s];
      if (Math.abs(dy) > MOVED) {
        for (let k = 0; k < vps; k++) this.born[s * vps + k] = -1e9;
        this.dirty(s);
      } else if (Math.abs(dy) > 0.01) {
        // The rut under it deepened (or a little soil settled): follow the ground.
        for (let k = 0; k < vps; k++) {
          const j = (s * vps + k) * 3;
          this.pos[j + 1] = T.heightAt(this.pos[j], this.pos[j + 2]) + LIFT;
        }
        this.ground[s] = y;
        this.dirty(s);
      }
    }
    if (this.dirtyHi >= 0) {
      const g = this.geo, a = this.dirtyLo * vps, cnt = (this.dirtyHi - this.dirtyLo + 1) * vps;
      for (const [name, size] of [['position', 3], ['uv', 2], ['aBorn', 1]] as const) {
        const at = g.attributes[name] as THREE.BufferAttribute;
        at.clearUpdateRanges();
        at.addUpdateRange(a * size, cnt * size);
        at.needsUpdate = true;
      }
      this.dirtyLo = Infinity; this.dirtyHi = -1;
    }
  }

  clear() { this.born.fill(-1e9); this.count = 0; this.next = 0; this.geo.setDrawRange(0, 0); (this.geo.attributes.aBorn as THREE.BufferAttribute).needsUpdate = true; }
}

/** One pitch of the tread pattern repeats over this many tyre (or track) widths. */
const PITCH = { tyre: 1.4, track: 0.45 };
/** Distance (m) a wheel moves before its print gets a new segment. */
const STEP = 0.3;

export class Traces {
  readonly group = new THREE.Group();
  private strips: Record<TraceKind, Strip>;
  private emitters = new Map<string, Emitter>();
  private terrain: Terrain | null = null;
  private now = 0;
  private tmp = [new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3()];

  constructor() {
    this.strips = { tyre: new Strip('tyre'), track: new Strip('track') };
    this.group.add(this.strips.tyre.mesh, this.strips.track.mesh);
    this.group.name = 'traces';
  }

  attach(T: Terrain) { this.terrain = T; }

  /**
   * A wheel or track (`key`, stable per contact) bearing on the ground at (x, z), `width` wide.
   * Call every step it touches; the print breaks where it lifts off (it isn't called) or jumps.
   */
  touch(key: string, kind: TraceKind, x: number, z: number, width: number) {
    const T = this.terrain;
    if (!T) return;
    const e = this.emitters.get(key);
    if (!e || this.now - e.seen > 0.25 || Math.hypot(x - e.x, z - e.z) > 3) {
      const [l, c, r] = this.edge(x, z, 1, 0, width, this.tmp);
      this.emitters.set(key, { x, z, v: 0, l: l.clone(), c: c.clone(), r: r.clone(), seen: this.now });
      if (e) this.fixStart(this.emitters.get(key)!, x, z, width);
      return;
    }
    e.seen = this.now;
    const dx = x - e.x, dz = z - e.z, d = Math.hypot(dx, dz);
    if (d < STEP) return;
    const [l, c, r] = this.edge(x, z, dx / d, dz / d, width, this.tmp);
    // The first segment's start edge was laid before the direction was known: square it up.
    if (e.v === 0) this.fixStart(e, e.x, e.z, width, dx / d, dz / d);
    const v1 = e.v + d / (width * PITCH[kind]);
    this.strips[kind].add(e, l, c, r, v1, this.now);
    e.x = x; e.z = z; e.v = v1 % 64;
    if (e.v === 0) e.v = 1e-3;
    e.l.copy(l); e.c.copy(c); e.r.copy(r);
  }

  private tmp2 = [new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3()];
  private fixStart(e: Emitter, x: number, z: number, width: number, fx = 1, fz = 0) {
    const [l, c, r] = this.edge(x, z, fx, fz, width, this.tmp2);
    e.l.copy(l); e.c.copy(c); e.r.copy(r);
  }

  private edge(x: number, z: number, fx: number, fz: number, width: number, out: THREE.Vector3[]) {
    const T = this.terrain!, hw = width / 2, rx = -fz * hw, rz = fx * hw;
    out[0].set(x - rx, 0, z - rz); out[1].set(x, 0, z); out[2].set(x + rx, 0, z + rz);
    for (const p of out) p.y = T.heightAt(p.x, p.z) + LIFT;
    return out;
  }

  update(dt: number) {
    this.now += dt;
    if (!this.terrain) return;
    this.strips.tyre.update(this.terrain, this.now);
    this.strips.track.update(this.terrain, this.now);
  }

  clear() { this.strips.tyre.clear(); this.strips.track.clear(); this.emitters.clear(); }
}

/** The one set of prints in the world, shared by every machine. */
export const traces = new Traces();
