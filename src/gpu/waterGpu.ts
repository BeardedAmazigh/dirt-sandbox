import * as THREE from 'three';
import { Terrain, N, CELL, HALF } from '../terrain';
import { waterShader } from '../watershade';

/**
 * Free water on the GPU: the same "virtual pipes" shallow-water model as the CPU version
 * (water.ts), on a grid twice as fine (one cell per terrain cell, 0.25 m), run in fragment
 * shaders on WebGL2 float textures, every cell every step. The surface is drawn straight from
 * the textures. A summary at the CPU grid's resolution (0.5 m: depth, flow, falls) is read back
 * a band at a time, without stalling, for the game's own questions (is this wheel in water?).
 */

/** Fine cells per side, and their size. */
export const FS = N;
const FWC = CELL;
/** Coarse (CPU) cells per side. */
const CS = N / 2;
const G = 9.81;
/** Two steps per 30 Hz tick: the finer grid wants the shorter step. */
const DT = 1 / 60;
const AREA = FWC * FWC;
const PIPE = DT * G * FWC;
const NONE = -1e9;
const MIN_DEPTH = 0.004;
const SOAK = 0.0004, FILM = 0.015;
/** Wet ground dries in about half a minute. */
const DRY = 8 / 255;
const MAX_PUSH = 32;
/** Fine cells per drawn tile side (8 m). */
export const FT = 32;
const FNT = FS / FT;
/** Coarse rows read back per frame. */
const BAND = 96;

const QUAD_VS = /* glsl */ `void main() { gl_Position = vec4(position.xy, 0.0, 1.0); }`;

const COMMON = /* glsl */ `
precision highp float;
precision highp sampler2D;
out highp vec4 fragOut;
uniform sampler2D uState; // r: wet (0..1), g: depth
uniform sampler2D uFlux;  // +x, -x, +z, -z outflow (m³/s)
uniform sampler2D uBed;   // r: bed height
uniform sampler2D uStatic; // r: river level, g: outflow level, b: roughness g·n²
const float NONE = ${NONE.toFixed(1)};
const int FS = ${FS};
float dep(ivec2 c) { return texelFetch(uState, c, 0).g; }
float bed(ivec2 c) { return texelFetch(uBed, c, 0).r; }
float lvl(ivec2 c) { return bed(c) + dep(c); }
`;

const FLUX_FS = /* glsl */ `${COMMON}
uniform vec4 uPush[${MAX_PUSH}];
uniform float uPushS[${MAX_PUSH}];
uniform int uNPush;
void main() {
  ivec2 c = ivec2(gl_FragCoord.xy);
  float d = dep(c);
  vec4 f = texelFetch(uFlux, c, 0);
  // Machines dragging the water: the net flow out of their cell eased towards 45% of their velocity.
  for (int k = 0; k < ${MAX_PUSH}; k++) {
    if (k >= uNPush) break;
    if (ivec2(uPush[k].xy) != c) continue;
    float q = d * ${FWC} * 0.45, e = uPushS[k];
    float nx = f.x - f.y + (q * uPush[k].z - (f.x - f.y)) * e;
    float nz = f.z - f.w + (q * uPush[k].w - (f.z - f.w)) * e;
    f = vec4(max(0.0, nx), max(0.0, -nx), max(0.0, nz), max(0.0, -nz));
  }
  if (d <= 0.0 || c.x == 0 || c.y == 0 || c.x == FS - 1 || c.y == FS - 1) { fragOut = vec4(0.0); return; }
  float h = bed(c) + d;
  float dd = max(d, 0.02);
  float sp = (f.x + f.y + f.z + f.w) / (${FWC} * dd);
  float rough = texelFetch(uStatic, c, 0).b;
  float damp = 1.0 / (1.0 + ${DT} * (0.004 + 0.06 * max(0.0, 1.0 - sp * 5.0) + rough * sp / pow(dd, 4.0 / 3.0) + 0.0015 / (d * d + 2e-4)));
  vec4 o = max(vec4(0.0), f * damp + ${PIPE} * (h - vec4(lvl(c + ivec2(1, 0)), lvl(c - ivec2(1, 0)), lvl(c + ivec2(0, 1)), lvl(c - ivec2(0, 1)))));
  float sum = o.x + o.y + o.z + o.w;
  if (sum > 0.0) o *= min(1.0, (d * ${AREA}) / (sum * ${DT}));
  fragOut = o;
}`;

const DEPTH_FS = /* glsl */ `${COMMON}
void main() {
  ivec2 c = ivec2(gl_FragCoord.xy);
  vec4 st = texelFetch(uState, c, 0);
  float d = st.g;
  vec4 f = texelFetch(uFlux, c, 0);
  float outf = f.x + f.y + f.z + f.w;
  float inn = 0.0;
  if (c.x > 0) inn += texelFetch(uFlux, c - ivec2(1, 0), 0).x;
  if (c.x < FS - 1) inn += texelFetch(uFlux, c + ivec2(1, 0), 0).y;
  if (c.y > 0) inn += texelFetch(uFlux, c - ivec2(0, 1), 0).z;
  if (c.y < FS - 1) inn += texelFetch(uFlux, c + ivec2(0, 1), 0).w;
  float nd = d;
  vec4 s = texelFetch(uStatic, c, 0);
  float b = bed(c);
  if (d > 0.0 || inn > 0.0) {
    nd = d + ${DT} * (inn - outf) / ${AREA};
    if (c.x == 0 || c.y == 0 || c.x == FS - 1 || c.y == FS - 1) nd = 0.0;
    else if (s.g > NONE) nd = min(nd, max(0.0, s.g - b));
    else if (nd < ${FILM}) nd = max(0.0, nd - ${SOAK} * ${DT});
    if (nd < 1e-6) nd = 0.0;
  }
  // The river's inflow holds its level.
  if (s.r > NONE) nd = max(0.0, s.r - b);
  float wet = nd > ${MIN_DEPTH} ? 1.0 : max(0.0, st.r - ${DRY} * ${DT});
  fragOut = vec4(wet, nd, 0.0, 0.0);
}`;

/** Flow velocity at a fine cell (m/s), from the pipes on its four sides. */
const VEL = /* glsl */ `
vec2 vel(ivec2 c) {
  float d = max(dep(c), 0.02) * ${FWC};
  vec4 f = texelFetch(uFlux, c, 0);
  float inL = c.x > 0 ? texelFetch(uFlux, c - ivec2(1, 0), 0).x - f.y : 0.0;
  float inR = c.x < FS - 1 ? f.x - texelFetch(uFlux, c + ivec2(1, 0), 0).y : 0.0;
  float inD = c.y > 0 ? texelFetch(uFlux, c - ivec2(0, 1), 0).z - f.w : 0.0;
  float inU = c.y < FS - 1 ? f.z - texelFetch(uFlux, c + ivec2(0, 1), 0).w : 0.0;
  return vec2(inL + inR, inD + inU) * 0.5 / d;
}
// Water tumbling into this cell from a higher one, or pouring over its lip into a lower one.
float fall(ivec2 c) {
  float hs = lvl(c), fl = 0.0;
  vec4 f = texelFetch(uFlux, c, 0);
  if (c.x > 0) fl = max(fl, (bed(c - ivec2(1, 0)) - hs) * texelFetch(uFlux, c - ivec2(1, 0), 0).x);
  if (c.x < FS - 1) fl = max(fl, (bed(c + ivec2(1, 0)) - hs) * texelFetch(uFlux, c + ivec2(1, 0), 0).y);
  if (c.y > 0) fl = max(fl, (bed(c - ivec2(0, 1)) - hs) * texelFetch(uFlux, c - ivec2(0, 1), 0).z);
  if (c.y < FS - 1) fl = max(fl, (bed(c + ivec2(0, 1)) - hs) * texelFetch(uFlux, c + ivec2(0, 1), 0).w);
  float lip = 0.0;
  if (c.x < FS - 1) lip = max(lip, (hs - lvl(c + ivec2(1, 0)) - 0.2) * f.x);
  if (c.x > 0) lip = max(lip, (hs - lvl(c - ivec2(1, 0)) - 0.2) * f.y);
  if (c.y < FS - 1) lip = max(lip, (hs - lvl(c + ivec2(0, 1)) - 0.2) * f.z);
  if (c.y > 0) lip = max(lip, (hs - lvl(c - ivec2(0, 1)) - 0.2) * f.w);
  // In the units of the CPU grid's cells (flows there are twice as wide).
  return max(fl, lip * 0.6) * 2.0;
}
`;

/** Coarse summary: mean depth, depth-weighted flow, the biggest fall (r, g, b, a). */
const SUMMARY_FS = /* glsl */ `${COMMON}${VEL}
void main() {
  ivec2 C = ivec2(gl_FragCoord.xy) * 2;
  float ds = 0.0, fl = 0.0; vec2 v = vec2(0.0); float w = 0.0;
  for (int k = 0; k < 4; k++) {
    ivec2 c = C + ivec2(k & 1, k >> 1);
    float d = dep(c);
    ds += d;
    if (d > ${MIN_DEPTH}) { v += vel(c) * d; w += d; fl = max(fl, fall(c)); }
  }
  fragOut = vec4(ds * 0.25, w > 0.0 ? v / w : vec2(0.0), fl);
}`;

/** Wet ground for the terrain's shader, at the coarse grid (bytes, filtered). */
const WET_FS = /* glsl */ `${COMMON}
void main() {
  ivec2 C = ivec2(gl_FragCoord.xy) * 2;
  float w = 0.0;
  for (int k = 0; k < 4; k++) w = max(w, texelFetch(uState, C + ivec2(k & 1, k >> 1), 0).r);
  fragOut = vec4(w, 0.0, 0.0, 1.0);
}`;

function target(size: number, type: THREE.TextureDataType, filter: THREE.MagnificationTextureFilter = THREE.NearestFilter) {
  return new THREE.WebGLRenderTarget(size, size, {
    type, format: THREE.RGBAFormat, minFilter: filter as THREE.MinificationTextureFilter, magFilter: filter,
    depthBuffer: false, stencilBuffer: false, generateMipmaps: false,
  });
}

/** What the GPU water needs from the CPU water at start: its river and its free water, on the coarse grid. */
export interface CoarseWater {
  bed: Float32Array; depth: Float32Array; river: Float32Array; outLevel: Float32Array; rough: Float32Array;
  fxp: Float32Array; fxn: Float32Array; fzp: Float32Array; fzn: Float32Array;
}

export class WaterGpu {
  private state: THREE.WebGLRenderTarget[];
  private flux: THREE.WebGLRenderTarget[];
  private summary: THREE.WebGLRenderTarget;
  readonly wet: THREE.WebGLRenderTarget;
  private bedTex: THREE.DataTexture;
  private bedData: Float32Array;
  private staticTex: THREE.DataTexture;
  private fluxMat: THREE.ShaderMaterial; private depthMat: THREE.ShaderMaterial;
  private sumMat: THREE.ShaderMaterial; private wetMat: THREE.ShaderMaterial;
  private quad: THREE.Mesh; private scene = new THREE.Scene(); private cam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  private cur = 0;
  private pushes: number[] = [];
  private band = 0;
  private reading = false;
  private readBuf = new Float32Array(CS * BAND * 4);
  /** The newest summary rows read back: [row0, rows, data] (taken by takeRows). */
  private rows: { b0: number; n: number; data: Float32Array }[] = [];
  private wetTimer = 0;
  private ticked = false;
  private readSkip = false;

  constructor(private gl: THREE.WebGLRenderer, private terrain: Terrain, init: CoarseWater) {
    const F = THREE.FloatType;
    this.state = [target(FS, F), target(FS, F)];
    this.flux = [target(FS, F), target(FS, F)];
    this.summary = target(CS, F);
    this.wet = target(CS, THREE.UnsignedByteType, THREE.LinearFilter);
    // Bed: the terrain under each fine cell (its four corners).
    this.bedData = new Float32Array(FS * FS);
    this.refreshBed(0, 0, FS - 1, FS - 1);
    this.bedTex = new THREE.DataTexture(this.bedData, FS, FS, THREE.RedFormat, F);
    this.bedTex.needsUpdate = true;
    // River, outflow and roughness, and the starting water: the coarse cells' own, shared by their four fine cells.
    const st = new Float32Array(FS * FS * 4), s0 = new Float32Array(FS * FS * 4), f0 = new Float32Array(FS * FS * 4);
    for (let b = 0; b < FS; b++) for (let a = 0; a < FS; a++) {
      const i = b * FS + a, j = (b >> 1) * CS + (a >> 1);
      st[i * 4] = init.river[j]; st[i * 4 + 1] = init.outLevel[j]; st[i * 4 + 2] = init.rough[j];
      const level = init.depth[j] > 0 ? init.bed[j] + init.depth[j] : NONE;
      const d = level > NONE ? Math.max(0, level - this.bedData[i]) : 0;
      s0[i * 4] = d > MIN_DEPTH ? 1 : 0; s0[i * 4 + 1] = d;
      if (d > 0) { f0[i * 4] = init.fxp[j] / 2; f0[i * 4 + 1] = init.fxn[j] / 2; f0[i * 4 + 2] = init.fzp[j] / 2; f0[i * 4 + 3] = init.fzn[j] / 2; }
    }
    this.staticTex = new THREE.DataTexture(st, FS, FS, THREE.RGBAFormat, F);
    this.staticTex.needsUpdate = true;
    const mat = (fs: string, extra: Record<string, THREE.IUniform> = {}) => new THREE.ShaderMaterial({
      glslVersion: THREE.GLSL3, vertexShader: QUAD_VS, fragmentShader: fs, depthTest: false, depthWrite: false,
      uniforms: { uState: { value: null }, uFlux: { value: null }, uBed: { value: this.bedTex }, uStatic: { value: this.staticTex }, ...extra },
    });
    this.fluxMat = mat(FLUX_FS, {
      uPush: { value: Array.from({ length: MAX_PUSH }, () => new THREE.Vector4()) },
      uPushS: { value: new Array(MAX_PUSH).fill(0) }, uNPush: { value: 0 },
    });
    this.depthMat = mat(DEPTH_FS);
    this.sumMat = mat(SUMMARY_FS);
    this.wetMat = mat(WET_FS);
    this.quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), this.fluxMat);
    this.quad.frustumCulled = false;
    this.scene.add(this.quad);
    // Starting water into the state and flux targets.
    const upload = (rt: THREE.WebGLRenderTarget, data: Float32Array) => {
      const t = new THREE.DataTexture(data, FS, FS, THREE.RGBAFormat, F);
      t.needsUpdate = true;
      const copy = new THREE.ShaderMaterial({
        glslVersion: THREE.GLSL3, vertexShader: QUAD_VS, depthTest: false, depthWrite: false, uniforms: { uSrc: { value: t } },
        fragmentShader: 'precision highp float; out highp vec4 fragOut; uniform sampler2D uSrc; void main() { fragOut = texelFetch(uSrc, ivec2(gl_FragCoord.xy), 0); }',
      });
      this.run(copy, rt);
      copy.dispose(); t.dispose();
    };
    upload(this.state[0], s0);
    upload(this.flux[0], f0);
    this.run(this.wetMat, this.wet, { uState: this.state[0].texture });
  }

  private run(m: THREE.ShaderMaterial, rt: THREE.WebGLRenderTarget, u: Record<string, THREE.Texture> = {}) {
    for (const k in u) m.uniforms[k].value = u[k];
    this.quad.material = m;
    const prev = this.gl.getRenderTarget();
    this.gl.setRenderTarget(rt);
    this.gl.render(this.scene, this.cam);
    this.gl.setRenderTarget(prev);
  }

  /** Fine cells' beds from the terrain heights, over a fine-cell rectangle. */
  private refreshBed(a0: number, b0: number, a1: number, b1: number) {
    const T = this.terrain, V = N + 1, B = this.bedData;
    for (let b = b0; b <= b1; b++) for (let a = a0; a <= a1; a++) {
      const i = b * V + a;
      B[b * FS + a] = (T.height(i) + T.height(i + 1) + T.height(i + V) + T.height(i + V + 1)) * 0.25;
    }
  }

  /** Terrain changed in the vertex rect: new beds there. */
  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const a0 = Math.max(0, x0 - 1), a1 = Math.min(FS - 1, x1), b0 = Math.max(0, z0 - 1), b1 = Math.min(FS - 1, z1);
    this.refreshBed(a0, b0, a1, b1);
    // Before the first step the whole texture goes up; after it, just the changed rectangle (gathered
    // over the frame, sent at the next tick). (three's texture update ranges take single RGBA rows only.)
    if (!this.ticked) { this.bedTex.needsUpdate = true; return; }
    const d = this.bedDirty;
    if (d[2] < 0) { d[0] = a0; d[1] = b0; d[2] = a1; d[3] = b1; }
    else { d[0] = Math.min(d[0], a0); d[1] = Math.min(d[1], b0); d[2] = Math.max(d[2], a1); d[3] = Math.max(d[3], b1); }
  }
  /** Fine-cell rectangle of bed changed since the last upload (a0, b0, a1, b1; a1 < 0 for none). */
  private bedDirty = [0, 0, -1, -1];
  /** The bed heights as a texture never drawn with, as the source of the rectangle uploads. */
  private bedSrc: THREE.DataTexture | null = null;
  private box = new THREE.Box2();
  private at = new THREE.Vector2();

  private flushBed() {
    const d = this.bedDirty;
    if (d[2] < 0) return;
    if (!this.bedSrc) this.bedSrc = new THREE.DataTexture(this.bedData, FS, FS, THREE.RedFormat, THREE.FloatType);
    this.box.min.set(d[0], d[1]); this.box.max.set(d[2] + 1, d[3] + 1);
    this.gl.copyTextureToTexture(this.bedSrc, this.bedTex, this.box, this.at.set(d[0], d[1]));
    d[2] = -1;
  }

  /** A machine part dragging the water at (x, z) (see WaterSim.push). */
  push(x: number, z: number, vx: number, vz: number, strength: number) {
    if (this.pushes.length >= MAX_PUSH * 5) return;
    const a = Math.floor((x + HALF) / FWC), b = Math.floor((z + HALF) / FWC);
    if (a < 1 || b < 1 || a >= FS - 1 || b >= FS - 1) return;
    this.pushes.push(a, b, vx, vz, strength);
  }

  /** One 30 Hz tick: two steps of the pipes, the summary for the CPU, and a band of it read back. */
  tick() {
    this.flushBed();
    const P = this.fluxMat.uniforms, pv = P.uPush.value as THREE.Vector4[], ps = P.uPushS.value as number[];
    const np = Math.min(MAX_PUSH, this.pushes.length / 5);
    for (let k = 0; k < np; k++) { pv[k].set(this.pushes[k * 5], this.pushes[k * 5 + 1], this.pushes[k * 5 + 2], this.pushes[k * 5 + 3]); ps[k] = this.pushes[k * 5 + 4]; }
    this.pushes.length = 0;
    for (let s = 0; s < 2; s++) {
      P.uNPush.value = s === 0 ? np : 0;
      const a = this.cur, b = 1 - a;
      this.run(this.fluxMat, this.flux[b], { uState: this.state[a].texture, uFlux: this.flux[a].texture });
      this.run(this.depthMat, this.state[b], { uState: this.state[a].texture, uFlux: this.flux[b].texture });
      this.cur = b;
    }
    this.run(this.sumMat, this.summary, { uState: this.stateTex, uFlux: this.fluxTex });
    this.ticked = true;
    this.readBand();
  }

  get stateTex() { return this.state[this.cur].texture; }
  get fluxTex() { return this.flux[this.cur].texture; }
  get bedTexture() { return this.bedTex; }

  /** Wet ground for the terrain (refreshed a few times a second). */
  updateWet(dt: number) {
    this.wetTimer -= dt;
    if (this.wetTimer > 0) return;
    this.wetTimer = 0.25;
    this.run(this.wetMat, this.wet, { uState: this.stateTex });
  }

  /** Read the next band of the summary back, without waiting for the GPU. */
  private readBand() {
    // A band every other tick: the whole map about every half second.
    if (this.reading || (this.readSkip = !this.readSkip)) return;
    this.reading = true;
    const b0 = this.band;
    this.band = (this.band + BAND) % CS;
    this.gl.readRenderTargetPixelsAsync(this.summary, 0, b0, CS, BAND, this.readBuf).then(() => {
      if (this.disposed) return;
      this.rows.push({ b0, n: BAND, data: this.readBuf.slice() });
      this.reading = false;
    }).catch(() => { this.reading = false; });
  }

  /** Summary rows read back since the last call. */
  takeRows() { const r = this.rows; this.rows = []; return r; }

  /** Free the textures and shaders (the water moves to the CPU). */
  dispose() {
    this.disposed = true;
    for (const t of [...this.state, ...this.flux, this.summary, this.wet]) t.dispose();
    this.bedTex.dispose(); this.staticTex.dispose();
    for (const m of [this.fluxMat, this.depthMat, this.sumMat, this.wetMat]) m.dispose();
    this.quad.geometry.dispose();
    this.rows = [];
  }
  private disposed = false;
}

// ---------------------------------------------------------------- drawing

/** The free water's surface drawn from the GPU textures: one instanced grid, a copy per wet tile. */
export class GpuWaterSurface {
  readonly mesh: THREE.Mesh;
  private geo: THREE.InstancedBufferGeometry;
  private origin: THREE.InstancedBufferAttribute;
  private uniforms: Record<string, THREE.IUniform>;

  constructor(scene: THREE.Scene, readonly gpu: WaterGpu) {
    const VS = FT + 1;
    const pos = new Float32Array(VS * VS * 3), idx: number[] = [];
    for (let z = 0; z < VS; z++) for (let x = 0; x < VS; x++) { const k = z * VS + x; pos[k * 3] = x; pos[k * 3 + 2] = z; }
    for (let z = 0; z < FT; z++) for (let x = 0; x < FT; x++) {
      const a = z * VS + x, b = a + 1, c = a + VS, d = c + 1;
      idx.push(a, c, b, b, c, d);
    }
    this.geo = new THREE.InstancedBufferGeometry();
    this.geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    const nrm = new Float32Array(VS * VS * 3);
    for (let k = 0; k < VS * VS; k++) nrm[k * 3 + 1] = 1;
    this.geo.setAttribute('normal', new THREE.BufferAttribute(nrm, 3));
    this.geo.setIndex(idx);
    this.origin = new THREE.InstancedBufferAttribute(new Float32Array(FNT * FNT * 2), 2);
    this.origin.setUsage(THREE.DynamicDrawUsage);
    this.geo.setAttribute('tileOrigin', this.origin);
    this.geo.instanceCount = 0;
    this.uniforms = { uState: { value: null }, uFlux: { value: null }, uBed: { value: gpu.bedTexture } };
    const mat = new THREE.MeshStandardMaterial({ color: '#2f7f84', roughness: 0.3, metalness: 0, transparent: true, opacity: 1 });
    const u = this.uniforms;
    mat.onBeforeCompile = (sh) => {
      Object.assign(sh.uniforms, u);
      waterShader(sh,
        `attribute vec2 tileOrigin; varying vec4 vWa; varying float vFoam;
         uniform highp sampler2D uState; uniform highp sampler2D uFlux; uniform highp sampler2D uBed;
         const int FS = ${FS};
         float dep(ivec2 c) { return texelFetch(uState, c, 0).g; }
         float bedh(ivec2 c) { return texelFetch(uBed, c, 0).r; }
         float lvl(ivec2 c) { return bedh(c) + dep(c); }`,
        `{
          ivec2 c = min(ivec2(tileOrigin + position.xz), ivec2(FS - 1));
          float d = dep(c), bd = bedh(c);
          bool wetHere = d > ${MIN_DEPTH};
          float y;
          if (wetHere) y = bd + d;
          else {
            // Dry corner: the level of the water beside it, so the surface runs flat into the bank.
            y = -1e9;
            if (c.x > 0 && dep(c - ivec2(1, 0)) > ${MIN_DEPTH}) y = max(y, lvl(c - ivec2(1, 0)));
            if (c.x < FS - 1 && dep(c + ivec2(1, 0)) > ${MIN_DEPTH}) y = max(y, lvl(c + ivec2(1, 0)));
            if (c.y > 0 && dep(c - ivec2(0, 1)) > ${MIN_DEPTH}) y = max(y, lvl(c - ivec2(0, 1)));
            if (c.y < FS - 1 && dep(c + ivec2(0, 1)) > ${MIN_DEPTH}) y = max(y, lvl(c + ivec2(0, 1)));
            y = y < -1e8 ? bd - 0.05 : min(y, bd + 0.3) - 0.01;
          }
          transformed = vec3((float(c.x) + 0.5) * ${FWC} - ${HALF.toFixed(1)}, y - 0.015, (float(c.y) + 0.5) * ${FWC} - ${HALF.toFixed(1)});
          vWp = transformed;
          // Flow: what comes in through each side and goes out through the other.
          float dd = max(d, 0.02) * ${FWC};
          vec4 f = texelFetch(uFlux, c, 0);
          float inL = c.x > 0 ? texelFetch(uFlux, c - ivec2(1, 0), 0).x - f.y : 0.0;
          float inR = c.x < FS - 1 ? f.x - texelFetch(uFlux, c + ivec2(1, 0), 0).y : 0.0;
          float inD = c.y > 0 ? texelFetch(uFlux, c - ivec2(0, 1), 0).z - f.w : 0.0;
          float inU = c.y < FS - 1 ? f.z - texelFetch(uFlux, c + ivec2(0, 1), 0).w : 0.0;
          vec2 v = vec2(inL + inR, inD + inU) * 0.5 / dd;
          float sp = length(v);
          if (sp > 3.0) { v *= 3.0 / sp; sp = 3.0; }
          // Foam: fast water, and water tumbling down from a higher cell.
          float fall = 0.0;
          if (wetHere) {
            float hs = bd + d;
            if (c.x > 0) fall = max(fall, (bedh(c - ivec2(1, 0)) - hs) * texelFetch(uFlux, c - ivec2(1, 0), 0).x);
            if (c.x < FS - 1) fall = max(fall, (bedh(c + ivec2(1, 0)) - hs) * texelFetch(uFlux, c + ivec2(1, 0), 0).y);
            if (c.y > 0) fall = max(fall, (bedh(c - ivec2(0, 1)) - hs) * texelFetch(uFlux, c - ivec2(0, 1), 0).z);
            if (c.y < FS - 1) fall = max(fall, (bedh(c + ivec2(0, 1)) - hs) * texelFetch(uFlux, c + ivec2(0, 1), 0).w);
            float lip = 0.0;
            if (c.x < FS - 1) lip = max(lip, (hs - lvl(c + ivec2(1, 0)) - 0.2) * f.x);
            if (c.x > 0) lip = max(lip, (hs - lvl(c - ivec2(1, 0)) - 0.2) * f.y);
            if (c.y < FS - 1) lip = max(lip, (hs - lvl(c + ivec2(0, 1)) - 0.2) * f.z);
            if (c.y > 0) lip = max(lip, (hs - lvl(c - ivec2(0, 1)) - 0.2) * f.w);
            fall = max(fall, lip * 0.6) * 2.0;
          }
          vWa = vec4(wetHere ? 1.0 : 0.0, d, v);
          vFoam = min(1.0, max(0.0, (sp - 2.5) * 0.8) + fall * 25.0);
        }`,
        'varying vec4 vWa; varying float vFoam;',
        `if (vWa.x < 0.5) discard;
         float depth = vWa.y; vec2 vel = vWa.zw;
         wVel = vel;
         vec3 shallow = vec3(0.2, 0.42, 0.36);
         diffuseColor.rgb = mix(shallow, diffuseColor.rgb, smoothstep(0.05, 0.9, depth));
         diffuseColor.rgb *= mix(1.0, 0.75, smoothstep(0.9, 3.0, depth));
         float br = vn(vWp.xz * 2.4 + vec2(uTime * 0.7, -uTime * 0.4));
         float edge = smoothstep(0.06, 0.0, depth - (br - 0.5) * 0.05);
         float fm = smoothstep(0.42, 0.68, clamp(vFoam + edge * 0.6, 0.0, 1.0) + (br - 0.5) * 0.35);
         wFoam = fm;
         diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.9, 0.96, 0.96), fm * 0.85);
         diffuseColor.a = mix(mix(0.42, 0.86, smoothstep(0.0, 1.0, depth)), 0.95, fm);`);
    };
    this.mesh = new THREE.Mesh(this.geo, mat);
    this.mesh.renderOrder = 1;
    this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
    scene.add(this.mesh);
  }

  dispose() {
    this.mesh.removeFromParent();
    this.geo.dispose();
    (this.mesh.material as THREE.Material).dispose();
  }

  /** Draw the tiles flagged as holding water (fine tile indices), with the current textures. */
  update(tiles: number[]) {
    this.uniforms.uState.value = this.gpu.stateTex;
    this.uniforms.uFlux.value = this.gpu.fluxTex;
    const o = this.origin.array as Float32Array;
    tiles.forEach((t, k) => { o[k * 2] = (t % FNT) * FT; o[k * 2 + 1] = Math.floor(t / FNT) * FT; });
    this.origin.clearUpdateRanges();
    this.origin.addUpdateRange(0, tiles.length * 2);
    this.origin.needsUpdate = true;
    this.geo.instanceCount = tiles.length;
    this.mesh.visible = tiles.length > 0;
  }
}

export const FINE_TILES = FNT;
