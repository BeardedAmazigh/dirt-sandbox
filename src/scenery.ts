import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { Terrain, HALF, N, CELL, groundMaterial } from './terrain';
import { surfaceAt, riverPath, waterAt, MAP_HALF, fertile, riverAt, developed } from './mapgen';
import type { Vegetation } from './vegetation';
import { LAYER_OUTLINE } from './render';
import { fbm, rng, hash2 } from './noise';
import { GROUPS_EXTRA } from './groups';
import { waterShader, waterUniforms } from './watershade';

// ---------------------------------------------------------------- sky & light

export function createSky(scene: THREE.Scene) {
  const geo = new THREE.SphereGeometry(1400, 48, 24);
  const uniforms = {
    top: { value: new THREE.Color(SKY.top) },
    horizon: { value: new THREE.Color(SKY.horizon) },
    sunDir: { value: SKY.sunDir.clone() },
    time: { value: 0 },
  };
  const mat = new THREE.ShaderMaterial({
    side: THREE.BackSide,
    depthWrite: false,
    fog: false,
    uniforms,
    vertexShader: `varying vec3 vP; void main(){ vP = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }`,
    fragmentShader: `uniform vec3 top; uniform vec3 horizon; uniform vec3 sunDir; uniform float time; varying vec3 vP;
      float h21(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
      float vn(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
        return mix(mix(h21(i), h21(i + vec2(1, 0)), f.x), mix(h21(i + vec2(0, 1)), h21(i + vec2(1, 1)), f.x), f.y); }
      float fbm(vec2 p) { float s = 0.0, a = 0.5; for (int i = 0; i < 5; i++) { s += vn(p) * a; p = p * 2.03 + 17.1; a *= 0.5; } return s; }
      void main(){
        vec3 d = normalize(vP);
        float y = d.y, t = pow(clamp(y, 0.0, 1.0), 0.45);
        float sd = max(dot(d, sunDir), 0.0);
        const vec3 warm = vec3(1.0, 0.85, 0.64);
        // A deep blue overhead fading to a pale haze at the horizon, warmer round the sun.
        vec3 col = mix(horizon, top, t);
        col = mix(col, col * 0.55 + warm * 0.5, pow(sd, 5.0) * 0.4 * (1.0 - t * 0.5));
        col += warm * (pow(sd, 40.0) * 0.22 + pow(sd, 350.0) * 0.7);
        col += vec3(1.0, 0.97, 0.9) * smoothstep(0.9993, 0.9996, sd) * 3.0;
        if (y < 0.0) col = mix(horizon, horizon * 0.9, clamp(-y * 4.0, 0.0, 1.0));
        if (y > 0.0) {
          float fadeH = smoothstep(0.0, 0.2, y);
          // Thin cirrus streaks high up, drifting.
          vec2 pc = d.xz / (y + 0.06) * 0.45 + vec2(time * 0.006, time * 0.002);
          float ci = smoothstep(0.56, 0.86, fbm(pc * vec2(0.5, 2.6) + 3.3)) * 0.3 * smoothstep(0.08, 0.35, y);
          col = mix(col, vec3(1.0, 0.99, 0.97), ci);
          // Fair-weather cumulus on a flat layer drifting with the wind: billowy (a warped field),
          // bright where they face the sun, grey-blue on their shaded sides and bases, silver-edged
          // round the sun, thinning into the haze at the horizon.
          vec2 p = d.xz / (y + 0.1) * 1.3 + vec2(time * 0.01, time * 0.004);
          vec2 w = vec2(fbm(p * 0.55 + 1.7), fbm(p * 0.55 + 9.2));
          float n = fbm(p * 0.9 + w * 1.1);
          float dens = smoothstep(0.52, 0.68, n);
          if (dens > 0.0) {
            float ns = fbm((p + sunDir.xz * 0.22) * 0.9 + w * 1.1);
            float shade = clamp((ns - n) * 5.0 + 0.45, 0.0, 1.0);
            float core = smoothstep(0.6, 0.85, n);
            vec3 cloud = mix(vec3(1.0, 0.985, 0.95), vec3(0.6, 0.66, 0.76), clamp(shade * 0.7 + core * 0.25, 0.0, 1.0));
            cloud += warm * pow(sd, 6.0) * (1.0 - core) * 0.5;
            cloud = mix(horizon * 1.03, cloud, fadeH);
            col = mix(col, cloud, dens * 0.96 * mix(0.6, 1.0, fadeH));
          }
        }
        gl_FragColor = vec4(col, 1.0);
      }`,
  });
  const sky = new THREE.Mesh(geo, mat);
  sky.frustumCulled = false;
  sky.onBeforeRender = () => { uniforms.time.value = performance.now() / 1000; };
  scene.add(sky);
  scene.fog = new THREE.Fog(new THREE.Color(SKY.fog), 80, 950);
  return sky;
}

/** The sky's colours, shared with the water that reflects it. */
export const SKY = {
  top: '#336bbd', horizon: '#cfdee8', fog: '#c9d9e3',
  sunDir: new THREE.Vector3(-55, 48, 38).normalize(),
};

export function createLights(scene: THREE.Scene) {
  // Sky fill: blue from above, the meadow's green-brown bounced from below.
  const hemi = new THREE.HemisphereLight('#b9d3f2', '#6a6744', 1.0);
  scene.add(hemi);
  // A warm afternoon sun.
  const sun = new THREE.DirectionalLight('#ffe7c2', 3.5);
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

/** The land beyond the map's mountains (and under it, hidden), coarse. */
export function createFarTerrain(scene: THREE.Scene) {
  const size = 2400, seg = 300;
  const geo = new THREE.PlaneGeometry(size, size, seg, seg);
  geo.rotateX(-Math.PI / 2);
  const pos = geo.getAttribute('position') as THREE.BufferAttribute;
  const colors = new Float32Array(pos.count * 3);
  const rocky = new Float32Array(pos.count);
  const a = new THREE.Color('#4f7a30'), b = new THREE.Color('#7b9a42');
  const forest = new THREE.Color('#2f5228');
  const snow = new THREE.Color('#f4f6f8'), bed = new THREE.Color('#5d6650');
  const c = new THREE.Color();
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i), z = pos.getZ(i);
    let y = surfaceAt(x, z);
    const inside = Math.abs(x) < HALF - 0.01 && Math.abs(z) < HALF - 0.01;
    if (inside) y -= 6; // hidden under the detailed map
    else if (Math.abs(x) <= HALF + 0.01 && Math.abs(z) <= HALF + 0.01) y -= 0.15;
    pos.setY(i, y);
    const n = fbm(x * 0.02, z * 0.02, 3) * 0.5 + 0.5;
    c.copy(a).lerp(b, n);
    const slope = Math.abs(surfaceAt(x + 3, z) - surfaceAt(x - 3, z)) + Math.abs(surfaceAt(x, z + 3) - surfaceAt(x, z - 3));
    // Wooded lower slopes, bare crags above.
    const woods = THREE.MathUtils.smoothstep(fbm(x * 0.012 + 9, z * 0.012 - 4, 3), -0.1, 0.25) * (1 - THREE.MathUtils.smoothstep(y, 45, 65));
    c.lerp(forest, woods * 0.75);
    rocky[i] = THREE.MathUtils.smoothstep(slope, 3.2, 5.0);
    if (slope > 4.5) c.copy(forest).lerp(a, 0.5);
    if (y > 62 + n * 14) c.copy(snow);
    else if (y > 48 && slope > 3) c.lerp(snow, 0.35);
    if (y < waterAt(x, z) - 0.05) c.copy(bed);
    colors.set([c.r, c.g, c.b], i * 3);
  }
  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geo.setAttribute('rocky', new THREE.BufferAttribute(rocky, 1));
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, groundMaterial());
  mesh.receiveShadow = true;
  scene.add(mesh);
  return mesh;
}

// ---------------------------------------------------------------- water

/** The river: a ribbon at the water level, with slow streaks drifting downstream and foam at the banks. */
export class River {
  constructor(scene: THREE.Scene) {
    const pts = riverPath(-1150, 1150, 2);
    const pos: number[] = [], edge: number[] = [], along: number[] = [], flow: number[] = [], idx: number[] = [];
    let dist = 0;
    pts.forEach((p, i) => {
      if (i > 0) dist += Math.hypot(p.x - pts[i - 1].x, p.z - pts[i - 1].z);
      const w = p.halfW + 2.4;
      const nx = -p.dz, nz = p.dx; // across the stream
      pos.push(p.x + nx * w, p.level, p.z + nz * w, p.x - nx * w, p.level, p.z - nz * w);
      edge.push(-1, 1); along.push(dist, dist);
      const l = Math.hypot(p.dx, p.dz) || 1;
      flow.push(p.dx / l, p.dz / l, p.dx / l, p.dz / l);
      if (i > 0) { const a = (i - 1) * 2; idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2); }
    });
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    geo.setAttribute('edge', new THREE.Float32BufferAttribute(edge, 1));
    geo.setAttribute('along', new THREE.Float32BufferAttribute(along, 1));
    geo.setAttribute('flow', new THREE.Float32BufferAttribute(flow, 2));
    geo.setIndex(idx);
    geo.computeVertexNormals();
    // Wound so its face points up.
    const nrm = geo.getAttribute('normal') as THREE.BufferAttribute;
    if (nrm.getY(0) < 0) { geo.setIndex(idx.map((_, k) => idx[k - (k % 3) + [0, 2, 1][k % 3]])); geo.computeVertexNormals(); }
    const mat = new THREE.MeshStandardMaterial({ color: '#2f7f84', roughness: 0.18, metalness: 0, transparent: true, opacity: 0.84 });
    mat.onBeforeCompile = (sh) => waterShader(sh,
      'attribute float edge; attribute float along; attribute vec2 flow; varying float vEdge; varying float vAlong; varying vec2 vFlow;',
      'vEdge = edge; vAlong = along; vFlow = flow;',
      'varying float vEdge; varying float vAlong; varying vec2 vFlow;',
      `// Inside the play area the simulated water draws the river.
       if (abs(vWp.x) < ${(HALF - 0.6).toFixed(2)} && abs(vWp.z) < ${(HALF - 0.6).toFixed(2)}) discard;
       float e = abs(vEdge);
       // The current: about 1 m/s mid-stream, slack at the banks.
       wVel = normalize(vFlow) * 1.0 * (1.0 - e * e);
       vec2 q = vec2(vAlong * 0.35 - uTime * 0.9, vEdge * 3.0);
       float streak = step(0.72, vn(q * vec2(0.6, 2.2)) * 0.7 + vn(vWp.xz * 0.9 + uTime * 0.3) * 0.3);
       diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.62, 0.85, 0.93), streak * 0.4);
       float foam = smoothstep(0.62, 0.8, e + (vn(vWp.xz * 2.0 + vec2(uTime * 0.6, 0.0)) - 0.5) * 0.12);
       // Flecks of foam riding the current.
       vec2 fq = vec2(vAlong - uTime * 1.0 * (1.0 - e * e), vEdge * 9.0);
       float fleck = step(0.86, vn(fq * vec2(1.6, 1.0))) * step(0.5, vn(fq * vec2(4.0, 3.0) + 9.0)) * (1.0 - e);
       foam = max(foam * 0.75, fleck * 0.6);
       wFoam = foam;
       diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.93, 0.97, 0.98), foam);
       diffuseColor.a = mix(diffuseColor.a, 0.95, foam);`);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.receiveShadow = true;
    mesh.renderOrder = 1;
    scene.add(mesh);
  }
  update(dt: number) { waterUniforms.uTime.value += dt; }
}

// ---------------------------------------------------------------- grass

/** Grass tufts in a window that follows the camera (the map is too big to cover at once). */
export class Grass {
  private mesh: THREE.InstancedMesh;
  private time = { value: 0 };
  private centre = new THREE.Vector2(1e9, 1e9);
  private xs: Float32Array; private zs: Float32Array; private vi: Int32Array; private mats: Float32Array;
  private n = 0;
  private flowers: THREE.InstancedMesh;
  private fx: number[] = []; private fz: number[] = []; private fv: number[] = [];
  private static readonly PETALS = ['#f4f1e6', '#f2d544', '#b98be0', '#e4574b', '#f6f0a0', '#ffffff'].map((c) => new THREE.Color(c));
  private static readonly WIN = 72;
  private static readonly STEP = 0.46;

  /** Grass and flowers shown or hidden (a graphics setting). */
  setVisible(on: boolean) { this.mesh.visible = on; this.flowers.visible = on; }
  /** Share of the tufts drawn (a graphics setting: fewer on slower computers). */
  private density = 1;
  setDensity(d: number) {
    if (d === this.density) return;
    this.density = d;
    this.centre.set(1e9, 1e9); // re-seed at the next update
  }

  constructor(scene: THREE.Scene, private terrain: Terrain, veg?: Vegetation | null, private cap = 26000) {
    const geo = veg?.geo.get('grass')?.clone().scale(1.5, 0.85, 1.5) ?? Grass.tuft();
    // Normals straight up, so the blades light like the ground they grow from.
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
    this.mesh = new THREE.InstancedMesh(geo, mat, cap);
    this.mesh.name = 'grass';
    this.mesh.receiveShadow = true;
    this.mesh.frustumCulled = false;
    this.mesh.count = 0;
    this.mesh.setColorAt(0, new THREE.Color(1, 1, 1));
    // Wild flowers among the tufts: white heads, coloured per instance.
    const fgeo = veg?.geo.get('flower0') && veg.geo.get('flower1')
      ? mergeGeometries([veg.geo.get('flower0')!, veg.geo.get('flower1')!.clone().translate(0.16, 0, 0.05)])!
      : Grass.flower();
    this.flowers = new THREE.InstancedMesh(fgeo, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.8, flatShading: true }), Math.ceil(cap * 0.12));
    this.flowers.frustumCulled = false;
    this.flowers.count = 0;
    this.flowers.setColorAt(0, new THREE.Color(1, 1, 1));
    scene.add(this.flowers);
    this.xs = new Float32Array(cap); this.zs = new Float32Array(cap);
    this.vi = new Int32Array(cap); this.mats = new Float32Array(cap * 16);
    scene.add(this.mesh);
  }

  /** Fallback flower: a stalk and a small head. */
  private static flower() {
    const stalk = new THREE.CylinderGeometry(0.008, 0.012, 0.42, 3);
    stalk.translate(0, 0.21, 0);
    const head = new THREE.IcosahedronGeometry(0.055, 0);
    head.scale(1, 0.6, 1); head.translate(0, 0.43, 0);
    const sc = new Float32Array(stalk.getAttribute('position').count * 3).fill(0);
    for (let i = 0; i < sc.length; i += 3) { sc[i] = 0.22; sc[i + 1] = 0.38; sc[i + 2] = 0.15; }
    stalk.setAttribute('color', new THREE.BufferAttribute(sc, 3));
    head.setAttribute('color', new THREE.BufferAttribute(new Float32Array(head.getAttribute('position').count * 3).fill(1), 3));
    stalk.deleteAttribute('uv'); head.deleteAttribute('uv');
    return mergeGeometries([stalk.toNonIndexed(), head])!;
  }

  /** Fallback tuft: 3 crossed blades with both windings, dark at the root and light at the tip. */
  private static tuft() {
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
    const dark = new THREE.Color('#44692b'), light = new THREE.Color('#93a852');
    const pp = geo.getAttribute('position') as THREE.BufferAttribute;
    const c = new THREE.Color();
    for (let i = 0; i < pp.count; i++) {
      c.copy(dark).lerp(light, THREE.MathUtils.clamp(pp.getY(i) / H, 0, 1));
      cols.set([c.r, c.g, c.b], i * 3);
    }
    geo.setAttribute('color', new THREE.BufferAttribute(cols, 3));
    return geo;
  }

  /** Re-seed the tufts around a new centre (deterministic per spot, so nothing shifts). */
  private fill(cx: number, cz: number) {
    this.centre.set(cx, cz);
    const T = this.terrain, V = N + 1, W = Grass.WIN / 2, sp = Grass.STEP;
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), s = new THREE.Vector3(), p = new THREE.Vector3(), up = new THREE.Vector3(0, 1, 0);
    let k = 0, nf = 0;
    const tint = new THREE.Color();
    const gx0 = Math.ceil((cx - W) / sp), gx1 = Math.floor((cx + W) / sp);
    const gz0 = Math.ceil((cz - W) / sp), gz1 = Math.floor((cz + W) / sp);
    for (let gz = gz0; gz <= gz1 && k < this.cap; gz++) {
      for (let gx = gx0; gx <= gx1 && k < this.cap; gx++) {
        const h1 = hash2(gx, gz), h2 = hash2(gx + 7919, gz - 104729);
        if (h1 > 0.62) continue; // thin the grid so it never reads as rows
        if (this.density < 1 && hash2(gx * 5 + 3, gz * 11 - 7) > this.density) continue;
        const x = (gx + h2 - 0.5) * sp, z = (gz + h1 * 1.6 - 0.5) * sp;
        if (!T.inBounds(x, z, 1)) continue;
        const ix = Math.round(T.toGrid(x)), iz = Math.round(T.toGrid(z)), i = iz * V + ix;
        if (T.topsoil(i) < 0.2 || T.disturbed[i] > 100) continue;
        if (T.paved[i] && T.pavedK[i] > 40) continue;
        if (T.sand[i] > 110 && h1 > 0.62 * (1 - T.sand[i] / 300)) continue; // sparse marram on the sand
        const y = T.heightAt(x, z);
        if (y < T.water[i] + 0.5) continue;
        if (Math.abs(T.heightAt(x + 0.5, z) - y) + Math.abs(T.heightAt(x, z + 0.5) - y) > 0.6) continue;
        if (fbm(x * 0.08, z * 0.08, 2) < -0.35) continue;
        const sc = 0.6 + h2 * 0.7;
        q.setFromAxisAngle(up, h1 * 40);
        s.set(sc, sc * (0.8 + hash2(gx * 3, gz) * 0.6), sc);
        p.set(x, y - 0.02, z);
        m.compose(p, q, s);
        m.toArray(this.mats, k * 16);
        this.mesh.setMatrixAt(k, m);
        // Tint: drier, straw-coloured tufts in the dry patches, a little variety everywhere.
        const dry = THREE.MathUtils.smoothstep(fbm((x + HALF) * 0.018 + 13, (z + HALF) * 0.018 - 5, 3) * 0.5 + 0.5, 0.55, 0.85);
        const v = 0.88 + hash2(gx * 5, gz * 3) * 0.22;
        tint.setRGB(v * (1 + dry * 0.35), v * (1 + dry * 0.12), v * (1 - dry * 0.3));
        this.mesh.setColorAt(k, tint);
        if (hash2(gx * 11, gz * 17) < 0.07 && nf < this.flowers.instanceMatrix.count) {
          const fs = 0.8 + h1 * 0.6;
          m.compose(p.set(x + 0.08, y - 0.02, z), q, s.set(fs, fs, fs));
          this.flowers.setMatrixAt(nf, m);
          const patch = Math.floor(fbm(x * 0.05 + 3, z * 0.05, 2) * 3 + 3 + hash2(gx, gz * 7) * 1.4) % Grass.PETALS.length;
          this.flowers.setColorAt(nf, Grass.PETALS[patch]);
          this.fx[nf] = x; this.fz[nf] = z; this.fv[nf] = i;
          nf++;
        }
        this.xs[k] = x; this.zs[k] = z; this.vi[k] = i;
        k++;
      }
    }
    this.n = k;
    this.mesh.count = k;
    this.mesh.instanceMatrix.needsUpdate = true;
    if (this.mesh.instanceColor) this.mesh.instanceColor.needsUpdate = true;
    this.flowers.count = nf;
    this.flowers.instanceMatrix.needsUpdate = true;
    if (this.flowers.instanceColor) this.flowers.instanceColor.needsUpdate = true;
  }

  update(dt: number, view: THREE.Vector3) {
    this.time.value += dt;
    if (Math.hypot(view.x - this.centre.x, view.z - this.centre.y) > 12) this.fill(view.x, view.z);
  }

  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const wx0 = x0 * CELL - HALF, wx1 = x1 * CELL - HALF, wz0 = z0 * CELL - HALF, wz1 = z1 * CELL - HALF;
    const m = new THREE.Matrix4(), zero = new THREE.Matrix4().makeScale(0, 0, 0);
    let any = false;
    for (let k = 0; k < this.n; k++) {
      const x = this.xs[k], z = this.zs[k];
      if (x < wx0 || x > wx1 || z < wz0 || z > wz1) continue;
      if (this.terrain.disturbed[this.vi[k]] > 100) this.mesh.setMatrixAt(k, zero);
      else {
        m.fromArray(this.mats, k * 16);
        m.elements[13] = this.terrain.heightAt(x, z) - 0.02;
        this.mesh.setMatrixAt(k, m);
      }
      any = true;
    }
    if (any) this.mesh.instanceMatrix.needsUpdate = true;
    let anyF = false;
    for (let k = 0; k < this.flowers.count; k++) {
      const x = this.fx[k], z = this.fz[k];
      if (x < wx0 || x > wx1 || z < wz0 || z > wz1) continue;
      if (this.terrain.disturbed[this.fv[k]] > 100) { this.flowers.setMatrixAt(k, zero); anyF = true; }
    }
    if (anyF) this.flowers.instanceMatrix.needsUpdate = true;
  }
}

// ---------------------------------------------------------------- bushes

/** Low shrubs along forest edges and in the meadows; trampled away by the machine. */
export class Bushes {
  private mesh: THREE.InstancedMesh;
  private xs: number[] = []; private zs: number[] = []; private vi: number[] = [];
  constructor(scene: THREE.Scene, private terrain: Terrain, veg?: Vegetation | null) {
    const r = rng(77);
    const geo = veg?.geo.get('bush')?.clone().scale(1.45, 0.8, 1.45) ?? Bushes.shrub(r);
    const T = terrain, V = N + 1;
    const spots: THREE.Matrix4[] = [];
    const q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0);
    for (let k = 0; k < 9000 && spots.length < 1300; k++) {
      const x = (r() * 2 - 1) * (MAP_HALF - 4), z = (r() * 2 - 1) * (MAP_HALF - 4);
      if (Math.hypot(x - 4, z - 6) < 38) continue;
      const dens = fbm(x * 0.018 + 9, z * 0.018 - 4, 3);
      if (dens < 0.0 || dens > 0.4) continue; // forest edges
      const y = T.heightAt(x, z);
      const sl = Math.hypot(T.heightAt(x + 1, z) - T.heightAt(x - 1, z), T.heightAt(x, z + 1) - T.heightAt(x, z - 1)) / 2;
      if (!fertile(x, z, y, sl)) continue;
      const i = Math.round(T.toGrid(z)) * V + Math.round(T.toGrid(x));
      if (T.topsoil(i) < 0.3) continue;
      const s = 0.7 + r() * 0.8;
      q.setFromAxisAngle(up, r() * 6.28);
      spots.push(new THREE.Matrix4().compose(new THREE.Vector3(x, y - 0.1, z), q, new THREE.Vector3(s, s * (0.8 + r() * 0.4), s)));
      this.xs.push(x); this.zs.push(z); this.vi.push(i);
    }
    this.mesh = new THREE.InstancedMesh(geo, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.9, flatShading: true }), Math.max(1, spots.length));
    spots.forEach((m, i) => this.mesh.setMatrixAt(i, m));
    this.mesh.count = spots.length;
    this.mesh.castShadow = this.mesh.receiveShadow = true;
    this.mesh.layers.enable(LAYER_OUTLINE);
    scene.add(this.mesh);
  }

  /** Fallback shrub: a cluster of faceted balls. */
  private static shrub(r: () => number) {
    const parts: THREE.BufferGeometry[] = [];
    const dark = new THREE.Color('#2f6a2e'), light = new THREE.Color('#6fae45');
    for (let b = 0; b < 5; b++) {
      const g = new THREE.IcosahedronGeometry(0.42 + r() * 0.25, 0);
      const p = g.getAttribute('position') as THREE.BufferAttribute;
      for (let i = 0; i < p.count; i++) p.setY(i, p.getY(i) * 0.75);
      const a = (b / 5) * Math.PI * 2;
      g.translate(Math.cos(a) * 0.4 * (b ? 1 : 0), 0.35 + r() * 0.15, Math.sin(a) * 0.4 * (b ? 1 : 0));
      const ni = g.index ? g.toNonIndexed() : g; ni.computeVertexNormals();
      const n = ni.getAttribute('normal') as THREE.BufferAttribute;
      const cols = new Float32Array(n.count * 3), c = new THREE.Color();
      for (let i = 0; i < n.count; i++) { c.copy(dark).lerp(light, 0.4 + n.getY(i) * 0.45); cols.set([c.r, c.g, c.b], i * 3); }
      ni.setAttribute('color', new THREE.BufferAttribute(cols, 3));
      ni.deleteAttribute('uv');
      parts.push(ni);
    }
    return mergeGeometries(parts)!;
  }

  onSurfaceChanged(x0: number, z0: number, x1: number, z1: number) {
    const wx0 = x0 * CELL - HALF, wx1 = x1 * CELL - HALF, wz0 = z0 * CELL - HALF, wz1 = z1 * CELL - HALF;
    const zero = new THREE.Matrix4().makeScale(0, 0, 0);
    let any = false;
    for (let k = 0; k < this.xs.length; k++) {
      const x = this.xs[k], z = this.zs[k];
      if (x < wx0 || x > wx1 || z < wz0 || z > wz1) continue;
      if (this.terrain.disturbed[this.vi[k]] > 100) { this.mesh.setMatrixAt(k, zero); any = true; }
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

const ROCK_VARIANTS = 8;

/**
 * Shared rock shapes (about unit size): the stylised rock models recoloured by tools/prep-rocks.mjs,
 * or, if they did not load, faceted procedural ones.
 */
function rockShapes(pack?: Vegetation | null) {
  const loaded: THREE.BufferGeometry[] = [];
  for (let v = 0; pack?.geo.has(`rock${v}`); v++) loaded.push(pack.geo.get(`rock${v}`)!);
  if (loaded.length) return loaded;
  const geos: THREE.BufferGeometry[] = [];
  for (let v = 0; v < ROCK_VARIANTS; v++) {
    const g = rockGeometry(300 + v * 13, 1, v % 3 === 0 ? 1 : 0);
    // Paint: pale on top, darker, mossy underneath.
    const n = g.getAttribute('normal') as THREE.BufferAttribute;
    const cols = new Float32Array(n.count * 3), c = new THREE.Color();
    const top = new THREE.Color('#d2cec4'), side = new THREE.Color('#a8a39a'), moss = new THREE.Color('#7f8f5a');
    for (let i = 0; i < n.count; i++) {
      const ny = n.getY(i);
      c.copy(side).lerp(top, THREE.MathUtils.clamp(ny * 0.8 + 0.3, 0, 1));
      if (ny > 0.75 && hash2(v * 31 + i, 5) > 0.55) c.lerp(moss, 0.55);
      cols.set([c.r, c.g, c.b], i * 3);
    }
    g.setAttribute('color', new THREE.BufferAttribute(cols, 3));
    geos.push(g);
  }
  return geos;
}

/** The shape's distinct corner points, scaled, for its convex hull collider. */
function scaledHull(g: THREE.BufferGeometry, s: number) {
  const src = g.getAttribute('position').array as Float32Array;
  const seen = new Set<string>(), out: number[] = [];
  for (let i = 0; i < src.length; i += 3) {
    const key = `${src[i].toFixed(3)},${src[i + 1].toFixed(3)},${src[i + 2].toFixed(3)}`;
    if (seen.has(key)) continue;
    seen.add(key);
    out.push(src[i] * s, src[i + 1] * s, src[i + 2] * s);
  }
  return new Float32Array(out);
}

/** Largest half-extent of a shape (how far it reaches from its centre, whichever way up it lands). */
function reach(g: THREE.BufferGeometry) {
  g.computeBoundingBox();
  const b = g.boundingBox!;
  return Math.max(-b.min.x, b.max.x, -b.min.y, b.max.y, -b.min.z, b.max.z);
}

const ROCK_MAT = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.9, flatShading: true });

/** Loose boulders all over the map: dynamic bodies that roll, tumble and can be shoved. */
export class Boulders {
  items: { body: RAPIER.RigidBody; variant: number; slot: number; size: number; dug?: boolean }[] = [];
  private meshes: THREE.InstancedMesh[] = [];
  private m = new THREE.Matrix4();
  private q = new THREE.Quaternion();
  private p = new THREE.Vector3();
  private sc = new THREE.Vector3();
  private geos: THREE.BufferGeometry[];
  /** Per variant: slots not yet used by a dug-out rock. */
  private free: number[][] = [];
  /** Dug-out rocks, oldest first (the oldest is reused when there is no free slot). */
  private dug: Boulders['items'] = [];
  private r = rng(77);
  /** Rocks dug out of the ground so far. */
  unearthed = 0;

  constructor(scene: THREE.Scene, private world: RAPIER.World, terrain: Terrain, pack?: Vegetation | null) {
    const r = rng(5);
    const geos = this.geos = rockShapes(pack);
    const NV = geos.length, far = geos.map(reach);
    const spots: { x: number; z: number; size: number; v: number }[] = [];
    // A rubble pile at the foot of the quarry face, plus a few meadow erratics (as before).
    for (let i = 0; i < 26; i++) spots.push({ x: -6 + (r() * 2 - 1) * 14, z: -30 + r() * 5, size: 0.35 + r() * 0.6, v: i % NV });
    for (let i = 0; i < 6; i++) spots.push({ x: 10 + (r() * 2 - 1) * 20, z: 14 + (r() * 2 - 1) * 14, size: 0.5 + r() * 0.5, v: (i + 3) % NV });
    // Scree at the foot of slopes and outcrops, and stones along the river.
    for (let k = 0; k < 6000 && spots.length < 190; k++) {
      const x = (r() * 2 - 1) * (MAP_HALF - 12), z = (r() * 2 - 1) * (MAP_HALF - 12);
      if (Math.hypot(x - 4, z - 6) < 26) continue;
      if (developed(x, z, 3)) continue;
      const y = terrain.heightAt(x, z);
      const sl = Math.hypot(terrain.heightAt(x + 2, z) - terrain.heightAt(x - 2, z), terrain.heightAt(x, z + 2) - terrain.heightAt(x, z - 2)) / 4;
      if (sl > 0.25 || y > 28) continue; // would roll away
      const rv = Math.abs(riverAt(x, z).sd) - riverAt(x, z).halfW;
      const rocky = terrain.rockAt(x, z) > y - 1.2;
      const p = rocky ? 0.35 : rv > 0 && rv < 6 ? 0.25 : 0.01;
      if (r() > p) continue;
      const n = 1 + Math.floor(r() * 3);
      for (let c = 0; c < n; c++) spots.push({ x: x + (r() - 0.5) * 3, z: z + (r() - 0.5) * 3, size: 0.3 + r() * r() * 1.1, v: Math.floor(r() * NV) });
    }
    const perVar = new Array(NV).fill(0);
    // Each one seated on the ground already (its lowest point a little below the surface, as a stone
    // bedded in the turf) and asleep: dropped from above, the map's couple of hundred boulders would
    // take the physics a good ten seconds of rolling and trembling to come to rest.
    const pt = new THREE.Vector3();
    for (const sp of spots) {
      const q = this.q.setFromEuler(new THREE.Euler(r() * 3, r() * 3, r() * 3)).clone();
      const pos = this.geos[sp.v].getAttribute('position') as THREE.BufferAttribute;
      let rise = 0;
      for (let i = 0; i < pos.count; i++) {
        pt.fromBufferAttribute(pos, i).multiplyScalar(sp.size).applyQuaternion(q);
        rise = Math.max(rise, terrain.heightAt(sp.x + pt.x, sp.z + pt.z) - pt.y);
      }
      const y = rise - sp.size * 0.08;
      const body = this.makeBody(sp.v, sp.size, sp.x, y, sp.z, q);
      body.sleep();
      this.items.push({ body, variant: sp.v, slot: perVar[sp.v]++, size: sp.size });
    }
    // Room for the rocks a dozer turns up out of the ground.
    const pool = Math.ceil(DUG_MAX / NV);
    for (let v = 0; v < NV; v++) {
      const im = new THREE.InstancedMesh(geos[v], ROCK_MAT, perVar[v] + pool);
      this.free.push(Array.from({ length: pool }, (_, k) => perVar[v] + pool - 1 - k));
      this.m.makeScale(0, 0, 0);
      for (let k = perVar[v]; k < perVar[v] + pool; k++) im.setMatrixAt(k, this.m);
      for (let k = 0; k < perVar[v] + pool; k++) im.setColorAt(k, ROCK_PLAIN);
      im.castShadow = im.receiveShadow = true;
      im.layers.enable(LAYER_OUTLINE);
      im.frustumCulled = false;
      scene.add(im);
      this.meshes.push(im);
    }
    this.sync(true);
  }

  private makeBody(v: number, size: number, x: number, y: number, z: number, q: THREE.Quaternion) {
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z).setLinearDamping(0.1).setAngularDamping(0.25).setRotation(q.clone()),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.convexHull(scaledHull(this.geos[v], size))!.setDensity(2600).setFriction(0.6)
        .setCollisionGroups(GROUPS_EXTRA.prop), body,
    );
    return body;
  }

  /**
   * A rock turned up out of the ground (by a bucket or a blade): a loose boulder of about
   * `size` m radius at (x, y, z), moving with (vx, vy, vz). Past DUG_MAX of them, the oldest
   * one dug out is taken away to make room.
   */
  spawn(x: number, y: number, z: number, size: number, vx = 0, vy = 0, vz = 0) {
    const v = Math.floor(this.r() * this.geos.length);
    let slot = this.free[v].pop();
    if (slot === undefined) {
      const k = this.dug.findIndex((d) => d.variant === v);
      if (k < 0) return null;
      const old = this.dug.splice(k, 1)[0];
      this.world.removeRigidBody(old.body);
      this.items.splice(this.items.indexOf(old), 1);
      slot = old.slot;
    }
    const q = this.q.setFromEuler(new THREE.Euler(this.r() * 6.28, this.r() * 6.28, this.r() * 6.28));
    const body = this.makeBody(v, size, x, y, z, q);
    body.setLinvel({ x: vx, y: vy, z: vz }, true);
    body.setAngvel({ x: (this.r() - 0.5) * 2, y: (this.r() - 0.5) * 2, z: (this.r() - 0.5) * 2 }, true);
    const item = { body, variant: v, slot, size, dug: true };
    this.items.push(item);
    this.dug.push(item);
    // Earthy: fresh out of the ground, not weathered grey.
    this.meshes[v].setColorAt(slot, ROCK_DUG[Math.floor(this.r() * ROCK_DUG.length)]);
    if (this.meshes[v].instanceColor) this.meshes[v].instanceColor.needsUpdate = true;
    this.unearthed++;
    return item;
  }

  /**
   * Boulders the ground has risen over (earth shoved or dumped onto them) work their way back up
   * to its surface, as stones do in a heap that is moving; the ground's collider would otherwise
   * push a buried one further down, out of the world. Call after each physics step.
   */
  surface(terrain: Terrain, dt = 1 / 60) {
    for (const b of this.items) {
      if (b.body.isSleeping()) continue;
      const t = b.body.translation();
      if (!terrain.inBounds(t.x, t.z, 1)) continue;
      this.plough(terrain, b, t, dt);
      const h = terrain.heightAt(t.x, t.z);
      if (t.y > h - b.size * 0.25) continue;
      b.body.setTranslation({ x: t.x, y: h + b.size * 0.45, z: t.z }, true);
      const v = b.body.linvel();
      if (v.y < 0) b.body.setLinvel({ x: v.x, y: 0, z: v.z }, true);
    }
  }

  /**
   * A boulder shoved into loose earth (a heap in front of a blade, spoil) ploughs through it: the
   * loose soil standing in its way above its lower third is pushed aside round it, as it would
   * flow round a stone, instead of holding it like a wall (the ground is one solid collider to the
   * physics). Native soil still holds it.
   */
  private plough(T: Terrain, b: { body: RAPIER.RigidBody; size: number }, t: RAPIER.Vector, dt: number) {
    const v = b.body.linvel(), sp = Math.hypot(v.x, v.z);
    if (sp < 0.08) return;
    const dx = v.x / sp, dz = v.z / sp, px = -dz, pz = dx, r = b.size;
    const floor = t.y - r * 0.35;
    // Cells across its front, up to how far it moves this step (and a little more).
    const reach = r * 0.6 + sp * dt * 2;
    const cell = T.cellSize, n = Math.max(1, Math.ceil(r / cell));
    let moved = 0;
    for (let a = -n; a <= n; a++) {
      const off = (a / n) * r * 0.85;
      for (let f = 0; f <= 2; f++) {
        const fx = t.x + dx * (r * 0.5 + (f / 2) * reach) + px * off, fz = t.z + dz * (r * 0.5 + (f / 2) * reach) + pz * off;
        const ix = Math.round(T.toGrid(fx)), iz = Math.round(T.toGrid(fz));
        const i = T.index(ix, iz), lo = T.loose[i] ?? 0;
        if (lo <= 0.005) continue;
        const h = T.rock[i] + T.soil[i] + lo, over = Math.min(lo, h - floor);
        if (over <= 0.01) continue;
        const vol = T.take(ix, iz, over);
        // Out to its sides (the side the cell is on), a little ahead: a bow wave.
        const side = off >= 0 ? 1 : -1, out = r * 1.25 + this.r() * 0.3;
        T.depositAt(t.x + px * side * out + dx * r * 0.4, t.z + pz * side * out + dz * r * 0.4, vol);
        moved += vol;
      }
    }
    return moved;
  }

  sync(all = false) {
    const touched = new Set<number>();
    for (const b of this.items) {
      if (!all && b.body.isSleeping()) continue;
      const t = b.body.translation(), q = b.body.rotation();
      this.m.compose(this.p.set(t.x, t.y, t.z), this.q.set(q.x, q.y, q.z, q.w), this.sc.setScalar(b.size));
      this.meshes[b.variant].setMatrixAt(b.slot, this.m);
      touched.add(b.variant);
    }
    for (const v of touched) this.meshes[v].instanceMatrix.needsUpdate = true;
  }
}

/** Most dug-out rocks lying about at once. */
const DUG_MAX = 160;
const ROCK_PLAIN = new THREE.Color(1, 1, 1);
const ROCK_DUG = ['#e7b78d', '#d9a77e', '#cfc0ae', '#e3c09a'].map((c) => new THREE.Color(c));

/** Big rocks bedded in the ground: fixed, too heavy for the machine to move. */
export class Rocks {
  constructor(scene: THREE.Scene, world: RAPIER.World, terrain: Terrain, pack?: Vegetation | null) {
    const r = rng(11);
    const geos = rockShapes(pack);
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
    const mats: THREE.Matrix4[][] = geos.map(() => []);
    let placed = 0;
    for (let k = 0; k < 5000 && placed < 85; k++) {
      const x = (r() * 2 - 1) * (MAP_HALF - 10), z = (r() * 2 - 1) * (MAP_HALF - 10);
      if (Math.hypot(x - 4, z - 6) < 40) continue;
      if (developed(x, z, 2)) continue;
      if (Math.abs(riverAt(x, z).sd) < riverAt(x, z).halfW + 4) continue;
      const y = terrain.heightAt(x, z);
      const sl = Math.hypot(terrain.heightAt(x + 2, z) - terrain.heightAt(x - 2, z), terrain.heightAt(x, z + 2) - terrain.heightAt(x, z - 2)) / 4;
      if (sl > 0.55) continue; // would hang off a cliff
      const rocky = terrain.rockAt(x, z) > y - 1.0;
      if (r() > (rocky ? 0.5 : 0.03)) continue;
      const size = 1.4 + r() * r() * 3.5, v = Math.floor(r() * geos.length);
      const q = new THREE.Quaternion().setFromEuler(new THREE.Euler((r() - 0.5) * 0.5, r() * 6.28, (r() - 0.5) * 0.5));
      const pos = new THREE.Vector3(x, y - size * (0.3 + sl * 0.4), z);
      world.createCollider(
        RAPIER.ColliderDesc.convexHull(scaledHull(geos[v], size))!.setTranslation(pos.x, pos.y, pos.z)
          .setRotation(q).setFriction(0.9).setCollisionGroups(GROUPS_EXTRA.prop), body,
      );
      mats[v].push(new THREE.Matrix4().compose(pos, q, new THREE.Vector3(size, size, size)));
      placed++;
    }
    geos.forEach((g, v) => {
      if (!mats[v].length) return;
      const im = new THREE.InstancedMesh(g, ROCK_MAT, mats[v].length);
      mats[v].forEach((m, i) => im.setMatrixAt(i, m));
      im.castShadow = im.receiveShadow = true;
      im.layers.enable(LAYER_OUTLINE);
      scene.add(im);
    });
  }
}
