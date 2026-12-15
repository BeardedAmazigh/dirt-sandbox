import * as THREE from 'three';

/** Layer used for objects that get ink outlines (trees, machines, boulders). */
export const LAYER_OUTLINE = 1;
/** Layer used for terrain in the outline pass (occludes outlines, gets none of its own). */
export const LAYER_TERRAIN = 2;

const normalVert = /* glsl */ `
#include <common>
varying vec3 vN;
void main() {
  #include <beginnormal_vertex>
  #include <defaultnormal_vertex>
  #include <begin_vertex>
  #include <project_vertex>
  vN = normalize(transformedNormal);
}`;

const normalFrag = /* glsl */ `
uniform float flag;
varying vec3 vN;
void main() { gl_FragColor = vec4(normalize(vN) * 0.5 + 0.5, flag); }`;

const compositeVert = /* glsl */ `
varying vec2 vUv;
void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }`;

const compositeFrag = /* glsl */ `
uniform sampler2D tColor;
uniform sampler2D tNormal;
uniform sampler2D tDepth;
uniform vec2 texel;
uniform float cameraNear;
uniform float cameraFar;
uniform float lineWidth;
uniform float outlines;
varying vec2 vUv;

float linDepth(vec2 uv) {
  float z = texture2D(tDepth, uv).x * 2.0 - 1.0;
  return (2.0 * cameraNear * cameraFar) / (cameraFar + cameraNear - z * (cameraFar - cameraNear));
}

vec3 aces(vec3 x) {
  const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
  return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 toSRGB(vec3 c) {
  return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
}

void main() {
  vec3 col = texture2D(tColor, vUv).rgb;

  // --- Ink outlines (only around flagged objects) ---
  vec4 c0 = texture2D(tNormal, vUv);
  float d0 = linDepth(vUv);
  float edge = 0.0;
  if (outlines > 0.5) {
  vec2 offs[4];
  offs[0] = vec2(1.0, 0.0); offs[1] = vec2(-1.0, 0.0); offs[2] = vec2(0.0, 1.0); offs[3] = vec2(0.0, -1.0);
  for (int k = 0; k < 4; k++) {
    vec2 uv = vUv + offs[k] * texel * lineWidth;
    vec4 c1 = texture2D(tNormal, uv);
    if (max(c0.a, c1.a) < 0.99) continue; // neither side is an outlined object
    float d1 = linDepth(uv);
    // The nearer pixel must be the outlined one, so terrain in front hides lines.
    bool nearIsObj = (d0 <= d1) ? (c0.a > 0.99) : (c1.a > 0.99);
    if (!nearIsObj) continue;
    float dd = abs(d0 - d1) / min(d0, d1);
    float nd = 1.0 - dot(c0.rgb * 2.0 - 1.0, c1.rgb * 2.0 - 1.0);
    float e = max(step(0.035, dd), step(0.55, nd));
    if (abs(c0.a - c1.a) > 0.01) e = 1.0;
    edge = max(edge, e);
  }
  }
  // Fade lines with distance so far forests stay soft.
  edge *= 1.0 - smoothstep(60.0, 220.0, d0);
  col = mix(col, col * 0.08, edge * 0.85);

  // --- Tone map + light grade ---
  col = aces(col * 1.08);
  float l = dot(col, vec3(0.2126, 0.7152, 0.0722));
  col = mix(vec3(l), col, 0.97); // a touch less saturated: natural, not candy
  // Afternoon grade: shadows lean cool (sky-lit), highlights warm (sun-lit), and a gentle S-curve
  // for depth without crushing the darks.
  col *= mix(vec3(0.95, 0.99, 1.05), vec3(1.035, 1.0, 0.95), smoothstep(0.15, 0.75, l));
  col = clamp(col, 0.0, 1.0);
  col = mix(col, col * col * (3.0 - 2.0 * col), 0.18);
  vec2 q = vUv - 0.5;
  col *= 1.0 - dot(q, q) * 0.35; // soft vignette
  gl_FragColor = vec4(toSRGB(clamp(col, 0.0, 1.0)), 1.0);
}`;

export class Renderer {
  readonly gl: THREE.WebGLRenderer;
  private colorRT: THREE.WebGLRenderTarget;
  private normalRT: THREE.WebGLRenderTarget;
  private normalMat: THREE.ShaderMaterial;
  private quadScene = new THREE.Scene();
  private quadCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  private composite: THREE.ShaderMaterial;

  constructor(canvasParent: HTMLElement) {
    this.gl = new THREE.WebGLRenderer({ antialias: false, powerPreference: 'high-performance' });
    this.gl.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.gl.shadowMap.enabled = true;
    this.gl.shadowMap.type = THREE.PCFSoftShadowMap;
    this.gl.toneMapping = THREE.NoToneMapping;
    canvasParent.appendChild(this.gl.domElement);

    this.colorRT = new THREE.WebGLRenderTarget(1, 1, { type: THREE.HalfFloatType, samples: 4 });
    const depthTex = new THREE.DepthTexture(1, 1);
    this.normalRT = new THREE.WebGLRenderTarget(1, 1, { depthTexture: depthTex });

    this.normalMat = new THREE.ShaderMaterial({
      vertexShader: normalVert, fragmentShader: normalFrag, uniforms: { flag: { value: 1 } },
    });

    this.composite = new THREE.ShaderMaterial({
      vertexShader: compositeVert,
      fragmentShader: compositeFrag,
      uniforms: {
        tColor: { value: this.colorRT.texture },
        tNormal: { value: this.normalRT.texture },
        tDepth: { value: depthTex },
        texel: { value: new THREE.Vector2() },
        cameraNear: { value: 0.1 },
        cameraFar: { value: 1000 },
        lineWidth: { value: 1 },
        outlines: { value: 1 },
      },
      depthTest: false, depthWrite: false,
    });
    const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), this.composite);
    quad.frustumCulled = false;
    this.quadScene.add(quad);
  }

  private w = 1; private h = 1;
  /** Share of the screen's resolution the scene is drawn at (scaled up to the screen at the end). */
  scale = 1;
  /** Ink outlines round machines, trees and rocks (an extra pass over them). */
  outlines = true;

  resize(w: number, h: number) {
    this.w = w; this.h = h;
    this.gl.setSize(w, h);
    const pr = this.gl.getPixelRatio() * this.scale;
    const W = Math.max(1, Math.round(w * pr)), H = Math.max(1, Math.round(h * pr));
    this.colorRT.setSize(W, H);
    this.normalRT.setSize(W, H);
    this.composite.uniforms.texel.value.set(1 / W, 1 / H);
    this.composite.uniforms.lineWidth.value = Math.max(1, pr * 0.9);
  }

  /** Draw the scene at `s` of the screen's resolution. */
  setScale(s: number) {
    if (Math.abs(s - this.scale) < 1e-3) return;
    this.scale = s;
    this.resize(this.w, this.h);
  }

  /** Multisampling of the scene (0, 2 or 4 samples a pixel). */
  setSamples(n: number) {
    if (this.colorRT.samples === n) return;
    this.colorRT.samples = n;
    this.colorRT.dispose(); // rebuilt with the new sample count when next drawn to
  }

  render(scene: THREE.Scene, camera: THREE.PerspectiveCamera) {
    const gl = this.gl;

    this.composite.uniforms.outlines.value = this.outlines ? 1 : 0;
    // 1) Normal/flag/depth pass: terrain (flag 0.5) then outlined objects (flag 1).
    if (this.outlines) this.outlinePass(scene, camera);

    // 2) Lit colour pass.
    gl.autoClear = true;
    gl.setRenderTarget(this.colorRT);
    gl.render(scene, camera);

    // 3) Composite to screen.
    this.composite.uniforms.cameraNear.value = camera.near;
    this.composite.uniforms.cameraFar.value = camera.far;
    gl.setRenderTarget(null);
    gl.render(this.quadScene, this.quadCam);
  }

  private outlinePass(scene: THREE.Scene, camera: THREE.PerspectiveCamera) {
    const gl = this.gl;
    const bg = scene.background;
    scene.background = null;
    scene.overrideMaterial = this.normalMat;
    gl.setRenderTarget(this.normalRT);
    gl.setClearColor(0x000000, 0);
    gl.clear();
    const shadowAuto = gl.shadowMap.autoUpdate;
    gl.shadowMap.autoUpdate = false;
    const mask = camera.layers.mask;
    gl.autoClear = false;
    camera.layers.set(LAYER_TERRAIN);
    this.normalMat.uniforms.flag.value = 0.5;
    gl.render(scene, camera);
    camera.layers.set(LAYER_OUTLINE);
    this.normalMat.uniforms.flag.value = 1.0;
    gl.render(scene, camera);
    camera.layers.mask = mask;
    scene.overrideMaterial = null;
    scene.background = bg;
    gl.shadowMap.autoUpdate = shadowAuto;
  }
}
