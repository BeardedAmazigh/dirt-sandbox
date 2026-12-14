import * as THREE from 'three';

/**
 * The look shared by the river and free water: small waves that drift with the current (stretched
 * along it and visibly carried downstream) or, on still water, slow crossing wind ripples; a glassy
 * sheen on calm water; and the sky reflected at grazing angles.
 *
 * A material using it sets `wVel` (flow, m/s, world xz) and `wFoam` (0..1) in its colour code, and
 * has a `vWp` varying with the world position.
 */
export const waterUniforms = {
  uTime: { value: 0 },
  uSkyTop: { value: new THREE.Color('#3f74c0') },
  uSkyHorizon: { value: new THREE.Color('#b4cfdf') },
  uSunDir: { value: new THREE.Vector3(-55, 48, 38).normalize() },
};

const PARS = /* glsl */ `
  uniform float uTime; uniform vec3 uSkyTop; uniform vec3 uSkyHorizon; uniform vec3 uSunDir;
  varying vec3 vWp;
  vec2 wVel = vec2(0.0); float wFoam = 0.0;
  float h21(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
  float vn(vec2 p) { vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
    return mix(mix(h21(i), h21(i + vec2(1, 0)), f.x), mix(h21(i + vec2(0, 1)), h21(i + vec2(1, 1)), f.x), f.y); }
  float wFlowing(vec2 v) { return smoothstep(0.05, 0.45, length(v)); }
  // Height of the small waves at p for water moving at v.
  float wvH(vec2 p, vec2 v) {
    float t = uTime;
    // Calm: two slow sets of wind ripples crossing each other.
    float calm = (vn(p * vec2(1.6, 2.2) + t * vec2(0.21, 0.1)) + 0.7 * vn(p * vec2(2.8, 2.0) - t * vec2(0.12, -0.25))) * 0.6;
    float k = wFlowing(v);
    if (k <= 0.0) return calm;
    float sp = length(v);
    vec2 dir = v / sp, perp = vec2(-dir.y, dir.x);
    vec2 q = vec2(dot(p, dir), dot(p, perp));
    // Flow mapping: two copies carried downstream half a cycle apart, each faded out as it stretches.
    float ph = t * 0.5, f0 = fract(ph), f1 = fract(ph + 0.5), adv = min(sp, 3.0) * 2.0;
    vec2 q0 = vec2(q.x - adv * f0, q.y), q1 = vec2(q.x - adv * f1 + 4.7, q.y + 2.3);
    float a0 = vn(q0 * vec2(1.0, 2.6)) + 0.6 * vn(q0 * vec2(2.3, 3.4) + 3.1);
    float a1 = vn(q1 * vec2(1.0, 2.6)) + 0.6 * vn(q1 * vec2(2.3, 3.4) + 3.1);
    return mix(calm, mix(a0, a1, 1.0 - abs(1.0 - 2.0 * f0)), k);
  }
`;

/** Bends the surface normal with the waves (world → view space). */
const NORMAL = /* glsl */ `
  {
    float e = 0.05, amp = mix(0.025, 0.05, wFlowing(wVel)) * (1.0 - wFoam * 0.7);
    float h0 = wvH(vWp.xz, wVel), hx = wvH(vWp.xz + vec2(e, 0.0), wVel), hz = wvH(vWp.xz + vec2(0.0, e), wVel);
    vec3 nW = normalize(vec3(-(hx - h0) / e * amp, 1.0, -(hz - h0) / e * amp));
    normal = normalize((viewMatrix * vec4(nW, 0.0)).xyz);
  }
`;

/** Calm water is glassy (a sharp sun glint), running water duller; foam is matt. */
const ROUGH = /* glsl */ `
  roughnessFactor = mix(mix(0.07, 0.3, wFlowing(wVel)), 0.9, wFoam);
`;

/**
 * The sky in the water, strongest at grazing angles (Fresnel), and the sun's glitter: a sharp,
 * broken streak of light on the ripples towards the sun.
 */
const REFLECT = /* glsl */ `
  {
    vec3 Vv = normalize(vViewPosition);
    float ndv = clamp(dot(normal, Vv), 0.0, 1.0);
    float fr = 0.03 + 0.97 * pow(1.0 - ndv, 4.0);
    vec3 rW = (vec4(reflect(-Vv, normal), 0.0) * viewMatrix).xyz;
    vec3 sky = mix(uSkyHorizon, uSkyTop, smoothstep(0.05, 0.55, rW.y));
    float amt = fr * (1.0 - wFoam) * 0.45;
    outgoingLight = mix(outgoingLight, sky, amt);
    float glint = pow(max(dot(normalize(rW), uSunDir), 0.0), 600.0) * step(0.45, vn(vWp.xz * 7.0 + uTime * 0.8));
    outgoingLight += vec3(1.0, 0.93, 0.8) * glint * 2.5 * (1.0 - wFoam);
    diffuseColor.a = mix(diffuseColor.a, 1.0, amt * 0.7 + glint);
  }
`;

/** Adds the shared water look to a MeshStandardMaterial's shader. `colour` is the material's own colour code. */
export function waterShader(sh: { uniforms: Record<string, THREE.IUniform>; vertexShader: string; fragmentShader: string }, vertPars: string, vertMain: string, fragPars: string, colour: string) {
  Object.assign(sh.uniforms, waterUniforms);
  sh.vertexShader = sh.vertexShader
    .replace('#include <common>', `#include <common>\nvarying vec3 vWp;\n${vertPars}`)
    .replace('#include <begin_vertex>', `#include <begin_vertex>\nvWp = (modelMatrix * vec4(position, 1.0)).xyz;\n${vertMain}`);
  sh.fragmentShader = sh.fragmentShader
    .replace('#include <common>', `#include <common>\n${PARS}\n${fragPars}`)
    .replace('#include <color_fragment>', `#include <color_fragment>\n${colour}`)
    .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>\n${ROUGH}`)
    .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>\n${NORMAL}`)
    .replace('#include <opaque_fragment>', `${REFLECT}\n#include <opaque_fragment>`);
}
