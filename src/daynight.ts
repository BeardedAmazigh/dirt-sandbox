import * as THREE from 'three';
import { waterUniforms } from './watershade';

/**
 * Day and night. The clock runs at a chosen pace (a game minute per real second by default, so a
 * day lasts 24 minutes), and the sun and moon follow their real paths across the sky for a valley at
 * 46° north in early May: sunrise about 5:00 and sunset about 19:00, solar time. From the sun's height
 * come the sunlight's colour and strength (white at midday, golden low down, red at the horizon,
 * gone at night), the sky's light from above, the sky's colours, the glow of dawn and dusk, the fog,
 * the stars and the moonlight, and how far the eye has adapted to the dark.
 */

const LAT = THREE.MathUtils.degToRad(46);
/** Day 125 (early May): the sun's declination. */
const DECL = THREE.MathUtils.degToRad(23.44 * Math.sin((2 * Math.PI * (284 + 125)) / 365));
/** The moon, two days past full: nearly opposite the sun, a little behind it. */
const MOON_LAG = THREE.MathUtils.degToRad(180 - 25);

/** Paces the clock can run at: game seconds per real second. */
export const PACES = [1, 60, 600];

type Key = [number, string | number];
/** A value keyed by the sun's height in degrees (keys ascending). */
function ramp(keys: Key[], h: number, out?: THREE.Color): number {
  let i = 0;
  while (i < keys.length - 1 && h > keys[i + 1][0]) i++;
  const [h0, a] = keys[i], [h1, b] = keys[Math.min(i + 1, keys.length - 1)];
  const t = h1 === h0 ? 0 : THREE.MathUtils.clamp((h - h0) / (h1 - h0), 0, 1);
  const s = t * t * (3 - 2 * t);
  if (out) { out.set(a as string).lerp(TMP.set(b as string), s); return 0; }
  return (a as number) + ((b as number) - (a as number)) * s;
}
const TMP = new THREE.Color();

const SKY_TOP: Key[] = [[-18, '#040a1c'], [-10, '#0b1736'], [-4, '#1d3466'], [0, '#35548f'], [6, '#3f6aae'], [20, '#3d78c9']];
const SKY_HORIZON: Key[] = [[-18, '#0d1630'], [-10, '#1a2648'], [-4, '#4c5684'], [0, '#c08f80'], [6, '#e6c29e'], [20, '#d3e2ec']];
const FOG: Key[] = [[-18, '#0a1022'], [-10, '#16203e'], [-4, '#3e4870'], [0, '#a98f8a'], [6, '#d7c8b4'], [20, '#c8d9e4']];
const GLOW: Key[] = [[-12, '#1a1020'], [-6, '#6a3a3a'], [-2, '#e0703a'], [2, '#ff9a50'], [8, '#ffc890'], [16, '#000000']];
const SUN_COL: Key[] = [[-1, '#ff6a20'], [2, '#ff8c42'], [8, '#ffc58a'], [20, '#ffe8c6'], [40, '#fff1d6']];
const SUN_I: Key[] = [[-1.5, 0], [2, 0.6], [10, 2.3], [35, 3.2]];
const HEMI_SKY: Key[] = [[-18, '#1c2848'], [-8, '#2a3a6a'], [-3, '#4a5a8a'], [2, '#9aa6cc'], [8, '#b4c6ea'], [20, '#bcd8ff']];
const HEMI_GROUND: Key[] = [[-12, '#0c100a'], [0, '#3a3a2c'], [15, '#5a6b3a']];
const HEMI_I: Key[] = [[-18, 0.16], [-10, 0.2], [-5, 0.36], [-2, 0.52], [2, 0.7], [8, 0.92], [20, 1.1]];
const EXPOSURE: Key[] = [[-18, 3.2], [-10, 3.0], [-5, 2.2], [-1, 1.5], [3, 1.15], [10, 1.0]];
const CLOUD_LIT: Key[] = [[-14, '#1c2238'], [-6, '#3c3a52'], [-1, '#e08a6a'], [4, '#ffc49a'], [14, '#fffcf5']];
const CLOUD_SHADE: Key[] = [[-14, '#0c1020'], [-6, '#24263a'], [0, '#6a5a6a'], [6, '#9aa0b4'], [14, '#b8c2d1']];

/** Direction to a body at this declination and hour angle, in the world (x east, y up, z south). */
function skyDir(decl: number, hourAngle: number, out: THREE.Vector3) {
  const e = -Math.cos(decl) * Math.sin(hourAngle);
  const n = Math.cos(LAT) * Math.sin(decl) - Math.sin(LAT) * Math.cos(decl) * Math.cos(hourAngle);
  const u = Math.sin(LAT) * Math.sin(decl) + Math.cos(LAT) * Math.cos(decl) * Math.cos(hourAngle);
  return out.set(e, u, -n).normalize();
}

export interface SkyUniforms {
  top: THREE.IUniform<THREE.Color>; horizon: THREE.IUniform<THREE.Color>; sunDir: THREE.IUniform<THREE.Vector3>;
  sunCol: THREE.IUniform<THREE.Color>; glow: THREE.IUniform<THREE.Color>; moonDir: THREE.IUniform<THREE.Vector3>;
  stars: THREE.IUniform<number>; starRot: THREE.IUniform<THREE.Matrix3>; cloudLit: THREE.IUniform<THREE.Color>;
  cloudShade: THREE.IUniform<THREE.Color>; moonGlow: THREE.IUniform<number>;
}

export class DayNight {
  /** Time of day in hours (0–24, solar time). */
  hours = 15;
  /** Index into PACES. */
  pace = 1;
  readonly sunDir = new THREE.Vector3();
  readonly moonDir = new THREE.Vector3();
  /** The sun's height above the horizon, degrees. */
  sunElev = 0;
  /** 0 by day, 1 in full night. */
  night = 0;
  /** How far the eye has opened up (the picture's exposure). */
  exposure = 1;
  /** Where the shadow-casting light stands, relative to the point it looks at (sun or moon). */
  readonly lightOffset = new THREE.Vector3();
  private basics: { mat: THREE.MeshBasicMaterial; base: THREE.Color }[] = [];
  private starRot = new THREE.Matrix4();
  private axis = new THREE.Vector3(0, Math.sin(LAT), -Math.cos(LAT));

  constructor(
    private sun: THREE.DirectionalLight, private hemi: THREE.HemisphereLight,
    private sky: SkyUniforms, private fog: THREE.Fog,
  ) {}

  /** Additive "light" effects (foam, ripples) drawn unlit: dimmed with the daylight so they don't glow at night. */
  dimWithDaylight(scene: THREE.Scene, skip: Set<THREE.Material>) {
    scene.traverse((o) => {
      const m = (o as THREE.Mesh).material as THREE.MeshBasicMaterial | undefined;
      if (!m || !(m as THREE.MeshBasicMaterial).isMeshBasicMaterial || m.blending !== THREE.AdditiveBlending || skip.has(m)) return;
      if (!this.basics.some((b) => b.mat === m)) this.basics.push({ mat: m, base: m.color.clone() });
    });
  }

  get clock() {
    const h = Math.floor(this.hours), m = Math.floor((this.hours - h) * 60);
    return `${String(h).padStart(2, '0')}:${String(m).padStart(2, '0')}`;
  }

  update(dt: number) {
    this.hours = (this.hours + (dt * PACES[this.pace]) / 3600) % 24;
    const H = ((this.hours - 12) / 24) * Math.PI * 2;
    skyDir(DECL, H, this.sunDir);
    skyDir(-DECL * 0.9, H + MOON_LAG, this.moonDir);
    const h = (this.sunElev = THREE.MathUtils.radToDeg(Math.asin(this.sunDir.y)));
    const moonElev = THREE.MathUtils.radToDeg(Math.asin(this.moonDir.y));
    this.night = THREE.MathUtils.smoothstep(-h, 3, 14);

    // Sunlight, or the moon's once the sun has gone well down (the one shadow-casting light).
    const moon = h < -4;
    if (!moon) {
      this.sun.intensity = ramp(SUN_I, h);
      ramp(SUN_COL, h, this.sun.color);
      this.lightOffset.copy(this.sunDir).multiplyScalar(80);
    } else {
      this.sun.intensity = 0.45 * THREE.MathUtils.smoothstep(-h, 4, 11) * THREE.MathUtils.smoothstep(moonElev, 0, 12);
      this.sun.color.set('#a9bcff');
      this.lightOffset.copy(this.moonDir).multiplyScalar(80);
    }
    if (this.lightOffset.y < 8) this.lightOffset.y = 8; // keep the shadow camera above the ground
    this.hemi.intensity = ramp(HEMI_I, h);
    ramp(HEMI_SKY, h, this.hemi.color);
    ramp(HEMI_GROUND, h, this.hemi.groundColor);

    const s = this.sky;
    ramp(SKY_TOP, h, s.top.value);
    ramp(SKY_HORIZON, h, s.horizon.value);
    ramp(GLOW, h, s.glow.value);
    ramp(CLOUD_LIT, h, s.cloudLit.value);
    ramp(CLOUD_SHADE, h, s.cloudShade.value);
    ramp(SUN_COL, Math.max(h, -1), s.sunCol.value);
    s.sunDir.value.copy(this.sunDir);
    s.moonDir.value.copy(this.moonDir);
    s.stars.value = THREE.MathUtils.smoothstep(-h, 5, 14);
    s.moonGlow.value = 0.25 + 0.75 * this.night;
    // The stars turn about the pole once a day.
    this.starRot.makeRotationAxis(this.axis, -H);
    s.starRot.value.setFromMatrix4(this.starRot);
    ramp(FOG, h, this.fog.color);

    waterUniforms.uSkyTop.value.copy(s.top.value);
    waterUniforms.uSkyHorizon.value.copy(s.horizon.value);
    const daylight = THREE.MathUtils.clamp(this.hemi.intensity / 1.1 + this.sun.intensity / 6, 0.08, 1);
    for (const b of this.basics) b.mat.color.copy(b.base).multiplyScalar(daylight);
    this.exposure = ramp(EXPOSURE, h);
  }
}
