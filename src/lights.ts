import * as THREE from 'three';

/**
 * Lamps on the machines: where each one is on its model (found on the models themselves: the
 * headlamps in the bumpers, grilles and fenders, the work lamps on the cab roofs, the tail lamps),
 * and what it lights. Switched per machine (X). A lit lamp glows (seen from in front of it), and the
 * nearest lit machines throw real beams from a small pool of spotlights, so the ground, the dirt and
 * the other machines are lit by them at night.
 */
type V3 = [number, number, number];
type Kind = 'head' | 'work' | 'tail' | 'beacon';
interface Lamp { p: V3; kind: Kind; dir: V3 }
interface Spec { lamps: Lamp[]; /** Lamps ride on the swinging house (excavators). */ house?: boolean }

const AHEAD: V3 = [0, -0.07, 1], WORK: V3 = [0, -0.5, 1], WORK_BACK: V3 = [0, -0.5, -1], BACK: V3 = [0, 0, -1], UP: V3 = [0, 1, 0];
/** Lamps in pairs either side of the centre line. */
const pair = (x: number, y: number, z: number, kind: Kind, dir: V3): Lamp[] => [{ p: [-x, y, z], kind, dir }, { p: [x, y, z], kind, dir }];

/** In each machine's own frame at rest (x right, y up, z forward, metres). */
export const LAMPS: Record<string, Spec> = {
  EXCAVATOR: { house: true, lamps: [{ p: [0.55, 2.68, 1.3], kind: 'work', dir: WORK }, { p: [1.25, 2.68, 1.3], kind: 'work', dir: WORK }, { p: [0, 2.1, -2.62], kind: 'work', dir: WORK_BACK }] },
  'WHEEL LOADER': { lamps: [...pair(1.06, 1.33, 0.95, 'head', AHEAD), ...pair(0.9, 2.72, 0.38, 'work', WORK), ...pair(0.9, 2.72, -1.2, 'work', WORK_BACK), ...pair(1.1, 0.5, -3.92, 'tail', BACK)] },
  'BACKHOE LOADER': { lamps: [...pair(0.45, 1.05, 2.47, 'head', AHEAD), ...pair(0.85, 2.85, 0.69, 'work', WORK), ...pair(0.85, 2.85, -1.6, 'work', WORK_BACK), ...pair(0.95, 0.85, -1.92, 'tail', BACK)] },
  BULLDOZER: { lamps: [...pair(0.4, 1.64, 2.02, 'head', AHEAD), ...pair(0.7, 2.5, 0.45, 'work', WORK), ...pair(0.7, 2.5, -1.38, 'work', WORK_BACK), ...pair(0.9, 1.5, -1.9, 'tail', BACK)] },
  'CRAWLER DOZER': { lamps: [...pair(0.63, 1.26, 2.44, 'head', AHEAD), ...pair(0.8, 2.19, 0.15, 'work', WORK), { p: [0.7, 2.2, -1.3], kind: 'work', dir: WORK_BACK }] },
  'MOTOR GRADER': { lamps: [...pair(0.27, 1.35, 6.5, 'head', AHEAD), ...pair(0.85, 2.55, 2.65, 'work', WORK), ...pair(0.85, 2.55, 0.9, 'work', WORK_BACK), { p: [0, 2.8, 2.1], kind: 'beacon', dir: UP }, ...pair(1.0, 1.0, -2.4, 'tail', BACK)] },
  'DUMP TRUCK': { lamps: [...pair(1.05, 0.42, 7.2, 'head', AHEAD), ...pair(1.27, 0.42, 7.2, 'head', AHEAD), ...pair(1.3, 0.55, -2.0, 'tail', BACK)] },
  'HAUL TRUCK': { lamps: [...pair(1.35, 0.5, 7.75, 'head', AHEAD), ...pair(1.4, 0.5, -2.0, 'tail', BACK)] },
  'TRUCK CRANE': { lamps: [...pair(1.06, 0.43, 8.05, 'head', AHEAD), ...pair(1.28, 0.43, 8.05, 'head', AHEAD), ...pair(1.3, 0.5, -2.6, 'tail', BACK)] },
  'MOBILE CRANE': { lamps: [...pair(1.4, 1.13, 6.1, 'head', AHEAD), ...pair(1.4, 1.0, -1.3, 'tail', BACK)] },
  'SITE CAR': { lamps: [...pair(0.6, 0.66, 3.96, 'head', AHEAD), ...pair(0.76, 0.66, 3.96, 'head', AHEAD), ...pair(0.85, 0.58, -1.27, 'tail', BACK)] },
  'CREW WAGON': { lamps: [...pair(0.81, 0.59, 3.82, 'head', AHEAD), ...pair(0.85, 0.49, -1.05, 'tail', BACK)] },
  'WALKING EXCAVATOR': { house: true, lamps: [...pair(1.0, 2.9, 1.8, 'work', WORK), { p: [-2.6, 5.1, -2.3], kind: 'work', dir: [0, -0.3, 1] }] },
};

/** The glow's colour (bright: it is tone-mapped down) and size. */
const GLOW: Record<Kind, { col: THREE.Color; size: number }> = {
  head: { col: new THREE.Color(2.6, 2.35, 1.95), size: 0.3 },
  work: { col: new THREE.Color(2.5, 2.45, 2.3), size: 0.34 },
  tail: { col: new THREE.Color(2.2, 0.12, 0.06), size: 0.2 },
  beacon: { col: new THREE.Color(2.6, 1.3, 0.1), size: 0.4 },
};
/** Beams: a headlamp pair throws a long, fairly narrow beam; work lamps flood wide and shorter. */
const BEAM = {
  head: { angle: 0.42, penumbra: 0.55, intensity: 90, distance: 70, color: '#fff0d8' },
  work: { angle: 0.8, penumbra: 0.6, intensity: 70, distance: 40, color: '#f4f6ff' },
};
const POOL = 4;

interface Fitted {
  parent: THREE.Object3D; pos: THREE.Vector3; dir: THREE.Vector3; kind: Kind; sprite: THREE.Sprite;
}
interface Beam { parent: THREE.Object3D; pos: THREE.Vector3; dir: THREE.Vector3; kind: 'head' | 'work' }
interface Lit { root: THREE.Object3D; lamps: Fitted[]; beams: Beam[]; on: boolean }

interface LitMachine { name: string; root: THREE.Object3D }

function glowTexture() {
  const c = document.createElement('canvas');
  c.width = c.height = 64;
  const g = c.getContext('2d')!;
  const r = g.createRadialGradient(32, 32, 0, 32, 32, 32);
  r.addColorStop(0, 'rgba(255,255,255,1)');
  r.addColorStop(0.18, 'rgba(255,255,255,0.85)');
  r.addColorStop(0.45, 'rgba(255,255,255,0.22)');
  r.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = r; g.fillRect(0, 0, 64, 64);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

export class VehicleLights {
  private lit = new Map<LitMachine, Lit>();
  private pool: THREE.SpotLight[] = [];
  /** The glow materials (kept out of the day/night dimming). */
  readonly materials = new Set<THREE.Material>();
  private tex = glowTexture();
  private v = new THREE.Vector3(); private w = new THREE.Vector3(); private q = new THREE.Quaternion();
  private time = 0;

  constructor(private scene: THREE.Scene, machines: LitMachine[]) {
    for (let i = 0; i < POOL; i++) {
      const s = new THREE.SpotLight('#ffffff', 0, 40, 0.5, 0.5, 2);
      s.castShadow = false;
      scene.add(s, s.target);
      this.pool.push(s);
    }
    for (const m of machines) this.fit(m);
  }

  private fit(m: LitMachine) {
    const spec = LAMPS[m.name];
    if (!spec) return;
    const house = spec.house ? (m as unknown as { house?: THREE.Object3D }).house : undefined;
    const parent = house ?? m.root;
    m.root.updateMatrixWorld(true);
    const lamps: Fitted[] = [];
    for (const l of spec.lamps) {
      // Rest-pose position in the machine's frame, carried into the part it rides on.
      const pos = new THREE.Vector3(...l.p);
      const dir = new THREE.Vector3(...l.dir).normalize();
      if (parent !== m.root) {
        m.root.localToWorld(pos); parent.worldToLocal(pos);
        const rq = m.root.getWorldQuaternion(new THREE.Quaternion()), pq = parent.getWorldQuaternion(new THREE.Quaternion());
        dir.applyQuaternion(rq).applyQuaternion(pq.invert());
      }
      const g = GLOW[l.kind];
      const mat = new THREE.SpriteMaterial({
        map: this.tex, color: g.col, blending: THREE.AdditiveBlending, transparent: true, depthWrite: false, fog: false,
      });
      this.materials.add(mat);
      const sprite = new THREE.Sprite(mat);
      sprite.scale.setScalar(g.size);
      sprite.visible = false;
      sprite.renderOrder = 3;
      this.scene.add(sprite);
      lamps.push({ parent, pos, dir, kind: l.kind, sprite });
    }
    // One beam for each group of lamps that light the same way (their mean position and direction).
    const beams: Beam[] = [];
    const groups: [Kind, number][] = [['head', 1], ['work', 1], ['work', -1]];
    for (const [kind, side] of groups) {
      const ls = lamps.filter((l) => l.kind === kind && Math.sign(l.dir.z) === side);
      if (!ls.length) continue;
      const pos = new THREE.Vector3(), dir = new THREE.Vector3();
      for (const l of ls) { pos.add(l.pos); dir.add(l.dir); }
      beams.push({ parent, pos: pos.divideScalar(ls.length), dir: dir.normalize(), kind: kind as 'head' | 'work' });
    }
    this.lit.set(m, { root: m.root, lamps, beams, on: false });
  }

  has(m: LitMachine) { return this.lit.has(m); }
  isOn(m: LitMachine) { return this.lit.get(m)?.on ?? false; }
  toggle(m: LitMachine) {
    const l = this.lit.get(m);
    if (!l) return false;
    l.on = !l.on;
    for (const f of l.lamps) f.sprite.visible = l.on;
    return l.on;
  }

  /** Places the glows and hands the beams to the lit machines nearest the camera. */
  update(dt: number, camera: THREE.Camera, focus: THREE.Vector3, night: number, driven?: LitMachine) {
    this.time += dt;
    const cam = camera.position;
    const glow = 0.3 + 0.7 * night;
    const cands: { b: Beam; d: number }[] = [];
    for (const l of this.lit.values()) {
      if (!l.on) continue;
      for (const f of l.lamps) {
        const p = f.parent.localToWorld(this.v.copy(f.pos));
        f.parent.getWorldQuaternion(this.q);
        const dir = this.w.copy(f.dir).applyQuaternion(this.q);
        f.sprite.position.copy(p).addScaledVector(dir, 0.07);
        // A lamp is seen bright from in front and not at all from behind.
        let a: number;
        if (f.kind === 'beacon') {
          // A rotating amber beacon: a bright sweep twice a second.
          a = 0.25 + 0.75 * Math.pow(Math.max(0, Math.cos(this.time * Math.PI * 2.4)), 6);
        } else {
          const toCam = this.v.copy(cam).sub(f.sprite.position).normalize();
          a = THREE.MathUtils.smoothstep(toCam.dot(dir), -0.15, 0.55);
        }
        (f.sprite.material as THREE.SpriteMaterial).opacity = a * glow;
        f.sprite.visible = a > 0.01;
      }
      // The machine being driven has first claim on the beams, then the nearest.
      const d = driven && this.lit.get(driven) === l ? -1 : l.root.position.distanceToSquared(focus);
      for (const b of l.beams) cands.push({ b, d });
    }
    cands.sort((a, b) => a.d - b.d);
    for (let i = 0; i < POOL; i++) {
      const s = this.pool[i], c = cands[i];
      if (!c) { s.intensity = 0; continue; }
      const cfg = BEAM[c.b.kind];
      s.intensity = cfg.intensity; s.angle = cfg.angle; s.penumbra = cfg.penumbra; s.distance = cfg.distance;
      s.color.set(cfg.color);
      c.b.parent.localToWorld(s.position.copy(c.b.pos));
      c.b.parent.getWorldQuaternion(this.q);
      s.target.position.copy(s.position).add(this.w.copy(c.b.dir).applyQuaternion(this.q).multiplyScalar(10));
      s.target.updateMatrixWorld();
    }
  }
}
