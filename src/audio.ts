import * as THREE from 'three';
import type { ExcavatorInput } from './excavator';

/**
 * Sound, built from field recordings (all CC0, see public/sounds/CREDITS.txt).
 *
 * Every machine has its own engine voice, placed in 3D where the machine is: a recorded diesel idle
 * and a recorded excavator working hard, cross-faded and pitch-shifted together as the revs rise,
 * so the firing rate follows the governor. The machine you drive revs up with the levers and the
 * throttle and lugs down when the bucket bites; the others tick over where they stand. On top: the
 * whine of the hydraulic pump (and the squeal of the relief valve when a ram is stalled or at its
 * stop), track shoes clanking over the sprocket, the bucket biting into earth and knocking stones,
 * earth pouring and landing, the dump body's pump and the reversing beeper, splashes, a river and
 * the meadow.
 */

/** What the sound needs from a machine. */
export interface AudibleMachine {
  cutting: boolean; beltSpeeds: number[]; shoePitch: number;
  root: THREE.Object3D;
  body: { linvel(): { x: number; y: number; z: number } };
  relief?: number;
  tipVel?: number;
  feet?: { planted: boolean; foot: THREE.Vector3 }[];
}

/** How a machine sounds: which idle recording, and its engine's firing rate at idle (Hz). */
export interface Voice {
  idle: 'idle' | 'idle_deep' | 'truck_idle';
  /** Firing rate at idle; at full revs it is 1.85 times this. Bigger engines fire slower. */
  base: number;
  tracks?: boolean; wheels?: boolean; legs?: boolean; truck?: boolean;
  /** Loudness of the engine (1 = an excavator's). */
  level?: number;
}

/** Firing rate of each engine recording (measured from its spectrum). */
const FIRING: Record<string, number> = { idle: 42.7, idle_deep: 28.3, truck_idle: 42.7, work: 79.2 };
const SOUND_URL = (import.meta.env.VITE_SOUNDS_URL as string | undefined) || `${import.meta.env.BASE_URL}sounds/`;
const MASTER = 0.9;

type Bank = Record<string, { buf: AudioBuffer; loop?: [number, number] }>;

/** A looping recording with its own gain. */
class Loop {
  readonly src: AudioBufferSourceNode;
  readonly gain: GainNode;
  constructor(ctx: AudioContext, bank: Bank, name: string, out: AudioNode, offset = Math.random()) {
    const s = bank[name];
    this.src = ctx.createBufferSource();
    this.src.buffer = s.buf;
    this.src.loop = true;
    if (s.loop) { this.src.loopStart = s.loop[0]; this.src.loopEnd = s.loop[1]; }
    this.gain = ctx.createGain();
    this.gain.gain.value = 0;
    this.src.connect(this.gain).connect(out);
    const [a, b] = s.loop ?? [0, s.buf.duration];
    this.src.start(0, a + offset * (b - a));
  }
  set(level: number, rate: number, t: number, tc = 0.06) {
    this.gain.gain.setTargetAtTime(level, t, tc);
    this.src.playbackRate.setTargetAtTime(rate, t, tc);
  }
}

const smooth = (a: number, b: number, x: number) => { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };

/** One machine's sounds. */
class MachineVoice {
  private readonly out: GainNode;
  private readonly panner: PannerNode;
  private readonly tone: BiquadFilterNode;
  private readonly lug: BiquadFilterNode;
  private readonly idle: Loop;
  private readonly work: Loop;
  private readonly hyd: Loop;
  private readonly relief: Loop;
  private readonly dig: Loop;
  private readonly roll: Loop | null = null;
  private readonly bed: Loop | null = null;
  private readonly beep: Loop | null = null;
  rpm = 0;
  private load = 0;
  private digLevel = 0;
  private nextBite = 0;
  private wasCutting = false;
  private clankPhase = [0, 0];
  private speedPrev = 0;
  private movedFor = 0;
  private planted: boolean[] = [];
  private readonly pos = new THREE.Vector3();

  constructor(private readonly a: SoundSystem, readonly m: AudibleMachine, readonly v: Voice) {
    const ctx = a.ctx;
    this.panner = a.panner(12);
    this.out = ctx.createGain();
    this.out.connect(this.panner).connect(a.machines);
    // Engine: idle and working recordings through a low-pass that opens with the revs, and a low shelf
    // that swells when the engine lugs under load.
    this.lug = ctx.createBiquadFilter(); this.lug.type = 'lowshelf'; this.lug.frequency.value = 160;
    this.tone = ctx.createBiquadFilter(); this.tone.type = 'lowpass'; this.tone.Q.value = 0.5;
    this.lug.connect(this.tone).connect(this.out);
    this.idle = new Loop(ctx, a.bank, v.idle, this.lug);
    this.work = new Loop(ctx, a.bank, 'work', this.lug);
    // Hydraulic pump whine, and the same whine pushed up into a squeal for the relief valve.
    this.hyd = new Loop(ctx, a.bank, 'hyd', this.out);
    this.relief = new Loop(ctx, a.bank, 'hyd', this.out);
    this.dig = new Loop(ctx, a.bank, 'dig', this.out);
    if (v.wheels || v.truck) {
      // Tyres rolling on dirt: the pour recording, low-passed, follows the speed.
      const lp = ctx.createBiquadFilter(); lp.type = 'lowpass'; lp.frequency.value = 900; lp.connect(this.out);
      this.roll = new Loop(ctx, a.bank, 'pour', lp);
    }
    if (v.truck) {
      this.bed = new Loop(ctx, a.bank, 'bedhyd', this.out);
      this.beep = new Loop(ctx, a.bank, 'beep', this.out, 0);
    }
  }

  update(active: boolean, ctl: ExcavatorInput, dt: number, t: number) {
    const m = this.m, v = this.v, a = this.a;
    this.m.root.getWorldPosition(this.pos);
    a.place(this.panner, this.pos.x, this.pos.y + 1.5, this.pos.z);
    const lv = m.body.linvel(), speed = Math.hypot(lv.x, lv.z);

    // Demand on the engine: levers, travel, and the bucket fighting the ground.
    const c = active ? ctl : null;
    const hyd = c ? Math.max(Math.abs(c.boom), Math.abs(c.stick), Math.abs(c.bucket), Math.abs(c.swing), Math.abs(c.aux1 ?? 0), Math.abs(c.aux2 ?? 0)) : 0;
    const drive = c ? Math.max(Math.abs(c.throttle), Math.abs(c.steer) * 0.7) : 0;
    const strain = (m.relief ?? 0) > 0 ? 1 : 0;
    const loadTarget = Math.min(1, (m.cutting ? 0.6 : 0) + strain * 0.5 + drive * 0.3);
    this.load += (loadTarget - this.load) * Math.min(1, dt * 4);
    // Revs: the governor brings them up quickly and lets them fall back slowly; a heavy bite drags them down.
    const target = active ? Math.min(1, 0.12 + hyd * 0.65 + drive * 0.6) - this.load * 0.12 : 0;
    this.rpm += (target - this.rpm) * Math.min(1, dt * (target > this.rpm ? 2.2 : 1.1));

    const f = v.base * (1 + 0.85 * this.rpm) * (1 - this.load * 0.04);
    const w = smooth(0.12, 0.8, this.rpm);
    const lvl = (v.level ?? 1) * (active ? 0.5 + 0.9 * this.rpm : 0.4) * 1.6;
    this.idle.set(Math.cos(w * Math.PI / 2) * lvl, f / FIRING[v.idle], t);
    this.work.set(Math.sin(w * Math.PI / 2) * lvl * (0.95 + this.load * 0.35), f / FIRING.work, t);
    this.tone.frequency.setTargetAtTime(2600 + this.rpm * 7000, t, 0.08);
    this.lug.gain.setTargetAtTime(this.load * 7, t, 0.1);

    // Hydraulics: the pump sings with the flow; the relief valve squeals when nothing moves.
    const flow = Math.max(hyd, active && v.truck ? Math.min(1, Math.abs(m.tipVel ?? 0) * 3) : 0);
    this.hyd.set(flow * (0.4 + 0.3 * this.rpm) * (v.level ?? 1), 0.85 + 0.2 * this.rpm + 0.08 * flow, t, 0.08);
    this.relief.set(strain * hyd * 0.45, 1.45 + this.rpm * 0.2, t, 0.05);

    // Digging: earth grinding past the bucket, a bite as it goes in, and now and then a stone.
    this.digLevel += ((m.cutting ? 1 : 0) - this.digLevel) * Math.min(1, dt * 6);
    this.dig.set(this.digLevel * 1.1, 0.9 + Math.random() * 0.05, t, 0.1);
    if (m.cutting && (!this.wasCutting || t > this.nextBite)) {
      a.shot(Math.random() < 0.3 ? `stone${Math.floor(Math.random() * 4)}` : `scoop${Math.floor(Math.random() * 7)}`,
        this.panner, 1.0 + Math.random() * 0.4, 0.85 + Math.random() * 0.3);
      this.nextBite = t + 0.5 + Math.random() * 0.9;
    }
    this.wasCutting = m.cutting;

    // Tracks: a shoe clanks each time one rolls over a sprocket.
    if (v.tracks) m.beltSpeeds.forEach((bs, s) => {
      this.clankPhase[s] += (Math.abs(bs) / m.shoePitch) * dt;
      if (this.clankPhase[s] >= 1) {
        this.clankPhase[s] %= 1;
        a.shot(`clank${Math.floor(Math.random() * 6)}`, this.panner, 0.5 * Math.min(1, Math.abs(bs) / 0.6), 0.55 + Math.random() * 0.2 + (s ? 0.05 : 0), 2600);
      }
    });
    // A walking machine: a thump as each foot comes down.
    if (v.legs && m.feet) {
      m.feet.forEach((ft, k) => {
        if (ft.planted && this.planted[k] === false) {
          a.shot('bodyfall', this.panner, 0.7, 0.6 + Math.random() * 0.1, 1800);
          a.shot('slam', this.panner, 0.18, 0.45 + Math.random() * 0.1, 900);
        }
        this.planted[k] = ft.planted;
      });
    }
    // Wheels: tyres crunching over dirt.
    if (this.roll) this.roll.set(Math.min(1, speed / 6) * 0.22, 0.6 + Math.min(0.5, speed / 12), t, 0.15);
    if (v.truck && this.bed && this.beep) {
      this.bed.set(Math.min(1, Math.abs(m.tipVel ?? 0) * 4) * 0.35, 1, t, 0.1);
      // Reversing beeper, while it backs up.
      const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(m.root.getWorldQuaternion(new THREE.Quaternion()));
      const back = active && (lv.x * fwd.x + lv.z * fwd.z) < -0.3 && ctl.throttle < 0;
      this.beep.set(back ? 0.22 : 0, 1, t, 0.01);
    }
    // Brakes: a hiss of air when a truck that has been driving stops.
    if (v.truck || v.wheels) {
      this.movedFor = speed > 2 ? this.movedFor + dt : speed < 0.3 ? this.movedFor : this.movedFor;
      if (this.speedPrev >= 0.3 && speed < 0.3 && this.movedFor > 3) { a.shot('air', this.panner, v.truck ? 0.35 : 0.2, 1); this.movedFor = 0; }
    }
    this.speedPrev = speed;
  }
}

export class SoundSystem {
  ctx!: AudioContext;
  bank: Bank = {};
  muted = false;
  private master!: GainNode;
  /** Machines go through a compressor so a busy site doesn't clip. */
  machines!: GainNode;
  private ambience!: GainNode;
  private voices: MachineVoice[] = [];
  private river!: Loop;
  private meadow!: Loop;
  private pour!: Loop;
  private pourPan!: PannerNode;
  private nextLand = 0;
  private fallingPrev = 0;
  private ready = false;
  private readonly pending: Promise<Record<string, ArrayBuffer> | null>;
  private manifest: Record<string, { loop?: [number, number] }> = {};
  private readonly lpos = new THREE.Vector3();
  private readonly lfwd = new THREE.Vector3();

  constructor(private readonly machineList: { m: AudibleMachine; v: Voice }[]) {
    // Fetch the recordings straight away (they are small); decode them once sound may start.
    this.pending = this.fetchAll().catch((e) => { console.warn('Sounds failed to load; the game runs silent.', e); return null; });
  }

  private async fetchAll() {
    const man = await (await fetch(SOUND_URL + 'sounds.json')).json() as Record<string, { loop?: [number, number] }>;
    this.manifest = man;
    const out: Record<string, ArrayBuffer> = {};
    await Promise.all(Object.keys(man).map(async (k) => { out[k] = await (await fetch(`${SOUND_URL}${k}.mp3`)).arrayBuffer(); }));
    return out;
  }

  /** On the first key or click (browsers allow sound only after one). */
  start() {
    if (this.ctx) return;
    const ctx = new AudioContext();
    this.ctx = ctx;
    this.master = ctx.createGain();
    this.master.gain.value = this.muted ? 0 : MASTER;
    // A fast limiter last, so a pile of bites, clanks and splashes at once never clips.
    const limit = ctx.createDynamicsCompressor();
    limit.threshold.value = -3; limit.knee.value = 0; limit.ratio.value = 20; limit.attack.value = 0.002; limit.release.value = 0.1;
    this.master.connect(limit).connect(ctx.destination);
    const comp = ctx.createDynamicsCompressor();
    comp.threshold.value = -16; comp.ratio.value = 4; comp.attack.value = 0.01; comp.release.value = 0.25;
    comp.connect(this.master);
    this.machines = ctx.createGain();
    this.machines.connect(comp);
    this.ambience = ctx.createGain();
    this.ambience.connect(this.master);
    this.applyVolumes();
    document.addEventListener('visibilitychange', () => { if (document.hidden) ctx.suspend(); else ctx.resume(); });
    this.pending.then(async (raw) => {
      if (!raw) return;
      await Promise.all(Object.entries(raw).map(async ([k, ab]) => {
        this.bank[k] = { buf: await ctx.decodeAudioData(ab), loop: this.manifest[k].loop };
      }));
      this.river = new Loop(ctx, this.bank, 'river', this.ambience);
      this.meadow = new Loop(ctx, this.bank, 'meadow', this.ambience);
      this.pourPan = this.panner(5);
      this.pourPan.connect(this.machines);
      this.pour = new Loop(ctx, this.bank, 'pour', this.pourPan);
      this.voices = this.machineList.map(({ m, v }) => new MachineVoice(this, m, v));
      this.ready = true;
    });
  }

  toggleMute() { this.setMuted(!this.muted); }
  setMuted(on: boolean) {
    this.muted = on;
    this.applyVolumes();
  }

  /** The player's volumes (0..1): everything, the machines, and the river and meadow. */
  private vol = { master: 1, machines: 1, ambience: 1 };
  private paused = false;
  setVolumes(master: number, machines: number, ambience: number) {
    this.vol = { master, machines, ambience };
    this.applyVolumes();
  }
  /** Quiet while the game is paused (the menu is open). */
  setPaused(on: boolean) { this.paused = on; this.applyVolumes(); }
  private applyVolumes() {
    if (!this.master) return;
    const t = this.ctx.currentTime;
    this.master.gain.setTargetAtTime(this.muted || this.paused ? 0 : MASTER * this.vol.master, t, 0.05);
    this.machines.gain.setTargetAtTime(this.vol.machines, t, 0.05);
    this.ambience.gain.setTargetAtTime(this.vol.ambience, t, 0.05);
  }

  panner(ref: number) {
    const p = this.ctx.createPanner();
    p.panningModel = 'equalpower';
    p.distanceModel = 'inverse';
    p.refDistance = ref; p.rolloffFactor = 0.9; p.maxDistance = 400;
    return p;
  }

  place(p: PannerNode, x: number, y: number, z: number) {
    const t = this.ctx.currentTime;
    p.positionX.setTargetAtTime(x, t, 0.03); p.positionY.setTargetAtTime(y, t, 0.03); p.positionZ.setTargetAtTime(z, t, 0.03);
  }

  /** A one-shot recording into `out`, with optional low-pass. */
  shot(name: string, out: AudioNode, level: number, rate = 1, lowpass = 0) {
    const s = this.bank[name];
    if (!s || level <= 0.002) return;
    const src = this.ctx.createBufferSource();
    src.buffer = s.buf; src.playbackRate.value = rate;
    const g = this.ctx.createGain(); g.gain.value = level;
    let node: AudioNode = src;
    if (lowpass) { const f = this.ctx.createBiquadFilter(); f.type = 'lowpass'; f.frequency.value = lowpass; node = node.connect(f); }
    node.connect(g).connect(out);
    src.start();
  }

  /** A one-shot at a point in the world. */
  shotAt(name: string, x: number, y: number, z: number, level: number, rate = 1) {
    const p = this.panner(4);
    p.positionX.value = x; p.positionY.value = y; p.positionZ.value = z;
    p.connect(this.machines);
    this.shot(name, p, level, rate);
    setTimeout(() => p.disconnect(), 7000);
  }

  update(dt: number, opts: {
    active: AudibleMachine; ctl: ExcavatorInput; camera: THREE.Camera; focus: THREE.Vector3;
    grains: { count: number; positions: Readonly<Float32Array>; velocities: Readonly<Float32Array> };
    groundAt: (x: number, z: number) => number;
    waterNear: (x: number, z: number) => number;
    splashes: { x: number; y: number; z: number; size: number }[];
  }) {
    if (!this.ready) { opts.splashes.length = 0; return; }
    const t = this.ctx.currentTime, L = this.ctx.listener;
    // The listener is the camera.
    opts.camera.getWorldPosition(this.lpos);
    opts.camera.getWorldDirection(this.lfwd);
    if (L.positionX) {
      L.positionX.setTargetAtTime(this.lpos.x, t, 0.03); L.positionY.setTargetAtTime(this.lpos.y, t, 0.03); L.positionZ.setTargetAtTime(this.lpos.z, t, 0.03);
      L.forwardX.setTargetAtTime(this.lfwd.x, t, 0.03); L.forwardY.setTargetAtTime(this.lfwd.y, t, 0.03); L.forwardZ.setTargetAtTime(this.lfwd.z, t, 0.03);
      L.upX.value = 0; L.upY.value = 1; L.upZ.value = 0;
    } else {
      L.setPosition(this.lpos.x, this.lpos.y, this.lpos.z);
      L.setOrientation(this.lfwd.x, this.lfwd.y, this.lfwd.z, 0, 1, 0);
    }
    for (const v of this.voices) v.update(v.m === opts.active, opts.ctl, dt, t);

    // Earth in the air: a pour where the grains fall, and the odd clod thumping down.
    const P = opts.grains.positions, V = opts.grains.velocities;
    let falling = 0, fx = 0, fy = 0, fz = 0, landing = 0, lx = 0, ly = 0, lz = 0;
    for (let i = 0; i < opts.grains.count; i++) {
      const vy = V[i * 3 + 1];
      if (vy > -0.8) continue;
      falling++; fx += P[i * 3]; fy += P[i * 3 + 1]; fz += P[i * 3 + 2];
      if (vy < -1.5 && P[i * 3 + 1] - opts.groundAt(P[i * 3], P[i * 3 + 2]) < 0.25) { landing++; lx = P[i * 3]; ly = P[i * 3 + 1]; lz = P[i * 3 + 2]; }
    }
    if (falling) this.place(this.pourPan, fx / falling, fy / falling, fz / falling);
    // A bucketful let go all at once: the load breaking up as it drops.
    if (falling > 60 && this.fallingPrev < 25) this.shotAt('rubble', fx / falling, fy / falling, fz / falling, Math.min(0.7, falling / 250), 0.8 + Math.random() * 0.2);
    this.fallingPrev = falling;
    this.pour.set(Math.min(1, falling / 120) * 0.6, 0.85 + Math.min(0.3, falling / 600), t, 0.12);
    if (landing && t > this.nextLand) {
      this.shotAt(Math.random() < 0.6 ? 'clod' : 'bodyfall', lx, ly, lz, Math.min(0.9, 0.25 + landing * 0.04), 0.8 + Math.random() * 0.4);
      this.nextLand = t + 0.12 + Math.random() * 0.2;
    }
    // Splashes.
    for (const s of opts.splashes) {
      this.shotAt(`splash${Math.floor(Math.random() * 3)}`, s.x, s.y, s.z, 0.15 + s.size * 0.6, 1.25 - s.size * 0.45 + Math.random() * 0.1);
    }
    opts.splashes.length = 0;

    // Surroundings: the river louder the nearer the water, the meadow always there.
    const near = opts.waterNear(opts.focus.x, opts.focus.z);
    this.river.set(Math.max(0, 1 - near / 45) ** 2 * 0.35, 1, t, 0.5);
    this.meadow.set(0.22, 1, t, 0.5);
  }
}
