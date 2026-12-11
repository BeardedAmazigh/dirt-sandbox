import type { ExcavatorInput } from './excavator';

/** What the sound needs from a machine. */
export interface AudibleMachine { cutting: boolean; beltSpeeds: number[]; shoePitch: number; }

/** Tiny synthesized diesel + hydraulics. Starts on first user gesture. */
export class EngineAudio {
  private ctx: AudioContext | null = null;
  private master!: GainNode;
  private low!: OscillatorNode;
  private low2!: OscillatorNode;
  private filter!: BiquadFilterNode;
  private whine!: OscillatorNode;
  private whineGain!: GainNode;
  private rpm = 0;
  private clank!: AudioBuffer;
  private clankPhase = [0, 0];
  private lastT = 0;
  muted = false;

  start() {
    if (this.ctx) return;
    const ctx = new AudioContext();
    this.ctx = ctx;
    this.master = ctx.createGain();
    this.master.gain.value = 0.18;
    this.master.connect(ctx.destination);

    this.filter = ctx.createBiquadFilter();
    this.filter.type = 'lowpass';
    this.filter.frequency.value = 320;
    this.filter.Q.value = 2;
    this.filter.connect(this.master);
    this.low = ctx.createOscillator(); this.low.type = 'sawtooth';
    this.low2 = ctx.createOscillator(); this.low2.type = 'square';
    const g1 = ctx.createGain(); g1.gain.value = 0.5;
    const g2 = ctx.createGain(); g2.gain.value = 0.18;
    this.low.connect(g1).connect(this.filter);
    this.low2.connect(g2).connect(this.filter);

    this.whine = ctx.createOscillator(); this.whine.type = 'triangle';
    this.whineGain = ctx.createGain(); this.whineGain.gain.value = 0;
    this.whine.connect(this.whineGain).connect(this.master);
    for (const o of [this.low, this.low2, this.whine]) o.start();

    // Track clank: a short metallic knock, played each time a shoe rolls over the sprocket.
    const n = Math.floor(ctx.sampleRate * 0.06);
    this.clank = ctx.createBuffer(1, n, ctx.sampleRate);
    const d = this.clank.getChannelData(0);
    for (let i = 0; i < n; i++) {
      const e = Math.exp(-i / (ctx.sampleRate * 0.012));
      d[i] = e * ((Math.random() * 2 - 1) * 0.6 + Math.sin(i * 2 * Math.PI * 310 / ctx.sampleRate) * 0.4);
    }
  }

  toggleMute() {
    this.muted = !this.muted;
    if (this.master) this.master.gain.value = this.muted ? 0 : 0.18;
  }

  update(ex: AudibleMachine, ctl: ExcavatorInput) {
    if (!this.ctx) return;
    const hyd = Math.max(Math.abs(ctl.boom), Math.abs(ctl.stick), Math.abs(ctl.bucket), Math.abs(ctl.swing));
    const drive = Math.max(Math.abs(ctl.throttle), Math.abs(ctl.steer));
    const target = Math.min(1, 0.15 + hyd * 0.6 + drive * 0.5 + (ex.cutting ? 0.3 : 0));
    this.rpm += (target - this.rpm) * 0.04;
    const t = this.ctx.currentTime;
    const base = 32 + this.rpm * 30;
    this.low.frequency.setTargetAtTime(base, t, 0.05);
    this.low2.frequency.setTargetAtTime(base * 2.01, t, 0.05);
    this.filter.frequency.setTargetAtTime(220 + this.rpm * 700, t, 0.05);
    this.whine.frequency.setTargetAtTime(520 + hyd * 380 + (ex.cutting ? -120 : 0), t, 0.08);
    this.whineGain.gain.setTargetAtTime(hyd * 0.025, t, 0.08);

    const dt = Math.min(0.1, t - this.lastT); this.lastT = t;
    ex.beltSpeeds.forEach((v, s) => {
      this.clankPhase[s] += (Math.abs(v) / ex.shoePitch) * dt;
      if (this.clankPhase[s] >= 1) {
        this.clankPhase[s] %= 1;
        const src = this.ctx!.createBufferSource();
        src.buffer = this.clank;
        src.playbackRate.value = 0.85 + Math.random() * 0.3 + (s ? 0.05 : 0);
        const g = this.ctx!.createGain();
        g.gain.value = 0.35 * Math.min(1, Math.abs(v) / 0.6);
        src.connect(g).connect(this.master);
        src.start(t + Math.random() * 0.01);
      }
    });
  }
}
