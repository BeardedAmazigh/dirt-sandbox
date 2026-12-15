import * as THREE from 'three';
import RAPIER from '@dimforge/rapier3d-compat';
import { STEP_SECTIONS, FRAME_SECTIONS, stepLaps, frameLaps, GpuTimer } from './perf';
import type { ExcavatorInput } from './excavator';
import { riverAt } from './mapgen';
import { CELL, HALF } from './sim/grid';

/**
 * Benchmark mode (?bench=all, or ?bench=dig,water,...): plays fixed scenarios with scripted
 * controls and measures them, then shows a report to copy.
 *
 * Repeatable by construction:
 * - controls follow simulation time (physics steps), not the clock, so every run asks the same
 *   work of the simulation whatever the frame rate;
 * - scenarios run in a fixed order from a freshly loaded map;
 * - automatic resolution is held still, so the drawing load does not change under the measurement.
 *
 * What a browser cannot report is left out rather than guessed: CPU use per core (use the task
 * manager), the memory of the worker threads outside a cross-origin isolated page, and GPU time
 * where the timer query is hidden.
 */

type Input = Partial<ExcavatorInput>;
type Machine = { body: RAPIER.RigidBody; root: THREE.Object3D };

/** What the benchmark needs of the game (main.ts passes it in). */
export interface BenchHost {
  world: RAPIER.World;
  terrain: { take(ix: number, iz: number, depth: number): number; heightAt(x: number, z: number): number };
  grains: {
    count: number; backend: string; threadsUsed: number; threadsAvailable: number;
    threadStats: { total: number; solve: number; wait: number; m: number; split?: number; gather?: number; groundMisses?: number; tilesLoaded?: number } | null;
    /** The soil threads' slab kernel ('js', 'rust', 'check'). */
    core: string;
    coreCheck: { passes: number; diffs: number; first: string } | null;
    spill(x: number, y: number, z: number, vx: number, vy: number, vz: number): boolean;
  };
  water: { threadMs?: number; backend?: string };
  machines: Record<string, Machine | undefined>;
  setActive(m: Machine): void;
  setInput(i: Input | null): void;
  /** Where the camera looks (null: the machine being driven). */
  setFocus(p: THREE.Vector3 | null): void;
  /** Hold automatic resolution where it is (true) for the run. */
  holdScale(on: boolean): void;
  hideWelcome(): void;
  /** Lowers the transporter's ramps etc.: per-machine extras the scenarios use. */
  placeOnDeck(m: Machine): boolean;
  gl: WebGL2RenderingContext;
  canvas: HTMLCanvasElement;
  info: () => Record<string, string | number | boolean>;
}

interface Scenario {
  name: string;
  what: string;
  /** Seconds of simulation to let it settle before measuring, then to measure. */
  warm: number; measure: number;
  setup(h: BenchHost): void;
  /** Controls at simulation time t (s since the scenario started). */
  input(t: number, h: BenchHost): Input;
  /** Extra per-step work (pouring grains). */
  step?(t: number, h: BenchHost): void;
}

const Z: Input = { throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 };
const ctl = (i: Input): Input => ({ ...Z, ...i });
/** A repeating timeline: [seconds, controls] pairs. */
function cycle(t: number, parts: [number, Input][]): Input {
  const period = parts.reduce((s, p) => s + p[0], 0);
  let u = t % period;
  for (const [d, i] of parts) { if (u < d) return ctl(i); u -= d; }
  return ctl({});
}
/** Seeded random numbers (mulberry32), so a pour is the same every run. */
function seeded(seed: number) {
  let a = seed >>> 0;
  return () => { a = (a + 0x6d2b79f5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}

/** Keeps `target` grains in play by pouring from a hopper 3–5 m over a 2.5 m square (as a dumping truck would). */
function pour(target: number, at: THREE.Vector3): Pick<Scenario, 'setup' | 'step' | 'input'> {
  let rnd = seeded(target);
  return {
    setup(h) { rnd = seeded(target); h.setFocus(at); const m = h.machines.excavator; if (m) h.setActive(m); },
    input: () => ctl({}),
    step(_t, h) {
      const g = h.grains.count;
      let k = Math.min(160, target - g);
      const y0 = h.terrain.heightAt(at.x, at.z);
      while (k-- > 0) {
        const x = at.x + (rnd() - 0.5) * 2.5, z = at.z + (rnd() - 0.5) * 2.5;
        if (!h.grains.spill(x, y0 + 3 + rnd() * 2, z, (rnd() - 0.5) * 0.4, -1 - rnd(), (rnd() - 0.5) * 0.4)) break;
      }
    },
  };
}

const POUR_AT = new THREE.Vector3(44, 0, 14);

export const SCENARIOS: Scenario[] = [
  {
    name: 'idle', what: 'Map at rest, excavator parked, nothing moving. The floor cost of the world.',
    warm: 20, measure: 20,
    setup(h) { const m = h.machines.excavator; if (m) h.setActive(m); }, input: () => ctl({}),
  },
  {
    name: 'dig', what: 'Excavator digging cycle: dig, lift, swing and dump, swing back (10 s, repeated).',
    warm: 4, measure: 40,
    setup(h) { const m = h.machines.excavator; if (m) h.setActive(m); },
    input: (t) => cycle(t, [[2.5, { boom: -1, stick: 1 }], [2.5, { bucket: 1, boom: 1, stick: -0.3 }], [2.5, { swing: 1, bucket: -1 }], [2.5, { swing: -1, boom: -0.4 }]]),
  },
  {
    name: 'dozer', what: 'Bulldozer pushing a heap: blade down, forward 6 s, blade up, back 4 s (repeated).',
    warm: 3, measure: 30,
    setup(h) { const m = h.machines.dozer; if (m) h.setActive(m); },
    input: (t) => cycle(t, [[1, { boom: -1 }], [6, { throttle: 0.8 }], [1, { boom: 1 }], [4, { throttle: -0.8 }]]),
  },
  {
    name: 'haul', what: 'Transporter driving with the wheel loader on its deck, through a turn.',
    warm: 3, measure: 25,
    setup(h) { const t = h.machines.transporter, l = h.machines.loader; if (t) { if (l) h.placeOnDeck(l); h.setActive(t); } },
    input: (t) => t < 12 ? ctl({ throttle: 0.8 }) : t < 20 ? ctl({ throttle: 0.5, steer: 0.6 }) : ctl({ throttle: -1 }),
  },
  {
    name: 'water', what: 'River bank breached: a 30 m trench cut below river level, water running into it.',
    warm: 2, measure: 30,
    setup(h) {
      // South from the river at x = 60: from inside the channel out to a pit, 1.2 m below the river.
      const x = 60;
      let zc = 0;
      for (let z = -200; z < 200; z += 0.5) { if (Math.abs(riverAt(x, z).sd) < 0.5) { zc = z; break; } }
      const r = riverAt(x, zc), floor = r.level - 1.2;
      const ix0 = Math.round((x - 1.25 + HALF) / CELL), ix1 = Math.round((x + 1.25 + HALF) / CELL);
      const iz0 = Math.round((zc + r.halfW - 1 + HALF) / CELL), iz1 = Math.round((zc + r.halfW + 30 + HALF) / CELL);
      for (let iz = iz0; iz <= iz1; iz++) for (let ix = ix0; ix <= ix1; ix++) {
        const wx = ix * CELL - HALF, wz = iz * CELL - HALF;
        const d = h.terrain.heightAt(wx, wz) - floor;
        if (d > 0) h.terrain.take(ix, iz, d);
      }
      h.setFocus(new THREE.Vector3(x, r.level, zc + r.halfW + 12));
      const m = h.machines.excavator; if (m) h.setActive(m);
    },
    input: () => ctl({}),
  },
  { name: 'grains-3k', what: 'Grains poured to keep 3,000 in play.', warm: 8, measure: 15, ...pour(3000, POUR_AT) },
  { name: 'grains-6k', what: 'Grains poured to keep 6,000 in play.', warm: 8, measure: 15, ...pour(6000, POUR_AT.clone().add(new THREE.Vector3(0, 0, 8))) },
  { name: 'grains-12k', what: 'Grains poured to keep 12,000 in play (or as many as the solver takes).', warm: 8, measure: 15, ...pour(12000, POUR_AT.clone().add(new THREE.Vector3(8, 0, 0))) },
  { name: 'grains-24k', what: 'Grains poured to keep 24,000 in play (or as many as the solver takes).', warm: 8, measure: 15, ...pour(24000, POUR_AT.clone().add(new THREE.Vector3(8, 0, 8))) },
];

interface Stat { avg: number; p50: number; p95: number; p99: number; max: number }
function stat(a: number[]): Stat {
  if (!a.length) return { avg: NaN, p50: NaN, p95: NaN, p99: NaN, max: NaN };
  const s = Float64Array.from(a).sort();
  const q = (f: number) => s[Math.min(s.length - 1, Math.floor(f * s.length))];
  return { avg: a.reduce((x, y) => x + y, 0) / a.length, p50: q(0.5), p95: q(0.95), p99: q(0.99), max: s[s.length - 1] };
}
const r1 = (v: number) => Math.round(v * 10) / 10, r2 = (v: number) => Math.round(v * 100) / 100;

export interface ScenarioResult {
  name: string; what: string;
  simSeconds: number; wallSeconds: number;
  /** Simulated seconds per real second: 1 is real time, below it the game ran in slow motion. */
  simSpeed: number;
  frames: number; fpsAvg: number; fps1Low: number; frameMs: Stat;
  /** Main-thread time per frame by section (ms), and the share of wall time the main thread was busy. */
  frameCpuMs: Record<string, number>; mainBusy: number;
  stepsPerFrame: number;
  /** Main-thread time per physics step by section (ms). */
  stepMs: Record<string, Stat>;
  gpuMs: Stat | null;
  grains: { avg: number; max: number; backend: string; threads: number; core: string };
  soilThread0Ms: { total: number; solve: number; wait: number; solvePer1k: number; split: number; gather: number; tilesMax: number; groundMisses: number } | null;
  /** ?core=check: kernel passes compared, how many differed (0: the Rust core matched the TypeScript bit for bit). */
  coreCheck: { passes: number; diffs: number; first: string } | null;
  waterThreadMs: number | null;
  awakeBodies: number;
}

/** Runs the scenarios, one after another, from main.ts's frame loop. */
export class Bench {
  private queue: Scenario[];
  private cur: Scenario | null = null;
  private t = 0; // simulated seconds into the current scenario
  private steps = 0;
  private wall0 = 0;
  private stepRec: number[][] = [];
  private frameRec: number[][] = [];
  private frameMs: number[] = [];
  private stepsInFrame: number[] = [];
  private grainN: number[] = [];
  private awake: number[] = [];
  private soil: { total: number; solve: number; wait: number; m: number; split: number; gather: number; tiles: number; miss: number }[] = [];
  private waterMs: number[] = [];
  private measuring = false;
  private frameSteps = 0;
  /** The benchmark's own work in this frame (scripted controls, pouring grains): taken out of 'sim'. */
  private scriptMs = 0;
  private scriptRec: number[] = [];
  readonly results: ScenarioResult[] = [];
  readonly gpu: GpuTimer;
  private panel: HTMLDivElement;
  done = false;
  /**
   * Simulation only (?benchmode=sim): eight physics steps a frame and one frame drawn in twenty.
   * For machines without a real GPU (CI, the cloud): the step timings are exact, the frame rates
   * mean nothing.
   */
  readonly simOnly = new URLSearchParams(location.search).get('benchmode') === 'sim';

  constructor(private h: BenchHost, names: string[]) {
    const all = names.includes('all') ? SCENARIOS : SCENARIOS.filter((s) => names.includes(s.name));
    this.queue = all.slice();
    this.gpu = new GpuTimer(h.gl);
    this.panel = document.createElement('div');
    this.panel.style.cssText = 'position:fixed;left:12px;top:12px;z-index:50;max-width:min(920px,calc(100vw - 24px));max-height:calc(100vh - 24px);overflow:auto;'
      + 'background:rgba(20,18,14,0.88);color:#f1e8d6;font:12px/1.45 ui-monospace,Menlo,Consolas,monospace;padding:10px 12px;border-radius:8px;border:1px solid rgba(232,176,74,0.5)';
    document.body.appendChild(this.panel);
    h.hideWelcome();
    h.holdScale(true);
    (window as unknown as { __bench: Bench }).__bench = this;
    this.next();
  }

  /** Controls for this physics step (called by main.ts before the step). */
  beforeStep() {
    const s = this.cur;
    if (!s) return;
    const t0 = this.measuring ? performance.now() : 0;
    this.h.setInput(s.input(this.t, this.h));
    s.step?.(this.t, this.h);
    if (this.measuring) this.scriptMs += performance.now() - t0;
  }

  /** After the step: its section times, and the clock. */
  afterStep() {
    if (!this.cur) return;
    if (this.measuring) stepLaps.take(this.stepRec);
    this.t += 1 / 60;
    this.steps++;
    this.frameSteps++;
  }

  /** At the end of each frame (after drawing): the frame's times, and on to the next phase. */
  afterFrame(rawDtMs: number) {
    this.gpu.poll();
    const s = this.cur;
    if (!s) return;
    if (this.measuring) {
      frameLaps.take(this.frameRec);
      this.scriptRec.push(this.scriptMs);
      this.frameMs.push(rawDtMs);
      this.stepsInFrame.push(this.frameSteps);
      this.grainN.push(this.h.grains.count);
      let n = 0; this.h.world.forEachActiveRigidBody(() => { n++; }); this.awake.push(n);
      const st = this.h.grains.threadStats; if (st && this.h.grains.count) this.soil.push({ total: st.total, solve: st.solve, wait: st.wait, m: st.m, split: st.split ?? 0, gather: st.gather ?? 0, tiles: st.tilesLoaded ?? 0, miss: st.groundMisses ?? 0 });
      if (this.h.water.threadMs !== undefined) this.waterMs.push(this.h.water.threadMs);
    }
    this.frameSteps = 0;
    this.scriptMs = 0;
    if (!this.measuring && this.t >= s.warm) this.startMeasuring();
    else if (this.measuring && this.t >= s.warm + s.measure) { this.finish(s); this.next(); }
    else if (this.steps % 30 === 0) this.progress();
  }

  private startMeasuring() {
    this.measuring = true;
    // On from the next step and the next frame: both start their clocks at their beginning.
    stepLaps.arm(); frameLaps.arm();
    this.wall0 = performance.now();
    this.stepRec = STEP_SECTIONS.map(() => []);
    this.frameRec = FRAME_SECTIONS.map(() => []);
    this.frameMs = []; this.scriptRec = []; this.stepsInFrame = []; this.grainN = []; this.awake = []; this.soil = []; this.waterMs = [];
    this.gpu.done.length = 0;
    this.steps = 0;
  }

  private finish(s: Scenario) {
    this.measuring = false;
    stepLaps.on = frameLaps.on = false;
    const wall = (performance.now() - this.wall0) / 1000;
    const sim = this.steps / 60;
    const ft = this.frameMs.filter((v) => v > 0);
    const sorted = Float64Array.from(ft).sort();
    const worst = sorted.slice(Math.floor(sorted.length * 0.99));
    const worstAvg = worst.length ? worst.reduce((a, b) => a + b, 0) / worst.length : NaN;
    const stepMs: Record<string, Stat> = {};
    STEP_SECTIONS.forEach((k, i) => { stepMs[k] = stat(this.stepRec[i]); });
    const totals = this.stepRec[0].map((_, j) => this.stepRec.reduce((a, r) => a + r[j], 0));
    stepMs.total = stat(totals);
    const frameCpuMs: Record<string, number> = {};
    FRAME_SECTIONS.forEach((k, i) => { frameCpuMs[k] = r2(stat(this.frameRec[i]).avg); });
    frameCpuMs.sim = r2(frameCpuMs.sim - stat(this.scriptRec).avg);
    const cpuPerFrame = FRAME_SECTIONS.reduce((a, k) => a + frameCpuMs[k], 0);
    const avgFrame = ft.reduce((a, b) => a + b, 0) / Math.max(1, ft.length);
    const avg = (a: number[]) => a.length ? a.reduce((x, y) => x + y, 0) / a.length : 0;
    this.results.push({
      name: s.name, what: s.what,
      simSeconds: r1(sim), wallSeconds: r1(wall), simSpeed: r2(sim / wall),
      frames: ft.length, fpsAvg: r1(1000 / avgFrame), fps1Low: r1(1000 / worstAvg), frameMs: round(stat(ft)),
      frameCpuMs, mainBusy: r2(cpuPerFrame / avgFrame),
      stepsPerFrame: r2(avg(this.stepsInFrame)),
      stepMs: Object.fromEntries(Object.entries(stepMs).map(([k, v]) => [k, round(v)])),
      gpuMs: this.gpu.available && this.gpu.done.length ? round(stat(this.gpu.done)) : null,
      grains: { avg: Math.round(avg(this.grainN)), max: Math.max(0, ...this.grainN), backend: this.h.grains.backend, threads: this.h.grains.threadsUsed, core: this.h.grains.core },
      soilThread0Ms: this.soil.length ? {
        total: r2(avg(this.soil.map((x) => x.total))), solve: r2(avg(this.soil.map((x) => x.solve))), wait: r2(avg(this.soil.map((x) => x.wait))),
        // Solving time per 1000 of the thread's own grains: compares kernels whatever the grain count.
        solvePer1k: r2(avg(this.soil.filter((x) => x.m > 0).map((x) => (x.solve / x.m) * 1000))),
        // Thread 0's own work as coordinator: edits, cutting slabs, ghosts, packing (stage 4.2 moves it to Rust).
        split: r2(avg(this.soil.map((x) => x.split))), gather: r2(avg(this.soil.map((x) => x.gather))),
        // Ground window (stage 4.1): tiles thread 0 held (most), and ground reads outside them (all threads, should be 0).
        tilesMax: Math.max(0, ...this.soil.map((x) => x.tiles)), groundMisses: Math.max(0, ...this.soil.map((x) => x.miss)),
      } : null,
      coreCheck: this.h.grains.coreCheck,
      waterThreadMs: this.waterMs.length ? r2(avg(this.waterMs)) : null,
      awakeBodies: Math.round(avg(this.awake)),
    });
  }

  private next() {
    this.h.setFocus(null);
    const s = this.queue.shift() ?? null;
    this.cur = s;
    this.t = 0; this.steps = 0; this.measuring = false;
    if (!s) { this.h.setInput(null); this.h.holdScale(false); void this.report(); return; }
    s.setup(this.h);
    this.progress();
  }

  private progress() {
    const s = this.cur;
    if (!s) return;
    const i = this.results.length + 1, n = this.results.length + this.queue.length + 1;
    const left = Math.max(0, s.warm + s.measure - this.t);
    this.panel.innerHTML = `<b style="color:#e8b04a">BENCHMARK ${i}/${n}: ${s.name}</b> · ${this.measuring ? 'measuring' : 'settling'} · ${Math.ceil(left)} s of simulation left<br>${s.what}<br><span style="opacity:.7">Leave the window in front and don't touch the controls.</span>`;
  }

  /** Memory: the page's JS heap (Chrome), and everything incl. workers where the page is isolated. */
  private async memory() {
    const m: Record<string, number | string> = {};
    const pm = (performance as unknown as { memory?: { usedJSHeapSize: number; totalJSHeapSize: number } }).memory;
    if (pm) { m.mainHeapUsedMB = r1(pm.usedJSHeapSize / 1048576); m.mainHeapTotalMB = r1(pm.totalJSHeapSize / 1048576); }
    const mu = (performance as unknown as { measureUserAgentSpecificMemory?: () => Promise<{ bytes: number; breakdown: { bytes: number; types: string[]; attribution: { scope?: string }[] }[] }> }).measureUserAgentSpecificMemory;
    if (mu && (self as unknown as { crossOriginIsolated?: boolean }).crossOriginIsolated) {
      try {
        const r = await mu.call(performance);
        m.allMB = r1(r.bytes / 1048576);
        let workers = 0; for (const b of r.breakdown) if (b.attribution.some((a) => a.scope === 'DedicatedWorkerGlobalScope')) workers += b.bytes;
        m.workersMB = r1(workers / 1048576);
      } catch (e) { m.allMB = `unavailable (${(e as Error).message})`; }
    } else m.allMB = 'unavailable (page not cross-origin isolated)';
    return m;
  }

  private async report() {
    this.done = true;
    const env: Record<string, string | number | boolean> = { ...this.h.info(), gpuTimer: this.gpu.available, mode: this.simOnly ? 'simulation only: frame rates and render times are not meaningful' : 'real time' };
    const mem = await this.memory();
    const json = { version: 1, date: new Date().toISOString(), env, memory: mem, results: this.results };
    (window as unknown as { __benchReport: unknown }).__benchReport = json;
    const rows = this.results.map((r) => `<tr><td>${r.name}</td><td>${r.fpsAvg}</td><td>${r.fps1Low}</td><td>${r.simSpeed}</td><td>${r.stepMs.total.avg}</td><td>${r.stepMs.rapier.avg}</td><td>${r.stepMs.grains.avg}</td><td>${r.stepMs.machines.avg}</td><td>${r.frameCpuMs.render}</td><td>${r.gpuMs ? r.gpuMs.avg : '–'}</td><td>${r.grains.avg}/${r.grains.max}</td><td>${r.soilThread0Ms ? r.soilThread0Ms.solvePer1k : '–'}</td><td>${Math.round(r.mainBusy * 100)}%</td></tr>`).join('');
    const chk = this.results.map((r) => r.coreCheck).filter((c) => c) as { passes: number; diffs: number; first: string }[];
    const checkLine = chk.length ? `<br>Kernel check: ${chk[chk.length - 1].passes} passes compared, ${chk[chk.length - 1].diffs} differed${chk[chk.length - 1].first ? ` (first: ${chk[chk.length - 1].first.replace(/</g, '&lt;')})` : ''}` : '';
    const text = JSON.stringify(json);
    this.panel.innerHTML = `<b style="color:#e8b04a">BENCHMARK DONE</b> · ${env.gpu ?? ''} · ${env.cores} threads · soil kernel ${env.grainCore}${checkLine}<br>
      <table style="border-collapse:collapse;margin:6px 0" cellpadding="3"><tr style="color:#e8b04a;text-align:left"><th>scenario</th><th>FPS</th><th>1% low</th><th>sim speed</th><th>step ms</th><th>rapier</th><th>grains</th><th>machines</th><th>render ms</th><th>GPU ms</th><th>grains avg/max</th><th>soil ms /1k grains</th><th>main busy</th></tr>${rows}</table>
      Memory: ${Object.entries(mem).map(([k, v]) => `${k} ${v}`).join(' · ')}<br>
      <button id="bench-copy" style="margin:8px 8px 4px 0;padding:6px 12px;background:#e8b04a;color:#1d1a14;border:0;border-radius:6px;font:inherit;cursor:pointer">COPY REPORT</button>
      <button id="bench-save" style="padding:6px 12px;background:none;color:#f1e8d6;border:1px solid #e8b04a;border-radius:6px;font:inherit;cursor:pointer">SAVE AS FILE</button>
      <span id="bench-msg"></span>
      <textarea readonly style="display:block;width:100%;height:90px;margin-top:6px;background:#0d0c0a;color:#cfc6b4;border:1px solid #444;font:11px ui-monospace,monospace">${text.replace(/</g, '&lt;')}</textarea>`;
    const msg = this.panel.querySelector('#bench-msg') as HTMLElement;
    this.panel.querySelector('#bench-copy')?.addEventListener('click', async () => {
      try { await navigator.clipboard.writeText(text); msg.textContent = ' copied'; } catch { (this.panel.querySelector('textarea') as HTMLTextAreaElement).select(); msg.textContent = ' select the text below and copy it (Ctrl+C)'; }
    });
    this.panel.querySelector('#bench-save')?.addEventListener('click', () => {
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([JSON.stringify(json, null, 1)], { type: 'application/json' }));
      a.download = `dirt-sandbox-bench-${Date.now()}.json`;
      a.click();
    });
  }
}

function round(s: Stat): Stat { return { avg: r2(s.avg), p50: r2(s.p50), p95: r2(s.p95), p99: r2(s.p99), max: r2(s.max) }; }

/** The scenarios asked for in the address (?bench=...), or null. */
export function benchRequested(): string[] | null {
  const v = new URLSearchParams(location.search).get('bench');
  return v ? v.split(',').map((s) => s.trim()).filter(Boolean) : null;
}
