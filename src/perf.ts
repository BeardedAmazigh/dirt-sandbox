/**
 * Timing for the benchmark (see bench.ts): where each physics step and each frame spends the main
 * thread's time, and the GPU's time per frame where the browser offers a timer query.
 *
 * Off (the default) every call returns at once: one boolean test, no clock read.
 *
 * Browsers that are not cross-origin isolated coarsen performance.now() (to ~0.1 ms in Chrome,
 * 1 ms in some others), so a single short section reads as 0 or one tick: only averages over
 * many steps mean anything, and the report gives averages.
 */

/** Sections of one physics step, in the order main.ts runs them. */
export const STEP_SECTIONS = ['input', 'machines', 'grains', 'rapier', 'objects', 'relax', 'sleeper'] as const;
/** Sections of one frame: the physics steps it ran, updating the scene for drawing, drawing (CPU side). */
export const FRAME_SECTIONS = ['sim', 'scene', 'render'] as const;

class Laps {
  on = false;
  /** NaN until start(): a lap with no start is not counted. */
  private t = NaN;
  /** This step's or frame's time per section (ms). */
  readonly acc: Float64Array;
  constructor(n: number) { this.acc = new Float64Array(n); }
  start() { if (this.on) { this.t = performance.now(); } }
  /** Turns timing on from the next start(), with nothing carried over. */
  arm() { this.on = true; this.t = NaN; this.acc.fill(0); }
  lap(i: number) {
    if (!this.on) return;
    const n = performance.now();
    if (this.t === this.t) this.acc[i] += n - this.t;
    this.t = n;
  }
  /** Hands this step's or frame's times to `into`, and clears them. */
  take(into: number[][]) {
    for (let i = 0; i < this.acc.length; i++) { into[i].push(this.acc[i]); this.acc[i] = 0; }
  }
}

export const stepLaps = new Laps(STEP_SECTIONS.length);
export const frameLaps = new Laps(FRAME_SECTIONS.length);

/**
 * GPU time of the frame's drawing, from EXT_disjoint_timer_query_webgl2: one query per frame,
 * read back a few frames later (never waited for). Null where the extension is missing (many
 * browsers hide it, or round its results).
 */
export class GpuTimer {
  private ext: { TIME_ELAPSED_EXT: number; GPU_DISJOINT_EXT: number } | null;
  private pending: WebGLQuery[] = [];
  private active: WebGLQuery | null = null;
  /** Finished frames' GPU times (ms), taken by the benchmark. */
  readonly done: number[] = [];
  constructor(private gl: WebGL2RenderingContext) {
    this.ext = gl.getExtension('EXT_disjoint_timer_query_webgl2');
  }
  get available() { return !!this.ext; }
  begin() {
    if (!this.ext || this.active || this.pending.length > 4) return;
    const q = this.gl.createQuery();
    if (!q) return;
    this.gl.beginQuery(this.ext.TIME_ELAPSED_EXT, q);
    this.active = q;
  }
  end() {
    if (!this.ext || !this.active) return;
    this.gl.endQuery(this.ext.TIME_ELAPSED_EXT);
    this.pending.push(this.active);
    this.active = null;
  }
  /** Collects the queries whose results have come back. */
  poll() {
    if (!this.ext) return;
    const gl = this.gl;
    const disjoint = gl.getParameter(this.ext.GPU_DISJOINT_EXT);
    while (this.pending.length) {
      const q = this.pending[0];
      if (!gl.getQueryParameter(q, gl.QUERY_RESULT_AVAILABLE)) break;
      const ns = gl.getQueryParameter(q, gl.QUERY_RESULT) as number;
      if (!disjoint) this.done.push(ns / 1e6);
      gl.deleteQuery(q);
      this.pending.shift();
    }
  }
}
