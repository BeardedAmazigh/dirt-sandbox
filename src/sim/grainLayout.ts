/**
 * The grain solver's data layout, shared by every backend (the GPU's compute shaders and the CPU
 * worker threads) and the game side that packs each step. No imports: worker threads load it.
 */

/** Per-bucket and per-bed record in the step data (floats): mk, mkPrev, inv, centre, a, b, c, d. */
export const REC = 68;
/** Edit ops: 12 floats each (type, i, j, 0 | x, y, z, 0 | vx, vy, vz, 0). */
export const OP = 12;
export const OP_ADD = 1, OP_MOVE = 2, OP_SETV = 3;
/** A grain spilling over a lip: its current velocity (in the solver, not a stale copy) is held to
 * at most (vx) across the ground and no upward speed. */
export const OP_SPILL = 4;
/** Most substeps in one step (a step can carry the time of steps the solver was too busy to take). */
export const MAX_SUB = 8;
/** Steps queued on a solver before the game holds back (the next step then carries their time). */
export const MAX_BEHIND = 4;

export interface GpuParams {
  max: number; R: number; cellS: number; gy: number;
  muS: number; muK: number; muG: number; omega: number;
  vMax: number; vFresh: number; dvMax: number; damp: number;
  plate: number; underFloor: number; iters: number;
}

/** Positions (xyz, w: age) and velocities (xyz, w: 0) of the first n grains, as of step seq. */
export interface Snapshot { seq: number; n: number; x: Float32Array; v: Float32Array }

/** One step for a solver: the step data laid out as the offsets say (see GranularSim.gpuStep). */
export interface StepInput {
  n: number; h: number; substeps: number; nB: number; nBed: number; nOps: number;
  data: Float32Array; len: number; bkOff: number; bedOff: number; bedHOff: number; opsOff: number;
}

/** What GranularSim needs of a solver that runs apart from the game (on the GPU or other threads). */
export interface GrainBackend {
  readonly max: number;
  /** Too far behind to take another step. */
  readonly busy: boolean;
  /** It stopped working (device lost, thread died): the game solves the grains itself. */
  readonly lost: boolean;
  readonly lastSeq: number;
  setShapes(data: Float32Array): void;
  /** Returns the step's sequence number, or -1 if it was too busy (nothing was done). */
  step(o: StepInput): number;
  takeSnapshot(): Snapshot | null;
  idle(): Promise<void>;
  destroy(): void;
}
