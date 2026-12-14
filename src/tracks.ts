import type { Terrain } from './terrain';
import { traces } from './traces';
import { travelSteer } from './excavator';

/**
 * Travel controls shared by the crawler machines (the excavator and the dozers): from the travel
 * lever and steering to each track's commanded belt speed.
 */

/** How far a track's commanded speed may run ahead of the belt (m/s): the drive's full force, no more. */
const LEAD = 0.35;

/**
 * Commanded belt speeds [left, right] for the lever and steering. Turning while travelling keeps
 * the difference between the tracks: at top speed the outer track holds top speed and the inner
 * one slows, instead of the turn being cut off. Backing, the machine heads the way it is steered.
 */
export function beltTargets(input: { throttle: number; steer: number }, maxSpeed: number, turnSpeed: number, out: number[]) {
  const diff = travelSteer(input) * turnSpeed;
  const room = Math.max(0, maxSpeed - Math.abs(diff));
  const base = Math.max(-room, Math.min(room, input.throttle * maxSpeed));
  out[0] = base + diff;
  out[1] = base - diff;
  return out;
}

/** How fast the difference between the tracks' speeds follows the steering (m/s²): steering is quick. */
const STEER_ACCEL = 3;

/**
 * Move the tracks' commands towards their targets. Their common speed (the machine's travel)
 * gathers at `accel` and comes back at `decel` (a hydrostatic drive brakes as the lever comes
 * back: a heavy machine stops in its own length, it does not coast); the difference between them
 * (the steering) follows at STEER_ACCEL, so the machine turns as soon as it is steered, even
 * while it is still gathering speed. A command never runs more than LEAD ahead of a belt held back
 * (a full-power climb, a stall against a heap): wound up, it would carry the machine on for seconds
 * after the lever is released.
 */
export function rampBelts(target: number[], cmd: number[], belt: number[], accel: number, decel: number, dt: number) {
  for (let s = 0; s < 2; s++) cmd[s] = Math.max(belt[s] - LEAD, Math.min(belt[s] + LEAD, cmd[s]));
  const step = (v: number, to: number, up: number, down: number) => {
    const slowing = Math.abs(to) < Math.abs(v) || to * v < 0;
    const r = (slowing ? down : up) * dt;
    return v + Math.max(-r, Math.min(r, to - v));
  };
  const mean = step((cmd[0] + cmd[1]) / 2, (target[0] + target[1]) / 2, accel, decel);
  const diff = step((cmd[0] - cmd[1]) / 2, (target[0] - target[1]) / 2, STEER_ACCEL, STEER_ACCEL);
  cmd[0] = mean + diff; cmd[1] = mean - diff;
  // Moving off in a turn: the inner track waits (it does not run backwards, a pivot, until the
  // travel has caught up with the steering); a pivot's tracks are commanded opposite anyway.
  for (let s = 0; s < 2; s++) if (target[s] * cmd[s] < 0 && target[s] * target[1 - s] >= 0) cmd[s] = 0;
}

/** Grousers ploughing the soil when a shoe slides on it: a share of its load, along and across. */
const PLOUGH_ALONG = 0.3, PLOUGH_ACROSS = 0.45;
/** Sliding speed (m/s) at which the ploughing is fully built up. */
const PLOUGH_V = 0.12;

/**
 * The resistance of the grousers (the bars across each shoe, pressed into the ground by the
 * machine's weight) ploughing through the soil when a shoe slides over it, on top of the soil's
 * shear. It grows quickly with the sliding speed to a share of the shoe's load, along the track
 * (a braked machine on a descent, a spinning track) and across it (a machine crossing a slope, a
 * pivot turn's track ends). It is what makes a crawler feel planted: it does not glide downhill on
 * stopped tracks, or slew sideways across a slope. [along, across] forces on the shoe from the
 * belt's slip along it and the shoe's sideways slip.
 */
export function plough(normal: number, slipAlong: number, slipAcross: number, out: number[]) {
  out[0] = PLOUGH_ALONG * normal * Math.tanh(slipAlong / PLOUGH_V);
  out[1] = PLOUGH_ACROSS * normal * Math.tanh(slipAcross / PLOUGH_V);
  return out;
}

/** Ground pressure (Pa) under a shoe that presses meadow soil down its full RUT_DEPTH. */
const RUT_PRESSURE = 90000;
/** Deepest a pass presses native soil (m), and how fast it gives under a loaded shoe (m/s). */
const RUT_DEPTH = 0.07, RUT_RATE = 0.12;

/**
 * A loaded shoe on native soil presses a rut: the deeper the heavier the shoe bears (by its
 * ground pressure), up to RUT_DEPTH, and only as deep as the heaviest pass so far. The soil it
 * squeezes out rises into low, firm berms either side of the track. So a crawler leaves two shallow
 * channels with raised edges where it drives, deeper where it turned on the spot or carried a
 * load, that water runs down and other machines feel.
 */
export function rutGround(T: Terrain, p: { x: number; z: number }, fwd: { x: number; z: number },
                          shoeW: number, segLen: number, normal: number, dt: number, maxDepth = RUT_DEPTH) {
  const pressure = normal / (shoeW * segLen);
  const depth = maxDepth * Math.min(1, pressure / RUT_PRESSURE);
  if (depth < 0.01) return;
  const fl = Math.hypot(fwd.x, fwd.z);
  if (fl < 1e-3) return;
  const fx = fwd.x / fl, fz = fwd.z / fl;
  T.press(p.x, p.z, fx, fz, shoeW / 2, segLen / 2, depth, RUT_RATE * dt);
}

/** Deepest a tyre presses native soil (m): a tyre's patch is short, so it ruts less than a track. */
const TYRE_RUT = 0.045;

/**
 * A rolling tyre's mark on the ground: its tread printed along the path it takes, and on native
 * soil a shallow rut as deep as its load presses (none on bare rock). `key` names the tyre.
 */
export function tyreGround(T: Terrain, key: string, p: { x: number; z: number }, fwd: { x: number; z: number },
                           width: number, radius: number, normal: number, dt: number) {
  const ix = Math.round(T.toGrid(p.x)), iz = Math.round(T.toGrid(p.z));
  if (!T.inBounds(p.x, p.z, 1)) return;
  const i = T.index(ix, iz), loose = T.loose[i] ?? 0, soil = T.soil[i] ?? 0;
  if (loose + soil < 0.03) return;
  traces.touch(key, 'tyre', p.x, p.z, width);
  if (loose <= 0.06) rutGround(T, p, fwd, width, radius * 0.5, normal, dt, TYRE_RUT);
}

/** A crawler track's print: `key` names the track, (x, z) the middle of its bearing length. */
export function trackPrint(T: Terrain, key: string, x: number, z: number, shoeW: number) {
  if (!T.inBounds(x, z, 1)) return;
  const i = T.index(Math.round(T.toGrid(x)), Math.round(T.toGrid(z)));
  if ((T.loose[i] ?? 0) + (T.soil[i] ?? 0) < 0.03) return;
  traces.touch(key, 'track', x, z, shoeW);
}
