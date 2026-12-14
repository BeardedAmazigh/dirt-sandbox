import type RAPIER from '@dimforge/rapier3d-compat';

/**
 * Loads machines put on loose props through their wheel and track rays (which push the machine,
 * but not what it stands on). Each physics step the props' owners take them: a log under a dozer
 * feels its weight, is pressed into the ground by it, and can snap.
 */
export interface PropLoad { fx: number; fy: number; fz: number; px: number; py: number; pz: number; n: number }

const loads = new Map<number, PropLoad>();

/** A machine bears on collider c with force f (N, as applied to the machine) at point p. */
export function pressProp(c: RAPIER.Collider | null | undefined, f: { x: number; y: number; z: number }, p: { x: number; y: number; z: number }) {
  if (!c) return;
  const b = c.parent();
  if (!b || !b.isDynamic()) return;
  let l = loads.get(c.handle);
  if (!l) { l = { fx: 0, fy: 0, fz: 0, px: 0, py: 0, pz: 0, n: 0 }; loads.set(c.handle, l); }
  l.fx += f.x; l.fy += f.y; l.fz += f.z;
  l.px += p.x; l.py += p.y; l.pz += p.z; l.n++;
}

/** This step's loads by collider handle, cleared for the next. */
export function takePropLoads() {
  const out = new Map(loads);
  loads.clear();
  return out;
}
