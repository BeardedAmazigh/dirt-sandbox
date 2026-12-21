// The tyre and track prints (src/traces.ts) in the machine references: the shared `traces` attached to the
// reference's terrain, advanced one physics step at a time, and its strips written as counts and hashes.
// native/tests/traces_check.hpp reads them.
//
// Written per kind (tyre, then track): count, next, check, hashes (f32) of the positions, texture coordinates,
// birth times, the ground each segment was laid on, and where.
import { traces } from '../../../src/traces';
import type { Terrain } from '../../../src/terrain';
import { hashF32 } from './sync_grains';

export function startTraces(T: Terrain) { traces.clear(); traces.attach(T); }

export function stepTraces(dt: number) { traces.update(dt); }

type Strip = { pos: Float32Array; uv: Float32Array; born: Float32Array; ground: Float32Array; where: Float32Array; next: number; count: number; check: number };

export function putTraces(put: (...v: number[]) => void) {
  const strips = (traces as unknown as { strips: Record<string, Strip> }).strips;
  for (const kind of ['tyre', 'track']) {
    const s = strips[kind];
    put(s.count, s.next, s.check, hashF32(s.pos, s.pos.length), hashF32(s.uv, s.uv.length), hashF32(s.born, s.born.length),
        hashF32(s.ground, s.ground.length), hashF32(s.where, s.where.length));
  }
}

/** The tread textures' texels (treadTextures), per kind: hashes of the colour and normal maps' bytes. */
export function putTreads(put: (...v: number[]) => void) {
  const strips = (traces as unknown as { strips: Record<string, { mesh: { material: { map: { image: { data: Uint8Array } }; normalMap: { image: { data: Uint8Array } } } } }> }).strips;
  for (const kind of ['tyre', 'track']) {
    const m = strips[kind].mesh.material;
    put(hashF32(m.map.image.data, m.map.image.data.length), hashF32(m.normalMap.image.data, m.normalMap.image.data.length));
  }
}
