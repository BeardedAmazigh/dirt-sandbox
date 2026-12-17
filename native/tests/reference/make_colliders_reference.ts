// Reference data for the native terrain collider (sim::TerrainColliders): the browser's own Terrain
// (src/terrain.ts) on the real map, with its 1,024 Rapier heightfield tiles, bodies dropped on it,
// then dug and dumped under while it settles, every step running `terrain.update(1/60)` (the collider
// half rebuilds edited tiles at most every 0.1 s) and `world.step()`. Writes data/colliders_ref.f64;
// native/tests/colliders_tests.cpp replays it.
//
// Layout: f64 values. magic 'COL1'; nb, then per body: shape (0 ball, 1 box), position 3, rotation 4,
// linvel 3, half 3, density, friction, restitution (all f32-exact), collision groups (packed); 3 cluster centres (x, z); bodies
// and colliders in the world after the constructor; then rays A (nr, per ray 6 inputs, toi, tile);
// poses (np records of nb x 7); rays B; bodies and colliders at the end.
import RAPIER from '@dimforge/rapier3d-compat';
import { writeFileSync } from 'node:fs';
import { Terrain } from '../../../src/terrain';
import { riverAt } from '../../../src/mapgen';
import { GROUPS } from '../../../src/groups';

await RAPIER.init();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
world.timestep = 1 / 60;
const t0 = Date.now();
const t = new Terrain(world);
console.log(`terrain built in ${((Date.now() - t0) / 1000).toFixed(1)} s`);

const out: number[] = [];
const put = (...a: number[]) => { for (const x of a) out.push(x); };
const f32 = Math.fround;
let seed = 4242;
const rnd = () => ((seed = (seed * 1103515245 + 12345) >>> 0) / 4294967296);
put(0x314c4f43);

// Clusters: the meadow on the corner of four tiles (x = z = 0 is a tile edge both ways), the quarry
// face, and a river bank (where the bank is 3 m out from the water's edge at x = 40).
let bz = 60;
while (Math.abs(riverAt(40, bz).sd) > riverAt(40, bz).halfW + 3) bz += 0.25;
const clusters: [number, number][] = [[0.1, -0.2], [-10, -33.5], [40, bz]];

const bodies: RAPIER.RigidBody[] = [];
const NB = 26;  // the last two carry the game's groups: a machine hull (meets the ground), a tyre (does not)
put(NB);
for (let i = 0; i < NB; i++) {
  const [cx, cz] = clusters[i % 3];
  const box = (i >> 1) % 2, half = box ? [0.3, 0.2, 0.25] : [0.22, 0, 0];
  const x = f32(cx + ((i % 4) - 1.5) * 0.7 + rnd() * 0.1), z = f32(cz + (((i / 4) | 0) % 2 - 0.5) * 0.7 + rnd() * 0.1);
  const y = f32(t.heightAt(x, z) + 1.2 + Math.floor(i / 8) * 0.7);
  let q = [rnd() - 0.5, rnd() - 0.5, rnd() - 0.5, 1];
  const l = Math.hypot(...q); q = q.map((v) => f32(v / l));
  const vel = [f32(rnd() - 0.5), 0, f32(rnd() - 0.5)];
  const density = f32(1 + i * 0.1), friction = f32(0.6), restitution = f32(0.1);
  const b = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(x, y, z)
    .setRotation({ x: q[0], y: q[1], z: q[2], w: q[3] }).setLinvel(vel[0], vel[1], vel[2]));
  const groups = i === 24 ? GROUPS.vehicle : i === 25 ? GROUPS.tyre : 0xffffffff;
  const cd = (box ? RAPIER.ColliderDesc.cuboid(half[0], half[1], half[2]) : RAPIER.ColliderDesc.ball(half[0]))
    .setDensity(density).setFriction(friction).setRestitution(restitution).setCollisionGroups(groups);
  world.createCollider(cd, b);
  bodies.push(b);
  put(box, x, y, z, ...q, ...vel, ...half.map(f32), density, friction, restitution, groups);
}
for (const [x, z] of clusters) put(x, z);
put(world.bodies.len() - NB, world.colliders.len() - NB);

// Collider handle -> tile index.
const tiles = (t as unknown as { tiles: (RAPIER.Collider | null)[] }).tiles;
const tileOf = (c: RAPIER.Collider) => tiles.findIndex((k) => k !== null && k.handle === c.handle);
const rays = () => {
  const n = 300;
  put(n);
  for (let k = 0; k < n; k++) {
    let o: number[], d: number[];
    if (k < 200) { o = [(rnd() - 0.5) * 500, 200, (rnd() - 0.5) * 500]; d = [0, -1, 0]; }
    else if (k < 250) { o = [-256 + 16 * Math.floor(rnd() * 33), 200, -256 + 16 * Math.floor(rnd() * 33)]; d = [0, -1, 0]; }
    else if (k < 280) { const [cx, cz] = clusters[k % 3]; o = [cx + (rnd() - 0.5) * 3, 30, cz + (rnd() - 0.5) * 3]; d = [0, -1, 0]; }
    else { o = [(rnd() - 0.5) * 400, 120, (rnd() - 0.5) * 400]; const sx = rnd() - 0.5, sz = rnd() - 0.5, l = Math.hypot(sx, 1, sz); d = [sx / l, -1 / l, sz / l]; }
    o = o.map(f32); d = d.map(f32);
    const hit = world.castRay(new RAPIER.Ray({ x: o[0], y: o[1], z: o[2] }, { x: d[0], y: d[1], z: d[2] }), 500, true);
    const toi = hit ? (hit as unknown as { timeOfImpact: number }).timeOfImpact : -1;
    put(...o, ...d, toi, hit ? tileOf(hit.collider) : -1);
  }
};
const poses = () => { for (const b of bodies) { const p = b.translation(), r = b.rotation(); put(p.x, p.y, p.z, r.x, r.y, r.z, r.w); } };

const DT = 1 / 60;
// Phase A: the bodies settle on the untouched map.
for (let s = 1; s <= 90; s++) { t.update(DT); world.step(); if (s === 1) rays(); if (s % 15 === 0) poses(); }
// Edits: a pit dug under the meadow cluster, spoil dumped onto the river-bank cluster.
const [mx, mz] = clusters[0], [rx, rz] = clusters[2];
for (let s = 0; s < 10; s++) {
  const x = mx - 1.5 + s * 0.3, z = mz;
  t.cut(x, z, 1, 0, 0.6, 0.4, t.heightAt(x, z) - 0.5, 0.25);
  t.relax(4);
}
for (let s = 0; s < 6; s++) t.depositAt(rx + (s % 3 - 1) * 0.6, rz + 0.8, 0.5);
// Phase B: the ground settles every step while the bodies react to it.
for (let s = 1; s <= 150; s++) { t.relax(4); t.update(DT); world.step(); if (s % 15 === 0) poses(); }
rays();
put(world.bodies.len(), world.colliders.len());

const dir = process.argv[2] ?? '.';
const b = Buffer.alloc(out.length * 8);
out.forEach((v, k) => b.writeDoubleLE(v, k * 8));
writeFileSync(`${dir}/colliders_ref.f64`, b);
console.log(`colliders_ref.f64: ${out.length} values, river bank at z = ${bz}`);
