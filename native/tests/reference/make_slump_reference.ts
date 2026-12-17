// Records what the browser game's ground slumping computes (src/terrain.ts, Terrain.relax: the real
// method, called on a Terrain whose ground is set up here), for the native build's reference port to
// match bit for bit. Run: native/tests/reference/make.sh
//
// The scenes use only + - * / and sqrt (exactly rounded in JavaScript and C++ alike), so the native
// test builds the same starting ground. Each scene: a fresh 2049 x 2049 ground (soil 10 m on rock at
// -10 m, so the surface is at 0), an edit, then `steps` physics steps of relax(4) as src/main.ts runs it.
/* global process */
import { writeFileSync } from 'node:fs';
import { Terrain, N } from '../../../src/terrain';

const V = N + 1, RB = 32, RBS = N / RB, CH = 64, CHUNKS = N / CH, TILES = N / 64;
const out: number[] = [];
const put = (...a: number[]) => { for (const x of a) out.push(Math.fround(x)); };

/** A Terrain with only what relax() touches, flat soil, nothing dirty. */
function ground(): any {
  const t: any = Object.create(Terrain.prototype);
  t.rock = new Float32Array(V * V).fill(-10);
  t.bed = new Float32Array(V * V).fill(-10);
  t.soil = new Float32Array(V * V).fill(10);
  t.loose = new Float32Array(V * V);
  t.disturbed = new Uint8Array(V * V);
  t.fresh = new Float32Array(V * V);
  t.relaxRect = new Int32Array(RBS * RBS * 4).fill(-1);
  t.relaxList = [];
  t.relaxScan = new Int32Array(RBS * RBS * 4).fill(-1);
  t.scanList = [];
  t.blockVer = new Uint32Array(RBS * RBS);
  t.editRect = new Int32Array(CHUNKS * CHUNKS * 4).fill(-1);
  t.edited = [];
  t.tileDirty = new Uint8Array(TILES * TILES);
  t.sx0 = V; t.sz0 = V; t.sx1 = -1; t.sz1 = -1;
  t.gx0 = V; t.gz0 = V; t.gx1 = -1; t.gz1 = -1;
  t.meshDirty = false; t.colliderDirty = false;
  t.submerged = null;
  return t;
}

interface Scene {
  name: string; cx: number; cz: number; steps: number;
  /** Sets the ground at (ix, iz); returns true when it changed (the vertex is then marked dirty). */
  edit: (t: any, ix: number, iz: number, i: number) => boolean;
  submerged?: (ix: number, iz: number) => boolean;
}
const R = 48; // region recorded: (2R+1)^2 vertices round the centre
const SNAP = [1, 10, 60, 300];

const scenes: Scene[] = [
  { // A column of dumped loose soil, 4 m high and 1 m in radius, on flat ground.
    name: 'dump', cx: 1007, cz: 1013, steps: 300,
    edit: (t, ix, iz, i) => {
      const dx = (ix - 1007) * 0.25, dz = (iz - 1013) * 0.25;
      if (Math.sqrt(dx * dx + dz * dz) > 1) return false;
      t.loose[i] = 4; return true;
    } },
  { // A pit 3 m deep and 4 m square dug into compact soil: vertical walls that collapse.
    name: 'pit', cx: 640, cz: 1400, steps: 300,
    edit: (t, ix, iz, i) => {
      if (Math.abs(ix - 640) > 8 || Math.abs(iz - 1400) > 8) return false;
      t.soil[i] -= 3; return true;
    } },
  { // The same column on ground sloping 1 in 5 (about 11 degrees) down towards -x.
    name: 'slope', cx: 1500, cz: 500, steps: 300,
    edit: (t, ix, iz, i) => {
      const dx = (ix - 1500) * 0.25, dz = (iz - 500) * 0.25;
      // Up 1 in 5 for 8 m either side of the centre, then back down to the flat at 16 m (the edited
      // square's edge), so no cliff is left anywhere.
      const ax = Math.abs(dx), f = ax <= 8 ? dx : (dx < 0 ? -1 : 1) * (16 - ax);
      t.soil[i] = 10 + 0.2 * f;
      if (Math.sqrt(dx * dx + dz * dz) <= 1) t.loose[i] = 4;
      return true;
    } },
  { // The column half under water (x below the centre): the wet side slumps as mud, much flatter.
    name: 'mud', cx: 300, cz: 300, steps: 300,
    edit: (t, ix, iz, i) => {
      const dx = (ix - 300) * 0.25, dz = (iz - 300) * 0.25;
      if (Math.sqrt(dx * dx + dz * dz) > 1) return false;
      t.loose[i] = 4; return true;
    },
    submerged: (ix) => ix < 300 },
  { // A ridge of loose soil 2 m high, 1 m wide and 12 m long, along the diagonal.
    name: 'ridge', cx: 1800, cz: 1800, steps: 300,
    edit: (t, ix, iz, i) => {
      const u = ((ix - 1800) + (iz - 1800)) * 0.25 / Math.SQRT2, w = ((ix - 1800) - (iz - 1800)) * 0.25 / Math.SQRT2;
      if (Math.abs(u) > 6 || Math.abs(w) > 0.5) return false;
      t.loose[i] = 2; return true;
    } },
];

put(scenes.length, R, SNAP.length, ...SNAP);
for (const s of scenes) {
  const t = ground();
  if (s.submerged) t.submerged = s.submerged;
  // Edit a square round the centre, row-major, marking what changed as the game's edits do.
  const E = 64;
  for (let iz = s.cz - E; iz <= s.cz + E; iz++) for (let ix = s.cx - E; ix <= s.cx + E; ix++) {
    if (s.edit(t, ix, iz, iz * V + ix)) t.markDirty(ix, iz);
  }
  put(s.cx, s.cz, s.steps);
  let total = 0;
  for (let i = 0; i < V * V; i++) total += t.soil[i] + t.loose[i];
  put(total - V * V * 10);
  let snap = 0;
  for (let step = 1; step <= s.steps; step++) {
    t.relax(4);
    if (step === SNAP[snap]) {
      snap++;
      for (let iz = s.cz - R; iz <= s.cz + R; iz++) for (let ix = s.cx - R; ix <= s.cx + R; ix++) {
        const i = iz * V + ix;
        put(t.soil[i], t.loose[i], t.disturbed[i], t.fresh[i]);
      }
      // Everything else must be untouched: sums over the whole map (f64, stored as f32).
      let soil = 0, loose = 0, dist = 0;
      for (let i = 0; i < V * V; i++) { soil += t.soil[i] - 10; loose += t.loose[i]; dist += t.disturbed[i]; }
      put(soil, loose, dist, t.relaxList.length);
    }
  }
  console.log(`${s.name}: done`);
}
writeFileSync(process.argv[2] + '/slump_ref.f32', Buffer.from(new Float32Array(out).buffer));
console.log(`slump_ref.f32: ${out.length} floats`);
