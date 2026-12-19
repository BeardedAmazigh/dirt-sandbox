# Native engine, Phase 4: simulation migration

Phase 4 of the plan in `NATIVE_ENGINE_AUDIT.md` §12: the simulation moves to the native stack, piece by
piece, each piece checked against the browser game, which stays unchanged on `main` as the reference.
Rendering, machines, audio and UI are Phase 6.

Each step has its own branch, made from the one before it:

| Step | Branch | Content |
|---|---|---|
| 4.1 | `native/phase4-mapgen` | Map generation |
| 4.2 | `native/phase4-colliders` | Terrain wired to Rapier: collider tiles from the native terrain, through the FFI |
| 4.3a | `native/phase4-grains` | Soil grains, game side, on `dirt_core`'s CPU solver (coordinator plus slabs on worker threads) |
| 4.3b | `native/phase4-grains-gpu` | Soil grains on the GPU (the HLSL port of the browser's WebGPU solver) |
| 4.4 | `native/phase4-loop` | One simulation loop in the app: fixed steps, terrain edits, slumping, water, grains |

Status levels as in Phase 3: **builds**, **correct** (CI, against the browser), **faster** (only
real-hardware benchmarks can say).

## 4.1 Map generation

`native/src/terrain/mapgen.{hpp,cpp}` is a line-for-line port of `src/mapgen.ts`, `src/noise.ts` and
the map part of the `Terrain` constructor. That covers:

- the landform (meadow, hills, massif, mountain ring, heath dunes, lake basin);
- the river (its centre line, levels that never rise downstream, and channel profile);
- the quarry bench;
- the road (spline, grade, bridge) and its distance grid;
- the yard and farm pads, and the fields;
- soil depth, outcrops and sand;
- the functions scenery uses: `fertile`, `developed`, `oldForestAt`, and `riverPath` for the water mesh.

`mapgen::build_map()` returns the 11 terrain fields, ready for `terrain::TerrainT` (3.3).

### Exactness

The port keeps the browser's arithmetic. It computes in doubles with the same order of operations and
no fused multiply-adds, and rounds to float wherever the browser stores into a `Float32Array`.
JavaScript's `Math.round`, `Math.hypot`, `Math.max` and `Math.min` (signed zeros included) and the
`|0` conversions in `hash2` are reproduced.

Trigonometry needed care:

- V8 (node 22) computes `Math.sin`, `Math.cos` and `Math.atan2` with fdlibm. glibc's `std::sin` and
  `std::cos` differ from it on about 3% of inputs, and MSVC's differ again.
- `native/src/terrain/js_trig.hpp` is therefore a port of fdlibm 5.3 (Sun's permissive licence, notice
  kept). It gives identical bits on Windows and Linux.
- Newer Chrome builds can use a different `sin`/`cos`. A browser on those can then differ from node by
  an ulp in a few vertices. The reference here is node's V8.

### Tests (`tests/mapgen_tests.cpp`, `tests/reference/make_mapgen_reference.ts`)

The generator builds the browser's real map in node and records:

- every field of the whole 2049 × 2049 map, as FNV-1a hashes in 65 bands of 32 rows, plus a sample of
  raw values every 97th vertex to show where any difference lies;
- 181,285 values from the mapgen functions: 6,000 points on the map, 1,500 out to ±900 m for the
  distant scenery, and points around the road; plus the whole road path, the river path and the pad
  heights;
- `sin`, `cos` and `atan2` on 2 million inputs each, aimed at fdlibm's branch edges, hashed bit by bit.

Result (Linux, local): **every band of every field identical**, built on 1 thread and on 4. All
probe values and all trig results match.

The test was checked by breaking the port on purpose:

- caught: a river depth changed by 1e-10 (368 probe values and 8 field bands); fdlibm's cosine
  polynomial branch moved; atan's range split moved;
- not caught, because the change makes no difference: the road rut threshold (ruts only occur where
  pavedK is already 255); the order of a multiplication by 2; fdlibm's `qx` constant and its
  second-pass reduction, which only decide how exactly a value is computed.

### Speed (Linux VM, 4 threads; indicative only)

| | Time |
|---|---|
| browser (node, 1 thread) | 3.5 s for the map |
| native, 1 thread | 1.7 s |
| native, 4 threads | 0.5 s (rows shared out; the result is bit-identical) |

Windows CI (MSVC, run 50031751826): identical results; 2.6 s on 1 thread, 1.1 s on 4.

## 4.2 Terrain colliders

`native/src/sim/terrain_colliders.hpp` (`sim::TerrainColliders`) ports the browser's
`Terrain.rebuildCollider` and the collider half of `Terrain.update`:

- the ground is 32 × 32 Rapier heightfield tiles of 64 cells;
- each tile has its own fixed body. Rapier wakes everything touching a body whose colliders change,
  so one shared body would wake the whole map at every dig;
- friction is 0.9, with the terrain collision group;
- edited tiles are rebuilt at most every 0.1 s, removing the old collider without waking anything, in
  the browser's order.

The heights come from the native terrain (3.3) built from the native map (4.1).

### FFI additions (ABI version 2)

- `dirt_physics_set_heightfield`: gives an existing body a heightfield collider with a translation,
  friction and collision groups, and can replace the body's previous collider. Before this, the FFI
  could only make a new body per heightfield.
- `dirt_physics_remove_collider`, with or without waking.
- `dirt_physics_set_collider_groups`: groups packed as in `src/groups.ts` (memberships << 16 | filter),
  unpacked the way rapier.js does it.

The heights are copied into Rapier, which owns its heightfields. That is 65 × 65 floats (17 KB) per
tile, and only edited tiles are copied. Nothing else crosses the boundary per step.

### Test (`tests/colliders_tests.cpp`, `tests/reference/make_colliders_reference.ts`)

The browser side runs its real `Terrain` and Rapier world on the real map. It drops 26 bodies in three
places: the meadow on the corner of four tiles, the quarry face and a river bank. Two of them carry
the game's collision groups: a machine hull, and a tyre (which in the game feels the ground through
rays). Each step runs `terrain.update(1/60)` and `world.step()`. After 90 steps it digs a pit under one
cluster and dumps spoil on another, then settles the ground every step for 150 more. It casts 300
rays before the edits and 300 after.

The native side does the same with the native map, terrain and colliders, through the FFI.

Result (Linux, local):

- all 1,024 tiles built; 7 rebuilt after the edits;
- 600 rays: all distances and hit tiles identical;
- 16 pose records of 26 bodies: **every value identical to the bit**;
- the hull rests on the ground and the tyre falls through it, as in the game.

Windows CI (MSVC, run 50034869568): the same, all 13 tests pass.

The test was checked by breaking things on purpose. These were caught:

- a rebuild cadence of 0.05 s instead of 0.1 s;
- a friction of 0.8;
- no dump;
- the wrong terrain membership bit.

These made no difference in this scene, and the doc says so rather than claim more:

- waking bodies when the old collider is removed (the new collider's contacts wake them anyway);
- a terrain filter without the terrain bit (terrain never meets terrain).

## 4.3a Soil grains on the CPU

The browser's grains have two halves:

- the game side, `GranularSim` (`src/granular.ts`): spilling, excavating, buckets, the truck bed,
  settling and baking grains back into the ground, and the budget;
- the solver, behind a backend. The default backend runs `dirt_core`'s coordinator and slab solver
  in worker threads, with halos exchanged after every solver iteration.

Native, both halves are now in `dirt_sim`:

- `native/src/sim/granular.{hpp,cpp}` (`sim::GranularSim<Terrain>`) ports `granular.ts` statement by
  statement, on either terrain layout (`Terrain` or `CompactTerrain`, 3.3).
- `native/src/sim/thread_grains.{hpp,cpp}` (`sim::ThreadGrains`) is the backend. It calls
  `dirt_core`'s coordinator and slabs through the FFI and runs the slabs on `core::Jobs`. Halos are
  copied in shared memory, with no message passing.
- `native/src/sim/ground_tiles.hpp` ports `groundTiles.ts`, the slabs' tile window of the ground plus
  its coarse grid.
- `native/src/sim/three_math.hpp` holds the parts of three.js the game side uses (vectors,
  quaternions, matrices), in the browser's order of operations.

Not ported:

- drawing (Phase 6);
- the browser's main-thread fallback solver, which runs only when workers are missing.

The time-based budget (`autoLimit`) is not ported yet. The limit is set by the caller (4.4).

### FFI additions (ABI version 3)

`DIRT_SLAB_COARSE`: a slab's coarse ground grid, mapped like the other slab fields and with a fixed
size (`dirt_slab_resize` refuses it). The tile window and the coarse grid are written into each
slab's own memory, so nothing crosses the boundary twice.

### Exactness

- three.js's `slerp` uses `Math.acos`. `js::acos` is fdlibm's `__ieee754_acos`, as in V8:
  - 0 of 2,000,000 inputs differ from node;
  - glibc's `acos` differs on 173,284.
- `GRAIN_VOL` and `tan(34°)` are written as the browser's bit patterns.
- The solver is `dirt_core`'s own code, so the only question was whether the native driver feeds it
  the same data in the same order. It does.

### Test (`tests/grains_tests.cpp`, `tests/reference/make_grains_reference.ts`)

The browser side runs its real `GranularSim` on the real map and `Terrain`. Its backend is
synchronous: the coordinator plus 4 slabs in one thread, so each result comes back exactly one step
later, as the native backend's do.

The scene runs for 640 steps:

- **Bucket A** digs, curls, swings and dumps into the bed.
- **The blade** (an open bucket):
  - pushes across the ground, then parks and lifts;
  - makes a second pass through the heap's loose soil;
  - measures before it cuts.
- **Bucket B** is prefilled, flipped over fast (slerp's arc-cosine branch) and lowered upside down
  to the ground. Grains poured over it rest beside and under its steel.
- **The truck bed** fills, then tips about its hinge.
- **A heap** of 1,800 grains is dropped, settles and is baked.
- `touches` is probed around bucket A every second step.
- The budget drops to 900 and 1,400 for a while, forcing the oldest grains to bake.
- Last, a table of `Math.acos` on 2,000,000 inputs.

The native side replays the same inputs and checks every step:

- the grain count and the solver input, hashed;
- positions, velocities, rest timers, ages and bucket flags, hashed;
- each bucket's load, drag and rest version;
- the bed's heap and pour;
- the volumes;
- the ground under the scene;
- every clod event and every cut result.

At the end it compares the full arrays.

It runs twice: 4 slabs on 4 threads, then serially. The two runs must be identical.

Result (Linux, local): **0 of 640 steps differ**. At most 1,857 grains and 4 slabs; 0 reads outside
the tile window; serial and threaded runs identical; the `acos` table matches.

Windows CI (MSVC, run 50043495442): the same, 0 steps differ; all 14 tests pass.

The test was checked by breaking the port on purpose. Caught:

- the bed's relax step;
- settle's rest threshold and time step;
- no halo exchange;
- the random generator;
- the mouth test in push-out;
- the pour jitter;
- slerp's branch threshold;
- the carved overlap;
- the heave berm;
- the bake margin;
- prefill spacing;
- into-bed rest;
- the spill slide;
- the mouth edge;
- the pose history length;
- the loose-soil share in a measuring cut;
- two of the `touches` probe points;
- `under_steel` returning false.

These made no difference, and why:

- settle's threshold 0.12 → 0.13: rest time grows in 1/60 s steps, so both thresholds trip on the
  same step.
- The perspective divide in `applyMatrix4`: every matrix here is affine.
- `hypot` → `sqrt` for a grain's speed: it is only compared with 0.25.
- slerp with glibc's `acos`/`sin`: glibc agrees with V8 on this scene's few inputs. The table above
  checks `js::acos` itself.
- `under_steel`'s ground clearance 0.15 → 0.1: no grain rests in that band.
- The tile window's margin 6 → 0.2 cells: nothing in the scene outruns the window between steps, so
  it never misses. The test reports misses as a separate check.

### Speed (Linux VM; indicative only)

About 1.0 s for the 640 steps on 4 threads, 1.2–1.3 s serially. At most 1,857 grains, so the solver
is too small here for threads to pay much. Real-hardware numbers come with 4.4, where the app runs the
grains every frame.

## 4.3b Soil grains on the GPU

The browser's GPU grain solver (`src/gpu/grainsGpu.ts`, WebGPU) is ported as it is:

- `native/shaders/grains.hlsl` holds its eight compute passes:
  - `edits`: the game's changes to the grain list;
  - `clear_counts`, `predict`, `scan`, `scatter`: a counting sort into a spatial hash;
  - `contacts`: grain on grain, all grains at once (Jacobi);
  - `boundary`: buckets, truck beds and the ground;
  - `finish`: new velocities and ages.

  The buffers, layout, constants and order of operations are the same.
- `native/src/gpu/grains_gpu.{hpp,cpp}` (`gpu::GpuGrains`) is a `sim::GrainBackend`, so the game side
  from 4.3a (`sim::GranularSim`) drives it exactly as it drives the CPU solver.
- `native/src/sim/grains_mirror.{hpp,cpp}` (`sim::MirrorGrains`) is the same passes in C++ single
  precision. It checks the shader's logic on any machine, Linux included, and documents what the GPU does.

| | Browser | Native |
|---|---|---|
| Step data, edits, records | written with `queue.writeBuffer` | copied from a per-slot upload buffer |
| Ground | whole map once, then the changed rectangle's whole rows | whole map once, then only the changed cells |
| Parameters per substep | one uniform buffer per substep | root constants, set per substep |
| Read-back | positions and velocities of the first n grains into one of 6 staging buffers, `mapAsync` | the same two copies into each slot's read-back buffer, collected once its fence has passed |
| Queued steps | at most 4 (`MAX_BEHIND`); then the game's next step carries the time | the same |
| Skipped read-backs | when no staging buffer is free | never: a slot is reused only once its step is collected |

The CPU never waits for the GPU. Each step records and submits its own command list on the device's
queue, as the browser submits its own command buffer. Step 4.4 decides whether the frame's list carries
it instead.

**Memory** (32,768 grains, as the browser):
- state: 2 MB;
- hash and sort: 0.9 MB;
- ground heights: 16.8 MB (the browser holds the same, plus a CPU copy, which the native side does not need);
- read-backs: 6 × 1 MB;
- upload buffers: grown as needed.

### Why the check cannot be bit for bit

A grain's rank in its hash cell comes from an atomic counter. That rank sets the order in which its
contacts are summed, so the last bit of the result can change from run to run, on any GPU. Grains are
chaotic, so such a difference grows.

The browser shows this itself. Its reference was run twice on the same software GPU:
- the runs differ in the last bit from step 1 or 2;
- they differ by 0.1 mm by step 12, and by centimetres by step 32;
- after a few hundred steps, some grains have taken different paths and are metres apart.

Averages such as the heap's mean height still agree within millimetres.

### Reference

1. `make_grains_reference.ts` (4.3a) also writes, when asked, everything the solver receives in its
   scene (`tests/data/grains_stream.f32`, 3.9 MB): the shapes, every step's data and edits, and the
   ground cells that changed.
2. `run_grains_gpu_reference.mjs` feeds that stream to the browser's own `GpuGrains`, unchanged, in
   headless Chromium (WebGPU on its software adapter). It does so twice and writes
   `tests/data/grains_gpu_ref.f32`:
   - per step: 12 physical measures from both runs;
   - at 32 steps: every grain's position and velocity from run A;
   - the largest difference between the two runs at those steps.

The solvers are driven open loop: each gets the same steps, whatever it returns. The native ground
is built by the native map generation (4.1) and checked to be the browser's to the bit.

### Checks (`tests/gpu_grains_tests.cpp`)

`grains_mirror` runs on every platform; `gpu_grains` runs the HLSL on WARP in CI. Each solver gets:

1. **Every step:** the right grain count, every value finite, every speed within the solver's cap.
2. **Steps 1–4:** every grain within max(10 µm, 20 × the browser's own run-to-run difference).
3. **One step from the browser's own state**, at ten points across the run (steps 16, 32, 64, 128,
   256, 320, 384, 448, 512, 576):
   - a fresh solver gets the ground and shapes as they were, and the browser's grains;
   - it takes the next step, and every grain must be within 10 µm of the browser's next state.

   No chaos builds up in one step, so this checks closely every kind of contact the scene has at
   that moment: buckets digging and carrying, the blade, the flipped bucket on the ground, the
   tipping bed, the heap.
4. **The whole run:** for each of the 12 measures (mean position, rms and top speed, age, lowest
   and highest grain, mean height above the ground, grains more than 1 cm into the ground, mean
   vertical speed, fast grains), the mean distance from the browser's run A over the 640 steps must
   be at most 3 × the browser's own A-to-B distance, plus a small floor.
5. **Mirror only:** a second run must be identical.

### Results

**C++ mirror vs the browser's WebGPU solver** (Linux, local):

- **step 1:** 150 grains, every one identical to the bit (except where the browser's two runs
  themselves differed);
- **steps 1–4:** within 1 µm;
- **one step from the browser's state:** identical to the bit at 7 of the 10 points; at most 0.48 µm
  at the other 3;
- **the whole run:** every measure within the browser's own spread, for example:

| Measure | Mirror vs browser | Browser vs itself |
|---|---|---|
| Mean height | 11.7 mm | 16.8 mm |
| rms speed | 0.040 m/s | 0.039 m/s |
| Grains in the ground | 1.7 | 0.5 |

- **bias:** none. On average the mirror has 0.5 fewer grains in the ground than the browser, not more.
- **contact order alone:** with its ranks reversed (contacts summed in another order), the mirror
  moves away from the browser by the same amounts.
- **repeatability:** a second run is identical.

**`shaders/grains.hlsl` on Direct3D 12** (WARP, Windows CI run 50054611278):

- **steps 1–4:** the same as the browser's own run-to-run difference (0.06–0.24 µm);
- **one step from the browser's state: identical to the bit at all 10 points.** The HLSL on
  Microsoft's software GPU and the browser's WGSL on Chromium's software GPU compute the same floats.
- **the whole run:** every measure within bounds:

| Measure | WARP vs browser | Browser vs itself |
|---|---|---|
| Mean height | 25.1 mm | 16.8 mm |
| rms speed | 0.029 m/s | 0.039 m/s |
| Grains in the ground | 0.53 | 0.52 |

- **time:** 640 steps in 8.4 s on WARP, waiting for each step's read-back. That says nothing about a
  real GPU.

The C++ mirror gives the same results on Windows (MSVC) as on Linux (GCC).

### Closed loop

The tests above drive the solver open loop and wait for every step. The game does neither:

- `sim::GranularSim` steps without waiting;
- read-backs arrive late and it replays its edits since the step they show;
- when four steps are queued, the solver refuses the next and the following step carries the time.

A second test runs exactly that, paced like the game at one step per 1/60 s frame. On a meadow,
1,500 grains are spilled over half a second and left to settle for ten seconds. Every grain's volume
must then be accounted for, either in the ground or as a grain still moving, and the heap must look
like the mirror's.

| Closed loop (CI run 50059209458) | C++ mirror | Direct3D 12 on WARP |
|---|---|---|
| Grains left after 10 s | 0 | 0 |
| Volume unaccounted for | 1.2e-9 m³ | 1.1e-8 m³ (of 6.1 m³) |
| Heap height | 0.90 m | 0.84 m |
| Read-backs | 599, on time | 577, at most 2 steps late |
| Steps held (four queued) | 0 | 3 |

This test caught a trap in its own first version. Unpaced, 600 game steps take a tenth of a second.
WARP was still on its first four steps, so the game side, rightly, held every step after them. The
real game cannot run that fast, so the test now runs at the game's pace.

### Speed

Nothing can be concluded yet:

- WARP takes 7–8 s for the 640 steps of the scene, waiting for each read-back;
- the browser's software GPU takes 14 s.

Both are software. The solver's work is the browser's, per step:

- clearing and scanning 65,536 hash cells, twice;
- 12 passes over the grains: predict, scatter, 4 × (contacts, boundary), finish;
- a read-back of 32 bytes per grain.

Real numbers come with 4.4, when the app runs the grains every frame on your hardware.

### Not done here

- **Where the step is recorded.** Each step submits its own command list. 4.4 decides whether the
  frame's list carries it, next to the water and slumping.
- **The ground on the GPU is held twice.** The grains keep their own height buffer (16.8 MB), as in
  the browser. Slumping and water already hold rock, soil and loose on the GPU (3.2), so the grains
  could read heights from those instead. That is a 4.4 decision, since it changes when the grains see
  a dig: at once rather than with the next step's upload.
- **The per-step read-back of every grain stays.** The audit's proposal to move grain logic (bucket
  membership, settling, baking) to the GPU would remove it. It is new code with only statistical
  equivalence, so it waits for the performance phase and your measurements.

## 4.4 One simulation loop

`sim::World` (`src/sim/world.{hpp,cpp}`) owns the game's simulation and steps it in the browser's
order (`src/main.ts`, `physicsStep` and `frame`). Each fixed step is 1/60 s, at most two a frame,
taken from the frame's dt (clamped to 0.1 s, with the browser's accumulator):

| # | Browser | Native |
|---|---|---|
| 1 | machines step | `World::before_step` (scripted actors until the machines come in Phase 6) |
| 2 | `grains.step(PHYSICS_DT)` | `GranularSim::step`, on the CPU solver or the GPU's (4.3a, 4.3b) |
| 3 | `world.step(...)` | `dirt::Physics::step` (Rapier through the FFI) |
| 4 | `terrain.relax(4)` | `TerrainT::relax(4)`, the browser's own slumping |
| per frame | `terrain.update(dt)`: `onSurfaceChanged(rect ± 3)`, colliders at most every 0.1 s | `World::frame` returns the rectangle; `TerrainColliders::update` |
| per frame | `water.update(dt)` (GPU: 30 Hz ticks, at most two) | `gpu::WorldGpu::record` |

The ground reads "under water" (loose soil slumps as mud) from the water's coarse depths, as
`main.ts` sets it: `depthAt(x, z) > 0.08`. The depths start as the starting water's. They are then
replaced band by band as the GPU water reads them back, as in the browser's GPU mode.

Not stepped here: boulders, trees, props, the sleeper, machines. They are game objects, not part of
the simulation migration, and come with the machines (Phase 6).

### The starting water (`src/water/water_init.cpp`)

The GPU water needs the browser's starting state: the river's channel full at its design level, its
current and per-cell roughness, shore hollows filled, the lake with its springs. This is a port of the
`WaterSim` constructor on the 0.5 m grid, bit-exact. `tests/water_init_tests.cpp` compares all nine
arrays by hash with the browser's own `WaterSim` built on the real map in node
(`make_water_init_reference.ts`), and every wet cell value by value. On Linux all nine arrays match,
across 47,550 wet cells and 13,870 m³ of water.

### The GPU half (`src/gpu/world_gpu.{hpp,cpp}`)

- **Ground mirror.** Rock, soil and loose per vertex, 3 × 16.8 MB in video memory. It is uploaded
  whole once, then each frame only the rectangle `World::frame` hands out. The GPU water's beds read
  it in place, as they read the slumping's buffers in Phase 3. The upload ring has one staging buffer
  per frame in flight, grown on demand.
- **Water.** `gpu::GpuWater` (3.2), started from the starting water. Ticks run at 30 Hz from the
  frame's dt, at most two a frame (`WaterSim.updateGpu`). Its band of read-back depths goes into the
  world (`World::set_depth`).
- The grains stay on their own path (4.3b): each step submits its own list and keeps its own height
  copy, which is refreshed from the terrain's edit rectangle at the step. Sharing the mirror would
  make the grains see a dig a frame later or earlier than the browser's grains do. So the two copies
  stay until a measurement says the 16.8 MB matters.

### Reference test (`tests/sim_world_tests.cpp`, `make_world_reference.ts`)

The browser's own `Terrain`, Rapier world, `GranularSim` (on the synchronous soil threads, now shared
with the grains reference in `tests/reference/sync_grains.ts`) and starting water run on the real
map, in `main.ts`'s order, through 440 frames of uneven length (1/144 s to 0.12 s), 600 steps in all.

The scene is on a river bank found on the map:
- a trench dug from dry land into the river, with its spoil heaped beside it, slumping as mud where
  it is under water;
- 400 grains poured onto the spoil, which land, settle and bake into the ground;
- 16 bodies dropped along the trench and later into it.

Every call the scene makes is recorded with its result, and the native test replays the same calls.
What must match, bit for bit:
- after every step: every body pose (7,680), the grain count and a hash of every position, and a hash
  of the soil and loose layers over a 40 × 40 m window;
- after every frame: the number of steps and the changed-surface rectangle (214 of them);
- at the end: the total material, every grain and every window value.

**Result (Linux): no difference anywhere.** 600 steps take 0.18 s here, on the CPU solver with
4 slabs.

Fault injection (each changes one thing in `world.cpp`):

| Fault | Caught |
|---|---|
| `relax(3)` instead of `relax(4)` | step 33 (ground), then the surface rectangle, then the grains |
| "under water" ignored (no mud) | step 128 (ground) |
| no two-step cap on the accumulator | step 12 |
| surface rectangle widened by 2 instead of 3 | frame 0 |
| three steps a frame instead of two | step 7 |
| dt not clamped to 0.1 s | **not caught**: with the two-step cap, the clamp only changes the collider timer by 0.02 s here, which never changes a rebuild in this scene |

The same test also runs `sim::RiverbankDemo` (the app's scripted scene, the reference scene driven
procedurally) on the CPU solver for 900 frames:
- the trench floor ends 0.45 m below the river's surface, so water has to run in;
- the grains' volume is all accounted for. The terrain's f32 layers drift by 1.65e-4 m³ over this
  scene on their own: the same figure without grains. The browser's arrays are f32 too, and the
  reference shows the native terrain rounds as it does.

### GPU test (`tests/gpu_world_tests.cpp`, WARP)

The demo scene runs with the grains on the GPU solver and the water on the GPU, paced at 60 Hz for
900 frames. Checks:
- the GPU's ground equals the terrain's, all three layers, byte for byte;
- water stands in the part of the trench that was dry land;
- the river keeps its depth;
- bands come back;
- the grains' volume is accounted for, to the terrain's f32 drift;
- most grains settle;
- neither the device nor the grain solver is lost.

Results (Windows CI, run 50537522965, WARP):

| Check | Result |
|---|---|
| GPU ground vs terrain | **0 of 3 layers differ**, after 324 rectangle uploads (1.58 MB in all) |
| Water along the trench (ground, depth) | 0 m: −0.69, dry; 2 m: −0.91, dry; **4 m: −1.42, 0.13 m; 6 m: −1.76, 0.45 m** (dry land before the dig); 8–12 m: the river, 0.99–1.17 m |
| Water | 450 ticks over 900 frames (30 Hz), 224 bands read back |
| Grains (GPU solver) | 400 poured, 0 left; volume unaccounted for 1.65e-4 m³ (the terrain's own drift, as on the CPU) |
| Lost device or solver | none |

The video memory is 321 MB: the ground mirror 50 MB, the water's fine grids the rest.

All 20 tests pass on Windows, all 11 on Linux. Under MSVC, as on Linux, the starting water is
bit-exact (all nine arrays) and the world reference shows no difference.

The app smoke run (300 frames on WARP) wrote:
- 300 steps, 150 water ticks, 74 bands;
- 299 ground uploads, 1,067 collider tiles rebuilt;
- 400 grains poured on the GPU solver, 30 still in play;
- water 0.24 m deep in the trench at the end;
- a frame of 349,277 water pixels, 571,728 ground pixels and 595 grain pixels.

The `--diag` smoke run (the Phase 2 scene) passes as before.

### The app

`dirt_native` now runs the world by default. The view is a top-down compute pass drawn straight from
the simulation's GPU buffers (`shaders/world_view.hlsl`): the ground mirror shaded with 0.5 m
contours, the water's depths over it, and the grains. The overlay shows each part's time per step,
water ticks, bands, uploads and video memory. Options:
- `--cpu-grains` puts the grains on the CPU solver;
- `--diag` runs the Phase 2 scene, with its own smoke test.

The smoke run checks:
- the steps, water ticks and bands, ground uploads and collider rebuilds;
- that the frame shows ground, water and grains.

This view is a diagnostic, not the game's renderer (Phase 6), and the scripted scene stands in for the
machines. No gameplay was added.

### Open points

- **Slumping alternatives in the loop.** The loop uses the browser's own `relax(4)`, which is
  requirement 2 and the bit-exact path. The flux and GPU versions (3.1) work on their own `Ground`
  arrays. Running them in the loop means having the terrain share those arrays, or copying a window
  each step. Both alternatives stay benchmarked (`slump_bench`) and can be wired in when you choose
  one from your hardware numbers.
- **The grain step on the frame's list**, and **one ground copy for grains and water**: kept apart, as
  above.
- **Speed.** Real numbers now come from the app itself on your machine (overlay, or `--smoke N
  --report file.json`, which records the per-step times). WARP and the CI runners only say it works.
