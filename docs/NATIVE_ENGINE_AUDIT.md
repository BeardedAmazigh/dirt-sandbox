# Dirt Sandbox: Native GPU-Driven Engine Migration — Phase 1 Audit

Status: **Phase 1 (audit) only.** Nothing in the game was changed. This document lives on the branch `native/phase1-audit`. Phase 2 waits for explicit approval.

Basis: the repository at commit `b8d3db9` (`main`), about 23,700 lines of TypeScript in 60 files under `src/`, plus:
- the Rust core under `engine/`;
- the Electron shell under `desktop/`;
- the workflows under `.github/`.

Measurements are quoted from `docs/ENGINE_MIGRATION.md` (Stages 1–4 of the Rust migration). They were taken on the same reference machine: a 4-core cloud container with software rendering, so CPU timings are meaningful there and GPU timings are not.

---

## 0. The most important finding: the brief assumes a different game

The brief describes a **2D falling-sand cellular automaton**: a grid of cells, each holding a material (sand, water, gas, fire…) that moves cell to cell, with heat, reactions, fire, explosions and pressure.

**Dirt Sandbox is not that game.** It is a **3D construction sandbox**:

- **The ground is a layered heightfield** (2.5D "column voxels"), not a grid of material cells. There are 2,049 × 2,049 vertices at 0.25 m (512 m × 512 m). Each vertex holds three continuous layer *thicknesses* (rock, compact soil, loose soil) and a few state bytes.
- **Moving earth is a particle solver**: position-based dynamics on spheres of radius 0.08 m. It runs only where earth is moving (buckets, blades, dumping), typically 0–6,000 grains, at most 32,768 on the GPU path.
- **Water is a shallow-water grid** (virtual pipes), not water cells.
- **Machines, boulders, stones, trees, logs and props are rigid bodies** in the Rapier physics engine. There are 15 drivable machines.
- Rendering is three.js (WebGL2) with 17 GLB models, instancing and LOD terrain.

I searched the whole source for the brief's mechanics. **None of these exist** (the only matches for "fire" are an engine's firing rate and a grain being "fired out"):
- fire, heat or temperature, thermal conductivity;
- flammability, reactions, explosions;
- gas, pressure fields;
- a material catalogue with per-material behaviour rules.

The brief says "do not invent features or assume mechanics that are not present". So this audit maps each requirement of the brief onto **what the code actually does**:

| The brief's concept | What it corresponds to in Dirt Sandbox |
|---|---|
| Falling-sand cell grid | **The terrain heightfield** (continuous heights per vertex) and its **slumping pass** `Terrain.relax`, which is a 2D cellular automaton over columns |
| "Particles" / "cells moving" | **Soil grains**: a PBD particle solver (`src/sim/grainSlab.ts`, `src/gpu/grainsGpu.ts`, `engine/dirt_core`) |
| Liquid flow | **Water**: shallow-water virtual pipes (`src/sim/waterCore.ts`, `src/gpu/waterGpu.ts`) |
| Material catalogue | **Five ground materials and states** (rock, compact soil, loose soil, mud = loose soil under water, surface sand), made ground (road, yard, farmyard, two crop fields), water, grains, and the rigid-body objects (§3) |
| Gas, heat, fire, reactions, explosions | **Not present.** Adding any of them is a new feature and needs your approval |

The rest of the brief (native C++, SDL3, Direct3D 12, HLSL compute, chunking, sleeping regions, memory layout, profiling, Steam) applies fully. The recommendations below follow the real simulations.

---

## 1. Existing game architecture

### 1.1 Stack

| Area | What is used |
|---|---|
| Language | TypeScript (ES2022), Vite 8 |
| Rendering | three.js 0.187, WebGL2. Custom GLSL for terrain, water, grass and an ink-outline composite pass (`src/render.ts`). Instancing for grains, clods, rubble, rocks, grass, trees, props |
| Rigid bodies | **Rapier 0.21** (Rust compiled to WebAssembly), single thread, fixed 1/60 s |
| CPU simulation threads | Web Workers with message passing: soil grain pool (1–16 threads, 32 on desktop) and one water worker. No shared memory |
| GPU simulation (optional) | WebGPU compute for the grains (32,768 max). WebGL2 render-to-texture for water at 0.25 m |
| Rust core | `engine/dirt_core`: the grain slab kernel, ground tiles and slab coordinator, **bit-identical** to the TypeScript, behind `?core=rust`. It already builds natively and has a native test |
| Audio | Web Audio, sample based (`src/audio.ts`, `public/sounds/`) |
| Persistence | `localStorage` for settings only. **There is no world save/load** |
| Desktop | Electron (`desktop/`), NSIS installer built by GitHub Actions on Windows |

### 1.2 Main loop (`src/main.ts`)

- `requestAnimationFrame` drives a **fixed 60 Hz physics step** with an accumulator, **at most 2 steps per frame**. Past that the game runs in slow motion: simulation speed is *not* independent of frame rate on slow machines.
- There is **no interpolation** between physics states.
- Water ticks at a fixed **30 Hz** in its own worker (or on the GPU).

Each physics step runs, on the main thread:
1. input;
2. machine controllers (drive, tyre/track ray casts, hydraulics, bucket and blade cuts into the terrain);
3. the grains' main-thread side (packing, snapshot, bucket membership, settling and baking into the terrain);
4. Rapier;
5. boulders, forest, props;
6. `terrain.relax(4)`;
7. the sleep manager.

Each frame: terrain chunk rebuilds, traces, grass, instance matrices, machine visuals, water view, camera, audio, HUD, render.

### 1.3 Modules (by size)

| Area | Files (lines) |
|---|---|
| Grains | `granular.ts` (1,898), `sim/grainSlab.ts` (409), `sim/grainWorker.ts` (376), `sim/grainsWorker.ts`, `sim/coordPlan.ts`, `gpu/grainsGpu.ts` (598), `engine/dirt_core` |
| Terrain | `terrain.ts` (1,126), `mapgen.ts` (443), `tracks.ts`, `traces.ts`, `rubble.ts` |
| Water | `water.ts` (984), `sim/waterCore.ts` (191), `sim/waterWorker.ts`, `gpu/waterGpu.ts` (487), `watershade.ts` |
| Machines | `excavator.ts` (1,123), `backhoe.ts`, `grader.ts`, `loader.ts`, `crane.ts`, `dozer.ts`, `crawler.ts`, `recovery.ts`, `transporter.ts`, `truck.ts`, `car.ts`, `chassis.ts` (461), `legs.ts` (walker), `machineContact.ts`, and a `*Model.ts` rig per model |
| World objects | `props.ts` (1,155), `trees.ts` (795), `scenery.ts` (762), `woodcut.ts`, `sleeper.ts` |
| Presentation | `render.ts`, `paint.ts`, `hud.ts`, `menu.ts`, `welcome.ts`, `topbar.ts`, `audio.ts`, `quality.ts`, `input.ts` |
| Measurement | `perf.ts`, `bench.ts` (9 scripted scenarios) |

---

## 2. Current simulation algorithms

### 2.1 Terrain slumping: a heightfield cellular automaton (`Terrain.relax`)

- **Grid:** vertices (2,049²); **state per vertex:** `rock`, `soil`, `loose` thicknesses (f32).
- **Rule, per vertex, against its 8 neighbours:**
  - If loose soil stands steeper than **38°**, move material until the pair is at **34°**. The move is scaled by 0.2 because up to 8 neighbours share it.
  - Under water, the angles drop to **14° / 11°** ("mud"). The water state is asked only when needed.
  - Compact soil steeper than **72°** fails: soil turns into loose soil (×0.4), and the vertex is marked "fresh" and "disturbed".
  - The threshold for any move is 2 mm.
- **Update order:** in place (Gauss–Seidel), **row-major** inside each dirty block, blocks in row-major order. Up to 4 iterations per step, stopping early when nothing moves.
- **Activity tracking:** the map is split into **32 × 32-cell blocks**, each with its own dirty rectangle. Only dirty blocks are scanned, and **nothing scans the whole map to find activity**. This is already the brief's "sleeping chunks + dirty regions".
- **Properties to keep in mind for a GPU version:**
  - Volume is conserved exactly (each move takes from one vertex and gives to another).
  - The in-place row-major order gives a **small directional bias**: material reaching a later vertex in the same pass can move again. A parallel version cannot reproduce this order, so it cannot be bit-identical (§6, §10).

### 2.2 Other terrain kernels (CPU, main thread)

- **Bucket cuts** (`Bucket.excavate` in `granular.ts`): the bucket's swept volume removes loose soil, then compact soil, from the heightfield, and spawns grains for the volume removed.
- **Blade cuts** (`Terrain.bladeCut`): a dozer or grader blade shoves loose soil along, which then slumps.
- **Pressing** (`terrain.ts`): heavy wheels and tracks press the native soil down by up to a set depth, recorded in `pressed` (mm). Made ground (roads, yards) resists.
- **Traces and ruts** (`tracks.ts`, `traces.ts`).
- After each edit:
  - render chunks are rebuilt (64 cells, 4 levels of detail);
  - **Rapier collider tiles** (64 cells) are rebuilt at most every 0.1 s;
  - the water bed is told of the change by dirty rectangles.

### 2.3 Soil grains (PBD particles)

- Grains are spawned by cuts and spills. Grains at rest are **baked back into the heightfield** (as loose soil), conserving volume.
- **Solver:**
  - 2 substeps × 4 iterations per step; radius 0.08 m;
  - Coulomb static/kinetic friction against grains (0.85/0.55) and ground (0.9);
  - speed caps.
  - Buckets are 2D distance fields measured from the meshes; truck beds are small heightfields of their own.
- **Data:** structure of arrays, preallocated. Spatial hash by counting sort; half-stencil of 13 neighbour cells.
- **Three backends**, all present and switchable:
  - **CPU workers** (default): slabs along the widest axis, ghost grains, halo exchange after every iteration.
  - **WebGPU**: Jacobi with over-relaxation, all grains at once, positions read back asynchronously, a step or two late.
  - **Main thread** fallback.
- **Rust core:** the slab kernel and the coordinator compute the same grains as the TypeScript **bit for bit**. Checked over 116,620 in-game passes.

### 2.4 Water (shallow water, virtual pipes)

- **CPU:** 1,024² cells of 0.5 m, **fixed 30 Hz**, Manning bed friction (n = 0.035), soaking and evaporation of thin films, a river held at its level, **only in awake 16 × 16 tiles**.
- **GPU:** 2,048² cells of 0.25 m, two steps of 1/60 s per tick. It runs in WebGL2 fragment shaders, every cell every step (no tile sleeping on the GPU). A 0.5 m summary is read back **one band at a time without stalling**, for the game's queries (is this wheel in water?).
- The update is flux-based (outflows from heads, then depths from flows). It is naturally parallel and race-free.

### 2.5 Rigid bodies (Rapier)

- 15 machines with hand-tuned controllers, about 190 boulders, up to 160 stones, breakable trees, logs and props.
- The terrain collider is 32 × 32 heightfield tiles, each on its own fixed body, so a dig wakes only nearby sleepers.
- `sleeper.ts` puts calm bodies to sleep sooner than Rapier would. This is what fixed the Ryzen 5 3400G slowdown.
- **Rapier is the largest CPU consumer** (§5).

---

## 3. Current material system

There is no data-driven material table. The materials are **fixed in code**:

| Material / state | Where stored | Physics | Visual |
|---|---|---|---|
| Rock (bare crags, quarry face; deep "weathered rock" below soil) | `rock` f32 layer | Not diggable at bare rock; deep soil goes ~120 m down | Rock colour, stones unearthed when digging deep (`Stones`) |
| Compact native soil | `soil` f32 layer | Holds 72° walls; fails into loose soil | Earth colour; **fresh cuts** darker (`fresh` f32, decays) |
| Loose soil | `loose` f32 layer | 38° start / 34° stop | Disturbed colour; 3D clods near the camera |
| Mud (state of loose soil under water) | derived from the water state | 14° / 11° | Wet tint (`wetUniform` texture) |
| Pressed soil | `pressed` u8 (mm) | Sinks under heavy wheels and tracks | Darker ruts |
| Made ground: road, yard, farmyard, corn, wheat | `paved` u8 (kind), `pavedK` u8 (how far inside; ruts) | Resists pressing where well inside | Its own colours, crops |
| Surface sand (heath dunes, lake beaches) | `sand` u8 (0–255) | **Visual and vegetation only**: no physics code reads it | Sand colour, sparse marram grass |
| Grass cover | `disturbed` u8 (0 meadow … 255 bare) | — | Grass blades fade out |
| Soil grains | grain arrays | One material (§2.3) | Instanced chunky rock meshes |
| Water | water grid | §2.4 | Shaded surface, foam, wet ground |
| Rigid objects | Rapier bodies | Boulders, stones, trees (mass, breakable trunks), logs, props | GLB and generated meshes |

So a GPU **material lookup table** is not needed for behaviour. The rules (§2.1) are three pairs of angles plus a water test. Making these thresholds data-driven (a small constant buffer) is cheap and worth doing. A per-cell material ID with a table, as in falling-sand engines, does not match this representation.

---

## 4. Current rendering architecture

- **Terrain:**
  - 64-cell chunks with **4 levels of detail** (vertex steps 1, 2, 4, 8 by distance), rebuilt on the CPU when edited (budget: 10 chunks per frame).
  - **Vertex colours are computed on the CPU** from the layers and state bytes (with an ambient-occlusion look over 6 vertices).
  - The fragment shader adds clods, crevices, bump, torn turf edges, contour lines and wetness.
- **Objects:**
  - Instanced meshes for grains, clods, rubble, rocks, grass, trees and props.
  - Machines are GLB models with rigs.
  - The CPU writes a 4×4 matrix per grain each frame.
- **Water:**
  - CPU path: a surface mesh per 8 m tile.
  - GPU path: the surface is drawn straight from the simulation textures, with no copy back to the CPU. This is the brief's "render from simulation output" already in place.
- **Post:** an ink-outline composite (normal pass + edge detect), PCF shadow maps, automatic resolution scaling and quality presets.
- **Draw calls:** no per-particle draws anywhere. Grains are one instanced draw.

---

## 5. Existing performance bottlenecks (measured)

Main-thread step time on the reference machine, 2 soil threads (from `docs/ENGINE_MIGRATION.md` §1.4):

| Scenario | ms/step | Rapier (WASM + glue) | Grain bookkeeping (main) | Terrain kernels |
|---|---|---|---|---|
| Idle | 5.0–5.4 | **≈ 66 %** | 4–5 % | 1 % |
| Digging, 4,450 grains | 6.4–7.0 | **≈ 57 %** | 12–13 % | 3–4 % |
| Swing and dump, 6,000 grains | 11.7 | ≈ 39 % | **34 %** | 8 % |

Findings:

1. **Rapier is the largest CPU cost**: single-threaded WebAssembly plus JS↔WASM crossings from ray casts and contact hooks. A GPU cell simulation does not touch it. Native Rapier (no WASM bounds checks, SIMD, optional multithreading) is the biggest likely CPU win of a native build. **That has to be measured, not assumed.**
2. **Grain bookkeeping on the main thread** grows with grain count (up to 34 %).
3. **Halo exchange** between soil threads is 20–25 % of each soil thread's step. That is the price of message passing. Native shared memory removes it.
4. **Grain count is capped by solver time:** about 2,500–3,400 grains in play with the CPU solver in the test scenes.
5. **Memory** (measured, renderer process): about 1,000 MB with 6 soil threads in TypeScript mode, about 800 MB with the Rust core's ground tiles.
   - Terrain layers and state: ≈ 122 MB; shading caches: 34 MB.
   - The water grid is held twice on the CPU path (≈ 95 MB).
6. **Slow motion instead of catching up** when a step exceeds about 8 ms on a 60 Hz display.
7. **Rendering cost** has not been measured on real GPUs yet. The Stage 2 benchmark reports from real hardware are still outstanding.

---

## 6. GPU compute migration feasibility, per simulation

| Simulation | GPU-friendly? | Evidence in this repo | Recommendation |
|---|---|---|---|
| **Water** (virtual pipes) | **Yes, high confidence** | Already runs on the GPU (WebGL2) at 4× the CPU cell count, every cell every step. Flux form, no write conflicts | **Port to HLSL compute first.** Add GPU tile sleeping (active-tile list built on the GPU, indirect dispatch), which the WebGL2 version cannot do. Read back only the coarse summary, asynchronously |
| **Soil grains** (PBD) | **Yes, measured** | Already runs on WebGPU (Jacobi, 32,768 grains) | Port to HLSL. **Caveat:** today the GPU path reads back every grain's position and velocity each step, because the game logic (bucket membership, settling, baking) is on the CPU. To meet "never transfer all simulation data each frame", that logic must move into compute shaders, reading back only **events** (grains baked: where and how much; per-bucket counts). This is real redesign work (§10) |
| **Terrain slumping** (`relax`) | **Maybe; must be measured** | CPU, in place, dirty blocks; 1–10 % of the step | The CPU needs the result in the **same step**: Rapier colliders, wheel ray casts, bucket cuts and grain baking all read the heights. A GPU version means terrain lives on the GPU with asynchronous readback of changed tiles, so the physics sees the ground a frame or two late. **Expectation:** a multithreaded CPU relax over dirty blocks (native, shared memory) will beat the GPU here, because the active area is small and the CPU needs the result at once. Benchmark both before choosing |
| Bucket / blade cuts, pressing | No | Small, irregular, tied to machine logic | CPU |
| Rigid bodies (Rapier) | No (in scope) | Rust library, CPU | CPU, native Rapier |
| Terrain vertex colours, LOD meshes | **Yes** | CPU today | Move shading inputs to the GPU: render terrain from height/state textures with GPU LOD (no CPU mesh rebuilds), and compute colours in shaders |

**Conclusion:** the GPU fits **water**, **grains** and **terrain rendering**. The CPU stays responsible for Rapier, machines, cuts, and (pending measurement) slumping. That is consistent with the brief's "do not assume GPU is faster".

---

## 7. Proposed C++ architecture

### 7.1 Language and libraries

- **C++23** application, **CMake**, MSVC on Windows (clang-cl as a second compiler in CI).
- **SDL3** for window, input, gamepad, audio device and timing.
- **GPU API: evaluate SDL3 GPU first (Phase 2), as the brief asks.**
  - SDL3 GPU has compute pipelines, storage buffers and textures, indirect dispatch, and D3D12/Vulkan/Metal backends. HLSL can be cross-compiled with SDL_shadercross.
  - **Points that may rule it out**, to be verified in Phase 2 against the current SDL release:
    - GPU timestamp queries (needed for "GPU compute time" in the profiler);
    - explicit async-compute queues;
    - PIX event markers;
    - wave intrinsics;
    - fine control of barriers and resource aliasing.
  - **My expectation:** SDL3 for the platform, **Direct3D 12 directly** for GPU work, behind a thin internal interface (`gpu::Device`, `Buffer`, `Texture`, `ComputePipeline`, `CommandList`, `Fence`, `TimestampQuery`). Vulkan can then be added behind the same interface.
- **HLSL**, compiled by **DXC** to DXIL at build time.
- **Dear ImGui** (SDL3 and D3D12 backends) for debug UI and the performance overlay.
- **Tracy** for CPU zones (and D3D12 GPU zones); **PIX** and **RenderDoc** captures.
- **glTF:** `cgltf` (single header) for the 17 GLB models.
- **Audio:** SDL3 audio streams with a small mixer porting `src/audio.ts`.

### 7.2 Physics and the existing Rust core: a decision for you

The brief says C++. Two pieces of the game are already Rust and would have to be rewritten to be C++:

1. **Rapier.** Every machine controller is tuned against its behaviour: friction, joints, solver, sleeping.
   - **Recommended:** keep Rapier natively, through a small Rust crate exposing a C ABI. This is the same pattern `engine/dirt_wasm` already uses.
   - Replacing Rapier with a C++ engine (e.g. Jolt Physics) would change how every machine drives and digs. That is the "redesign" the brief forbids, and it needs a full re-tuning.
2. **`engine/dirt_core`** (grain kernel, ground tiles, coordinator). It is bit-identical to the browser solver.
   - **Recommended:** link it as a static library for the CPU grain path, so the browser and native builds share one reference implementation.

So the native executable would be **C++ (application, rendering, GPU compute, game logic) + Rust static libraries (Rapier, dirt_core)**, built by CMake calling Cargo (via Corrosion). This keeps behaviour, at the cost of two toolchains.

### 7.3 Threads

| Thread | Work |
|---|---|
| Main | SDL events, input, game logic, machine controllers, Rapier step, CPU terrain edits, command recording, present |
| Job system (fixed pool, hardware threads − 2) | CPU slumping over dirty blocks (if it stays CPU), CPU grain slabs with shared memory (if the CPU grain path is kept), terrain shading data, asset decode |
| Background | Asset loading (GLB, textures, sounds), and save/load if you approve that feature |
| Audio | SDL3 audio callback/stream |

No GPU-bound work is spread over CPU cores to raise CPU use.

### 7.4 Frame and step scheduling

- Fixed 60 Hz physics step and fixed 30 Hz water tick, **decoupled from rendering**.
- Up to N steps per frame, with a configurable catch-up limit. Rendering **interpolates** between the last two states, which fixes the current judder on high-refresh screens.
- GPU work is recorded once per frame: all water ticks and grain substeps due go into one command list.
- **Two or three frames in flight**, with fences per frame. The CPU waits only when it is a full ring ahead.
- Readbacks go to ring buffers in READBACK heaps and are consumed frames later, never waited on.

---

## 8. Recommended "cellular automaton" approach

**Margolus and checkerboard falling-sand schemes do not apply.** They move discrete occupied cells. Dirt Sandbox moves **continuous amounts of material between columns**.

The right parallel form for the heightfield rules is **flux-based Jacobi**, the same structure the water already uses. It meets the brief's correctness list:

1. **Pass 1 (gather slopes, compute outflows):**
   - Each vertex computes, from the *previous* heights, how much loose soil it sends to each of its 8 neighbours under the existing rule (38°/34°, mud 14°/11°, compact failure at 72°).
   - The total is clamped to what the vertex holds. Outflows are written to its own slots only, so there are **no write conflicts**.
2. **Pass 2 (apply):** each vertex adds what its neighbours send and subtracts what it sends.
   - **Volume is conserved exactly** by construction: every amount is subtracted once and added once.
   - **No duplication or loss.** There is **no directional bias**, because every vertex sees the same previous state.
3. **Activity:**
   - A block becomes active when edited or when a neighbour block changes past a threshold.
   - The GPU appends active blocks to a list, consumed by **indirect dispatch**, so sleeping blocks cost nothing and there is no full-map scan.
   - Block boundaries need a 1-vertex halo, read from neighbours through the shared buffer.

**What changes:**
- The current Gauss–Seidel in-place order converges faster per pass and has a slight row-major bias. The Jacobi form needs more passes for the same settling (the existing 0.2 sharing factor will need checking) and will not match the TypeScript bit for bit.
- Acceptance is therefore **statistical**:
  - equal total volume;
  - the same final repose angles (34° loose, 11° mud) within tolerance;
  - heap shapes compared against the TypeScript on scripted digs (§11).
- The same flux form also works on the CPU, so the CPU/GPU choice in §6 is about speed, not rules.

The **grains** stay a PBD particle solver (its GPU version is Jacobi, as `grainsGpu.ts` already does). The **water** stays virtual pipes.

---

## 9. Recommended memory architecture

### 9.1 Terrain (2,049² vertices = 4.2 M)

Today: 6 × f32 + 5 × u8 per vertex ≈ 29 B → **122 MB** on the CPU, plus 34 MB of shading caches.

Proposed layout (structure of arrays, one buffer per field, chunk-tiled 64 × 64 for locality):

| Field | Today | Proposed | Why it is safe |
|---|---|---|---|
| `soil`, `loose` | f32 | **f32** (unchanged) | Slumping thresholds are 2 mm. Quantising would change behaviour |
| `rock` | f32 | f32 at first; u16 at 2 mm only if tests show no difference | Changes only by deep digging |
| `bed` (original rock level) | f32 | u16 relative or recomputed from map generation | Read-only after generation |
| `fresh` | f32 | **u8** | A fading tint |
| `water` mirror per vertex | f32 | **removed**: read from the water simulation | Duplicate state |
| `disturbed`, `pressed`, `paved`, `pavedK`, `sand` | u8 ×5 | packed into one u32 + one u8 | Same values |
| Shading caches | 2 × f32 | **removed**: computed in shaders | Derived data |

Estimate: about **14 B per vertex, ≈ 60 MB** instead of 156 MB, with identical physics fields. This is to be confirmed by measurement in Phase 5.

### 9.2 GPU memory

| Resource | Size (estimate) |
|---|---|
| Terrain heights for rendering (rock+soil+loose sum, or 3 layers) | 17–50 MB |
| Terrain state for shading (packed) | 17–21 MB |
| Water at 0.25 m: depth, bed, 4 outflows | 6 × 16.8 MB ≈ 100 MB at f32. **No ping-pong buffers are needed**: the flux pass reads depths and writes flows, then the depth pass reads flows and writes depths. Outflows in f16 if tests allow (≈ 67 MB) |
| Grains (32,768 at 64 B + hash) | ≈ 3 MB |
| Readback rings (water summary band, grain events) | < 2 MB |
| Models and textures | to be measured (17 GLBs) |

**Rules:**
- All simulation resources are created at load and reused. There is no per-frame allocation.
- Uploads go through a persistent ring buffer.
- The CPU copy of water is only the 0.5 m summary that game logic needs.

---

## 10. Expected migration difficulties

1. **Scope.** This is a port of a whole game, not just a simulation: 23,700 lines of TypeScript; three.js rendering with custom shaders, shadows and outlines; 17 rigged models; 15 machine controllers; audio; UI, menus, HUD and welcome page. Phases 2–3 are small. **Phases 4 and 6 are several months of work.** The browser game stays the reference throughout.
2. **Physics fidelity.** Machine feel depends on Rapier and its JS-side controllers. Keeping Rapier (§7.2) is what makes "preserve gameplay" achievable.
3. **Same-step terrain reads.** Physics, cuts and grains read the ground every step. Any GPU-authoritative terrain introduces latency that must be shown not to change behaviour.
4. **Grain logic on the GPU.** Moving membership, settling and baking into compute is required to stop per-step full readback. It is new code with only statistical equivalence to the current logic.
5. **Bit-exactness is lost** wherever a Gauss–Seidel order becomes Jacobi (slumping, grains). The test suite must judge equivalence by physical measures (§11).
6. **Development environment.**
   - This session runs on Linux with no GPU and no Windows. I can write and build the C++ with **GitHub Actions on Windows runners** (as the EXE is built today).
   - I can run compute tests there on **WARP**, Microsoft's software D3D12 device, for correctness.
   - **Real performance numbers can only come from your PC** (and your friend's Ryzen 5 3400G). Every performance claim will wait for those reports.
7. **No save/load exists.** The brief lists save/load as a CPU task and a Phase 7 check. Building it is a new feature; I will not add it without your approval.
8. **Two migrations at once.** The Rust migration (Stage 4 of `docs/ENGINE_MIGRATION.md`) is in progress for the browser game. Running both doubles the work. See the decision at the end.
9. **Steam.** Steamworks SDK integration, depots and builds need your Steam partner account. That is out of my reach until you set it up.

---

## 11. Proposed benchmarking methodology

### 11.1 Scenarios: the same ones in both builds

Reuse the browser's scripted scenarios (`src/bench.ts`), re-implemented in the native build with identical input scripts:

| Scenario | What |
|---|---|
| `idle` | Map at rest |
| `dig`, `dozer`, `haul` | Excavator cycle, dozer pushing a heap, transporter with the loader on its deck |
| `water` | River bank cut by a 30 m trench |
| `grains-3k` … `grains-24k` | Grains poured to hold 3k–24k in play |

Added for the native engine:
- **Scale series:** water and slumping on 512 m, 1 km and 2 km maps; grain counts up to 128k on the GPU.
- **Block-size series** for slumping and water activity: 32², 64², 128² (the brief's list).
- **Sleep series:** many separate small edits against one large edit (tests the active-block lists).

### 11.2 Metrics (the overlay and the saved JSON report)

- **Frames:** FPS, average frame time, 1 % low.
- **Simulation:** simulation ms per step (CPU, per system), simulation passes per frame.
- **GPU:** GPU ms per pass, from D3D12 timestamp queries.
- **CPU and GPU utilisation:**
  - CPU utilisation from `GetProcessTimes`;
  - GPU utilisation from D3DKMT/PDH GPU engine counters where available, otherwise marked unavailable;
  - VRAM via `IDXGIAdapter3::QueryVideoMemoryInfo`.
- **Memory:** RAM working set.
- **Activity:** active / sleeping block counts, total and active cell counts, grains in play.

### 11.3 Correctness and regression tests (every commit, CI)

- **CPU ports:** bit-for-bit against the TypeScript where the order is kept, as done for the Rust core. Golden data comes from running `waterCore.ts` and `Terrain.relax` headless in Node.
- **GPU ports (on WARP in CI):**
  - **Conservation:** total soil volume and total water volume, to float tolerance.
  - **Repose:** after scripted dumps, the maximum stable slope is 34° ± tolerance for loose soil and 11° for mud.
  - **No loss or duplication:** the grain count matches the spawned count minus the baked count.
  - **Symmetry:** a heap dumped on flat ground stays symmetric, which checks for no directional bias.
- **Visual:** reference screenshots of fixed camera views against the browser build, reviewed by eye. Pixel equality is not expected.

### 11.4 Comparison with the browser build

Same machine, same scenarios: the browser report (`?bench=all`) against the native report. No performance improvement is claimed without both numbers.

---

## 12. Proposed phase plan (adapted to this repository)

| Phase | Deliverable | Verifiable here? |
|---|---|---|
| 2. Foundation | `native/` directory (CMake, SDL3, D3D12 device, swap chain, a compute + draw test, DXC shader build, ImGui, Tracy). Windows CI build; WARP compute test in CI. SDL3 GPU vs D3D12 evaluation written up | Builds and WARP tests in CI; **running it is up to you** |
| 3. GPU prototype | The real models, not falling sand: (a) water virtual pipes in HLSL with active tiles; (b) flux-form slumping on the GPU and multithreaded on the CPU; benchmarked against each other and against the TypeScript (block sizes 32/64/128) | Correctness on WARP; speed on your PC |
| 4. Simulation migration | Terrain layers and edits, grains (GPU, plus `dirt_core` CPU path), Rapier native via a C-ABI crate, map generation | Same |
| 5. Optimisation | Memory layout (§9), scheduling, readback, chunking | Your PC |
| 6. Game integration | Machines, models, rendering look, audio, UI, menus, HUD | Your PC |
| 7. Validation | Correctness suite, performance comparison, GPU compatibility (NVIDIA, AMD incl. 3400G iGPU, Intel), packaging | Your PC and other machines |

Each phase is on its own branch, merged when it builds and passes its tests. The browser game on `main` is not touched by Phases 2–5.

---

## 13. Decisions needed before Phase 2

1. **Approval to start Phase 2.**
2. **Rust in the native build:** keep Rapier and `dirt_core` as Rust static libraries (recommended, §7.2), or rewrite in C++ (physics re-tuning, much longer)?
3. **The browser Rust migration:**
   - **pause** its Stage 4.3+ (recommended, so effort goes to the native engine, with `dirt_core` shared by both);
   - or continue both.
4. **New features the brief implies but the game lacks**: fire, heat, gas, reactions, explosions; world save/load. Leave out (recommended, per "do not invent features"), or approve as separate work later?
