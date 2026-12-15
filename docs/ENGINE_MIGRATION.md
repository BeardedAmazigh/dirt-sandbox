# Dirt Sandbox: Hybrid Rust Engine Migration

Technical migration document. Each stage adds a section here; earlier sections are kept as written.

| Stage | Status |
|---|---|
| 1. Source audit | **Done** (this document, 2026-12-15) |
| 2. Performance baseline | Waiting for approval |
| 3. Rust core | Not started |
| 4. Progressive migration | Not started |
| 5. Optimization | Not started |
| 6. Final validation | Not started |

---

## Stage 1: Source audit

### 1.0 How this audit was done

- I read the whole `src/` tree (≈22,500 lines of TypeScript in 60 files), the Vite config, the two GitHub workflows and the Electron shell in `desktop/`.
- I measured three things on the current `main` (commit 3017400) to check what the code suggests:
  1. A **main-thread CPU profile** (Chrome DevTools Protocol sampling profiler, 0.2 ms interval) over 900 fixed physics steps: idle, then a scripted excavator dig, curl, swing and dump cycle.
  2. **Resident memory** of the browser processes with 1 and with 6 soil threads.
  3. Earlier measurements from this project (the multi-core soil change and the Ryzen 5 3400G work), quoted where they apply.
- **Limits of these numbers.** The test machine is a 4-core cloud container with **software rendering** (SwiftShader). CPU-side simulation timings are meaningful there. GPU and frame-rate numbers are not: real FPS, 1% lows and GPU time must come from real hardware in Stage 2. Treat every number below as indicative until Stage 2 repeats it under controlled scenarios.

### 1.1 What the game is, technically

It is not a falling-sand particle game. It is a **3D construction sandbox** in which:

- **The ground is a heightfield**, not particles: 2048 × 2048 cells of 0.25 m (512 m × 512 m, 4.2 M vertices), each vertex holding three material layers (rock, compact soil, loose soil) plus per-vertex state (disturbed, fresh, pressed, paved, sand, wetness). Loose soil slumps to its angle of repose by a relaxation pass over dirty blocks.
- **Particles (grains) exist only where earth is moving**: in and around buckets and blades, pouring from a dumping bucket or truck. Earth cut from the heightfield becomes grains; grains that come to rest are baked back into the heightfield. Volume is conserved. Typical counts are 0–6,000 on the CPU and up to 32,768 on the GPU.
- **Water is a separate grid simulation**: a shallow-water "virtual pipe" model at 0.5 m (CPU) or 0.25 m (GPU).
- **Machines and loose objects are rigid bodies** in Rapier: 15 machines, about 190 boulders, up to 160 stones, trees, logs, props.

So the "particle engine" the migration brief describes corresponds to the **soil grain solver**. It is one of four simulations, and not the biggest CPU consumer (see 1.4).

### 1.2 Languages, frameworks, build and hosting

| Area | What is used |
|---|---|
| Language | TypeScript, ES2022, built by Vite 8 |
| Rendering | three.js 0.187, `WebGLRenderer` (WebGL2). Custom shaders for terrain, water, grass and outlines. Instancing for grains, clods, rocks, grass and trees |
| Rigid-body physics | **Rapier 0.21** (`@dimforge/rapier3d-compat`): **Rust compiled to WebAssembly**, single-threaded, non-SIMD build |
| GPU compute | WebGPU compute shaders for the optional grain solver (`src/gpu/grainsGpu.ts`). WebGL2 render-to-texture for the optional GPU water (`src/gpu/waterGpu.ts`) |
| Threads | Web Workers with `postMessage` and transferable buffers. **No `SharedArrayBuffer`, no `Atomics`, no WebAssembly threads anywhere** |
| Audio | Web Audio (`src/audio.ts`), sample-based |
| Persistence | `localStorage` for settings, key layout and solver choice only. **There is no world save/load system** |
| Browser hosting | (1) the claude.ai artifact: a sandboxed cross-origin iframe; (2) GitHub Pages (`.github/workflows/pages.yml`) |
| Desktop | **Electron** (`desktop/main.cjs`), NSIS installer built by `.github/workflows/desktop.yml`. It serves the game over an `app://` protocol **with COOP/COEP headers, so it is already cross-origin isolated** (`SharedArrayBuffer` is available but nothing uses it) |

### 1.3 Simulation architecture as it is now

#### Main loop (`src/main.ts`)

- `requestAnimationFrame` drives a **fixed 60 Hz physics step** with an accumulator.
- At most **2 steps per frame**. When the CPU can't keep up, the simulation **runs in slow motion** instead of catching up. So simulation speed is *not* independent of FPS on slow machines.
- There is **no interpolation** between physics states. Bodies are drawn at their latest step pose, so on 120/144 Hz screens some frames repeat the previous pose (judder).

#### What `physicsStep()` runs, in order, all on the main thread

1. Input; machine selection.
2. `transporter.updateCarried`.
3. For each awake machine, `m.step()`: drive model, tyre or track contacts (Rapier ray casts from JS, several per wheel or roller), hydraulics, and bucket cuts (`Bucket.excavate`, `Terrain.bladeCut`).
4. `grains.step()`: the main-thread side of the soil solver.
   - Pack the step (bucket and bed poses, edits) for the solver backend.
   - Apply the newest snapshot.
   - Judge which grains are in a bucket or at rest, and bake resting grains into the heightfield.
5. `world.step(events, hooks)`: **Rapier** (WASM), with JS contact-filter hooks for trees.
6. `boulders.surface`, `forest.step`, `props.step`.
7. `terrain.relax(4)`: angle-of-repose slumping over dirty 32 × 32 blocks.
8. `sleeper.step`: puts calm bodies to sleep, sooner than Rapier would.

#### Per frame (not per step)

- Terrain chunk rebuilds (`terrain.update`, 64-cell chunks, 4 levels of detail).
- Traces, grass, rubble, river.
- Instance matrices for boulders, props and grains (`grains.sync` writes 16 floats per grain).
- Machine visuals, water view, camera, audio, HUD.
- `renderer.render`.

#### Soil grains (`src/granular.ts`, `src/sim/*`)

Three interchangeable backends behind `GrainBackend`, switchable while running:

| Backend | Where | Capacity | Notes |
|---|---|---|---|
| `cpu` (default) | Worker pool: `navigator.hardwareConcurrency − 2` threads (`− 1` on desktop), at most 16 (32 desktop) | 3,000 grains per thread, held down further by measured speed | Message passing only |
| `gpu` | WebGPU compute | 32,768 | Jacobi contacts with over-relaxation |
| `main` | The game's own thread | 3,400 | The original solver, kept as a fallback |

- **Solver:** position-based dynamics (PBD).
  - 2 substeps × 4 iterations per step, radius 0.08 m.
  - Coulomb static/kinetic friction against soil, steel and ground.
  - Bucket shapes are 2D distance fields measured from the mesh. Truck beds are heightfields of their own.
- **Data layout is already Structure-of-Arrays**: `Float32Array` x/p/v, `Uint8Array` flags, `Int32Array` hash chains. No per-grain objects.
- **Spatial partitioning already exists**: a uniform spatial hash with cell size 2R + 0.03 m.
  - The worker slab (`grainSlab.ts`) uses a counting sort into 32,768 buckets and a half-stencil of 13 neighbour cells, so each pair is found once.
  - Contact pairs are gathered once per substep and solved every iteration.
- **Multithreading (`grainWorker.ts`):**
  - Thread 0 owns every grain.
  - Each step it cuts the grains into slabs along the axis of widest spread, balanced by count.
  - Each slab receives ghost copies of neighbouring grains within reach.
  - After **every iteration** the threads exchange halo positions through direct `MessagePort`s between each pair.
  - Thread 0 gathers the slabs and posts positions and velocities (8 floats per grain) to the game. The game uses them one or more steps later and never waits.
  - Gauss–Seidel inside a slab; each side moves its own grain by half across slab edges.
- **Scaling (measured earlier, solver threads only, 12,000 grains):** 19.9 ms/step on 1 thread, 13.6 on 2, 12.5 on 3. Halo traffic limits the gain.
- **Determinism:** not deterministic across thread counts. The slab cut changes the contact order across edges.

#### Water (`src/water.ts`, `src/sim/waterCore.ts`, `src/sim/waterWorker.ts`)

- Shallow-water virtual-pipe model on 1024 × 1024 cells of 0.5 m, a fixed 30 Hz tick, only in awake 16 × 16 tiles.
- Runs on **its own worker** (CPU path) or on the GPU (WebGL2, 0.25 m).
- The main thread keeps a full mirror of the grid for rendering, foam and contact queries.
- The terrain bed is sent to the worker as dirty rectangles.

#### Rigid bodies

- Rapier world, fixed 1/60 s.
- 15 machines, each with their own JS controller (`chassis.ts`, `crawler.ts`, `excavator.ts`, …); boulders, stones, trees with breakable trunks, props.
- The terrain collider is 32 × 32 Rapier heightfield tiles of 64 cells, rebuilt when dug.
- `src/sleeper.ts` puts resting bodies to sleep: this is what fixed the 3400G problem.

### 1.4 Where the CPU time goes (measured)

Main thread, fixed steps only (no rendering), 4-core container, 2 soil threads. Shares are of sampled main-thread time:

| Scenario | ms / step | Grains | Rapier (WASM + JS glue + crossings) | `granular.ts` (main side) | `terrain.ts` | three.js math | Machine code |
|---|---|---|---|---|---|---|---|
| Idle, 2 s after load | 5.0–5.4 | 0 | **≈ 66 %** (49–51 + 13 + 4) | 4–5 % | 1 % | 4–5 % | 5–6 % |
| Digging | 6.4–7.0 | 4,450 | **≈ 57 %** | 12–13 % | 3–4 % | 6–7 % | 2–3 % |
| Curling a full bucket | 9.2 | 6,000 | **≈ 48 %** | 20 % | 7 % | 6 % | 2 % |
| Swing and dump | 11.7 | 6,000 | ≈ 39 % | **34 %** | 8 % | 6 % | 2 % |
| Digging again | 10.1 | 6,000 | ≈ 48 % | 21 % | 10 % | 6 % | 2 % |

"(program)" (engine-internal time) took the remaining 5–11 % and is not split out.

**Findings**

1. **The largest single CPU consumer is Rapier, which is already Rust.**
   - The game's only WebAssembly module took 29–51 % of main-thread step time.
   - Its JS bindings took another 8–13 %, and JS↔WASM crossings 2–4 %.
   - The crossings come from ray casts per wheel and roller, contact-filter hooks, and body reads and writes from the machine controllers.
   - Rewriting the *particles* in Rust does not touch this cost.
2. **The soil solver proper is already off the main thread** (CPU path). Its main-thread remainder (`granular.ts`) is bookkeeping that grows with grain count: packing, snapshot application, bucket membership, settling and baking into the terrain, cutting. That reached about 4 ms per step while dumping.
3. **Terrain kernels** (`relax`, `bladeCut`, `excavate`'s heightfield edits, collider tile rebuilds) took up to 10 % during digging.
4. **Rendering cost could not be measured here** (software GL). On the 3400G the earlier fix showed the frame was CPU-bound. Real-GPU timing is a Stage 2 item.
5. With two steps per frame allowed, **any step over about 8 ms already drops a 60 Hz display into slow motion**. The 6,000-grain dump case (11.7 ms on this machine) does.

**Single- or multithreaded?** Partly multithreaded:

- The soil grains (CPU path) run on 1–16 worker threads, and the water on 1 worker.
- Everything else runs on the **single main thread**: Rapier, machines, terrain editing and relaxation, grain bookkeeping, rendering preparation.
- Rapier's WASM build cannot use threads in the browser.

### 1.5 Where the RAM goes

Measured: browser renderer process RSS 786 MB with 1 soil thread, **1,020 MB with 6** (+47 MB per extra thread). Main-thread JS heap ≈ 470 MB. The GPU process took ≈ 380 MB with software GL; this is not representative of a real GPU.

From the source (sizes at 2049² = 4.2 M vertices; F32 = 16.8 MB, U8 = 4.2 MB):

| Owner | Arrays | Size |
|---|---|---|
| Terrain layers and state (`terrain.ts`) | 6 × F32 (rock, bed, soil, loose, fresh, water) + 5 × U8 | **≈ 122 MB** |
| Terrain shading caches (`patchCache`, `dryCacheA`) | 2 × F32 | 34 MB |
| **Each soil worker's private copy of the ground heights** (`grainsWorker.ts`) | 1 × F32 per thread, plus the main thread's copy | **16.8 MB × (threads + 1)**. Measured all-in at 47 MB per thread with the worker's own heap and buffers. **On a 16-thread CPU (14 soil threads) that is ≈ 650 MB** |
| Water grid, CPU path: main-thread mirror and worker copy (`waterCore.ts`, `water.ts`) | about 9 × F32 + 2 × U8 at 1024², twice, plus 3 × F32 summaries | ≈ 95 MB |
| Rapier heightfield tiles (WASM heap) | 32 × 32 tiles × 65² heights | ≈ 17 MB plus bodies and broad-phase |
| Grain arrays (`granular.ts`) | sized for 32,768 grains | ≈ 3 MB (small) |
| Render geometry, models, textures | terrain chunks with LOD, 16 GLB models (~1–2 MB each, decoded larger), shadow maps | GPU memory, not measured here |

**Findings**

1. The biggest *avoidable* RAM cost is **one full copy of the 512 m map's heights in every soil thread**. Grains only ever exist within a few metres of a bucket, so each thread needs a small window of the ground, not the map.
2. The **water grid is held twice** (main-thread mirror and worker).
3. The terrain arrays are large but they *are* the world. They can be shrunk only by changing representation (tiles, half precision), which risks behaviour changes and must be justified by measurement first.
4. **No per-frame garbage from particles:** grain storage is preallocated, and per-step messages use transferable buffers. Some small allocations remain: `slice()` of step data and snapshot arrays every step, and `new THREE.Vector3` in machine code. These cause GC pressure, not RAM growth.

### 1.6 Duplicate simulation state (relevant to "one authoritative state")

- **Ground heights:** the terrain (main thread), plus a copy per soil worker, plus Rapier's collider tiles, plus the water bed (main and worker). These are kept in step by dirty-rectangle messages.
- **Grains:** authoritative in soil thread 0. The main thread holds a snapshot one or more steps old.
- **Water:** authoritative in the worker (or GPU). The main thread holds a mirror.

The copies exist because the browser build cannot share memory (see 1.8). They are *copies*, not *competing* states: one owner writes, the others read.

### 1.7 What should move to Rust, what should stay in JavaScript

**Move to Rust (one shared crate, compiled to WASM now and native later), in this order of expected benefit**

| Component | Today | Why |
|---|---|---|
| **Grain solver kernel**: slab solve, spatial hash, contacts, buckets, beds, ground (`sim/grainSlab.ts`) | JS in workers | Hot inner loops over SoA arrays. It is the per-thread kernel, self-contained (≈410 lines, no imports beyond the layout) and has an exact JS reference to compare against. Rust with WASM `simd128` should beat V8 JIT here, **but by how much is unknown: Stage 3 must benchmark it before anything else moves** |
| **Slab coordinator**: splitting, halo packing (`sim/grainWorker.ts`) | JS thread 0 | Moves with the kernel. Fewer copies once both sides are Rust |
| **Ground window for the soil threads** | full map per thread | The largest RAM saving (1.5). Can be done in JS too, but belongs to the new core |
| **Grain bookkeeping on the main thread**: settle, bake, membership, `excavate`'s grain side (`granular.ts`) | JS main thread | Up to 34 % of the main-thread step when dumping |
| **Terrain kernels**: `relax`, `bladeCut`, heightfield cuts, collider tile packing (`terrain.ts`) | JS main thread | Up to 10 %. Rust owning the terrain layers in WASM memory lets the renderer read them through `Float32Array` views (zero copy) |
| **Water core** (`sim/waterCore.ts`) | JS worker | Already off-thread and cheap when still. Migrate only if Stage 2 shows it matters (river breaches, flooding) |

**Keep in JavaScript**

- UI, menus, HUD, welcome screen, input and key layouts, camera, audio, settings, asset loading.
- **three.js rendering** (see 1.9).
- **Machine controllers** (`excavator.ts`, `chassis.ts`, `crawler.ts`, …):
  - Thousands of lines of tuned behaviour, written against Rapier's JS API.
  - They took 2–6 % of the step.
  - Rewriting them in Rust is a redesign risk with little gain.
  - The gain lies in fewer JS↔WASM crossings (batched ray casts), not in the language.
- **Rapier stays Rapier.** It is already Rust. Options, all needing measurement:
  1. its SIMD build (`@dimforge/rapier3d-simd-compat`);
  2. fewer crossings;
  3. more sleeping and cheaper colliders;
  4. eventually, running the whole fixed step in a dedicated simulation worker (see 1.10).

### 1.8 WebAssembly multithreading on the current hosts

| Host | Cross-origin isolated? | `SharedArrayBuffer` / WASM threads | Consequence |
|---|---|---|---|
| **claude.ai artifact** | No: sandboxed cross-origin iframe, and the page cannot set headers | **Not available** | Message-passing workers only |
| **GitHub Pages** | No: Pages cannot set COOP/COEP headers | **Not available natively** | The `coi-serviceworker` workaround re-serves the page with the headers from a service worker. It costs a reload on first visit, every cross-origin resource needs CORP/CORS, and it fails where service workers can't register (some private modes, sandboxed frames). Usable as an opt-in, not something to depend on |
| **Electron desktop** | **Yes**: `app://` protocol with COOP/COEP (`desktop/main.cjs`) | **Available today** (unused) | Can run true shared-memory WASM threads |

**Technical consequences for the Rust core**

1. **Browser build (artifact, Pages):**
   - One **independent WASM instance per worker**, each with its own linear memory. The module is compiled once and the `WebAssembly.Module` is posted to the workers.
   - Data moves by transferable buffers. This is today's architecture with the JS kernel swapped for Rust.
   - It is multithreaded only in the sense the game already is: separate workers, no shared memory. I will not describe it as "WASM threads".
2. **WASM SIMD (`simd128`)** needs no isolation and runs in all current browsers (Chrome/Edge 91+, Firefox 89+, Safari 16.4+). Ship a non-SIMD build only if Stage 2 finds users on older browsers.
3. **True WASM threads** (`wasm-bindgen-rayon`, shared memory, `Atomics`):
   - They need cross-origin isolation and a nightly toolchain with `build-std` (atomics, bulk-memory).
   - They are usable in Electron now and on Pages with the service-worker workaround, **never inside the claude.ai artifact**.
   - So the shared-memory path must be an *addition* behind feature detection (`crossOriginIsolated`), never the only path.
4. **Without isolation, `performance.now()` is coarsened** (≈100 µs in Chrome, 1 ms in some browsers). In-browser per-step profiling needs averaging over many steps.
5. **Linear memory** only grows, up to 4 GB (wasm32). Preallocating pools at startup avoids growth stalls.
6. **Rapier cannot use its `parallel` (Rayon) feature in any browser build here.** Its WASM build is single-threaded.

### 1.9 Should the rendering system be preserved?

**Yes.**

- three.js/WebGL2 already instances the high-count objects (grains, clods, rocks, grass, trees) and uses chunked LOD terrain.
- Automatic resolution scaling and quality levels already exist, from the 3400G work.
- On the evidence so far the frame is CPU-bound, not GPU-bound.

Two small, measurable improvements fit the brief:

1. **Compact grain instance data.** Write position + quaternion + scale (8 floats) into an `InstancedBufferAttribute` read by a custom vertex shader, instead of a full 4×4 matrix per grain (16 floats) composed in JS every frame. Once Rust owns the grains, this buffer can be a view straight into WASM memory.
2. **Render interpolation** between the last two physics states (see 1.10).

WebGPU rendering is not justified by any measurement here.

### 1.10 Recommended target architecture

```
 Main thread (JS)                         Soil workers (1..N)               Water worker
 ───────────────────────────────          ─────────────────────────         ─────────────
 UI · input · camera · audio              dirt_core (Rust → WASM)           waterCore (JS,
 three.js renderer (unchanged)            · grain SoA store + pools          Rust later if
 machine controllers (JS)                 · spatial hash (counting sort)     measured)
 Rapier world (Rust → WASM, 1 thread)     · PBD contacts, buckets, beds
 dirt_core instance (Rust → WASM):        · ground window (local tiles)
 · terrain layers (authoritative)         ◄── step input, edits (transfer)
 · relax / cut / blade kernels            ──► grain snapshot (transfer)
 · grain bookkeeping
 renderer reads terrain + grain
 buffers as views into WASM memory
```

- **One Rust crate (`dirt_core`)** owns the soil world (terrain layers, grains, beds). It is compiled to:
  - **WASM**, for the browser (per-worker instances, message passing) and for Electron (shared memory and `wasm-bindgen-rayon` when `crossOriginIsolated`);
  - **native**, later (Rayon), with the same physics code.
- **Thin bridges:**
  - `wasm_bridge`: `wasm-bindgen`, raw pointers and lengths into linear memory, no per-grain JS objects.
  - `native_bridge`: added later, not built now.
- **Rapier stays the rigid-body owner**, with fewer JS crossings.
- **Fixed-step scheduler** with render interpolation and a bounded catch-up policy that keeps simulation speed constant when the machine can carry it, plus an explicit, visible fallback when it cannot. The current silent slow motion is the behaviour to fix.
- **Later option, only if Stage 2 shows the main thread is still the limit:** move the *whole* fixed step (Rapier + machine controllers + `dirt_core`) into one simulation worker and leave the main thread only rendering and input. This is the biggest possible FPS-stability gain and the biggest refactor, because every machine reads Rapier synchronously and drives three.js objects. It needs its own decision.

**On a native Windows/Steam build**

- **Electron** already ships. It is cross-origin isolated, so the WASM-threads path gives desktop users shared-memory multithreading without a separate native engine.
- **Tauri** uses the system WebView2 on Windows (Chromium-based) with a native Rust backend. It is lighter, but running the simulation *natively* in Tauri's Rust side while rendering in the WebView means sending the render state across IPC every frame. That contradicts the "no full particle copy per frame" rule.
- A true native build therefore means either WASM in the WebView (as Electron does now) or a **native renderer** (e.g. `wgpu`), which is a rendering migration.
- **Recommendation:** keep `dirt_core` free of browser dependencies (std only, `cfg` features for `wasm`/`rayon`), so native compilation stays a build target, and decide on the native shell later with measurements.

### 1.11 Migration plan (concrete, file by file)

Each step is its own commit, keeps the game working, and keeps the JS path selectable (`?core=js` / `?core=rust`) until the Rust path is validated.

#### Stage 2: Baseline (next, needs approval)

1. Add a benchmark mode `?bench=<scenario>`:
   - fixed inputs through the existing `overrideInput`/`stepFixed` test hooks;
   - fixed spawn, settle time and duration;
   - a report the page prints, so you or your friend can paste it back.
2. Scenarios:
   - idle (settled 30 s);
   - excavator dig cycle;
   - loader into a truck and dump;
   - dozer push with blade heap;
   - river breach (water);
   - grain stress at 3k / 6k / 12k / 24k grains;
   - transporter hauling a machine.
3. Instrumentation (`performance.now` sections in `physicsStep`, plus the workers' existing `stats`):
   - per-subsystem ms/step: machines, grain main side, Rapier, trees/props, relax, sleeper;
   - worker solve, halo and gather times;
   - frame time average and 1 % low;
   - GPU time via `EXT_disjoint_timer_query_webgl2` where offered;
   - JS heap and worker count;
   - grain count.
4. Runs:
   - this container (CPU side only);
   - **your PC and the Ryzen 5 3400G** in a normal browser, for real FPS, GPU time and memory;
   - the Electron EXE.
5. Deliverable: a baseline table in this document. No game behaviour changes.

#### Stage 3: Rust core, first slice

1. `engine/` Cargo workspace with:
   - `dirt_core`, modules `grain_store` (SoA, pools), `spatial_grid`, `grain_solver`, `ground` (ground window), `memory` (scratch arenas);
   - `dirt_wasm` (wasm-bindgen bridge).
   - Build with `wasm-pack`/`wasm-bindgen` into `src/wasm/`, wired into Vite. A CI step builds it for Pages and the desktop installer.
2. Port `grainSlab.ts` 1:1 (same passes, same constants) to `grain_solver`.
3. `grainWorker.ts` calls the WASM slab when `?core=rust`. JS remains the default.
4. Validation:
   - the same recorded slab inputs run in JS and Rust, with positions and velocities compared after N steps;
   - pile statistics (neighbours per grain, repose angle, volume conservation);
   - the existing dig, dump, haul and water scenarios.
5. **Decision gate:** keep going only if Rust is clearly faster (target ≥ 1.3× per thread with `simd128`) at equal results. If not, stop and report: the measured bottleneck is then elsewhere (Rapier), and the plan shifts there.

#### Stage 4: Progressive migration (one commit each, each benchmarked)

1. Coordinator (slab split, halo pack, gather) into Rust.
2. **Ground window** instead of a full map copy per thread (expected ≈ 40 MB less RAM per soil thread).
3. Grain bookkeeping from `granular.ts` (settle, bake, membership) into the main-thread `dirt_core` instance.
4. Terrain layers move into WASM memory. `relax`, cuts and blade run in Rust; the renderer and Rapier tile builder read views.
5. Water core, if Stage 2 justified it.

#### Stage 5: Optimization (driven by the Stage 2/4 profiles)

1. Shared-memory path when `crossOriginIsolated` (Electron now; Pages as an opt-in), replacing halo messages with shared buffers and `wasm-bindgen-rayon`.
2. Cell-sorted grain order for cache locality; persistent pair lists; SIMD contact batches.
3. Rapier:
   - try the SIMD build;
   - batch the wheel and roller ray casts into one call per machine;
   - cut hook crossings.
4. Render interpolation and the compact grain instance buffer.
5. GPU compute (the existing WebGPU solver) is kept as an option and compared against the Rust CPU path at equal grain counts.

#### Stage 6: Final validation

- Every machine, material and interaction checked against the Stage 2 scenarios.
- Simulation speed constant across frame rates.
- RAM within budget.
- Browser, Pages and Electron all working.
- `cargo build` of `dirt_core` for a native target in CI, so native compilation stays possible.

### 1.12 Known limitations of this audit

- CPU numbers come from a 4-core container, and GPU/FPS numbers are not available here. Stage 2 fixes this with real-hardware runs.
- The idle profile was taken 2 s after load, before every body had settled. Stage 2 settles for 30 s.
- The worker-side solver times are from the earlier multi-core work, not re-measured today.
