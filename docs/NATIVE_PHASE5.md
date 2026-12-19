# Native engine, Phase 5: optimisation

Phase 5 of the plan in `NATIVE_ENGINE_AUDIT.md` §12: memory layout (§9), scheduling (§7.4), readback and
chunking. The plan marks it **"Your PC"**: this phase is judged by measurements on real hardware, and
the CI runners (WARP, a software GPU) can only show that the measuring works and that nothing changed
behaviour. The browser game on `main` is untouched.

Status levels as before: **builds**, **correct** (CI), **faster** (only real-hardware numbers can say).

| Step | Branch | Content |
|---|---|---|
| 5.1 | `native/phase5-measure` | Run measurements: the metrics of §11.2 in the overlay, the JSON report and a per-frame CSV |
| 5.2 | `native/phase5-measure` | Memory by part: CPU terrain store, GPU water, ground mirror, grains, view |
| 5.3 | `native/phase5-measure` | GPU water in place: one state and one flux buffer instead of two of each (−96 MB, same results bit for bit) |
| 5.4 | `native/phase5-measure` | GPU water in tiles: only the 16 × 16-cell tiles that can change are worked (same results bit for bit) |

## Where Phase 5 starts

Several §7.4 and §9 items were already done in earlier phases, so they are not repeated here:

| Item | Where it is done |
|---|---|
| Terrain memory reduction (§9.1) | 3.3: `CompactStore`, 29 → about 19 bytes a vertex, with regression tests first (requirement 5) |
| Fixed 60 Hz steps, 30 Hz water, decoupled from rendering | 4.4: `sim::World::frame`, `WorldGpu::record` |
| Frames in flight with a fence each | Phase 2: `gpu::FrameRing` (the CPU waits only when a full ring ahead) |
| Readbacks into rings, collected frames later, never waited on | 3.2 (water bands), 4.3b (grains, six slots) |
| Activity: only changed blocks worked | 3.1 (slumping block lists, GPU indirect dispatch), 3.2 (water tiles) |
| All simulation resources made at load, uploads through persistent buffers | 3.2, 4.3b, 4.4 |

What was missing was a way to **measure** the result on your machine. Without it, nothing in this phase
could be chosen or confirmed, so 5.1 comes first.

## 5.1 Run measurements

`src/core/metrics.{hpp,cpp}` (portable, tested on Linux by `tests/metrics_tests.cpp`):

- `core::Series`: the samples of one quantity over a run. Summary: count, mean, minimum, median, 99th
  percentile (nearest rank), maximum, and the mean of the slowest 1 % of samples.
- `core::ProcessSampler`: the process's CPU time (user and kernel, all threads) against wall time, and
  its resident memory now and at peak. On Windows: `GetProcessTimes`, `GetProcessMemoryInfo`.

`src/app/gpu_usage.{hpp,cpp}` (Windows): how busy the GPU is with this process, from the "GPU Engine"
performance counters (what Task Manager shows). Each engine type's utilisation is summed over this
process's instances, and the busiest type is taken. Where the counters do not exist, the report says
`"available": false`.

The app now measures every frame after a warm-up (`--warmup N`, default 60 frames: loading, first
uploads, shader caches):

| Measure | Source |
|---|---|
| Frame time, FPS (average, 1 % low) | Wall time between frames, **measured in every mode**: smoke runs keep their fixed 1/60 s simulation step but now report real frame times |
| CPU frame time | The CPU's work for a frame, present included |
| World time | `sim::World::frame` (all fixed steps of the frame and the colliders) |
| Per step: scene, grains, Rapier, slumping | New running totals in `sim::World::Stats`; a frame's steps are the difference of two readings. The step itself is unchanged |
| GPU total and per pass | D3D12 timestamp queries (water + ground, world view, blit + overlay) |
| CPU use | Process CPU time ÷ (wall time × logical processors) |
| RAM | Working set and peak; the terrain store's own size |
| GPU busy | Performance counters, twice a second |
| VRAM | Peak of `QueryVideoMemoryInfo` (local and shared) |

"1 % low" is the FPS of the mean of the slowest 1 % of frames; the report also gives the FPS of the 99th
percentile frame.

Outputs:
- the overlay's new "Run" line: average FPS, 1 % low, CPU %, RAM, GPU busy;
- the JSON report's new `"run"` section (each quantity's full summary);
- `--trace FILE.csv`: one row per measured frame (frame, wall ms, CPU ms, world ms, steps, GPU ms, GPU
  busy %, grains).

The smoke test now also checks that the measurements were taken: 240 frames measured of 300, a frame
summary, GPU times, process CPU time, a working set, step times.

### CI result (WARP, Windows runner): the measuring works

Run 50540764197, `app_smoke` (300 frames, 60 warm-up), 21/21 tests pass. Excerpt:

| Measure | WARP value | Meaning |
|---|---|---|
| FPS average / 1 % low | 4.5 / 2.0 | WARP renders on the CPU: not a performance figure |
| GPU total, mean | 220 ms | of which world view 84 ms, water + ground 131 ms on tick frames |
| World (CPU), mean | 0.66 ms | grains 0.55, slumping 0.06, Rapier 0.03 ms a step |
| CPU use | 97 % of 4 threads | WARP's rasteriser using the cores |
| GPU busy | available, mean 99.8 % | the counters exist even for WARP |
| Peak VRAM | 380 MB | WARP's "VRAM" is system memory |
| Terrain store | 78.5 MB | see 5.2 |

## 5.2 Memory by part

The world report gains `"gpu_memory_mb"`: water, ground mirror (three layers and its staging), grains
(state, hash, staging, read-back), view (scene texture, grain upload), and their total. With the
`"run"` section's RAM and terrain-store figures, this checks the §9 estimates by measurement.
Allocation sizes do not depend on the GPU, so the CI run measures them correctly.

Measured (run 50542117676), against the audit's estimates:

| Part | Estimate (§9) | Measured | Note |
|---|---|---|---|
| CPU terrain store | ≈ 60 MB (14 B a vertex) | **78.5 MB** (18.7 B a vertex) | The 3.3 layout keeps `rock` and `bed` as f32. The §9.1 u16 `bed` and u16 `rock` steps were left out on purpose: `rock` changes when digging, and both feed bit-exact tests. The browser's layout is 122 MB |
| GPU water | ≈ 100 MB, "no ping-pong buffers needed" | **273 MB** | The 3.2 port kept the browser's ping-pong (two state and two flux buffers): 64 B a cell on 2048². 5.3 removes it: **177 MB** |
| GPU ground mirror | 17–50 MB | **50 MB** | rock, soil and loose, f32, 2049² |
| GPU grains (32,768) | ≈ 3 MB | **27 MB** | The estimate left out the 2049² ground copy (16.8 MB) and the six read-back and upload slots |
| GPU view | — | 4.6 MB | 1280 × 720 scene texture and the grains' upload ring |

## 5.3 GPU water in place

The audit (§9.2) noted that the water needs no ping-pong buffers. Checked pass by pass in
`shaders/water.hlsl`:

| Pass | Reads | Writes |
|---|---|---|
| flux | its own previous flows; its own and its 4 neighbours' depths; beds, statics, pushes | its own flows |
| depth | its own previous state; its own and its 4 neighbours' **new** flows; beds, statics | its own state |

Neither pass reads a neighbour's value from the buffer it writes. So a cell can read its own previous
value from the buffer it writes, and the second state buffer and second flux buffer go. The
transitions between the passes already order one pass's writes before the next one's reads.

- Each pass is now a per-cell function with two entry points: `flux_main` / `depth_main` (two buffers)
  and `flux_inplace_main` / `depth_inplace_main` (one). Compiled with DXC, the in-place passes'
  instructions are the same as before. Only the buffer that the cell's own value is loaded from
  differs.
- `gpu::GpuWater::Layout`: `in_place` (default) or `ping_pong` (the 3.2 layout, kept available).
- Memory: 2048² × (8 + 16) B = **96 MB less** (water 273 → 177 MB). This matters most on an
  integrated GPU such as the Ryzen 5 3400G's, whose "video memory" is the system's RAM.
- `gpu_water` runs both layouts side by side on the five water scenes, with the dig and the pushes, and
  requires the **whole grids (depth, wet, flux, summary) to be identical byte for byte** at every
  snapshot. It also checks the saving to the byte. The comparison with the browser's WebGL water
  is unchanged.
- `water_bench` times both layouts' ticks (`tick_ms` and `tick_ping_pong_ms`). Reading and writing the
  same buffer can be faster (less memory traffic) or slower (some GPUs cache read-only buffers better)
  depending on the GPU: only your numbers can say.

CI result (run 50544208348, WARP), 21/21 tests pass:

| Check | Result |
|---|---|
| In place against ping-pong, whole grids | **identical at 5 of 5 snapshots** (depth, wet, flux, summary) |
| Against the browser's WebGL water | unchanged, within the 3.2 bounds |
| Saving | 96.0 MB exactly; water 273 → **177 MB**; app's tracked GPU total 355 → 259 MB |
| App peak VRAM (WARP) | 380 → 284 MB |
| App scene | unchanged: 150 ticks, 74 bands, trench depth 0.235 m, every smoke check passes |
| Tick time on WARP | in place 197 ms, ping-pong 217 ms (a software GPU: not a performance result) |

## 5.4 GPU water in tiles (chunking)

Until now the water passes covered all 4.2 million cells, twice a tick, as in the browser. Most of the
map is dry. A dry cell with no wetness and no flows, whose neighbours are dry, is left exactly as it
was by a step:
- the flux pass writes 0 flows for a dry cell;
- the depth pass, with no inflow, keeps depth 0, and wetness 0 stays 0.

Skipping it therefore changes nothing. With the in-place layout (5.3), a skipped cell keeps its
values with no copy.

| Pass | What it does |
|---|---|
| depth (each step) | flags the cell's 16 × 16 tile if, after the step, the cell holds water, wetness still drying, flows, or is a river cell (a river cell's level follows its bed, which digging can lower) |
| build (each tick) | one thread per tile: listed if it or one of its four neighbours was flagged in the previous tick; clears its flag for this tick |
| args | the indirect dispatch: a thread group per listed tile |
| flux, depth, summary | run on the list (`ExecuteIndirect`); a tile's 8 × 8 coarse cells for the summary |

Why the neighbours suffice: water moves at most one cell a step, two a tick, and a tile is 16 cells
wide. A cell's four neighbours are in its own tile or in the four next to it. The first tick works
every cell, so every summary starts written. Two flag buffers alternate, so a tile never reads a flag
that is being cleared. Cost: 128 KB of flags, a 64 KB list, and a 16,384-thread pass a tick.

- `gpu::GpuWater::Layout::tiles` is the default. `in_place` (5.3) and `ping_pong` (3.2) remain.
- `active_tiles()` is read back with the band, never waited on. It is shown in the overlay, the
  report (`water.tiles_worked`) and `water_bench.json`.
- The smoke test checks that some, but not all, tiles are worked.

CI result (WARP; runs 50546598418 and 50548947995, 21/21 tests pass):

| Check | Result |
|---|---|
| First tick | every tile (16,384), as designed |
| Tiled against ping-pong (every cell), whole grids | **identical at 5 of 5 snapshots** (depth, wet, flux, summary), on the five scenes with the dig and the pushes |
| Tiles worked, water test scenes | 2.2–2.7 % (357–440 of 16,384) |
| Tiles worked, the app's whole map (river, lake, trench) | 7.7 % (1,264 of 16,384) |
| App scene | unchanged: 150 ticks, 74 bands, trench depth 0.235 m |
| Work on WARP (not a speed result) | water bench tick 15–20 ms against 381–426 ms for every cell (two runs); app "water + ground" pass p99 51 ms, from 279 ms |

The work drops in proportion to the wet area. How that turns into time on a real GPU (each listed tile
is one 256-thread group, and the build pass is fixed cost) is for your `water_bench.json`.

## Not done, and why

- **One ground copy for grains and water.** The grains read the ground as it was at their own step
  (their upload goes with the step, as in the browser); the water and the view read the frame's mirror.
  Sharing one buffer would make the grains see the ground at a different time than the browser's do,
  which is a behaviour change (requirement 2), for about 17 MB of video memory.
- **Grain steps on the frame's command list.** Each grain step submits its own list, as in the browser.
  Moving them saves one or two submissions a frame. Whether that is measurable needs your numbers.
- **Interpolated rendering.** It matters for moving machines, which arrive in Phase 6.
- **Slumping alternatives in the loop.** Waiting for your `slump_bench.json` (Phase 3.1).

## What your measurements decide

Send, from the preview download:
```
dirt_native.exe --smoke 1200 --no-vsync --report report.json --trace trace.csv
dirt_native.exe --smoke 1200 --report report_vsync.json
dirt_slump_bench.exe --json slump_bench.json
dirt_water_bench.exe --json water_bench.json
```
(`water_bench.json` now holds both water layouts' tick times.)
Each choice above is then made from the numbers: which part of the frame costs most on a real GPU (the
GPU per-pass times), whether the CPU side matters at all (world time against frame time), and whether
the integrated GPU of a Ryzen 5 3400G is within budget.
