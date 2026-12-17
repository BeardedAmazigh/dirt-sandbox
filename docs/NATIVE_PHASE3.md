# Native engine, Phase 3: simulation on the native stack

Branches `native/phase3-slumping` (3.1, from `native/phase2-foundation`) and `native/phase3-water`
(3.2, from 3.1). The browser game on `main` is
unchanged and stays the reference implementation.

Status levels used below, kept apart on purpose:

- **builds**: compiles on Windows (MSVC) and Linux (GCC) in CI;
- **correct**: passes its checks against the browser's behaviour (CI, Windows and Linux; GPU on WARP);
- **faster**: only real-hardware benchmarks can say. CI numbers are from shared 4-core virtual
  machines and the WARP software GPU, and are listed only to show that the tools work.

## 3.1 Ground slumping

Three implementations, all kept, all behind the same calls (`mark`, `relax(ground, iterations)`,
`dirty_blocks`):

| Implementation | Where | What it is |
|---|---|---|
| Reference | `native/src/terrain/slump_reference.cpp` | Line-for-line port of the browser's `Terrain.relax` (in-place Gauss-Seidel over per-block dirty rectangles, doubles over float storage) |
| Flux, CPU | `native/src/terrain/slump_flux.cpp` | Two-pass Jacobi: sends from frozen heights, scaled so no vertex sends more than it has, then applied. Blocks shared among threads (`core::Jobs`) |
| Flux, GPU | `native/shaders/slump.hlsl`, `native/src/gpu/slump_gpu.cpp` | The same scheme in HLSL. The GPU builds its own list of active blocks and dispatches indirectly, so iterations need no readback |

The flux versions exist because Gauss-Seidel cannot be split across threads: every vertex reads
what the previous one just wrote. Flux reads only the heights as they were at the start of the
iteration, so any number of threads (or GPU lanes) give the same result.

The rules are unchanged: the same angles (38°/34° loose, 14°/11° mud, 72° compact wall failure),
the 2 mm threshold, and the same neighbour order. Only the way they are applied differs (flux
rates below). No new material or mechanic.

### Correctness

Test scenes (`native/tests/slump_scenes.hpp`), built exactly as
`native/tests/reference/make_slump_reference.ts` builds them in the browser's own `Terrain` code:

- **dump**: a 4 m loose column, 1 m radius, on flat ground;
- **pit**: 3 m deep, 4 m square, in compact soil;
- **slope**: the column on a 1-in-5 slope;
- **mud**: the column half under water;
- **ridge**: a 12 m loose diagonal ridge.

Results:

- **Reference vs browser**: bit for bit. 0 of 752,800 values differ (soil, loose, disturbed and
  fresh over 48 m round each scene, after 1, 10, 60 and 300 steps), plus the map totals and the
  dirty list length.
- **Flux, CPU**: 1 thread and 4 threads agree bit for bit. Compared with the reference:
  - volume is kept (to 1e-4 m³);
  - every heap settles with no unstable vertex;
  - top within 10%, radius within 10% + 0.25 m, flank within 3°;
  - steepest loose slope below 38.5°.
- **Flux, GPU** (single precision, run on WARP in CI): the same heap measures as the CPU flux version
  to the printed digit, in every scene, and settles in the same number of steps (to the 10-step check
  interval). 41 checks.

| Scene | Reference: steps, top, radius, flank, centre | Flux (CPU and GPU) |
|---|---|---|
| dump | 15, 1.909 m, 2.43 m, 37.9°, (+0.006, −0.012) | 25, 1.919 m, 2.43 m, 37.8°, (0, 0) |
| pit | 16, r 2.19 m, wall 45.2° | 47, r 2.19 m, 45.3°, (0, 0) |
| slope | 21, 1.873 m, 3.17 m, 43.2°, cx −0.105 | 37, 1.857 m, 3.17 m, 43.3°, cx −0.110 |
| mud | 43, 1.469 m, 3.09 m, 22.5° | 78, 1.454 m, 3.08 m, 22.6° |
| ridge | 6, 1.169 m | 9, 1.161 m |

Findings:

1. **Directional bias.** The browser's Gauss-Seidel sweeps rows in one order, which shifts heaps
   6–20 mm towards the end of the sweep. Flux has no bias: symmetric heaps stay centred to within
   0.001 m. This is too small to see in play, but it is measurable.
2. **Settling speed.** Flux needs about 1.5–3× more iterations to settle, because a vertex sees
   its neighbours' changes one iteration later. To match the browser's settling time it has to run
   more iterations per step.
3. **Rates** (`FluxParams`, chosen by a sweep): loose 0.15, compact 0.2.
   - Loose 0.25 or more oscillates.
   - Loose 0.2 flattens mud heaps.
   - Compact 0.25 leaves pit walls 3–4° flatter.
   - Compact 0.3 widens the pit.

### Benchmark

`dirt_slump_bench` (shipped in the preview zip) runs every implementation on the five scenes. It
also runs **wide**, which is for the benchmark only: 256 dump columns at once, spread over the whole
map, so that hundreds of blocks are active. For each it reports the steps to settle, the wall time to
settle (best of 3) and the milliseconds per step. The GPU row is timed from submit to finish of the
whole settle in one command list.

```
dirt_slump_bench.exe --json slump_bench.json
```

Numbers from shared 4-core virtual machines (Linux, the CPU rows only). They show the tool works and
give rough relative sizes, not conclusions:

| Scene | Reference | Flux, 1 thread | Flux, 4 threads |
|---|---|---|---|
| dump | 0.04 ms/step, 0.7 ms to settle | 0.19 ms/step, 4.6 ms | 0.26 ms/step, 6.5 ms |
| wide (256 heaps) | 16.9 ms/step, 254 ms | 45.6 ms/step, 1,141 ms | 12.7 ms/step, 317 ms |

What these suggest, to be confirmed on real hardware:

- **One dig at a time** touches a few blocks. Every CPU version then takes well under 1 ms per step,
  and threads only add overhead. Slumping is not a bottleneck here, and the reference stays the
  cheapest.
- **Flux per iteration on one thread** costs about 3× the reference: two passes and scratch space
  instead of one pass in place.
- **Flux on 4 threads** scales about 3.6× on wide work. That is enough to beat the reference per
  step, but not yet in time to settle, because flux needs more steps. More cores (the 3400G has 8
  threads; desktop CPUs have 12–32) should widen the gap.
- **GPU on WARP** (software) is meaningless for speed. On a real GPU the case for it is the one
  Phase 4 brings: the ground will live on the GPU for rendering and water, and slumping there needs
  no upload or readback.

**Recommendation (pending real-hardware numbers):**

- Keep the reference as the default for ordinary digging: it matches the browser and costs the least.
- Use flux on all cores when many blocks are active at once (wide changes).
- Move to flux on the GPU once the terrain is GPU-resident (Phase 4).

All three stay available, selectable, and covered by the tests.

### CI tests (Windows: 7, Linux: 3)

| Test | Checks |
|---|---|
| ffi | 39 |
| slump (reference vs browser, flux vs reference) | 55 |
| world | 13 |
| gpu | 16 |
| gpu_slump (GPU vs CPU flux, WARP) | 41 |
| slump_bench (runs once, WARP) | — |
| app_smoke | — |

## 3.2 GPU water

The browser's GPU water (`src/gpu/waterGpu.ts`) is ported as it is. It uses the same "virtual
pipes" shallow-water model on the 0.25 m grid, with the same passes, constants and rules. The only
change is that WebGL fragment shaders become Direct3D 12 compute shaders (`native/shaders/water.hlsl`,
`native/src/gpu/water_gpu.cpp`).

| Pass | Browser | Native |
|---|---|---|
| Starting water | CPU fills fine textures from the CPU water's 0.5 m hand-over | `init`: the 0.5 m hand-over is uploaded once and spread on the GPU |
| Beds | CPU array of 4.2 M floats, rebuilt from terrain heights and uploaded in rectangles | `bed`: computed on the GPU from the ground's own buffers (rock, soil, loose, held by `GpuSlump`), over the changed rectangle |
| Flow | `FLUX_FS`, two steps per 30 Hz tick, machine pushes in the first | `flux`, the same |
| Depth | `DEPTH_FS` | `depth`, the same |
| Summary for the CPU | `SUMMARY_FS`; 96 rows read back every other tick, asynchronously | `summary`; the same band copied to a readback buffer and collected a frame later, without waiting |
| Wet ground | `WET_FS` into a byte texture | `wet` into a byte buffer |

**No CPU grid and no per-tick stall.** The CPU holds neither the fine water grid nor the bed grid.
The only data coming back is the band the browser also reads (1.5 MB every other tick), and it is
copied on the GPU and read a frame later, so the CPU never waits.

The state, flux and bed buffers are exposed (`state()`, `flux()`, `bed()`) so the Phase 4 renderer
can draw the surface straight from them, as the browser's `GpuWaterSurface` does.

**Memory.** On the GPU:
- water: 273 MB;
- ground: 90.5 MB, shared with slumping.

The browser's WebGL version needs about 370 MB for the same grid, because WebGL makes it use
four-channel float textures for two-value state and three-value statics. This is still the largest
single block of memory, and the first candidate for 3.3. That matters most on integrated GPUs such as
the Ryzen 5 3400G's, which share system RAM.

### Correctness

Reference data comes from the browser's own `WaterGpu`, run unchanged in headless Chromium (WebGL2
on its software renderer) by `native/tests/reference/make_water_reference.ts`. It covers five walled
32 m scenes run for 240 ticks (8 s), with state, flux and summary snapshots after 1, 10, 60, 120 and
240 ticks (2.9 M values):
- **dambreak**: 1 m of water released into a dry basin;
- **lake**: a 2 m lake at rest over a bumpy bed;
- **river**: inflow down a 2% channel to an outflow;
- **push**: two machine wheels dragging a lake;
- **dig**: a trench cut through a wall at tick 61, which the water then floods.

| Check | Result |
|---|---|
| CPU mirror (`src/water/water_mirror.cpp`, the shaders re-done in C++ single precision) vs browser, Linux and Windows | dambreak, push, dig: identical. Lake, river: within 5.4e-7 m depth, 2.8e-7 m³/s flow |
| GPU (WARP) vs browser | dambreak, push, dig: identical. Lake, river: within 7.2e-7 m depth, 3.6e-7 m³/s flow |
| Volume | equal to the browser's to 0.0001 m³ in every scene and snapshot |
| Lake at rest | no flow at all (0.0) after 240 ticks |
| Dig | no water past the wall before the dig; 44.7 m³ by tick 240 |
| Band read back | bit for bit the summary rows on the GPU; 120 bands in 240 ticks, no waits |
| Wet map | exact |

The remaining differences come from `sin`, `pow` and the bed's float sums rounding differently in
the last bit. Tests: `water` (mirror, 112 checks) and `gpu_water` (WARP, 107 checks).

### Performance

`dirt_water_bench` (in the preview zip) times one water tick with GPU timestamps: two steps of both
passes over all 4.2 M cells, plus the summary. It also times the wet map, a 16 m bed rebuild, and the
CPU time to record the tick.

```
dirt_water_bench.exe --json water_bench.json
```

The browser runs every cell every step, so the cost does not depend on how much water there is.
That is kept, to preserve behaviour.

On WARP (CI's software GPU) a tick takes about 400 ms, which says nothing about a real card. An
estimate from memory traffic gives an idea of the range:
- about 0.9–1 GB moved per tick (two steps of two passes over 4.2 M cells, about 100 bytes per cell
  per step);
- a discrete card with 200–400 GB/s should therefore take a few milliseconds per tick;
- the Ryzen 5 3400G's integrated GPU shares about 40 GB/s with the CPU, which puts a tick at roughly
  25 ms. At 30 ticks a second that is most of the frame.

The browser on that machine pays the same cost, which fits the 20–24 FPS reported there. If the
benchmark confirms it, the obvious remedy is to skip tiles that are dry, with no water near them.
Nothing can change in those cells, so the results stay identical. That is an optimisation proposal for
after the measurements, not something done here.

## Next

- 3.3: terrain memory reduction, only after regression tests cover all terrain functions.
