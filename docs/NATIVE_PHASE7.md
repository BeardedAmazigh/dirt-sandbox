# Native engine, Phase 7: validation

Branch `native/phase7-validation`, from `native/phase6-ui`. The audit's last phase (§12): a correctness
suite, a performance comparison with the browser build, GPU compatibility and packaging. Like Phases 2–6,
nothing here changes the game's behaviour (requirement 2). Requirement 4 matters most in this phase:
compiling, passing the correctness tests and being faster are three separate claims, and the last one is
made only from benchmarks run on real hardware.

| Step | Deliverable | Verified where |
|---|---|---|
| **7.1 Correctness suite** | The audit's §11.3 checks completed, grouped by label; a GPU check pack in the download | CI (Linux, Windows on WARP); your GPU through `check_this_pc.bat` |
| 7.2 Performance comparison | Native `--bench` scenarios with the browser's `bench.ts` scripts, and a script comparing the two reports | Your PC (both builds, same machine) |
| 7.3 GPU compatibility | GPU choice, capability checks with clear messages, a GPU report, a low preset for integrated GPUs (Ryzen 5 3400G) | CI for the code paths; your PC and other GPUs for the results |
| 7.4 Packaging | A Windows installer built by CI | CI; installing it is up to you |

## 7.1 Correctness suite

### What it checks, by label

Every test carries one or more labels (`native/CMakeLists.txt`, end), so a part of the suite runs on its
own with `ctest -L <label>`:

| Label | Meaning | Tests |
|---|---|---|
| `parity` | The browser's own results, recorded from its code (`tests/reference/`), matched bit for bit where the order of operations is kept, or to a stated tolerance where the GPU decides it | ffi, slump, water, terrain, mapgen, water_init, ground_colour, forest, js_pow, js_math, machines, rocks, colliders, grains, grains_mirror, driving, excavator, boulders, trees, props, walker, dozer, loader, grader, backhoe, crane, recovery, transporter, sim_world, gpu_water, gpu_grains |
| `invariants` | Physics that must hold whatever the reference says | slump, water, grains, grains_mirror, loader, sim_world, gpu_slump, gpu_water, gpu_grains, gpu_world |
| `gpu` | Direct3D 12: WARP in CI, a real GPU with `--hardware` | gpu, gpu_slump, gpu_water, gpu_grains, gpu_world (and the two benchmarks) |
| `unit` | The engine's own pieces | render, metrics, audio, world, gpu |
| `app` | The game itself, run headless for a few hundred frames, with screenshots | app_smoke, app_smoke_machines, app_smoke_drive, app_smoke_garage, app_smoke_diag |
| `bench` | Timings (meaningful only on real hardware) | water_bench, slump_bench |

The `gpu`, `app` and `bench` tests exist only in the Windows build.

### The audit's §11.3 list, and where each check is

| §11.3 check | Where | Status |
|---|---|---|
| CPU ports bit for bit against the TypeScript | all `parity` tests on the CPU | existing (Phases 2–6) |
| **Conservation**: soil volume | slump (CPU flux), gpu_slump; sim_world, gpu_world (the whole loop, to the terrain's f32 drift) | existing |
| **Conservation**: water volume | water (CPU mirror), gpu_water (each tick, against the browser) | existing |
| **Repose**: dry loose soil | slump, gpu_slump: `scenes::repose_fault` | **new**: a settled heap's flanks rest between the stop and start angles (34° and 38°) and no loose slope is steeper than the start angle |
| **Repose**: mud | slump, gpu_slump | **new**: under water, mud's flanks near 11° to 14°, nothing steeper than 14° (new wet-side measures in `slump_metrics.hpp`) |
| **No loss or duplication** of grains | sim_world, gpu_world, loader | **new**: `GranularSim::tally()` counts every grain added, baked into the ground and merged into a truck body; grains in play must equal added − baked − bedded, and every grain poured must have been added |
| **Symmetry** (no directional bias) | slump (centre and reach); gpu_slump | centre on the GPU existing; **new**: equal reach each way on the GPU too (its blocks run in any order) |
| Same result on any thread count | slump (1 and 4 threads, bit for bit), grains (threaded and serial) | existing |
| Visual: fixed views against the browser | app smoke screenshots on the preview release | existing, reviewed by eye |

Measured with the new checks (Linux, CPU):

| Scene | Result |
|---|---|
| dump (dry column, 4 m) | flanks 37.8°, steepest 38.2° |
| ridge | flanks 36.7°, steepest 38.2° |
| mud, wet side | flanks 15.1° (the central slope estimate crosses into the dry half's toe), steepest 14.4° |
| sim_world demo, 900 frames | 400 grains added, 400 baked, 0 left |
| loader filling a dump truck | 841 added, 211 baked, 181 merged into the body, 449 in play: none missing |

`GranularSim::tally()` is three counters bumped where grains are added and removed; nothing reads them in
the game, so the grains behave as before (the parity tests still match the browser bit for bit).

### On your graphics card: `checks/check_this_pc.bat`

CI runs the GPU tests on WARP, Microsoft's software rasteriser. That proves the shaders and the code are
correct, but not that a given driver runs them the same way. The download's `checks` folder holds the
five GPU tests, the four data files they read (about 17 MB) and `check_this_pc.bat`. The script:

1. runs each test with `--hardware` (the first hardware GPU);
2. writes everything to `checks_report.txt`, including the GPU used: its name, vendor, feature level, shader model, wave sizes and memory;
3. ends with a pass/fail summary.

CI runs the packed folder once as shipped (`check_this_pc.bat --warp`), so a broken package fails the build.

Results from the GPUs the audit names (NVIDIA, AMD including the Ryzen 5 3400G's integrated Vega 11,
Intel) are still to come: they need your PC, your friend's and any other machine available.

| GPU | Driver | Result |
|---|---|---|
| (to be filled from your reports) | | |
