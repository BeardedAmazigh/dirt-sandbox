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
| **7.3 GPU compatibility** | GPU choice, capability checks with clear messages, a GPU report, a low preset for integrated GPUs (Ryzen 5 3400G) | CI for the code paths; your PC and other GPUs for the results |
| 7.4 Packaging | A Windows installer built by CI, installed, updated and removed on the runner | CI; installing it on your PC is up to you |

## 7.1 Correctness suite

### What it checks, by label

Every test carries one or more labels (`native/CMakeLists.txt`, end), so a part of the suite runs on its
own with `ctest -L <label>`:

| Label | Meaning | Tests |
|---|---|---|
| `parity` | The browser's own results, recorded from its code (`tests/reference/`), matched bit for bit where the order of operations is kept, or to a stated tolerance where the GPU decides it | ffi, slump, water, terrain, mapgen, water_init, ground_colour, forest, js_pow, js_math, machines, rocks, colliders, grains, grains_mirror, driving, excavator, boulders, trees, props, dozer, loader, grader, backhoe, crane, recovery, transporter, sim_world, gpu_water, gpu_grains |
| `invariants` | Physics that must hold whatever the reference says | slump, water, grains, grains_mirror, loader, sim_world, gpu_slump, gpu_water, gpu_grains, gpu_world |
| `gpu` | Direct3D 12: WARP in CI, a real GPU with `--hardware` | gpu, gpu_slump, gpu_water, gpu_grains, gpu_world (and the two benchmarks) |
| `unit` | The engine's own pieces | render, metrics, audio, world, gpu |
| `app` | The game itself, run headless for a few hundred frames, with screenshots | app_smoke, app_smoke_machines, app_smoke_drive, app_smoke_garage, app_smoke_ui_scale, app_smoke_diag |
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

### The GPU grains' "lowest y" measure (investigated during 7.3b)

`gpu_grains` compares 12 measures over a 600-step replay of the browser's grains with the browser's own run.
One of them, "lowest y", failed 4 times on CI with exactly 0.125 against an allowance of 0.091. Each time the
solver code was unchanged. Findings:

- Per step, the GPU solver matches the browser exactly: one step from the browser's state differs by 0. Every
  pass is followed by a UAV barrier, and no pass reads another grain's data while it is being written.
- Over a run it varies by design, like the browser's WebGPU solver. A grain's rank in its cell comes from an
  atomic counter, so contacts are summed in a different order from run to run.
- "Lowest y" is set by one grain's resting place. Traced on the CPU mirror, the lowest grain lies on the dug
  ground and stays still for the last ~150 steps. The measure is large when a grain rolled into the deepest dip
  in the browser's run but not in the native one. The ground and the list of grains removed follow the
  browser's recording, so once the runs diverge, different physical grains are removed. The other measures
  (mean height, height above ground, grains in the ground, speeds) stay within tolerance in those runs.
- The spread, sampled: the CPU mirror with 300 shuffled rank orders (`dirt_grains_mirror_tests tests/data
  --rank-sweep 300`) gave 0.006 to 0.080. The GPU on WARP, 20 runs on CI (`--gpu-repeat 20`), gave 0 of 20
  over the allowance, on a few repeated values from 0.0096 to 0.054.
- The 0.125 outcome did not recur, so it has not been traced. If the check fails again, the test now prints
  the lowest grain's position, the ground under it and the browser's values for the steps furthest apart.

Decision: the allowance stays as it is. If the check fails again and the trace shows a grain resting in a
different dip, the floor of that one measure will be raised to 0.15 m (about three grain radii), with every
other check unchanged. A CI step runs the GPU solver 20 times as a diagnostic; it does not gate the build.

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
| AMD Radeon RX 7900 XT | 32.0.32031.5009 | all pass, with the grains' rounding allowance below |

**Rounding on a real card.** Direct3D lets a division or a square root be 1 ULP off; WARP and the browser's reference
round to the nearest float, a card need not. On the RX 7900 XT, 6 grains went beyond the 10 µm limit of `gpu_grains`
(at most 33 µm, the same in every run): grains at the edge of a contact, where the last bit decides. With `--hardware` the
test therefore also runs the C++ mirror 100 times with such rounding (`MirrorGrains::round_seed`). A grain beyond 10 µm
passes only if that rounding alone moves the same grain as far, give or take the 10 µm. About a fifth of the grain
steps are that sensitive; all others keep the plain limit, and so does everything on WARP.

## 7.2 Performance comparison

### The native benchmark: `dirt_native.exe --bench all`

`src/app/bench.hpp` is `src/bench.ts` played in the native game loop:

- **The same nine scenarios, in the same order**, each on the map as the previous one left it: `idle`, `dig`,
  `dozer`, `haul`, `water`, `grains-3k`, `grains-6k`, `grains-12k`, `grains-24k`, with the same settling and
  measuring lengths (269 simulated seconds in all, measuring included).
- **The same scripted controls**, by simulated time (fixed 60 Hz steps), not the clock. They reach the machine
  through the game's input path, gears included, as `main.ts` passes `overrideInput` through `applyGear`.
- **The same set-ups**: the excavator (BZ-24 for `dozer`, the transporter with the loader set on its deck for
  `haul`). The `water` trench is cut south from the river at x = 60, 1.2 m below its surface, 2.5 m wide, reaching
  30 m past the bank. The pours keep their target in play from a hopper 3–5 m over a 2.5 m square, with the same
  seeded random numbers (mulberry32, seeded with the target) and at most 160 grains a step.
- **Real time**, as the browser's default mode: a frame's real duration is simulated, at most two steps a frame.
  Below real speed the game runs in slow motion, which `simSpeed` reports.
- **Defaults**: the game's default settings (the player's saved ones are not read), no garage.

`--bench dig,water` runs some of them; `--bench-out FILE` (default `bench_native.json`); `--bench-scale S`
shortens every scenario (CI: `app_bench`, at 0.03 on WARP, checks the scripts run and the report is written).

The report has `bench.ts`'s form: `results` rows with the same names (`fpsAvg`, `fps1Low`, `simSpeed`,
`frameMs`, `frameCpuMs`, `stepsPerFrame`, `stepMs`, `gpuMs`, `grains`, `awakeBodies`). `env` names the GPU,
thread count, grain solver, window size and vsync, and `memory` the working set and video memory. Where the two
builds measure differently:

| Measure | Browser | Native |
|---|---|---|
| `stepMs.total` | input + machines + grains + Rapier + objects + relax + sleeper | machines + grains + Rapier + slumping (the World's own sections) |
| `frameCpuMs.render` | drawing on the main thread | the frame's CPU time less the world's (drawing, present, UI) |
| `gpuMs` | WebGL timer query, where the browser exposes it | D3D12 timestamps (water, ground, view, blit + overlay) |
| Grains | the soil threads (CPU) or WebGPU | the GPU solver by default (`--cpu-grains`: the CPU threads, about 6,000 at most) |

`tests/bench_tests.cpp` (label `bench`) plays all nine headless at a tenth of their length and checks:
- each scenario's machine drives;
- the excavator digs and the dozer goes back and forth;
- the transporter drives with the loader riding on its deck (2 m above the ground, 7.3 m back from the trailer's centre, where `placeOnDeck` sets it);
- the trench ends below the river's surface;
- the pours keep grains in play;
- the report holds nine results.

### Comparing: `bench_compare.html`

A page in the download (and `native/tools/`) that loads both reports in the browser, with nothing sent anywhere.
It lays each scenario's measures side by side with the ratio ("1.7× better"), and warns when the reports come
from different GPUs or thread counts, a shortened or software-GPU native run, or a browser run in
simulation-only mode. It also warns when vsync caps both builds at the screen's refresh rate: then the step and
main-thread times are the comparison, not the frame rate.

### What is claimed, and what is not (requirement 4)

Nothing yet. CI proves that the benchmark runs and writes its report. The timings it records on WARP say nothing
about real hardware. The comparison needs both reports from the same PC:

1. `dirt_native.exe --bench all`, with the window in front (about 5 minutes), then once more with `--no-vsync`;
2. the browser game with `?bench=all` (https://beardedamazigh.github.io/dirt-sandbox/?bench=all), SAVE AS FILE;
3. `bench_compare.html` on both.

| PC | GPU | Result |
|---|---|---|
| (to be filled from your reports) | | |

## 7.3 GPU compatibility

7.3a: picking the graphics card, saying clearly why a card cannot run the game, an adapter report, and a
message when the device is lost mid-game. 7.3b: the browser's GRAPHICS presets (`quality.ts`:
AUTO/LOW/MEDIUM/HIGH), with AUTO picking MEDIUM on integrated graphics such as the Ryzen 5 3400G.

### What the game needs, and why (`src/gpu/requirements.hpp`)

The needs come from what the engine uses, not from a guess:

| Need | Why | Below it |
|---|---|---|
| Direct3D 12, feature level 12_0 | every resource and pipeline the engine creates fits within 12_0 | blocked: the message says to update the driver and names the vendor's site |
| Shader model 6.0 | the shaders are compiled to DXIL for cs/vs/ps_6_0; no wave intrinsics, no typed UAV loads | blocked: driver update |
| 512 MB video memory budget | CI runs allocate 437 MB of tracked GPU memory (water 177, view 179, ground mirror 52, grains 28) and peak at 476 MB | blocked; on integrated graphics the message also points at the BIOS setting for graphics memory (UMA frame buffer size) |
| 1 GB budget | headroom for the driver and other programs | warning: close other programs, use GRAPHICS LOW |

Integrated graphics also get a warning, since GRAPHICS AUTO will pick MEDIUM for them in 7.3b. The game detects
them from the device itself (UMA), or from the name as the browser's `quality.ts` does. A software renderer
(WARP) gets a warning that it is slow. The rules are tested on Linux (`gpu_requirements` test, label `unit`):
for example a 3400G with a 2 GB budget runs with a warning, a 256 MB budget is blocked with the BIOS hint,
and an RX Vega 64 does not count as integrated.

### Choosing the card

- By default: the first adapter in the system's high-performance order that is hardware and meets the needs.
  On a laptop with two GPUs this is the discrete one. If none qualifies, the error lists the reason for each card
  and says that `--warp` runs on the software renderer.
- `--adapter N`: adapter N of that same list (counting from 0), checked against the same needs.
- `--warp`: the software renderer, as before.

### The adapter report: `dirt_native.exe --gpu-info FILE`

This writes JSON and exits without opening a window. For each adapter it gives the name, vendor, IDs, software
or integrated, UMA, whether a 12_0 device could be created, feature level, shader model, wave lanes, dedicated
and shared memory, budget, `runs_the_game`, the blocking `problems` and the `notes` (warnings). It ends with
`game_picks`: the index the game would choose, or −1. `check_this_pc.bat` now adds this report to
`checks_report.txt`, so one file describes the card and its test results. CI runs the packed folder and fails if
the report has no adapter list.

The app's own report (`--report`) adds to `adapter`: `uma`, `integrated`, `budget_mb`, `warnings`, and
`device_lost`. The F1 overlay shows the warnings under the adapter name, and they are also printed to the log.

### Device lost

When a frame fails and Direct3D reports the device removed (driver reset after a hang, driver crash, card removed
or driver updated while running), the game stops with a message in words. It gives the reason (for example
"the graphics card stopped responding (DXGI_ERROR_DEVICE_HUNG)"), the vendor's driver link, and the advice to
try GRAPHICS LOW. The reason is also written to the report as `device_lost` and listed in `failures`. Smoke and
CI runs skip the message box. The game does not try to recreate the device and continue: the GPU holds the
world's state (water, grains, ground mirror), so recovering would mean reloading it. That would be a new
mechanism, not validation.

### Verified where

| What | Where |
|---|---|
| Requirement rules and messages | Linux test `gpu_requirements` |
| Adapter choice, `--gpu-info`, the report fields | Windows CI (WARP and the runner's Basic Render adapter): the code paths only |
| A real card's verdict, a laptop's two GPUs, a lost device | your PC and friends' PCs, via `checks_report.txt` |

### 7.3b The GRAPHICS presets (`src/app/quality.hpp`)

The settings menu has the browser's GRAPHICS row: AUTO, LOW, MEDIUM, HIGH. It is saved with the other settings,
default AUTO. The presets are `quality.ts`'s values, field for field (test `quality`, label `unit`):

| | HIGH | MEDIUM | LOW | Native |
|---|---|---|---|---|
| Ink outlines | on | on | off | the composite's outline pass |
| Shadow map | 2048 | 2048 | 1024 | the sun's shadow map is recreated at that size |
| Grass tufts drawn | 100% | 65% | 40% | the same hash the browser thins with (`ground_cover.hpp`) |
| Trees cast shadows within | 48 m | 30 m | 16 m | the tree tiers (`tree_tier`) |
| Machines cast shadows within | 90 m | 50 m | 30 m | machines farther from the view centre skip the shadow pass |
| Render resolution | 100% | 100% | 80% | the scene drawn smaller, the composite filters it up bilinearly |
| Multisampling | 4× | 2× | none | **not ported**: the native view has no MSAA at any level |

**AUTO** works as `main.ts` does. It picks MEDIUM on integrated graphics (from 7.3a's detection: the device's UMA
flag, or the name) and HIGH otherwise. It then runs `AutoScale`, ported line for line. When frames are slower
than 52 fps and the game's own CPU time is under 70% of the frame, the GPU is the bottleneck, so the resolution
drops by 0.08, or by 0.15 below 35 fps. It goes down to 60% on integrated graphics and 70% otherwise. After
12 s, and then each 5 s of frames faster than 57 fps, it climbs back 0.05. The game's own time does not count the
time spent waiting on the GPU, either for a frame in flight or for present. A slow processor therefore never
lowers the resolution. The button shows what AUTO chose, for example "AUTO · MEDIUM 85%". Automatic
resolution is held while the menu, the garage or the loading screen is up, and in smoke runs and benchmarks, as
`bench.ts` holds it.

`--graphics low|medium|high|auto` forces a level for one run. The F1 overlay shows the level, the render
scale and the shadow map size. The reports (`--report` and the benchmark's `env`) record `quality`, `preset`,
`renderScale` and `integratedGpu`, as the browser's benchmark does, so `bench_compare.html` can compare runs on
the same level.

Verified where:

| What | Where |
|---|---|
| Preset values, AUTO's choice, `AutoScale` (drops, the 12 s hold, the climb back, CPU-bound frames left alone) | Linux test `quality` |
| The LOW path (80% scene and upscale, 1024 shadow map, no outlines) still shows terrain, machines and their shadows | Windows CI `app_smoke_low` (WARP) |
| How the levels look and what they cost on a 3400G or a discrete card | your PC: `--bench all` at each level, the frame times in the report |

Default runs on WARP now draw at MEDIUM, because WARP counts as integrated: 65% of the tufts and shorter
shadow distances. Nothing in the simulation changes (requirement 2).

## 7.4 Packaging: the Windows installer

CI builds `DirtSandboxNative-Setup.exe` from the same folder as `dirt-native-windows.zip`, and both go on the
`native-preview` release. The zip still works without installing.

| | |
|---|---|
| Script | `native/installer/dirt_native.nsi` (NSIS, like the browser's desktop build in `desktop/installer.nsi`) |
| Where | `%LOCALAPPDATA%\Programs\Dirt Sandbox Native`, for the Windows account that runs it, so no administrator prompt. Another folder can be picked |
| Needs | 64-bit Windows 10 or 11. The installer stops on anything older. The graphics card is checked by the game itself (7.3) |
| Installs | the game, `models\`, `sounds\`, the GPU checks (`checks\`), the two benchmarks, `bench_compare.html`, `README.txt` |
| Shortcuts | desktop. Start menu folder: the game, Check this PC (GPU tests), README, Benchmark comparison, Uninstall. All start in the install folder, so reports written with a bare name land there |
| Updates | running a newer setup over the top closes the game, replaces `models\` and `sounds\` whole, and keeps everything else |
| Uninstall | Installed apps, or the Start menu. It removes only what it installed. Reports you wrote (`report.json`, `checks\checks_report.txt`, ...) stay, and so does the folder if it holds them. Settings in `%APPDATA%\DirtSandbox` are kept for a later install |
| Version | `project(... VERSION 0.7.0)` in `native/CMakeLists.txt`, with the CI run number as the fourth part. `dirt_native.exe` now carries the desktop build's icon and a version resource (`installer/dirt_native.rc.in`) |
| Not signed | no code-signing certificate, so Windows SmartScreen may warn ("Windows protected your PC"): More info, then Run anyway |

### Verified where

| What | Where |
|---|---|
| The script compiles | locally with makensis 3 on Linux, and on CI |
| Silent install, every file and shortcut in place, listed in Installed apps | Windows CI (`native/installer/test_installer.ps1`) |
| The installed game starts from another folder, finds its models and sounds, and its smoke report says ok (WARP) | Windows CI |
| An update over the top replaces `models\` and keeps the player's files | Windows CI |
| Uninstall leaves only the player's files, the registry entry and the shortcuts gone | Windows CI |
| The installer on a real PC (pages, install, the game starts) | your PC: works (reported after build 0.7.0.101) |

## 7.5 After play-testing: the dozers' ride and the interface size

### The dozers' ride (`src/machines/crawler.hpp`, `tests/dozer_ride_tests.cpp`)

A player's recording showed the CZ-7 and the BZ-24 rocking, rolling and climbing as they cut. The new test
`dozer_ride` drives each dozer, with the game's settings, through passes in a trench, blade held in the ground,
back and forth, with the heap growing. It measures earth cut, worst roll, time pitched over 12°, time moving up
or down over 0.5 m/s, steps where the body rocks back and forth, and the mean tilt rate. It found three causes:

| Cause | Fix (game only, `Crawler::game_ride`) | Before → after |
|---|---|---|
| Once the tracks pressed ruts, the hull rested on its track frames: the tracks bore 21% of the weight, spun, and the CZ-7 stuck | the frames meet machines and props, not the ground | CZ-7 earth cut 14.5 → 32.8 m³ |
| The track springs' damping used the speed over the last step, so the body rocked from one step to the next | damping uses the speed at the contact now | rocking steps 44-49% → 1-2% |
| With no steering, passes wandered onto the spill beside the cut and the dozer rolled onto one track | the tracks hold the heading while the steering is released | worst roll 23° (frames fix alone) → 3-4° |

Tracks also crush loose fill under them faster, and pitch and roll rates are capped lower. The browser's ride
is kept behind the flag, so the `dozer` parity test is unchanged. `dirt_dozer_ride_tests <models> --browser-ride`
runs the old ride, for comparison.

**That was not enough: the test had missed the real case.** It ran without the stones and boulders digging turns up,
and never refreshed the ground's colliders, so it did not show what players still saw. With both in, and a plan that
pivots, pushes and reverses in its own pit, the CZ-7 rolled to 40°. The tests are now `dozer_ride_trench`,
`dozer_ride_work` and `dozer_ride_pit`. What changed, for the game only:

- **Planted by friction** (`Crawler::plant`): sideways motion and swinging are stopped by the tracks' friction, not
  only resisted; parked, the tracks are locked; the lean follows the plane under the whole tracks, eased.
- **Earth slumped onto the shoes lifts the machine, it does not throw it**: the load of buried track ends is capped.
- **The hull no longer rubs on the pit's walls** while the machine is upright.
- **The blade levels itself across** (grade control) unless the player tilts it. A leaning blade cut deeper on its low
  side at each pass, which is how the machine ended up on its side.
- **Dug stones are debris to a dozer**: it drives over them. Other machines still meet them.
- Turning is 25% slower and gathers gradually.

- **Held on a slope**: the friction also cancels the pull of the slope in the step to come. Without it a parked dozer
  crept downhill, and one CI run stopped at 0.055 m/s, over the limit.

Digging is chaotic, so two processors give two different runs, and one run proves little. `--nudge N` starts the dozer
N x 3 cm further on. The pit plan, six starts each:

| Dozer | Worst roll (six runs) | Creep when stopped (m/s) | Worst sideways slide (m/s) |
|---|---|---|---|
| BZ-24 | 8.5-12.3° | 0.008-0.016 (was 0.017-0.049) | 0.03-0.08 |
| CZ-7 | 9.8-13.5° | 0.006-0.007 (was 0.011-0.014) | 0.04-0.12 |

The test's roll limit in the pit is 16° (it was 14°, which one start in twelve went over before this fix).

**Drawn between two steps** (`App::smooth_machines`): the physics runs at 60 steps a second, so on a faster screen the
machines and the camera moved by jerks. They, and the grains, are now drawn between the last two steps. How it all
feels can only be judged in the game.

**Fewer stones**: digging turns up 40% fewer rocks and boulders, for every machine (`Stones::rate` 0.6).

### Interface size (Settings, INTERFACE SIZE)

The menus and panels were laid out in pixels for a 1080p window, so they looked small at 1440p and above. The
settings page now has INTERFACE SIZE:

- **AUTO** (the default) follows the window's height: 1080 pixels or less 100%, 1440p 135% (1440 / 1080, rounded to 5%), 2160p 200%. The button
  shows what it chose.
- **BY HAND**: a slider from 75% to 250%, applied when it is let go.

It is saved with the other settings (`uiAuto`, `uiScale`). ImGui lays the interface out in a window that many
times smaller and draws it up to the real one; the fonts are rasterised at the drawn size, so text stays sharp.
Everything drawn with ImGui scales: menus, garage, HUD, mission panels, map, multiplayer names. `--ui-scale S`
forces a size, and the smoke test `app_smoke_ui_scale` draws the garage at 150% on CI
(`smoke_ui_scale_ui.bmp`).

## 7.6 The loading screen (`src/app/loading.hpp`, `src/app/splash.cpp`)

The splash artwork fills the window with the game's logo; the label, the bar, the percentage and the five icons are
drawn live over it. `assets/splash/` holds the picture without its painted bar and icons (`tools/splash_prep.py` makes
it), and is copied to `splash/` beside the program.

- **Real progress**: the bar shows work done. The loader says which of 13 stages it is on (the map, the soil, the
  water, the ground's colours, the models, ...). Each stage's share of the bar is an estimate of its share of the time;
  the smoke reports give the measured times (`loading.stages`).
- **The window never waits**: the game is made on a thread of its own, with its own command lists; the main thread goes
  on drawing. `gpu::Device` and `gpu::DescriptorHeap` may be used from both. Closing the window stops the loader at its
  next stage. What must be on the main thread (settings, network, targets) is `App::finish_world`.
- **Transitions**: in from black, the bar easing towards what is done (never past it), then a fade into the garage.

Checked by the `loading` unit test, by every smoke run (all of them start this way) and by a picture on the release
(`ci_splash.bmp`).

## 7.7 The native view's own look (`shaders/post.hlsl`, `shaders/scene.hlsl`)

Until here the native view matched the browser's picture. The browser stays as it is; the native view adds:

| What | GRAPHICS |
|---|---|
| Ambient obscurance: contact shading where things meet the ground, in tracks, under machines (not on grass, which it turned black) | HIGH 14 samples, MEDIUM 8 |
| A glow round the sun and its glints on metal and water | HIGH, MEDIUM |
| Edges smoothed (FXAA): there was no anti-aliasing before | all |
| Brown earth and meadow greens in place of orange and bright green, with broad sweeps and dry patches | all |
| Clouds' shadows drifting over the land | all |
| Paint, steel and wet ground mirror the sky; leaves let some sun through; haze warmer towards the sun | all |
| Shadows' edges no longer crawl as the camera moves, nor stop at a line on the ground | all |

Their cost is not measured: CI has no graphics card. `--bench` (7.2) now measures the native view with these on, so
its GPU times are no longer for the same picture as the browser's.
