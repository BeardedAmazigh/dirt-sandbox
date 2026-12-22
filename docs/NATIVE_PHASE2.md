# Dirt Sandbox native engine — Phase 2: foundation

Branch: `native/phase2-foundation`. The browser game on `main` is not changed by this work, and the browser Rust migration stays paused after Stage 4.2, as agreed.

Phase 2 builds the foundation only:
- the build system;
- the C++ ↔ Rust boundary;
- SDL3;
- Direct3D 12 with HLSL;
- Dear ImGui and Tracy;
- Windows CI.

It adds no gameplay, materials or simulation mechanics, and changes none: the Rust libraries are the existing ones, called as the browser calls them.

---

## 1. Status: what is shown, and what is not

| Level | Status | Evidence |
|---|---|---|
| **Compiles** | Yes: Windows (MSVC, x64) and Linux (GCC 13) | `.github/workflows/native.yml`, both jobs; MinGW-w64 locally as a third compiler for the Windows code |
| **Correct** | Yes, by the tests in §5: the boundary, bit-identical parity with the browser, the diagnostic world, Direct3D 12 compute on WARP, and a 300-frame run of the application on WARP | CI test logs, `smoke_report.json` and `smoke_report.bmp` (CI artifact `dirt-native-windows`) |
| **Faster** | **Not measured, and not claimed.** CI runners share CPUs and draw with WARP, a software GPU. Every time in the reports is there to prove the timers work, not to rank anything | Phase 3 benchmarks, run on real hardware (your PC; the 3400G) |

---

## 2. Layout

```
engine/dirt_ffi/                Rust: C ABI over Rapier 0.36 and dirt_core (staticlib)
  include/dirt_ffi.h            the C header: the contract
native/
  CMakeLists.txt                C++23; Corrosion builds the Rust crate with Cargo
  cmake/App.cmake               Windows: SDL3 3.4.22, Dear ImGui 1.93.1, Tracy 0.15.0, DXC
  src/ffi/                      C++ wrappers: RAII objects, std::expected errors, spans (no copies)
  src/gpu/                      Direct3D 12 layer (device, frames, swap chain, timers, pipelines)
  src/app/                      SDL3 application, diagnostic world, ImGui overlay
  shaders/                      HLSL (compiled at build time to DXIL, embedded as headers)
  tests/                        ffi_tests, world_tests, gpu_tests; reference data from the browser
.github/workflows/native.yml    Windows and Linux: build and test
```

All dependencies are fetched at configure time at pinned versions:
- **Corrosion** v0.6.1, **SDL** release-3.4.22, **Dear ImGui** v1.93.1, **Tracy** v0.15.0;
- Rust crates are pinned by `engine/Cargo.lock`.

**Build (Windows, Visual Studio 2022 or later, Rust from rustup, CMake 3.25+):**

```bash
cmake -S native -B native/build -A x64
```

```bash
cmake --build native/build --config Release
```

```bash
ctest --test-dir native/build -C Release --output-on-failure
```

**Run:**

```bash
native/build/Release/dirt_native.exe
```

Options:
- `--warp`: use the software GPU;
- `--debug`: the D3D12 debug layer;
- `--no-vsync`;
- `--size W H`;
- `--grains N`;
- `--smoke FRAMES --report FILE.json`: run that many frames, check, write a report and the last frame as a BMP.

Keys: F1 overlay, R drop again, V vsync, Esc quit.

---

## 3. The C++ ↔ Rust boundary (`dirt_ffi`)

**The rule: C++ owns the application and the engine's lifetime; Rust owns Rapier and the simulation systems that already exist in Rust.**

### 3.1 Contract (the comment at the top of `dirt_ffi.h`)

- **Ownership.** Every Rust object (a physics world, a grain slab, a slab coordinator) is created by `dirt_*_new` and destroyed by `dirt_*_free`. C++ holds each one in a move-only RAII class (`dirt::Physics`, `dirt::Slab`, `dirt::Coordinator`), so it cannot leak or be freed twice. Rapier handles are plain 64-bit values (generation and index). A removed body's handle is never reused, so a stale handle is refused with `NOT_FOUND`, not misread.
- **Threads.** Objects share nothing: different objects may be used on different threads at once, and one object by one thread at a time. Tested: four Rapier worlds stepped on four threads give the same poses as one stepped alone. The last error is kept per thread.
- **Errors.** Every function returns a `DirtStatus`:

  | Status | Meaning |
  |---|---|
  | `OK` | success |
  | `ERR_NULL` | a null pointer was passed |
  | `ERR_INVALID` | a bad value: a NaN, a non-unit quaternion, an unknown enum value, an index out of range |
  | `ERR_NOT_FOUND` | an unknown handle |
  | `ERR_PANIC` | Rust panicked |
  | `ERR_POISONED` | the object panicked earlier |

  The message is read with `dirt_last_error`. Enums cross as `uint32_t` and are checked, because an out-of-range Rust enum would be undefined behaviour.

  A Rust panic never unwinds into C++: it is caught at the boundary (the crate is built with the `native` profile, `panic = "unwind"`). The object is then marked poisoned, and every later call on it fails with `ERR_POISONED` instead of touching a half-updated state.

  In C++, every call returns `dirt::Result<T>` (`std::expected`). Nothing throws.
- **Copies.** Bulk data is not copied across the boundary.
  - Grain arrays (`X`, `P`, `V`, records, ground tiles) are Rust-owned buffers that C++ views in place through `std::span` (`Slab::view`, `Slab::tile`, `Coordinator::view_f`).
  - Many bodies or rays move in one call (`read_poses`, `cast_rays`), not one call each.
  - The only copy per frame in the application is the one any GPU upload needs: the grain positions into the upload buffer.

### 3.2 Exactly the browser's behaviour

The browser runs Rapier through `@dimforge/rapier3d-compat` 0.21.0. Its WebAssembly is built from the crate **rapier3d 0.36.0**, with parry3d 0.31.1 and glam 0.33.10, the versions pinned here. Two findings were needed for bit-identical results:

1. **Input quaternions must be used as given, not normalised.** The browser passes them through unchanged, and re-normalising alters the last bit. A non-unit quaternion (more than 1e-3 off) is refused instead.
2. **glam must use scalar maths** (`scalar-math`, the default feature `browser-parity` of `dirt_ffi`). WebAssembly has no SSE. With SSE, a few operations round differently, and in a pile of bodies one ulp grows into visibly different poses within a second.

   `--no-default-features` builds the SIMD version, so Phase 5 can measure whether the speed is worth losing exact parity.

**Result: zero differences.** 1,680 pose values over 300 steps and 16 ray casts from the browser's own Rapier are all equal bit for bit. 800 grains over 200 substeps from the browser's TypeScript grain solver are equal too, both on a whole map and on ground tiles, and so are the coordinator's planned slabs.

---

## 4. The application

### 4.1 Frame

1. SDL events.
2. **Fixed 60 Hz steps** with an accumulator, at most 4 per frame.
3. The command list of this frame-in-flight slot. The CPU waits only when it is a full ring ahead (2 frames).
4. The diagnostic world's poses and grains are written into this slot's region of persistently mapped upload buffers.
5. **Compute:**
   - the diagnostic view (terrain from the heights given to Rapier, bodies from Rapier's poses);
   - a UAV barrier;
   - the grains, one thread each.
6. A full-screen triangle copies the view to the back buffer, and Dear ImGui draws the overlay.
7. Timestamps are resolved and read two frames later, with no stall. Present is flip-discard, with tearing when vsync is off and the system allows it.

PIX and RenderDoc see the named regions ("Diagnostic view", "Blit and overlay"). Tracy is compiled in, on demand: it costs nothing until the Tracy viewer connects, and then shows "Frame", "Rapier step", "Grain substeps", "GPU wait" and "Present".

### 4.2 The diagnostic world (not gameplay)

- **Rapier:** 24 balls and boxes are dropped on a 32 × 32 heightfield at 0.25 m. It is the parity test's scene.
- **dirt_core:** a column of 1,470 grains collapses into a heap on flat ground. It uses the browser's grain parameters (R 0.08 m, 2 substeps × 4 iterations).
- Every 20 s, the bodies are removed and added again through the ABI, and the column drops again.

The overlay shows:
- FPS, CPU and GPU frame times;
- the adapter, feature level, shader model, wave sizes and video memory;
- the Rust library versions;
- Rapier counts and step time, and ray hits;
- grain-solver time and heap height.

### 4.3 GPU layer

`src/gpu` is deliberately thin: classes over D3D12, not an abstraction that hides it, because Phases 3–5 need direct control.

| Class | What it does |
|---|---|
| `Device` | adapter (high-performance hardware, or WARP), debug layer, queue, fence, timestamp frequency, video memory budget |
| `FrameRing` | command allocators for frames in flight |
| `Swapchain` | flip-discard swap chain, with tearing when allowed |
| `DescriptorHeap` | descriptor allocation with a free list (ImGui draws from it too) |
| `GpuTimer` | named timestamp spans, read back with latency |
| `Marker` | PIX / RenderDoc event regions |
| `compute_pipeline`, `fullscreen_pipeline` | pipelines whose root signatures come from the HLSL |

Shaders:
- compiled by the Windows SDK's **DXC** at build time (shader model 6.0, `-WX`);
- embedded as headers, so the executable carries them;
- the build also passed the official Linux DXC 1.8.2505 during development.

---

## 5. Tests

| Test | Platforms | What it checks |
|---|---|---|
| `ffi` (`dirt_ffi_tests`) | Windows, Linux | ABI version; every error path (null, NaN, non-unit quaternion, bad enum, unknown and removed handles); panics are caught and poison the object; per-thread errors; zero-copy views; **Rapier and grain solver bit-identical to the browser** (reference data recorded from the browser's code by `tests/reference/make_reference.ts`); coordinator edits → plan → load → solve → gather equal a direct solve; 4 threads |
| `world` (`dirt_world_tests`) | Windows, Linux | The diagnostic world for 10 s: the bodies come to rest on the heightfield, all 16 rays hit it, and the grain column collapses into a heap. The heap is checked: no grain lost or below the ground, no ground misses, the heap's centre stays on the column (no directional bias), and its outline angle is between 10° and 60°. Reset works |
| `gpu` (`dirt_gpu_tests --warp`) | Windows | Device and features; every pipeline of the build is created; the descriptor allocator; **a compute dispatch of 1,048,576 values equals the CPU**, with GPU timestamps; the diagnostic passes draw a known grain where it should be, on the background where nothing is |
| `app_smoke` (`dirt_native --smoke 300 --warp`) | Windows | The whole application: SDL3 window, swap chain, ImGui, 300 frames, then checks. Rapier has its bodies and its rays hit; the grains collapsed with no ground misses; GPU timestamps arrived; one readback of the final frame shows the terrain and the grains drawn. It writes `smoke_report.json` and `smoke_report.bmp` |

### 5.1 Results (GitHub Actions, Windows Server, MSVC x64, WARP)

All 4 test programs pass on Windows (MSVC). The portable ones also pass on Linux (GCC 13). There are no compiler warnings in the engine's own code at `/W4`.

| What | Result |
|---|---|
| Rapier, native vs browser | 300 steps, 24 bodies: **0 of 1,680** pose values differ; ray casts **0 of 16** |
| Grain solver, native vs browser TypeScript | 800 grains, 200 substeps: **0** values and **0** pair counts differ, whole map and ground tiles; 0 ground misses |
| Coordinator | 720 grains added by edits, planned, solved and gathered back: **0** values differ from a direct solve |
| Diagnostic world after 10 s | 23 bodies over the heightfield, 23 at rest on it (one rolled off the tile's edge); 16 of 16 rays hit. The 4.95 m grain column became a heap 0.87 m high with a 2.10 m radius. The centre moved (0.035, −0.024) m, under a grain's radius. Outline angle 22.5°; lowest grain at 0.080 m (= R); 0 ground misses |
| Same, Linux vs Windows | **Identical numbers** on both: the Rust libraries are deterministic across compilers and OSes |
| GPU compute (WARP) | 1,048,576 values: **0 differ** from the CPU; GPU timestamps arrive |
| Diagnostic passes (WARP) | A known grain is drawn as a 21-pixel disc; the background is exact |
| Application, 300 frames on WARP | All checks pass. Rapier: 25 bodies and colliders; 16 of 16 rays hit. Grains: 1,470, heap 1.33 m high after 5 s, 0 ground misses. GPU spans "diagnostic view" and "blit + overlay" are timed. In the final frame: 290,521 terrain pixels, 48,163 grain pixels, the rest background |

The WARP timings in the report (about 120 ms per frame, almost all of it in the software rasteriser) prove only that the timers work.

---

## 6. SDL3 GPU or Direct3D 12 directly?

The audit (§7.1) asked whether SDL3's own GPU API could be used. I checked it against SDL 3.4.22 (`include/SDL3/SDL_gpu.h`):

| Need (later phases) | SDL3 GPU | Direct3D 12 |
|---|---|---|
| Compute pipelines, storage buffers and textures, indirect dispatch | Yes | Yes |
| **GPU timestamps** (GPU time per pass in the overlay and benchmarks) | **No query API** | Yes (`GpuTimer`) |
| **Async compute** (water and slumping overlapping rendering) | **No**: one queue, no queue choice | Yes (compute queues; Phase 5) |
| PIX markers | Debug groups; on D3D12 they need `WinPixEventRuntime.dll` | Native events |
| Wave intrinsics (reductions in slumping and water) | Usable in HLSL, but **no way to query wave size or support** | `D3D12_OPTIONS1` (shown in the overlay) |
| Explicit barriers, resource aliasing, placed resources (the memory plan, audit §9) | **No**: barriers are automatic, no aliasing | Yes |
| Portability (Vulkan, Metal) | Yes | Windows only; a Vulkan backend can come later behind the same thin layer |

**Decision:**
- **SDL3 for the platform:** window, input, timing (and audio later).
- **Direct3D 12 directly for the GPU.**

The two missing features that decide it are GPU timestamps and async compute. Both are required by the brief's profiling and GPU-scheduling goals.

---

## 7. GPU water (requirement 4): the plan, investigated

The browser's GPU water (`src/gpu/waterGpu.ts`) is a WebGL2 render-to-texture virtual-pipes solver at 0.25 m, ticking at 30 Hz. Rendering reads the water depth straight from its texture.

Ported, it becomes:
- two HLSL compute passes, flux then depth, in the same order;
- the same textures as UAVs: `R32F` depth, `RGBA32F` outflow, ping-ponged;
- the terrain heights read from the GPU copy of the terrain the renderer already needs.

So there is **no CPU copy of the water grid, no second terrain copy, and no readback per tick.**

The only readbacks are the ones the browser also has: buoyancy samples and the CPU queries of the machines. They go through a ring of READBACK buffers, read frames later without waiting, as the frame loop above already does for timestamps.

This is Phase 3 work. Nothing of the water is ported in Phase 2.

---

## 8. Next (waiting for your approval)

**Phase 3, as approved in principle:**

**Ground slumping:**
- keep the current in-place Gauss-Seidel version as the reference;
- add the proposed flux-based Jacobi version, as multithreaded CPU and as an HLSL compute shader;
- validate both against it: volume conservation, slope angles, heap shapes, directional bias;
- benchmark both on real hardware.

**GPU water:** the port described in §7.

**Terrain memory reduction:** only after regression tests of every terrain function are in place.

Before any of this: **run `dirt_native.exe` on your PC**, from the CI artifact or your own build. Then send me its overlay numbers, or a `--smoke 600 --report` file. That makes the first real-hardware data point.
