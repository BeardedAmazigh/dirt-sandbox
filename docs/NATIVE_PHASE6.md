# Native engine, Phase 6: the game

Phase 6 of the plan in `NATIVE_ENGINE_AUDIT.md` §12: the game itself on the native engine (its look,
machines, models, input, interface, audio), one step at a time, each on its own branch. As before, the
browser game on `main` is the reference and stays unchanged; nothing new is added to the game, and
what is ported is tested against the browser's own output wherever the port is meant to be exact.

Status levels as before: **builds**, **correct** (CI), **faster** (only real-hardware numbers can say).

| Step | Branch | Content |
|---|---|---|
| 6.1a | `native/phase6-render` | The ground's per-vertex colours, bit for bit with the browser |
| 6.1b | `native/phase6-render` | The 3D view: camera, sky, ground with levels of detail, lighting, fog, grains, water stand-in, composite |
| next | | The ground's detail shader, shadows, ink outlines, the water's look (watershade), then models and machines |

## 6.1a Ground colours, bit for bit

The browser colours the ground per vertex (`Terrain.colorFor` and `grassColor` in `src/terrain.ts`):
grass, dry and lush patches, roads, yards, fields and furrows, dunes and beaches, river beds, rock, dug
and dumped earth, with an ambient-occlusion term from the ground round each vertex. The native port is
`terrain::ground_colour` (`src/terrain/ground_colour.hpp`), line for line, in doubles in the browser's
order, using the earlier bit-exact ports of `Math.hypot`, `hash2` and `fbm`.

Two things had to match beyond the code itself:

- **The colour constants.** three.js converts each hex colour to linear with `Math.pow(x, 2.4)`. V8's
  `pow` and the C library's differ in the last bit for 9 of the 75 channels, so the native palette holds
  the browser's exact values (taken from the reference data, checked by the test).
- **The noise caches.** The browser keeps its two noise fields per vertex in `Float32Array`s, filled on
  demand: the first lookup at a vertex returns the unrounded value and stores it, every later lookup
  the stored float. Which one a colour sees depends on history. `colour::NoiseCache` keeps two bits a
  vertex for which lookups have happened, and recomputes the value, so the native colours match in
  either case. The browser colours lazily, at each chunk's level of detail; the native view colours the
  whole map at startup. On an unchanged map both are first lookups, so the values are the same; the only
  difference left would be a vertex that the browser first colours after an edit (a last-digit
  difference, far below what a screen shows).

**Test** (`tests/ground_colour_tests.cpp`, data from `tests/reference/make_ground_colour_reference.ts`,
the browser's own `Terrain` run in node): the palette; then, after replaying the browser's first chunk
build, six windows of the real map (road, yard, field, beach, river bank, rock; 96 × 96 vertices each)
before and after a script of cuts, takes, deposits and slumping, and the whole map at a stride. 332,000
values, all equal, bit for bit, on GCC (Linux) and MSVC (Windows CI).

## 6.1b The 3D view

`app::Renderer` (`src/app/renderer.{hpp,cpp}`, shaders `shaders/scene.hlsl` and `shaders/composite.hlsl`)
replaces the top-down diagnostic picture of Phase 4. It draws from the simulation's own GPU buffers, so
nothing is copied back for drawing:

| Part | As in the browser | Native |
|---|---|---|
| Camera | `main.ts`: orbit round the active machine, yaw / pitch / distance, clamps, eye kept 0.8 m above ground | `render::OrbitCamera`, the same numbers; the target is the demo's trench (no machines yet); mouse drag and wheel |
| Lens | `PerspectiveCamera(55, aspect, 0.1, 1600)` | the same, with reversed depth (1 near, 0 far) in a 32-bit float buffer for precision |
| Sky | `scenery.ts` sky dome shader: gradient, sun glow, cirrus, cumulus | the same shader, on a full-screen triangle at the far plane |
| Ground mesh | 64-cell chunks, levels of detail 1/2/4/8 at 24/60/140 m round the camera's target, shared index buffers with skirts (`chunkIndex`), normals by central differences over the step (`fillChunk`) | the same layout and rules; vertices pulled in the vertex shader from the ground mirror (rock + soil + loose); chunks outside the picture skipped |
| Ground colour | `colorFor` per vertex, float32 | 6.1a, packed to 8 bytes a vertex (colour as half floats, looseness, bare earth, rock flag), 33.6 MB; rebuilt on the CPU threads over each frame's changed rectangle widened by 7 vertices (the colour reads the ground up to 6 vertices away), and uploaded |
| Lighting | `HemisphereLight('#b9d3f2', '#6a6744', 1.0)`, `DirectionalLight('#ffe7c2', 3.5)` from (−55, 48, 38), `MeshStandardMaterial` | three.js's diffuse terms: (hemisphere + sun · N·L) · albedo / π |
| Fog | `Fog('#c9d9e3', 80, 950)` | three.js's: smoothstep over view depth |
| Composite | `render.ts`: ACES at 1.08, saturation 0.97, afternoon grade, S-curve, vignette, sRGB | the same, in a compute pass into the frame texture the app blits |
| Grains | instanced flat-shaded rocks in the five dirt tints (`dirt.ts`) | small flat-shaded octahedra in the same five tints |
| Water | `watershade.ts` | a stand-in: the GPU water's depths as a surface, dark teal by depth, the sky at grazing angles (the real look is the next step) |

The view is in linear HDR (`R16G16B16A16_FLOAT`) until the composite. A second target (`R8_UINT`) takes
what each pixel shows (sky, ground, water, grain); the composite puts it in the frame's alpha, which the
swap chain ignores, so the smoke run can check the picture without guessing from colours.

Not in 6.1, on purpose: the ground's per-pixel detail shader (`groundMaterial`: stones on rock, clods,
crevices, contour lines), shadows, the ink outlines, the water's look, trees and props, models and
machines. Rock areas therefore show their vertex colour (moss and grit) without the stone drawn over it.

**Tests.** Portable (`tests/render_tests.cpp`, Linux and Windows): half-float conversion (every half
round-trips; 200,000 floats round to the nearest half, ties to even); the projection (the target at the
centre, depth 1 at the near plane and 0 at the far, the field of view at the edges); the frustum test;
the orbit camera's clamps and ground clearance; the chunk levels round a point and the index counts of
each level; the packed colours equal to `ground_colour` packed, on many threads as on one. The app's smoke
run (WARP) checks that every pixel was drawn by something, that the frame shows ground, water and grains,
that chunks were drawn at full detail and others skipped, and that the ground was recoloured as it
changed. CI attaches the last frame (`ci_smoke_frame.bmp`) to the preview release.

### CI results

![The smoke run's last frame on the CI runner (software GPU)](images/native_phase6_frame.png)

Windows runner, WARP (a software GPU: these numbers show that it works, not how fast it is), run of
`80cf705`: **23 of 23 tests pass**, including `ground_colour` and `render` (also on Linux, 14 of 14).

| Smoke run (1280 × 720, frame 300 of the scripted scene) | |
|---|---|
| Pixels | ground 742,410, water 179,172, grains 18 (30 grains in view), sky 0 (hills fill the top of this view), drawn by nothing 0 |
| Chunks | 10 / 19 / 62 / 344 at the four levels of detail, 589 outside the picture; 276,480 ground triangles |
| Ground colours | the whole map (4.2 million vertices) in 198 ms at startup, on the runner's threads |
| GPU memory | the view 50.5 MB (colours 33.6 MB, targets, uploads); all tracked parts 305 MB |
| GPU time on WARP, last frame | water and ground 26.7 ms, scene 100.2 ms, composite 9.1 ms (software rasterising; a real GPU does this in a fraction of a millisecond) |

The first frame CI captured showed straight seams across the water: the chunks' skirts, drawn on the
see-through surface. The water pass now discards them (water needs no skirts; the ground keeps them).
