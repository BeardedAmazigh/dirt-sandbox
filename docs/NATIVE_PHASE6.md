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
| 6.2 | `native/phase6-look` | The ground's detail shader, the sun's shadows, the water's look (watershade) |
| 6.3 | `native/phase6-models` | Trees (placement and model packs, bit for bit) and ink outlines |
| 6.4 | `native/phase6-rocks` | Boulders, big rocks, the land beyond the map and its trees |
| 6.5a | `native/phase6-machines` | The 15 machines' models (rigs bit for bit) drawn at their spawn spots, at rest |
| 6.5b | `native/phase6-driving` | The two cars and the two dump trucks drive: chassis physics bit for bit with the browser, keyboard, follow camera |
| 6.5c-1 | `native/phase6-dig` | The excavator: crawler tracks, the arm, digging into grains, loading a dump truck, the arm pushing machines; bit for bit with the browser |
| 6.5c-2 | `native/phase6-dozer` | The two dozers: crawler tracks, the blade cutting and pushing heaps, automatic blade control, stones' bookkeeping, the blade pushing machines; bit for bit with the browser |
| 6.5c-3 | `native/phase6-loaders` | The wheel loader, the motor grader and the backhoe loader: tyres on soil, buckets and blades digging, the ripper, the backhoe's seat, stabilisers and keep-clear guard, the tools pushing machines; bit for bit with the browser |
| 6.5d | `native/phase6-cranes` | The two truck cranes, the recovery crane, the transporter and the walking excavator: hooks on ropes, rated-load limiters, outriggers, a trailer on a drawbar with ramps and a deck machines stand on, four walking legs; bit for bit with the browser. All 15 machines drive |
| 6.6a | `native/phase6-props` | Boulders and the big rocks as bodies: seated, unearthed by the tools, pushed, rolling, settling and surfacing; the tools meeting them; bit for bit with the browser |
| 6.6b | `native/phase6-props` | Trees as bodies: smashed through, struck by tools and crashes, undermined; fallen trees in pieces, logs that bend and break under loads, chips; bit for bit with the browser |
| next | | 6.6c props; 6.7 tyre and track prints; 6.8 interface, menus, HUD, audio |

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

## 6.2 The look

Branch `native/phase6-look`. Three ports, each line for line from the browser's shaders. None changes
the simulation, and no new feature is added.

**The ground's detail shader** (`terrain.ts` `groundMaterial` → `ground_ps` in `shaders/scene.hlsl`):
- **Disturbed soil:** the clods (Worley cells) with their bump and crevices, and the torn turf rim.
- **Rock:** stone drawn in world space (beds, joints, gullies, cracks, lichen).
- **Wet ground:** it darkens and turns glossy under water (bilinear over the water's wet map).
- **Contour lines:** 1 m apart, on by default, **C** toggles them as in the browser.
- **Lighting:** three.js's MeshStandardMaterial with the hemisphere light and the sun (Lambert plus
  direct GGX). Roughness is 0.95, falling to 0.42 when wet.

**The sun's shadows** (`scenery.ts`):
- **The map:** a 2048 × 2048 depth map from the sun, 45 m either side of the camera's target, depth
  from 1 to 220 m.
- **Casters:** the ground's chunks at the main view's levels of detail (culled by the light's box)
  and the grains.
- **Receivers:** the ground, the grains and the water.
- **Sampling:** a comparison sampler with bias −0.0004 and normal bias 0.04, over 3 × 3 filtered taps
  (the browser's PCF soft shadows).
- **The light's matrix:** in `render/view.hpp` (`light_view_proj`). Its test checks that the target
  lands at the centre, the depth at distance, the box edges at ±1, and the light frustum.

**The free water** (`waterGpu.ts` `GpuWaterSurface` with `watershade.ts` → `water_vs`/`water_ps`):
- **The surface:** a vertex at each fine cell's centre, at the water's level. A dry corner takes the
  level beside it, so the surface runs flat into the bank.
- **Flow and foam:** read from the flux and bed buffers. The water is foamy where it runs fast or
  falls from a higher cell, and at its thin edges.
- **The waves:** small waves carried downstream by the flow (two flow-mapped copies), or slow wind
  ripples on still water.
- **The surface finish:** glassy when calm and duller when running. The sky shows at grazing angles,
  and the sun glints on the ripples.

### CI results

![The smoke run's last frame with the 6.2 look, on the CI runner (software GPU)](images/native_phase62_frame.png)

The numbers come from a Windows runner with WARP, a software GPU: they show that the code works, not
how fast it is. On commit `c85cebb`, **23 of 23 tests pass** (Linux 14 of 14).

**Pixels:** ground 745,089, water 176,493, grains 18, drawn by nothing 0.

**Shadow map:** 86 chunks drawn into it.

**GPU memory:** the view now holds 66.5 MB. The extra 16 MB is the shadow map plus the larger
constants.

**WARP timing, last frame:** scene 664 ms (100 ms before 6.2), composite 14 ms. The ground's detail
shader and the 9 shadow taps on every pixel are costly when rasterised in software. Performance
conclusions wait for real hardware.

## 6.3 Trees and ink outlines

Branch `native/phase6-models`.

**Tree placement, bit for bit** (`src/scenery/forest.hpp`, a port of the `Forest` constructor in
`trees.ts`):
- the same random generator (`noise.ts` `rng`, seed 42);
- the same density field, fertility, species, sizes, yaws and tints, read from the map before any play.
- The test `forest` checks all 6,493 trees against the browser's own (2,774 on the map, the rest beyond
  the mountains). They are equal field by field.

**Model packs** (`src/render/model_pack.cpp`, read with cgltf, a port of `loadModelPack`):
- the nodes of `vegetation.glb` and `rocks.glb` with their triangles unshared and their vertex colours;
- the face normals three.js computes, rounded the same way;
- the measured tree sizes.
- The test compares every node (vertex count, hashes of positions, colours and normals) and the sizes
  with the browser's: all equal.

**Drawing:**
- **One instanced draw per species, variant and tier**, from one vertex buffer of the pack's tree
  meshes.
- **Colour and material:** vertex colour times the tree's tint, standard material at roughness 0.85.
- **Tiers** round the camera's target, as `Forest.relod` sets them:
  - within 48 m: detailed, casting shadows;
  - within 80 m: detailed;
  - within 160 m: the far model;
  - beyond that: the coarsest model, which takes no shadow.
- **Clear view:** crowns between the camera and its target are left out (`Forest.unblock`).
- **Culling:** trees outside the picture are skipped, and those outside the sun's box stay out of the
  shadow map.
- **Not yet:** the trees beyond the mountains, which wait for the far terrain. Felling, colliders and
  wood chips come with the machines.

**Ink outlines** (`render.ts`):
- **The normal and flag target:** beside the colour, the scene writes each pixel's normal and a flag:
  0.5 for the ground, 1 for outlined objects (trees now, machines and rocks later). The water is
  masked out, as it is in the browser's outline pass.
- **Edge detection:** the composite reads that target and the scene's depth, and marks an edge where an
  outlined object is the nearer side and the depth jumps by 3.5 %, the normal turns, or the flag
  changes.
- **The line:** it darkens the colour to 8 % at 85 % strength, fading between 60 and 220 m.

**Packaging:** the packs and their credits are copied beside the program (`models/`) and into the
preview zip.

### CI results

![The smoke run's last frame with the trees and outlines, on the CI runner (software GPU)](images/native_phase63_frame.png)

These numbers come from a Windows runner with WARP, a software GPU. On commit `354ce3c`, **24 of 24 tests
pass**, including the new `forest` (Linux 15 of 15).

**Trees:** 2,774 on the map. Drawn this frame by tier: 4, 19, 28 and 870 (the coarsest). 36 cast
shadows, in 30 draw calls.

**Pixels:** trees 55,855, ground 689,234, water 176,493, drawn by nothing 0.

**GPU memory:** the view now holds 71.1 MB (tree meshes and instances, plus the normal and flag
target).

**WARP timing, last frame:** scene 588 ms, composite 34 ms (outlines included). Again, speed has to be
measured on real hardware.

**The first trees frame showed every near tree as the same pine and the distant ones as bare trunks.**
`SV_VertexID` does not count the draw's start vertex on every device (WARP here), so every draw read
the first model. Each mesh's first vertex now comes in the draw constants.

**One CI attempt failed in `gpu_grains`.** That is the GPU grain solver's closed-loop comparison, and
this phase doesn't touch it. Every single-step comparison was exact. One statistic over the 10-second
chaotic run (the lowest grain) fell just outside its tolerance. A re-run of the same commit passed.

## 6.4 Rocks, boulders and the land beyond the map

Branch `native/phase6-rocks`.

**Placement, bit for bit** (`src/scenery/rocks.hpp`, ports of `scenery.ts`):
- **Boulders** (`Boulders`): the same generator (seed 5), the quarry rubble, the meadow stones and the
  scree, each seated on the ground as the browser seats it (the shape turned by its Euler angles, raised
  until no vertex is below the ground, then bedded 8 % of its size).
- **Big rocks** (`Rocks`, seed 11): position, size, rotation and the depth they sink into the slope.
- **The land beyond the map** (`createFarTerrain`): the 2.4 km plane of 301 x 301 vertices, its heights
  (6 m down under the map, 0.15 m down on its edge), colours (meadow, woods, crags, snow, river bed),
  rockiness and normals (three.js's `computeVertexNormals`, with its single-precision sums).
- The test `rocks` checks them against the browser's own output: all 190 boulders (shape, size, and
  position and rotation as Rapier's single-precision body holds them), all 85 rock matrices, and the
  land's vertex and index counts with hashes of every attribute and the triangles. All equal.

**Drawing:**
- **Rocks and boulders:** the rock pack's 11 shapes, in the same vertex buffer as the trees. One
  instanced draw per shape, with a full matrix per instance. Vertex colour times the instance colour
  (white, `ROCK_PLAIN`), standard material at roughness 0.9, flat. They cast and receive the sun's
  shadows and are outlined. Those outside the picture are skipped.
- **Boulders stay where they were seated** until the physics moves them (boulder bodies come with the
  machines).
- **The land beyond the map:** one indexed mesh (180,000 triangles), drawn with the ground's material
  and receiving shadows. It is not in the outline pass, as in the browser. Its `rocky` attribute has one
  component, so loose and bare earth read 0, as WebGL fills them.
- **All 6,493 trees**, now including the 3,719 beyond the mountains. The per-frame lists of trees and
  rocks hold 8,192 entries.
- **GPU memory:** the model meshes and the land's buffers are copied once into GPU memory, rather than
  read from upload memory every frame.

**Windows headers:** `far` is a macro there. One build failed on a variable of that name, now renamed.

### CI results

![The smoke run's last frame with the boulders, rocks and the land beyond the map, on the CI runner (software GPU)](images/native_phase64_frame.png)

These numbers come from a Windows runner with WARP, a software GPU. On commit `1af3596`, **25 of 25 tests
pass**, including the new `rocks` (Linux 16 of 16).

**Rocks:** 190 boulders and 85 big rocks. This frame draws 109 of them, and 32 cast shadows.

**Trees:** 2,774 on the map and 3,719 beyond it. Drawn by tier: 4, 19, 28 and 1,168 (the coarsest tier
now includes trees beyond the mountains).

**Pixels:** rocks 17,672, trees 55,751, ground 672,411 (the land beyond the map included), water
175,748, drawn by nothing 0.

**GPU memory:** the view holds 77.2 MB, 6.1 MB more than 6.3 (the land's vertices and indices, and the
rock instances).

**WARP timing, last frame:** scene 609 ms, composite 37 ms. Speed has to be measured on real hardware.

## 6.5a The machines, at rest

Branch `native/phase6-machines`.

**The rigs, bit for bit** (`src/machines/*_rig.hpp`, ports of the browser's `src/*Model.ts`): every machine's
scene graph as the browser's rig loader builds it from its model: the parts regrouped into joints (house,
boom, stick, bucket, arms, axles, steering knuckles, outrigger beams, ramps, legs), the geometry rebuilt
where the browser rebuilds it (cylinders, belts, deck planks, drawbar, tracks), repainted to the fleet's
worn ochre (`paint.ts repaint`), with each mesh's material, shadow flags and visibility. The test
`machines` checks 20 graphs (the 15 machines, the three hook blocks' own and the transporter's trailer)
against the browser's own output: every mesh in traversal order, its material, flags, effective
visibility, world matrix at rest, vertex count and hashes of its positions, colours, normals and instance
matrices. All equal.

What had to be exact for that:
- three.js's maths at r187 (`sim/three_math.hpp`): matrix compose and decompose, quaternions from Euler
  angles and axis-angle, `lookAt`, normal matrices, `CylinderGeometry`, `TorusGeometry` positions and
  `toCreasedNormals`, in double precision in JavaScript's order.
- `GLTFLoader`'s node matrices (decomposed and recomposed in double), and material colours read from the
  file's JSON as doubles (cgltf keeps single precision).
- `Math.pow`, `sin`, `cos`, `atan2` and `hypot` as V8 computes them. **Caveat:** the references come from
  node 22 (V8 12.4). A browser with another V8 may differ in the last bit of `pow`; the game does not
  depend on that, the bit-exact test does.

**The fleet** (`src/machines/fleet.hpp`): the rigs at `main.ts`'s spawn spots, set down as each class
sets its body down (a wheel's radius and 0.15 m above the ground for the wheeled machines, 0.2 m for the
cranes, `ride` and 0.25 m for the crawlers, the transporter on the highest ground along its length), the
crane hooks under their booms' heads with the first rope length, the recovery crane's two hooks under
their sheaves, the trailer with its tractor. A Linux test builds it on flat ground: 15 machines, 20
graphs, 367 placed meshes, all finite and above the ground.

At rest means the joints as the models hold them (the boom, stick and bucket where the rig leaves them,
outriggers stowed), not the classes' first poses; the walking excavator stands on its legs as built
(foot placement comes with its physics). Nothing moves yet: physics and driving are 6.5b.

**Drawing** (`scene.hlsl machines_vs / machines_ps`):
- Each shown mesh once per placement (an instanced mesh, such as the transporter's wheels, once per copy),
  in the models' vertex buffer, with its own matrix and normal matrix: 241 meshes, 367 placements, 823,390
  triangles.
- `MeshStandardMaterial` as three.js computes it: the material's colour times the vertex colour,
  roughness and **metalness** (diffuse times 1 − metalness, specular from 0.04 towards the albedo), flat
  shading from the screen-space derivatives or the mesh's normals, the hemisphere and the sun, the sun's
  shadow, fog.
- Single-sided materials with their back faces culled, double-sided ones from both sides with their
  normals turned; the car shells' back faces at 45 % (`carModel.ts`). three.js's front faces are
  counter-clockwise on screen, Direct3D's clockwise by default, so the machine pipelines set
  `FrontCounterClockwise` (`GraphicsDesc::front_ccw`). The first CI frame, without it, showed the
  machines' inner faces in their own shadow.
- The glass blended over the rest after the grains, not in the depth buffer nor the outline pass.
- The casters into the sun's shadow map; outlined; `what` = 6 for the smoke checks.
- `--look X Z` aims the camera at another spot from farther away; the CI smoke run `app_smoke_machines`
  looks at the yard (`--look 10 4`) and checks that the machines are drawn, cast shadows and show up.

**Memory:** the machines' vertices are unshared, as the browser holds them: 2.37 million vertices of
36 bytes, 81.5 MB of GPU memory. Smaller layouts (no normals for flat meshes, half floats) are possible
later; they are left until the look is settled.

### CI results

![The machines' yard on the CI runner (software GPU), from the second smoke run](images/native_phase65_frame.png)

These numbers come from a Windows runner with WARP, a software GPU. On commit `a15dd52`, **28 of 28 tests
pass**, including the new `app_smoke_machines` (Linux 18 of 18).

**Machines:** 15 machines, 241 meshes, 367 placements; 241 draw calls, 228 into the shadow map. In the
trench view they stand in the distance (13,673 machine pixels).

**GPU memory:** the view holds 158.8 MB, 81.6 MB more than 6.4, for the machines' vertices.

**WARP timing, last frame of the trench view:** scene 958 ms (609 ms in 6.4), composite 42 ms. A
software rasteriser drawing 823,000 more triangles; speed has to be measured on real hardware.


## 6.5b Driving: the cars and the dump trucks

The wheeled machines of the browser run on one chassis (`src/chassis.ts`, `TruckChassis`): a Rapier body
with hull colliders, held up by ray-cast tyres whose springs, soil shear and rolling resistance are worked
out in the game's own code, eight sub-steps a frame, and handed to Rapier as impulses. 6.5b ports it with
its two users that only drive:

| Browser | Native | What it holds |
|---|---|---|
| `chassis.ts` | `machines/chassis.hpp` (`Chassis`) | the tyres (spring and damper on each ray, tandem and axle load sharing, Janosi–Hanamoto shear with relaxation, anti-lock, traction control, limited-slip lock), the automatic drive (spool, power limit, governor, engine brake, hold brake on slopes), Ackermann steering eased with speed, ground types (compact, loose with sinkage, rock, wet), tyre ruts, the frame ploughing loose fill |
| `car.ts` | `machines/car.hpp` (`Car`) | the site car (rear drive) and the crew wagon (four-wheel drive): one hull from the side profile |
| `truck.ts` | `machines/truck.hpp` (`DumpTruck`) | the DT-25 and HT-30: frame, cab and tipping body colliders, the ram (I/K), the load in the body as grains (`Bed`), its mass moved onto the body's collider |
| `main.ts` (machines, input, camera) | `machines/driven.hpp`, `app/app.cpp` | the four machines at the Fleet's spawn spots, stepped where the browser steps its machines; the active one takes the keys, the others an idle input; the camera eases to 2.2 m over the active machine |

What the chassis needs from Rapier comes through five new calls of the C boundary (ABI 4): convex hulls and
cylinders with a given mass or density and collision groups; a collider moved on its body (the steered
wheels); velocities read and impulses applied in batches; and ray casts with a groups filter that skip
the machine's own body. A machine's tyre rays are cast in one call and its impulses applied in one call,
in the browser's order. The FFI also reads a body's mass properties, for tests and diagnostics.

The browser's maths has to be met exactly: `Math.exp`, `Math.tanh`, `Math.tan` and `Math.atan` as V8
computes them (`terrain/js_exp.hpp`, a port of V8's fdlibm, checked against node in `js_math`), and
three.js r187's vector and quaternion order of operations (`sim/three_math.hpp`).

**One finding in Rapier.** The crew wagon drifted from the browser from its second step, by about one
part in 10⁸ of angular velocity. The cause was its principal inertia, 1 ulp off: Rapier gets it from
glamx's 3×3 symmetric eigen solver, which calls `acos` and `cos` on `f32`. In WebAssembly those are Rust's
port of musl's libm; natively they are the platform's (glibc, MSVC), which round differently now and then.
glam's own `libm` feature doesn't reach glamx, whose inherent `f32` calls always win under `std`. A copy of
glamx 0.3.1 in `engine/vendor/glamx` routes those three calls through the `libm` crate (see its `DIRT.md`),
and the workspace patches crates.io to it. In WebAssembly this is exactly what was computed before.

### Bit for bit

`native/tests/reference/make_driving_reference.ts` runs the browser's own modules in node:
- the real map, the DT-25, HT-30, site car and crew wagon at their spawn spots;
- 720 steps (12 s) of scripted driving: accelerating, steering both ways, braking, reversing, the trucks
  tipping their bodies;
- grains poured into the DT-25's body while it waits.

`driving` replays it natively and compares every value: each machine's position, rotation and
velocities, steering, torque, pedals, gear, tip, payload, every wheel's nine states, the grains each
step, and the ground's hashes at the end. **195,840 values, 0 differences.** A second part builds the app's
set-up (the Fleet and `Driven`), drives the DT-25 for 5 s (19 m, 24 km/h) and checks that the others
stay put and the placements follow the bodies.

### In the app

- W/S throttle and brake, A/D steer, I/K tip the dump body (by key position, so the same keys on AZERTY).
- V or Tab switches to the next machine. Vsync moves to F2.
- The camera follows the active machine once you drive or switch. Before that it starts on the trench.
- The machine instances are rewritten each frame into a region per frame in flight (an upload ring of
  367 placements × 128 bytes).
- `--drive`: the DT-25 drives itself. The `app_smoke_drive` CI run checks it travels more than 5 m and the
  others under 1 m. Its last frame is published as `ci_driving_frame.bmp`.

### CI results

![The DT-25 driving itself on the CI runner (software GPU), frame 300 of the --drive smoke run](images/native_phase65b_drive.png)

**Tests:** on commit `934bd80`, **31 of 31 tests pass on Windows** (MSVC), including the new
`app_smoke_drive`, and **20 of 20 on Linux** (GCC).

**Bit-exact under both compilers:** `driving` gives 195,840 values and 0 differences on both. The
app set-up drives the DT-25 18.9 m to 24.5 km/h in 5 s, and the other three stay put (0.0 m).

**Smoke run:** after 300 frames of `--drive`, the camera on the truck sees 213,333 machine pixels. The
ruts its tyres pressed into the meadow show behind it.

The picture shows the main gap: the DT-25 has driven into the BZ-24 dozer and through it. The
machines that do not drive yet are only drawn: they have no bodies or colliders until their own steps
(6.5c, 6.5d). Until then, a driven machine passes through them.

### Not in 6.5b

Left for the next steps, as in the plan:
- Colliders for the 11 machines that do not drive yet (they come with their chassis in 6.5c and 6.5d).
- The browser's props (pallets, pipes) and pushing between machines (`machineContact`). The native world
  has no props yet, and nothing pushes a machine with no one driving it.
- Tyre prints (`traces.ts`), drawn as decals in the browser.
- Trees and boulders as bodies a machine can knock over.
- Putting machines to sleep when they are far and still (`Sleeper`); resetting a machine.
- Tracked machines, tools, digging and loading a truck from a bucket: 6.5c. Cranes, transporter and
  walker: 6.5d. A dashboard, machine bar and sounds come with the interface.

## 6.5c-1 The excavator

The excavator is the browser's main machine and the first to dig. It is the first tracked machine, the first
with a hydraulic arm, and the first to change the ground with a tool. 6.5c-1 ports it with the shared parts
the other tracked and tool machines will reuse:

| Browser | Native | What it holds |
|---|---|---|
| `excavator.ts` | `machines/excavator.hpp` (`Excavator`) | the four joints (swing, boom, stick, bucket), which ramp to the commanded speed and slow while cutting or loaded; the house collider swinging with the house; ground contacts under the rollers and round the idlers and sprockets; the belly ploughing loose fill; the arm's and payload's weight on the chassis; the bucket cutting the ground into grains (`GranularSim.excavate`), bearing on it or on rock; a kinematic bucket body following the bucket |
| `tracks.ts` | `machines/tracks.hpp` | travel and steering to belt speeds, the belts' ramps, the frame ploughing, ruts pressed under the shoes |
| `machineContact.ts` | `machines/tool_push.hpp` (`ToolPush`) | a tool meeting another machine: contact queries for the bucket, boom and stick, a spring with friction, the reaction on the excavator's own frame, the stall when the arm can push no further, and the register of machines being pushed (a pushed truck lets go of its hold brake) |
| `main.ts` | `machines/machine.hpp`, `driven.hpp` | the `Machine` base that the chassis and the excavator share; the excavator first in the list and active at the start, as in the browser |

The C boundary goes to ABI 5, with four new things a tool needs:
- capsule and round-cuboid colliders (the excavator's track frames and carbody);
- a kinematic body's next pose, set in batches (the bucket);
- world centres of mass, read in batches;
- contact queries with a ball, a capsule or a collider's own shape, filtered by groups and excluding the machine's own bodies. Each hit returns the other body's mass, velocities and centre of mass, so the push is worked out in C++ in one call per tool.

As in rapier.js, a collider-shape query uses the shape the collider was built from.

### Bit for bit

`native/tests/reference/make_excavator_reference.ts` runs the browser's own modules in node:
- the real map, with the excavator at its spawn spot and a DT-25 parked within reach.
- A small scripted operator reads the joints and does two full loading cycles: drive up and turn, swing round, lower, dig, curl and lift, swing over the truck's body, dump.
- Then it presses the bucket onto the truck's side, so the arm pushes the truck.
- The operator's inputs are written out with the state, so the native test replays them exactly.
- The tracks' random soil throw uses the same seeded generator on both sides.

Over 3,600 steps (60 s) it digs 5.22 m³ and leaves 1.73 m³ in the truck's body. The arm then pushes the
truck for 266 steps.

`excavator` replays it natively. It compares:
- 356 values of the rig and the bucket (shape, hull, contacts);
- each step, the excavator's pose, velocities, joints, belts, cut resistance, load, slips and every track contact's state, the push totals, and the truck's full state;
- the grains each step, and the ground's hashes at the end.

**551,156 values, 0 differences.** It matched on its first run. The `app fleet` part of `driving` now
builds five machines and drives the excavator 4.5 m in 5 s (1.5 m/s at most on tracks); the four others
stay put.

### In the app

- The excavator is the first machine and active at the start, as in the browser.
- Controls:
  - W/S and A/D drive the tracks;
  - E/Q swing;
  - I/K boom;
  - J/L stick;
  - U/O bucket.
- These go by key position, as in `input.ts`, so the keys are the same on AZERTY.
- The overlay shows its speed, joint angles, load and whether it is cutting.
- `--drive` now drives the excavator. `app_smoke_drive` expects more than 3 m for a tracked machine.

### CI results

![The excavator driving itself on the CI runner (software GPU), frame 300 of the --drive smoke run](images/native_phase65c_excavator.png)

**Tests:** on commit `427b716`, **32 of 32 tests pass on Windows** (MSVC), including the new `excavator`,
and **21 of 21 on Linux** (GCC).

**Bit-exact under both compilers:** `excavator` gives 551,156 values and 0 differences on both, and
`driving` still gives 195,840 values and 0 differences.

**Smoke run:** `app_smoke_drive` passes. After 300 frames of `--drive`, the camera is on the excavator, and
its tracks have pressed two ruts into the meadow behind it.

### Not in 6.5c-1

- Props and boulders pushing back on the bucket (`propReaction`), and stones unearthed by the bucket (`stones.ts`). These come with props and stones.
- Track prints (drawing).
- The walking excavator (6.5d).
- Bodies for the machines that do not drive yet.

## 6.5c-2 The dozers

The BZ-24 bulldozer and the CZ-7 crawler dozer are one class in the browser (`Dozer`), built on the tracked
base that the recovery crane will also use (`Crawler`). 6.5c-2 ports both, with the stones' bookkeeping:

| Browser | Native | What it holds |
|---|---|---|
| `crawler.ts` | `machines/crawler.hpp` (`Crawler`) | the body and track-frame capsules; the track contacts along the bottom run (the ground felt over a shoe's footprint, from the height grid) and round the idlers and sprockets; shear-grip belts on a power-limited hydraulic drive; ruts, spinning tracks scuffing loose fill, the belly ploughing, fill cleared from the tracks' way; no hopping (`steady`) |
| `dozer.ts` | `machines/dozer.hpp` (`Dozer`) | the blade's lift, pitch and tilt; automatic blade control (with the lift key off it holds its depth below the ground ahead, and eases up when the tracks slip under a cut); the blade working the ground (`Terrain::blade_cut`, already ported); the machine feeling the cut, the heap's drag and rock under the edge; clods breaking off the heap as grains; the blade meeting other machines (`ToolPush`); a kinematic blade body |
| `dozerModel.ts` | `machines/dozer_rig.hpp` | the specs gain their physics: track layout, blade size, solids and masses, drive, lift range, push force |
| `stones.ts` | `machines/stones.hpp` (`Stones`) | how many stones the cut soil holds (more over the rock), their sizes and random draws; the stones themselves come out through a hook for boulders, which the native world does not have yet |

The FFI goes to ABI 6 with one call, `dirt_physics_set_velocities` (`setLinvel` and `setAngvel` in batches),
which the crawlers' steadying uses.

### Bit for bit

`native/tests/reference/make_dozer_reference.ts` runs the browser's own modules in node:
- the real map, both dozers at their spawn spots, and a DT-25 parked across the CZ-7's way;
- the game's per-frame `updateVisual` after every step, because the blade control reads the pose it leaves;
- two scripted operators. Each phase lasts until a condition or a step count. The phases:
  - **BZ-24:** lowers its blade into the ground, cuts and pushes a heap (steering a little), lifts, backs up turning, tilts and pitches the blade, cuts again, then back-drags.
  - **CZ-7:** cuts a strip, lifts, steers to the truck and pushes it sideways, then backs off.

The two dozers dig 23.4 m³ and 2.0 m³. The BZ-24's heap reaches 5.4 m³ and spills clods as grains. The CZ-7
pushes the truck for 436 steps, about 7 m. One `Stones` serves both, as in `main.ts`. Its boulders are left
out in the reference as in the native world, so the count, sizes and random draws run the same on both sides.

`dozer` replays it natively. It compares:
- 564 values of the rigs (track contacts, the blade's grains shape and hull, the edge);
- each step, both dozers' pose, velocities, joints, belts, slips, heap, cut, blade control, spill debt, every track contact and the push totals, and the truck's full state;
- the grains each step, and at the end the stones and the ground.

**737,365 values over 2,400 steps (40 s), 0 differences.** The one bug the comparison found: the blade's pose
was never handed to the grain solver. The grains disagreed from the first clod that spilled, at step 361.

### In the app

- The dozers come after the excavator, in the browser's order, and share the world's `Stones`.
- Controls (by key position, so the same keys on AZERTY):
  - I/K lift the blade; let go and the automatic control holds its depth;
  - U/O pitch the blade;
  - E/Q tilt it;
  - W/S and A/D drive.
- The overlay shows the blade's angles, the heap, what has been dug, and whether it is cutting.
- `driving`'s app check now builds seven machines and checks the six idle ones stay put.

### CI results

**Tests:** on commit `65721ff`, **33 of 33 tests pass on Windows** (MSVC), including the new `dozer`, and
**22 of 22 on Linux** (GCC).

**Bit-exact under both compilers:** `dozer` gives 737,365 values and 0 differences on both. `excavator`
(551,156) and `driving` (195,840) still give 0 differences, and the app check passes with seven machines.

### Not in 6.5c-2

- Stones as boulders, and boulders and logs pushing back on the blade (`propReaction`): they come with props.
- The ripper: the browser's dozers have none.
- Track prints (drawing).

## 6.5c-3 The loaders and the grader

The three remaining digging machines on wheels, each ported step for step from its browser class:

| Browser | Native | What it holds |
|---|---|---|
| `loader.ts` | `machines/loader.hpp` (`WheelLoader`) | the articulated WL-19: the front frame and its colliders turned about the hinge, four ray-contact tyres (the rear axle oscillates and shares its load), soil-shear grip with slip damping kept under what the body takes at the contact, a hydrostatic drive; the arm and the bucket held level; the bucket digging into grains, the ground bearing it, rock under the edge, the bucket pushing machines; the arm and load weighing on the front frame |
| `grader.ts` | `machines/grader.hpp` (`MotorGrader`) | six tyres (tandem rear axles sharing their load, undriven front wheels), the moldboard's lift, bank, circle, side shift and pitch, the blade digging and carrying its windrow, the rear ripper loosening the ground, the blade pushing machines |
| `backhoe.ts` | `machines/backhoe.hpp` (`BackhoeLoader`) | four-wheel drive and Ackermann front steering; a loader bucket on the front and a backhoe on its swing post, each a tool that digs, pushes machines and has its own kinematic body; the seat turned round (C), the machine braked while facing the backhoe; two stabiliser legs let down until the rear tyres lift, each pad a stiff damped spring holding its spot sideways; the backhoe held off the machine's rear, wheels and legs |

Shared pieces: `machine.hpp` gains a rig node's triangles in its own frame (as the grains' bucket shape
gathers them) and world position and rotation from a matrix; `tool_push.hpp` gains `contactMass` (the
mass the body shows at a contact point along a direction, `machineContact.ts`); `chassis.hpp`'s tyre
ground work becomes a free function the three machines share.

The FFI goes to ABI 7 with two calls the tyres and pads need, both read in the middle of a step, after the
impulses applied so far, exactly as the browser's Rapier reads them:
- `dirt_physics_velocity_at_points`: a body's velocity at a batch of points (`velocityAtPoint`);
- `dirt_physics_read_inv_inertia`: inverse mass and world inverse inertia (`contactMass`'s inputs).
`ffi` checks both (the velocity at the centre of mass equals the linear velocity bit for bit, a point a
metre off adds ω × r, bad input refused).

### Bit for bit

Three references run the browser's own modules in node, each machine at its spawn spot on the real map:
- **Wheel loader** (`make_loader_reference.ts`, a DT-25 parked nearby): lowers its bucket, digs into the
  meadow, crowds and lifts, backs up turning, drives to the truck, dumps over its side, then drives into
  the truck so the bucket pushes it. It digs 3.4 m³, puts 1,246 kg in the truck and pushes it 392 steps.
- **Motor grader** (`make_grader_reference.ts`, a DT-25 ahead): cuts with the blade banked, circled and
  shifted, carries the windrow, rips, and pushes the truck with the blade. It digs 6.6 m³, rips 0.85 m³
  and pushes for 215 steps.
- **Backhoe loader** (`make_backhoe_reference.ts`): digs with the loader bucket, lifts, backs up; turns the
  seat round, lets the stabilisers down until the rear tyres lift, digs with the backhoe, lifts (held off
  the machine for 300 steps by the keep-clear guard), swings aside, dumps, swings back, raises the
  stabilisers, turns back and drives off with the backhoe dragging. 13.5 m³ dug by both buckets.

`loader`, `grader` and `backhoe` replay them natively and compare, each step, the machine's pose,
velocities, joints, drive command, every tyre's state, the tools' digging state and push totals (and the
truck's full state where there is one), the grains, and at the end the ground:

| Test | Values | Steps | Differences |
|---|---|---|---|
| `loader` | 213,652 | 2,400 | 0 |
| `grader` | 237,604 | 1,900 | 0 |
| `backhoe` | 202,489 | 2,200 | 0 |

The comparisons found two summation-order slips: the grader's load (`reduce((s, b) => s + b.load +
b.dragged)` adds left to right), and the backhoe's dug total (`moved += dl + dh` adds the two first).

### In the app

- The three come in the browser's order (`main.ts`: excavator, loader, backhoe, dozers, grader, trucks,
  cars): ten machines drive now.
- New keys, by key position as in the browser (`input.ts`):
  - T/G (aux 1): the grader's blade pitch, the backhoe's stabilisers;
  - B/N (aux 2): the grader's ripper;
  - C: turns the backhoe's seat round. Contours move to X, the browser's key.
- The overlay shows each machine's joints, load and what it has dug; the backhoe's line says which way
  the seat faces.
- `driving`'s app check builds ten machines and checks the nine idle ones stay put; the app's
  `--drive` smoke run expects ten.

### CI results

**Tests:** on commit `4f58a0a`, **36 of 36 tests pass on Windows** (MSVC), including the new `loader`,
`grader` and `backhoe` and the three app smoke runs (`--drive` with ten machines), and **25 of 25 on Linux**
(GCC).

**Bit-exact under both compilers:** `loader` (213,652 values), `grader` (237,604) and `backhoe` (202,489)
give 0 differences on both, as do `excavator` (551,156), `dozer` (737,365) and `driving` (195,840).

### Not in 6.5c-3

- Boulders and logs pushing back on the buckets and blades, loads pressed into props, moving decks under a
  tyre: they come with props.
- Stones unearthed by the buckets (`onNativeCut`), tyre prints (drawing).

## 6.5d The cranes, the transporter and the walker

> The walker described here stood on legs. The native game now has the Walker Mk II on four sprung track modules in its place
> ([WALKER_MK2.md](WALKER_MK2.md)); `legs.hpp`, `walker_rig.hpp` and the `walker` parity test are on branch
> `archive/walker-legs`.

The last five machines, each ported step for step from its browser class:

| Browser | Native | What it holds |
|---|---|---|
| `crane.ts` | `machines/crane.hpp` (`TruckCrane`), `crane_rig.hpp` | the TC-16 and the MC-60 on their chassis: slew, luffing boom and their colliders placed each step, a hook block on a rope joint whose length the winch sets, a sling to what the hook takes hold of, four outriggers (beams out, jacks down until the tyres unload, each pad a stiff damped spring), a rated-load limiter over tyres or outriggers that stops the motions that would overload it |
| `recovery.ts` | `machines/recovery.hpp` (`RecoveryCrane`) | the RC-30 on crawler tracks (the crawler port of 6.5c-2): its house and boom, two hook blocks on one winch, taking hold with one hook or both, a limiter over the edge of the tracks |
| `transporter.ts` | `machines/transporter.hpp` (`Transporter`) | the TL-60 tractor on its chassis, the trailer a body of its own on a drawbar joint with eight bogie tyres, two ramps let down until their tips rest on the ground (bisection with rays) and put up again, the deck and ramps as colliders machines stand on, what rides on it counted as hauled |
| `legs.ts`, `excavator.ts` | `machines/legs.hpp` (`Legs`), the walker's parts of `excavator.hpp`, `walker_rig.hpp` | the walking excavator: four planted feet, each leg an actuator holding its hip at the height that keeps the body level within its reach and pushing the body along against its foot as far as the foot's grip allows, a crawl gait with the body swayed over the three feet that stay down, each lifting foot swung to where the body will be over it; the excavator's arm and bucket at its size, kept off its own legs (the legs as clusters of spheres, points on the stick and bucket) |

Machines stand on the transporter's deck through their own running gear: every wheel and track ray now
reports what it hit, a hit on a moving body takes that body's velocity at the point as the ground's
(`propLoad.ts` `surfaceVel`), and no ruts or prints are made on a deck (`onDeck`). The crawlers' rays
pass through light loose things as the browser's `rayFilter` does.

The FFI stays at ABI 8 and gains the calls these need: impulse joints (rope, generic; added, removed,
anchors moved), setting poses, waking bodies, what a collider is part of (body, dynamic, groups), the
dynamic bodies a ball meets (the hooks taking hold), rays that pass through light bodies, and torque
impulses (the walker's strides). `ffi` checks each.

### Bit for bit

Five references run the browser's own modules in node, each machine at its spawn spot on the real map:
- **Truck cranes** (`make_crane_reference.ts`): the TC-16 drives, sets up on its outriggers, luffs, slews,
  pays its hook out and reels it in, packs up and drives off (it lifts no machine); the MC-60 sets up, and
  its hook takes hold of a 2.3 t car parked under it, hoists it, slews round with the limiter watching,
  sets it down and lets go.
- **Recovery crane** (`make_recovery_reference.ts`): drives and stops, lowers its boom and pays out both
  hooks onto a car parked under them, which they take hold of; it is hoisted, slewed round, lowered and
  let go, and the crane drives off turning.
- **Transporter** (`make_transporter_reference.ts`): drives and brakes, lets its ramps down; a car drives up
  onto the deck, the ramps go up, the transporter hauls it through a bend and stops, the ramps come down
  and the car backs off: 2.3 t hauled.
- **Walker** (`make_walker_reference.ts`): walks, turns on the move, stops (its feet re-centre with a few
  steps), reaches out and swings round, digs 81 m³, sweeps its arm past its own legs (held off them 498
  times) and backs away on a curve with the bucket dragging.

| Test | Values | Steps | Differences |
|---|---|---|---|
| `crane` | 721,570 | 3,000 | 0 |
| `recovery` | 436,666 | 2,600 | 0 |
| `transporter` | 702,271 | 3,600 | 0 |
| `walker` | 226,507 | 3,000 | 0 |

Two slips the comparisons found: a payload in tonnes divided as f32 (`mass / 1000` on Rapier's f32 before
promoting it), and the walker's reference grain solver keeping its starting limit of 3,400 grains (made
with the `main` solver), which the walker's big bucket reaches; the test sets the same limit.

### In the app

- All 15 machines drive, in the browser's order (`main.ts`). Their hook blocks and the trailer are drawn
  where their bodies are.
- As in `main.ts`: the TC-16's hook takes hold of no machine; the recovery crane's hooks do not take hold
  of the truck cranes' hook blocks, nor theirs of its hooks; the transporter counts what stands on its
  deck each step and wakes it while it is driven.
- Keys, by position as in the browser (`input.ts`): E/Q slew, I/K boom (the transporter's ramps), J/L
  hoist, U/O take hold / let go, T/G outriggers; the walker walks and turns on W/S and A/D.
- The overlay shows each crane's slew, boom, radius, rope, hook load against the limiter, outriggers and
  tonnes lifted, the transporter's ramps, deck load and tonnes hauled, the walker's feet down.
- `driving`'s app check builds 15 machines, checks the 14 idle ones stay put and the hooks' and trailer's
  placements follow; the app's `--drive` smoke run expects 15.

### CI results

**Tests:** on commit `a35dd4c`, **40 of 40 tests pass on Windows** (MSVC), including the new `crane`,
`recovery`, `transporter` and `walker` and the three app smoke runs (`--drive` with 15 machines), and
**29 of 29 on Linux** (GCC).

**Bit-exact under both compilers:** `crane` (721,570 values), `recovery` (436,666), `transporter`
(702,271) and `walker` (226,507) give 0 differences on both, as do `excavator` (551,156), `dozer`
(737,365), `loader` (213,652), `grader` (237,604), `backhoe` (202,489) and `driving` (195,840).

### Not in 6.5d

- Props, boulders and logs to lift (the hooks take hold of the dynamic bodies there are: machines), loads
  pressed into props: they come with props (6.6).
- The rope falls (drawing) and the sleeper (parked machines put to sleep): later steps.

## 6.6a Boulders and rocks as bodies

| Browser | Native | What it holds |
|---|---|---|
| `boulders.ts` (`Boulders`) | `scenery/boulders.hpp` (`Boulders`) | the 190 seated boulders, each a dynamic body with a convex hull of its rock model (density 2600, damping 0.1 / 0.25), put to sleep in their seats; the free slots a stone unearthed by a tool takes (`spawn`: a random rock, turned and spun, in one of the dug-out tints), reusing the oldest dug one past the limit; after each physics step (`surface`) boulders ploughing loose fill and buried ones lifted out of the ground |
| `rocks.ts` (`Rocks`) | `scenery/boulders.hpp` (`Rocks`) | the 85 big bedded rocks as hull colliders on one fixed body |
| `stones.ts` | `machines/stones.hpp` | `fromBucket`: stones the grains' native cuts turn up become boulders |
| the machines' `propReaction` | `machines/machine.hpp` (`prop_push`, `tool_contacts`) and each tool | the excavator's bucket, the dozers' blade, the loader's bucket, the grader's blade and the backhoe's tools feel the boulders they push and push back through their cylinders (the excavator's light ones capped at three times their weight a step); a dozer's blade or an excavator bucket held by a boulder stalls as it does on a machine |

The rock pack's positions in the browser are an interleaved buffer (position and colour, stride 6), and the
hull is built from the whole array, so the hulls' points include the colour triples. Native builds the same
point list (`hull_source`): with the six-float points every hull, mass and inertia matches.

The FFI stays at ABI 8 and gains: putting bodies to sleep and reading whether they sleep, setting
translations only, and a collider's contacts (`dirt_physics_contacts_with`: each solver contact of each
manifold with the other collider, the normal, the impulse, the point and which side the collider is on, as
the browser's `contactPairsWith` / `contactPair` give them). `ffi` checks each (115 checks).

### Bit for bit

`make_boulders_reference.ts` runs the browser's `Boulders`, `Stones` and `Rocks` with the BZ-24 dozer and the
excavator on the real map, in the browser's step order, `Math.random` seeded: the dozer comes down the quarry
floor with its blade in the ground into the rubble pile at the foot of the face, pushes, lifts, backs up and
pushes again; the excavator, beside the pile, digs among the boulders and dumps to its side, three times; the
grains report their cuts to `Stones`, and what they turn up becomes a boulder. Each step: the inputs, both
machines' state, the boulders' count, those awake and a hash of all their poses; every 30 steps every
boulder's pose; at the end the terrain.

| Test | Values | Steps | Differences |
|---|---|---|---|
| `boulders` (placement) | 1,901 | | 0 |
| `boulders` (bodies) | 372,967 | 3,000 | 0 |

### In the app

- The boulders and rocks are built from the renderer's rock pack before the machines, surfaced after every
  physics step, and the stones the tools and the grains' cuts turn up become boulders.
- Each frame the boulders are drawn where their bodies are: their instances are rewritten into a per-frame
  upload region while any moved, then the bedded rocks follow unchanged.
- The `--drive` smoke run expects 15 machines and at least 190 boulders.

### CI results

On commit `a0c0a2d`: **41 of 41 tests pass on Windows** (MSVC), **30 of 30 on Linux** (GCC); `boulders`
gives 0 differences on both.

### Not in 6.6a

- The reference unearths one stone; reusing the oldest dug boulder past the limit is ported but not run by it.
- The loader's, grader's and backhoe's pushes on boulders use the same `prop_push` as the dozer and
  excavator but have no boulder reference of their own.

## 6.6b Trees as bodies

| Browser | Native | What it holds |
|---|---|---|
| `trees.ts` (`Forest`) | `scenery/trees.hpp` (`Forest`) | the 2,770 trees on the map as trunk cylinders on one fixed body; trunks a machine smashes through when it comes fast and heavy enough (the contact filter, run inside the physics step), trees struck by a bucket or a blade until their strain gives, knocked down by a boulder or a falling log, or undermined by digging; a fallen tree in pieces (the stump, then a log with the crown on it, a body of its own), logs that bend and split where loads bear on them (machines driving over them, tools, boulders), the passing of a falling tree through the machine that felled it |
| `woodcut.ts` | `scenery/trees.hpp` (`TrunkProfile`, `Chips`); `app/renderer.cpp` (`break_face`) | trunk radius up each model; chips flying off each break; the torn end grain |
| `propLoad.ts` (`pressProp`) | `machines/machine.hpp` (`press_prop`, `PropLoads`) | what the wheels and tracks put on the logs they drive over, borne into the log at the next step |
| `main.ts` `treeHitters` | `Machine::tools()`, `Machine::swing_speed()` | every machine's tools, then the machines with none |

The FFI stays at ABI 8 and gains: cones, active hooks, the trees' contact filter (trunk colliders with the
work that breaks them, the machines' motion before each step, a log's passing body, the smashed pairs taken
after the step), a collider's contact pairs and one pair's manifolds as the browser reads them, a body's
colliders, body kinds and damping. `ffi` checks each (134 checks).

The browser's collider wrappers are looked up by index alone. A collider removed since the last step still
has its pairs in Rapier's narrow phase until the next one: `contactPairsWith` then hands the callback the
collider now at that index, or null, and the callback throws on null (the binding drops the error). The
machines' prop reactions and the forest's log loads therefore skip a log split a step earlier; native does
the same in `dirt_physics_contacts_with` and `dirt_physics_pairs_with`.

### Bit for bit

`make_trees_reference.ts` runs the browser's `Forest` (built before the boulders, as `main.ts` does) with an
excavator, the BZ-24 dozer and the DT-25 dump truck in a stand of trees on the real map, in the browser's step
order, `Math.random` seeded (the chips and three.js's object ids, which draw on it too): the truck drives into
the trees and backs out, the dozer pushes through them, backs and pushes again, the excavator sweeps its
bucket through the trunks. Each step: the inputs, the three machines' state, trees knocked, logs broken,
pieces, chips, a hash of the pieces' poses and of every trunk's strain, the boulders and the grains; every 30
steps every piece and the near trees; at the end the terrain.

| Test | Values | Steps | Differences |
|---|---|---|---|
| `trees` | 249,255 compared | 3,000 | 0 (30 trees knocked, 12 logs broken, 72 pieces) |

### In the app

- The forest is built on the renderer's trees and the vegetation pack, before the boulders; the machines' motion
  goes to the contact filter before each physics step, the forest steps after it, and each frame it is told
  where the ground changed and the chips fly.
- Fallen trees leave the tree draws. Their pieces go through the rock draws, whose instance now carries a kind
  and a height range: the tree's near model, keeping the faces whose centre lies in the piece's range (as
  `clipModel` does), the torn end grain at each break and the chips.
- The end grain is `breakFace` at unit radius, scaled to the trunk; native keeps 8 seeds where the browser
  makes each face from the piece's own seed, so the splinters differ in shape. The ring texture is worked out
  in the pixel shader from the face's texture coordinates.

### CI results

On commit `75b2bdb` (the forest's physics): **42 of 42 tests pass on Windows** (MSVC), **31 of 31 on Linux**
(GCC); `trees` gives 0 differences on both. On commit `16f53b3` (the forest in the app, its pieces drawn):
42 of 42 on Windows, the app's smoke runs included.

### Not in 6.6b

- No smoke run fells a tree, so the drawing of pieces, end grain and chips has not yet been seen in a CI frame.
- The trees' level-of-detail swap and crown unblocking for pieces (`Forest.update` beyond the chips): pieces
  always draw the near model.

## 6.6c Props as bodies

`src/props.ts` becomes `native/src/scenery/props.hpp` (the props: site cabins, containers, toilets, fuel tank,
light tower, pipes, pallets, blocks, barriers, cones, bales, fences, signs, power line, the farm, the bridge),
`crops.hpp` (the corn and wheat fields) and `props_geometry.hpp` (their meshes).

- Every prop is built in the browser's order from the same kit of primitives, so the colliders, groups and
  bodies come out identical. Breakable props are sensors (`dirt_physics_set_sensor`, new in ABI 8) whose hits
  are read with `dirt_physics_intersections_with` and `dirt_physics_intersection_pair`, which resolve the
  other collider by index as rapier.js does.
- `Props::step` runs after the forest with the hitters `main.ts` builds (the machines' bodies and their
  speeds); broken props turn into debris bodies, fallen power-line spans drop their wires.
- Crops flatten where the ground changed under them, as `Crops.onSurfaceChanged` does.

### Bit for bit

`props_tests` builds the forest, boulders, rocks, props and crops, then drives the four machines through the
yard for 2,400 steps. It compares every step the loose, movable and debris bodies, every 30 steps every list,
and after building and at the end the crop counts and a hash of their matrices.

| Test | Values | Steps | Differences |
|---|---|---|---|
| `props` | 254,146 compared | 2,400 | 0 (9 props broken, 23 debris bodies) |

### In the app

- Props are drawn through the machines' pipelines (vertex pulling, one instance per part), in the shadow and
  main passes. Each frame the movable props, loose props and debris take their body poses; broken parts follow
  their debris body; fallen spans are hidden.
- Crops are one instance set of corn and one of wheat; flattened plants get a zero matrix.
- The meshes were checked by drawing a dump of every triangle with back faces culled (no missing faces).

### CI results

On commit `c138aa1` (the props' physics): **43 of 43 tests pass on Windows** (MSVC), **32 of 32 on Linux**
(GCC); `props` gives 0 differences on both. On commit `226ee79` (props and crops drawn): 43 of 43 on
Windows, the app's smoke runs included.

### Not in 6.6c

- No smoke run checks the props' draw counts, so their drawing has been checked only by the triangle dump.

- The sign lettering is drawn as coloured bands and the fence mesh as thin bars, not textures.
- Crops are drawn without per-instance culling (about 1.5 million triangles with every plant).
- No outlines on props.

## 6.7 Tyre and track prints

`src/traces.ts` becomes `native/src/machines/traces.hpp`: each tyre or track bearing on soil lays a strip
behind it, a segment every 0.3 m. Tyres print a lug tread, tracks their grouser bars. A print fades between
200 s and 360 s, follows a rut that deepens under it, and disappears where the ground has since moved more
than 9 cm. The CPU side is a line-for-line port: the emitters, a ring of 6,000 segments per kind (positions,
texture coordinates and birth times stored as the browser's `Float32Array`s), the check against the ground,
and the tread textures' texels.

- The machines reach the one shared set through `Machine::traces`, as the browser's machines reach the
  `traces` singleton. Tyres call it from `tyre_ground` (car, trucks, loader, grader, backhoe, the
  transporter's trailer); crawler tracks call it from `track_print` (excavator, dozers). Each is keyed by
  body and wheel or track, as the browser keys them.
- The prints change nothing in the simulation: each print is touched before the rut under it is pressed, so
  it reads the same heights as in the browser.

### Bit for bit

The loader, grader, backhoe, transporter and props references now also attach the browser's `traces` to their
terrain and step it once per physics step (`tests/reference/traces_ref.ts`). Every 60 steps, and at the end,
they write each kind's count, next, check and the hashes of its arrays. The props reference also writes the
hashes of the tread textures' bytes. Tracks are covered by the props run (excavator and dozer); tyres by
all five.

| Test | Values | Prints at the end | Differences |
|---|---|---|---|
| `loader` | 214,308 | 313 tyre segments | 0 |
| `grader` | 238,132 | 395 tyre segments | 0 |
| `backhoe` | 203,097 | 161 tyre segments | 0 |
| `transporter` | 703,247 | 2,232 tyre segments | 0 |
| `props` | 254,806 | 1,503 tyre, 837 track segments; tread textures | 0 |

### In the app

- The app keeps one set of prints on its terrain, gives it to every machine and advances it each frame by the
  frame time (at most 0.1 s), as `main.ts` does.
- The renderer copies each kind's segments into an upload heap (one region per frame in flight), rewriting
  only the segments that changed. It draws them after everything opaque and before the glass and water:
  alpha-blended, not written to depth, with a depth bias towards the eye (three.js: polygonOffset -2, -4),
  and not in the outline pass.
- The tread textures and their mip levels (2 x 2 means, colour in linear light) sit in a buffer. The pixel
  shader filters them itself: trilinear, with up to 4 samples along the footprint for three.js's
  anisotropy 4. The normal map is applied in three.js's derivative tangent frame (`getTangentFrame`) with
  normal scale 2. The prints are lit with the ground's standard material (roughness 1), receive the sun's
  shadow, and are fogged.
- The drive smoke run expects the driven machine to lay prints.

### CI results

On commit `16a92e3` (the prints' logic): **43 of 43 tests pass on Windows** (MSVC), **32 of 32 on Linux**
(GCC); every print check gives 0 differences on both. On commit `d029fdf` (the prints drawn): 43 of 43 on
Windows, the app's smoke runs included. The drive smoke frame shows the excavator's grouser bars behind
each track. The first attempt failed only `gpu_grains`: its closed-loop statistical check ("lowest y")
varies from run to run on the software GPU, and that test does not include the prints. The re-run passed.

### Not in 6.7

- The mip levels and anisotropic filtering approximate the GPU's own; prints far away may look a little
  sharper or softer than in the browser.
- The browser sorts transparent objects by distance; native draws the prints before the water.

## 6.8 Interface, menus and sound

6.8 adds the game around the world. It brings the browser's driving HUD, gears and cruise control, pause
menu, settings, garage and sound to the native app. It adds no gameplay, materials or simulation. Gears,
cruise and reset act on a machine as `main.ts` does (`applyGear`, `resetMachine`). The machines' physics are
unchanged.

### 6.8a Driving HUD and controls (`app/hud.*`, `app/ui_draw.hpp`)

- **Machine panel:** name and model, travel speed, load, gear, and the earth moved, per machine as `hud.ts`
  shows them.
- **Panels around it:** the stats chip, the controls help (key caps follow the keyboard layout: QWERTY,
  AZERTY or the system's), the fleet bar with each machine's picture, and the credits line.
- **Keys:** 1-4 gears (`GEAR_SHARE`), F cruise, R reset, H help, M mute, X contours, V or Tab next machine.
- **Type:** Segoe UI (the browser's `system-ui` on Windows), drawn with Dear ImGui.

### 6.8b Menu, settings and garage (`app/screens.*`, `app/settings.hpp`)

- **Pause menu (Esc):** pauses the game: the world gets dt = 0 while it is open, as the browser does.
  - Pages: Resume, Garage, Reset machine, Settings, Sound, Controls, Quit.
  - Settings: shadows, FPS line, contour lines and spacing, camera speed, invert camera, keyboard layout.
  - Sound: on/off, master, machines, river and meadow.
- **Saved settings:** stored in the user's folder (`SDL_GetPrefPath`), as `key=value` lines. Smoke runs use
  the defaults and save nothing.
- **Garage:** the game opens there.
  - The camera circles the chosen machine (`welcome.ts`).
  - Each machine has a card with its picture, specs and a short blurb; arrows browse, Enter or DRIVE drives.
- **Machine pictures:** taken behind the loading screen, one a frame, as `main.ts` `shoot` does.
  - The camera stands at the machine's front quarter, with the other machines moved out of sight.
  - The middle of the frame is copied into one picture atlas.

### 6.8c Sound (`audio/`, `app/game_sound.*`)

- **The graph:** `audio::SoundSystem` is `audio.ts` ported to a software mixer. It has the same graph and the
  same numbers. It is plain C++ with no audio API, so it is tested on Linux.
  - Each machine has an engine voice (idle and work loops cross-faded, pitch following the revs), pump whine
    and relief squeal, digging, bites and stones, track clanks, footfalls, tyres, the dump body's pump, the
    reversing beeper and air brakes.
  - Around the machines: earth pouring and landing, rubble, splashes, the river (louder near water) and the
    meadow.
- **Decoding:** the recordings (the browser's `public/sounds`: 36 CC0 MP3s) are decoded with dr_mp3, pinned
  to a dr_libs commit. They are copied into `sounds/` beside the program, with their credits.
- **Web Audio equivalents:**
  - `setTargetAtTime`: a per-sample one-pole approach to the target.
  - Panners: 'equalpower' panning with 'inverse' distance, at the camera.
  - Biquads: the Audio EQ Cookbook, as Web Audio defines them (lowpass Q in dB, lowshelf S = 1).
  - Machines bus compressor and master limiter: the DynamicsCompressor's settings, a 6 ms look-ahead and
    Chromium's automatic make-up gain, with a simpler soft knee and envelope. So the loudness of a busy site
    is close to the browser's, not sample-exact.
- **Inputs each frame:**
  - Machines: their poses and motion, the driver's levers, `cutting`, `relief`, the dump bodies' tip speed,
    the track belts and the walker's feet.
  - Grains: falling and landing ones, and splashes where they break the water (`water.ts` `plop`, from the
    native water depths).
  - River: the distance to water, from `waterNear`'s rings.
- **Playback:** the main thread renders a little ahead of the device: 60-200 ms queued, more when frames are
  slow, through an SDL3 audio stream. This needs no locks.
  - The menu pauses the sound.
  - The master, machines and ambience volumes, and mute, come from the settings.
- **Smoke runs:** they open no device and render the same sound into nothing. They check that all 36
  recordings loaded and that the output is finite and in range.

### CI results

- **6.8a** (`2977236`): Linux and Windows pass. The driving UI frame (`ci_driving_ui.bmp`) shows the HUD.
- **6.8b** (`9ca66f9`): Linux and Windows pass, the new `--garage` smoke run included.
  - The garage frame (`ci_garage_ui.bmp`) shows the brand, the excavator's card with its specs and the
    DRIVE button, the controls panel, and the fleet rail with every machine's picture.
- **6.8c** (`9894534`): **45 of 45 tests pass on Windows** (MSVC), the new `audio` test and the four app
  smoke runs included.
  - Each smoke run's report has a `sound` entry: 36 recordings loaded, no audio device, output finite.
  - Peaks were 0.24 to 0.96 over 28 to 73 s of rendered sound.
- **Linux:** the new `audio` test passes, so 33 of 33 tests pass.
  - It decodes every recording and checks its loop points.
  - It drives a busy site for 6 s: output finite, peak 1.0 or less, one-shots bounded.
  - It checks left and right placement, mute and pause.

### Not in 6.8

- The browser's splash spray, foam and water particles are not drawn natively. Splashes are only heard.
- The mixer reaches full scale on a very busy site in the same way the browser does. The limiter's make-up
  gain keeps rare peaks at or just under 0 dBFS, and they are clipped.

## Preview fixes (after testing the 6.8 preview)

What the preview showed, the cause, and the fix.

| Report | Cause | Fix |
| --- | --- | --- |
| Track belts don't move (dozers, recovery crane) | The belts are reshaped on the CPU each step, but the renderer uploaded machine vertices only once | Meshes marked `dynamic` get a vertex region per frame in flight in an upload heap, rewritten when the mesh's `version` changes (`Renderer::write_dyn`) |
| Boulders hover until touched | `place_boulders` started its seat search at `rise = 0` (as `scenery.ts` does), so a boulder over a hollow kept the height of its centre: 87 of 190 floated, the worst by 2.77 m. The test-only trench script also ran in the real game | The game seats them from minus infinity (0 floating); the parity tests keep the browser's seat (`browser_seat = true`). The trench demo runs only in smoke runs. The browser keeps its bug, unchanged as the reference |
| Crane cables missing | `crane.ts` / `recovery.ts` draw the ropes as world-space cylinders; never ported | `machines/ropes.hpp`: two falls and four luffing ropes on each truck crane, two falls per hook on the recovery crane, placed as `<crane> ropes` |
| No grass, flowers or small vegetation | `scenery.ts` Grass and Bushes never ported | `scenery/ground_cover.hpp`, drawn through the props' instance path; the GRASS & FLOWERS setting |
| Dirt poured into a truck vanishes | Grains landing in a dump body merge into its heap (`Bed::h`, so the load and its weight were there), but `granular.ts` Bed's surface mesh was never ported, so nothing showed | `TruckRig::heap`: a dynamic mesh in the body, a vertex per cell corner tinted from the grains' tints (rng 53), reshaped from the depths when they change (average and peak of the four cells, the browser's lumps); collapsed to a point while the bed is empty. The loader test checks it stands over the floor when loaded; the parity test leaves it out (the browser draws it apart from the model) |

Two gameplay tunings the player asked for, in the native game only (the parity tests keep the browser's values):

- The excavator travels and turns 30 % faster: `ExcavatorSpec::travel_scale = 1.3` scales top speed, turn rate, ramp and travel power. The HUD's top speed follows.
- Dozers no longer stall against rocks piled at the blade: `Dozer::prop_relief = 0.45`, the share of the boulders' and stones' push-back that reaches the machine.
