# Browser Earthmoving & Farming Sandbox: Research and Technical Plan

*Working title: TBD. Prepared 2026-12-10.*

---

## 1. What Dirt Town is (reference research)

Sources: the Steam listing (via search snippets), the Steam demo page, fan wikis, guides and a preview. The Steam store host was blocked from this environment, so I could not view the screenshots or trailer myself. Facts below come from secondary text sources and should be checked against the store page.

| Aspect | What the sources say |
|---|---|
| Developer / publisher | Skyturns (self-published) |
| Release | Demo Nov 13, 2026; Early Access Dec 4, 2026 (Windows, macOS) |
| Genre | Heavy-machinery construction sandbox. **No farming**: the sources describe mining, extraction and road building only |
| Core loop | Clear routes, fell trees, shift boulders, dig and haul material, build roads, earn money, buy bigger machines. Side jobs include building a dirt-bike track and draining a swamp to reach resources |
| Machines (EA) | Wheel loader, hauler (dump truck), dozer, excavator, plus a dirt bike and a snow-plow attachment |
| Terrain | Voxel-based digging, dumping and sculpting. The whole map can be dug and nothing resets. Material comes in layers: sand slumps, clay holds a wall. Loose soil settles at its angle of repose and tyres leave ruts |
| Water / weather | Water pools, runs and floods (you can dam a creek). Rain makes puddles and creeks. Moisture changes grip, and a loaded hauler sinks into wet soft ground |
| Physics feel | Buckets fill with real dirt, loads shift with momentum, and vehicles feel heavy. Patch notes mention fixes for a held rock being thrown and for the excavator tipping over |
| Multiplayer | Co-op for up to 4 players |
| Art style | Described as "stylized", with higher system requirements than the look suggests. Key art shows a dozer, excavator and dump truck in a pine forest. Some in-game 3D models use disclosed AI-generated art |
| Criticism | Physics is praised, but the work gets repetitive and content is thin. Performance is still being tuned (a guide recommends half-rate physics) |

**What makes it feel good:** dirt behaves like a material, not like voxels being deleted. Machines are heavy and controlled through their joints. Every change stays. Weather changes how the ground behaves.

**Where it is weak, and our opening:** repetitive work, thin progression, heavy hardware needs. A **farming layer** reuses the same soil simulation (moisture, compaction, soil type) and gives the dirt a long-term purpose. That is our differentiator.

### Note on originality
We can match the genre, the mechanics and the *kind* of feel: heavy, tactile, stylized and outdoorsy. The game itself must be our own: its own name, map, machine designs, UI, logo, colors and audio. No copied assets, no lookalike branding and no replicated screens. The machines are generic real-world types (excavator, loader, dozer, tractor), so we design our own versions of them.

---

## 2a. Visual breakdown of the reference screenshots (added 2026-12-10)

What the six screenshots show, and how each look is produced technically:

| Element | What we see | How to get this kind of look in three.js |
|---|---|---|
| Overall | Low-poly, faceted nature with **dark ink outlines**, combined with realistic light (strong sun, soft shadows, AO, slight bloom). "Painterly toon + PBR" | Normal/depth edge-detection outline pass (post-process) plus mesh-hull outlines on foliage; standard PBR lighting underneath |
| Trees | Faceted pine cards with flat-shaded planes, outlined, saturated greens; brown trunks with a light rim | Hand-modelled low-poly meshes, flat normals, toon ramp on foliage only, instancing + wind vertex shader |
| Grass / ground cover | Dense blade grass and leafy clover-like cover; trampled where vehicles drive | GPU-instanced grass (compute-culled), density mask texture that digging and driving write into |
| Dirt surface | Terracotta / orange-brown, **covered in chunky faceted clods and pebbles**; darker freshly cut soil | Triplanar soil texture + instanced "clod" meshes scattered by a GPU noise function on loose-soil cells; a darker tint for moisture/fresh cut |
| Loose dirt in motion | Piles made of hundreds of small faceted chunks | Particles rendered as instanced low-poly rocks (not spheres): this is the signature look |
| Rock | Light grey cliffs with vertical streaks, orange topsoil band on top (visible layers); breaking into large angular boulders | Triplanar rock texture with vertical striation; material layers shown in cuts; boulders as Rapier convex-hull rigid bodies (Voronoi-fractured in advance) |
| Trench walls | Near-vertical cut walls holding in cohesive soil | Requires high-resolution terrain near the player + triplanar mapping; cohesion in the soil model (see 4.2). Overhangs aren't shown, so a heightfield still works |
| Machines | Cleaner, more realistic detailed models with mud on tyres; excavator with grapple and breaker attachments; mobile crusher with conveyor | Mid-poly PBR models; mud mask; attachment system |
| UI | Minimal light-grey HUD panel, machine name in letter-spaced caps, key-cap pills for hints; coloured player tags with distance | HTML/CSS overlay; easy to do and cheap |
| Camera | Third-person chase, slight wide FOV, mild depth of field | Orbit/chase camera + optional DoF |

**Takeaway for our game:** the look is reachable in a browser. The three key ingredients are (1) an outline post-process, (2) instanced faceted chunks for dirt and clods, and (3) layered triplanar terrain. We build the same *kind* of look with our own models, palette, machine liveries, HUD design and characters, not copies of these.

## 2. Art direction (our own)

**"Stylized-real diorama":** simple, readable shapes with physically based light.

- **Machines:** chunky, slightly exaggerated proportions (bigger buckets, fat tyres, thick hydraulic rams). Mid-poly (5k–20k triangles). Flat-color PBR materials with a little wear (edge chipping and mud driven by a per-vehicle "dirt mask" that builds up as you work). Our own livery, for example a cream-and-teal or orange-and-charcoal palette, chosen to differ from the classic yellow.
- **Terrain:** the star of the show. Triplanar texturing blended by **material layer** (topsoil, clay, sand, gravel, rock) and by a **moisture value** (wet soil darkens, gets glossier and forms puddles). Fresh cuts show visible layers.
- **Nature:** low-poly pines and broadleaf trees with wind sway, instanced grass that is flattened under tracks and removed where you dig.
- **Lighting:** one warm directional sun plus a sky/hemisphere ambient term, cascaded shadows (2–3 cascades), SSAO, light height fog and a soft tonemap (AgX/ACES). A day/night cycle and overcast rain presets.
- **Juice:** dust puffs, mud spray from tyres, small debris particles, exhaust smoke that follows engine load, and camera shake on heavy contact.
- **Audio** (matters as much as visuals): engine RPM layering, hydraulic whine tied to joint speed, track clank, and dirt "pour" sounds whose intensity follows the particle flow rate.

---

## 3. Browser technology stack

| Layer | Choice | Why |
|---|---|---|
| Language / build | TypeScript + Vite | Fast iteration, easy to deploy as a static site |
| Rendering | **three.js r18x, WebGPURenderer + TSL** (falls back to WebGL2 automatically) | Mature; compute shaders on WebGPU for terrain and particles |
| Rigid-body physics | **Rapier (`@dimforge/rapier3d-compat`, WASM)** in a Web Worker | Fast and deterministic. Has multibody joints with motors (excavator arm), heightfield colliders and a raycast vehicle controller |
| Terrain / soil sim | Custom: GPU compute (WebGPU) with a CPU fallback | No engine provides this, and it is the core of the game |
| Water | Shallow-water "virtual pipes" model on a 2D grid (GPU) | Cheap, convincing pooling, flow and damming |
| Save | IndexedDB, storing changed terrain chunks (compressed diffs) | Persistent world, nothing resets |
| Multiplayer (later) | WebRTC data channels (host-authoritative) plus a small signalling server | Co-op for 2–4 players |
| Audio | Web Audio API (granular and looped layers) | Sound tied to engine RPM |

Alternatives considered: Babylon.js (good, with built-in Havok physics, a fair choice if preferred) and Unity/Godot web exports (large downloads and weak WebGPU compute support, so rejected).

---

## 4. Core simulation design (the hard part)

### 4.1 Terrain representation: layered heightfield ("column voxels")
Full 3D voxels with marching cubes are expensive in a browser and are rarely needed for earthmoving. Use instead:

- A grid of cells (for example 0.25 m resolution near the player, in chunks of 64×64).
- Each cell stores a **stack of material layers**: `[bedrock h, rock h, clay h, sand h, topsoil h, loose h]`, plus `moisture` and `compaction`.
- Rendering: a chunked heightfield mesh with LOD (clipmaps). The vertex shader reads the height texture, so edits only re-upload a texture region.
- Collision: Rapier heightfield colliders per chunk, rebuilt only for edited chunks (throttled).
- Optional later: small true-3D overhangs or tunnels as separate SDF patches. Not needed for v1.

### 4.2 Granular behaviour (makes dirt feel like dirt)
- **Angle-of-repose relaxation:** each tick, a cell moves loose material to neighbours whose slope exceeds the material's repose angle (sand about 34°, dry topsoil about 38°, wet clay about 60°+). Runs on the GPU and produces natural slumping, piles and collapsing trench walls.
- **Cohesion:** clay and compacted soil can hold steeper walls until they get wet. Moisture lowers cohesion and causes collapses after rain.
- **Compaction:** driving over cells raises compaction (needed for road building: "compact to 90% to finish the road segment") and lowers dig speed.

### 4.3 Loose material in motion: hybrid particles
When a bucket or blade cuts terrain:
1. The volume cut from the heightfield is computed from the tool's swept intersection.
2. It is converted into **particles** (pooled, about 2–6k max; each represents a few litres to about 0.1 m³ of material).
3. The particles are simulated with simple PBD/DEM-lite on the GPU, colliding with the tool and vehicle shapes and with the heightfield, so the bucket fills, overflows and spills realistically.
4. **Mass feedback:** the sum of particle mass in a bucket or truck bed is applied as a force to the Rapier bodies, so loaded trucks are heavier, slower and tippier.
5. Once at rest, particles are **re-deposited** into the heightfield as a `loose` layer, which then relaxes per 4.2.

This is the same split real games in this genre use. It gives particle realism where the player looks and cheap heightfield storage everywhere else.

### 4.4 Vehicle physics
- **Wheeled** (loader, hauler, tractor, pickup): Rapier `DynamicRayCastVehicleController` plus a custom tyre model whose grip depends on surface material, moisture and load. **Sinkage**: a simplified Bekker terramechanics model lowers the effective suspension rest point on soft or wet ground and carves ruts into the heightfield.
- **Tracked** (dozer, excavator undercarriage): multi-ray "track contact" (6–10 rays per side) with differential drive and high friction; tracks also compact soil.
- **Articulated** (excavator boom, stick, bucket and swing; loader lift and tilt; dozer blade): Rapier multibody joints with **motor targets** driven by the controls. Joint speed falls with load (hydraulic flow limit), so a loaded bucket feels heavy. A counterweight and centre of mass decide whether the machine tips.
- **Fixed physics step** of 60 Hz in a worker, a "half-rate physics" option (30 Hz with interpolation) for weak hardware, and interpolated rendering.

### 4.5 Water and weather
- A 2D shallow-water grid on top of the terrain (virtual pipes method). Rain adds water, soil absorbs it (raising moisture), and it evaporates on sunny days.
- Water flows into holes and trenches, so draining a field, digging a pond or a drainage ditch is real gameplay.
- Moisture drives mud: lower grip, more sinkage, darker and glossier shading and cohesion changes.

### 4.6 Controls
- Gamepad and keyboard/mouse. Excavator: ISO-style twin-stick layout (left stick for swing and stick, right stick for boom and bucket), with an optional "assisted" mode where the mouse aims the bucket tip and IK drives the joints, for accessibility.
- Third-person orbit camera plus a cab view.

---

## 5. Our game: construction + farming loop

The construction half produces landform; the farming half gives the land a purpose.

1. **Land jobs (construction):** clear forest, pull stumps, level pads, cut roads (grade, then gravel, then compaction), dig ponds and drainage ditches, build terraces on hills.
2. **Farming:** plough, till, seed, irrigate and harvest with tractors and implements. Crop yield depends on the **same soil grids**: topsoil depth, moisture (too wet and it rots; drainage matters) and compaction (heavy machines hurt yield, so plan your haul routes).
3. **Economy:** sell crops, gravel and timber, take contracts from neighbouring plots, and buy machines and implements.
4. **Progression:** small farm with a compact tractor and mini excavator, then a mid-size operation with a loader and dump truck, then large dozer and earthworks contracts for a regional road.
5. **Seasons:** spring rain (mud and floods), summer (dust, irrigation), autumn harvest, winter (frozen ground and snow plowing).

This answers the criticism of the reference game: every dig changes the farm's future yields, so the work is not repetitive busywork.

---

## 6. Performance budget (mid-range laptop, integrated GPU, 1080p)

- 60 fps target with a 30 fps floor. Physics 60 Hz in a worker (30 Hz option).
- Terrain view about 1.5 km with clipmap LOD; active simulation radius about 128 m around the players.
- At most 6k dirt particles and 8 active vehicles.
- Initial download under 40 MB (Draco/meshopt meshes, KTX2/Basis textures), with streaming for the rest.
- Quality presets with a fallback path when WebGPU is unavailable (CPU relaxation on a smaller grid, fewer particles).

---

## 7. Risks

| Risk | Mitigation |
|---|---|
| Browser GPU compute support and compatibility | WebGPU is in Chrome, Edge and Safari 26, and in Firefox in recent releases. Keep a WebGL2 and CPU fallback path |
| Heightfield collider rebuild cost | Small chunks, rebuild only edited chunks, throttle and amortize across frames |
| Particles ↔ heightfield conversion artifacts (popping, volume loss) | Conserve volume exactly by tracking it; deposit gradually; test volume totals in automated tests |
| Excavator joint instability under load | Multibody (reduced-coordinate) joints, motor force limits, substepping |
| Scope creep (multiplayer, seasons) | Strict phases (below); multiplayer only after single-player feels right |

---

## 8. Roadmap

| Phase | Goal | Done when |
|---|---|---|
| **0. Feel prototype** (2–3 wks) | One 128×128 m plot, layered heightfield, repose relaxation, one excavator, bucket particles, dump into a pile | Digging and dumping a pile "feels like dirt" in the browser at 60 fps |
| 1. Vehicles | Loader, dump truck, dozer; tyre and track models; load mass feedback; sinkage and ruts | Dig, load, haul and dump loop works |
| 2. Water & weather | Shallow water, rain, moisture, mud, day/night | Can dam a creek and drain a field |
| 3. Farming | Tractor, implements, crop growth on soil grids, economy, save/load | First full season playable |
| 4. Content & art pass | Final map, machine models, audio, UI, contracts | Vertical slice |
| 5. Co-op | WebRTC, 2–4 players, synced terrain diffs | Two friends can dig together |

**Proposed next step:** build the Phase 0 feel prototype (three.js WebGPU + Rapier + GPU terrain relaxation + an excavator) and judge the feel before anything else.

---

## Sources
- [Steam Community: Dirt Town](https://steamcommunity.com/app/5275590)
- [Dirt Town on Steam](https://store.steampowered.com/app/5275590/?snr=1_5_9__205)
- [Dirt Town Demo, Steam](https://store.steampowered.com/app/5471710/Dirt_Town_Demo/)
- [Crit Pick: Dirt Town](https://critpick.me/blog/dirt-town/)
- [Dirt Town road building & dirt physics](https://dirttowngame.com/road-building/)
- [nisu.io guide](https://nisu.io/guides/dirt-town-game/)
- [Insert Coins preview](https://insertcoins.press/en/articles/dirt-town-preview)
- [Cinevva review](https://app.cinevva.com/game-reviews/2026-12-07-dirt-town-indie-game-design)
- [grindnstrat guide](https://grindnstrat.com/dirt-town-guide/)
- [aprasi guide](https://www.aprasi.com/blogs/trending-topics/dirt-town-game-guide-demo-tips-and-release-date)
- [dirttown.wiki](https://www.dirttown.wiki/), [dirttownwiki.wiki](https://dirttownwiki.wiki/en), [ModDB](https://www.moddb.com/games/dirt-town)
- [Sand-racer: sand sim & terramechanics in WebGPU (three.js)](https://discourse.threejs.org/t/sand-racer-real-time-sand-simulation-terramechanics-in-webgpu-three-js-r187-tsl/96255)
- [three-avbd (GPU rigid bodies, WebGPU)](https://github.com/sbobyn/three-avbd/wiki)
- [Rapier + three.js thread](https://discourse.threejs.org/t/physics-rapier3d-js-three-js/25610)
- [Bulldozer with ammo physics, three.js](https://discourse.threejs.org/t/endless-dinamic-map-with-bulldozer-with-ammo-physics/66911)
- [Open-world browser: marching cubes (Cinevva)](https://app.cinevva.com/blog/2026-02-25-open-world-browser-part-07-marching-cubes.html)
- [Open-world browser: terrain sculpting](https://app.cinevva.com/de/blog/2026-04-13-open-world-browser-part-13-terrain-sculpting)
- [Highvale: voxel game on three.js WebGPU](https://discourse.threejs.org/t/highvale-a-voxel-survival-game-on-three-js-webgpu-playable-in-the-browser/95701)
- [False Earth: WebGL to WebGPU (Codrops)](https://tympanus.net/codrops/?p=109307)
- [80.lv: fully diggable terrain in Unity](https://80.lv/articles/unity-indie-devs-shared-how-they-made-fully-diggable-terrain)
