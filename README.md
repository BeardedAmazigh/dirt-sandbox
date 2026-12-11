# Dirt Sandbox (working title)

A browser earthmoving and farming sandbox: heavy machines, dirt that behaves like a material, and a world that remembers every change.

Status: **Phase 0, feel prototype.** One 128 × 128 m plot and one excavator that can dig, carry and dump real material.

Research and full technical plan: [`docs/research.md`](docs/research.md)

## Run it

```bash
npm install
npm run dev
```

Open the printed URL (default http://localhost:5173). `npm run build` produces a static site in `dist/`.

## Controls

| Key | Action |
|---|---|
| W / S | drive forward / back |
| A / D | turn (skid steer) |
| Q / E | swing the house |
| I / K | boom up / down |
| J / L | stick in / out |
| U / O | bucket curl / dump |
| R | reset machine upright |
| H | show / hide controls |
| M | mute |
| Mouse drag / wheel | orbit / zoom camera |

Gamepad (ISO layout): left stick = swing + stick, right stick = boom + bucket, RT/LT = drive, RB/LB = turn.

## What's in the prototype

- **Layered terrain** (`src/terrain.ts`): every vertex stores rock / native soil / loose fill. Loose fill slumps at its angle of repose (~36°); native soil holds steep walls (~72°) until undercut, then collapses. Rock can't be dug.
- **Excavator physics** (`src/excavator.ts`): a 22 t rigid body. The hydraulic joints ramp up and slow down under load. Arm and payload weight act where they really are, so a loaded bucket at full reach pulls the machine forward. Pressing the bucket into rock lifts the front of the machine; the joints stall instead of driving through.
- **Crawler tracks**: 9 ground contacts per track, one under each bottom roller, the idler and the sprocket. Each track is a belt driven by a flow-controlled hydraulic travel motor (5.4 km/h, ~100 kN drawbar per side) with a holding brake, so a parked machine doesn't creep on slopes. Grip comes from soil shear (Janosi–Hanamoto): it builds up with shear displacement to cohesion·area + load·tanφ, and differs for compact soil, loose fill and bare rock. Sideways grip drops while a track is spinning. A blocked machine spins its tracks, which dig in and throw soil backwards. Loose fill is pressed out into ruts with berms. The shoe chain, sprocket, idler and rollers animate at belt speed, and the clank follows the shoe rate.
- **Digging**: the bucket only takes material when it moves into the ground mouth-first or teeth-first, at most the volume it sweeps, up to 0.9 m³.
- **Dirt particles** (`src/dirt.ts`): tipping the bucket pours the excess over the lip as a stream of ~15 cm rigid-body clumps (3 L each). Soil isn't elastic, so a clump that lands becomes part of the ground at once. The pile then settles like real soil: a slope starts to slide above 38° and stops at 34°, so it slumps and holds instead of oozing. Volume is conserved exactly.
- **Bucket contents** (`src/bucketSim.ts`): a granular particle simulation. Each 14 cm soil grain is a real particle with position-based dynamics (3 substeps, grain–grain contacts through a spatial hash, static/kinetic Coulomb friction). The bucket's inner cavity is measured from the model itself: the mesh is sliced, turned into a distance field, and the hollow is flood-filled from the mouth. Dug soil enters as grains at the deepest free spot, settles under gravity, heaps up, and is carried by friction against the moving steel. Tilting the bucket lets the grains slide and pour out over the lip; grains that leave become physics clods and then merge into the terrain, so no soil is created or lost.
- **Look** (`src/render.ts`, `src/scenery.ts`): ink-outline post-process on trees, rocks and machines; faceted pines; instanced grass that disappears where the ground is disturbed; chunky clods on dirt; procedural ground detail and concavity shading.

Stack: TypeScript, Vite, three.js (WebGL2), Rapier (WASM).

## Layout

```
src/
  main.ts       bootstrap, fixed 60 Hz physics loop, camera
  terrain.ts    layered heightfield, cutting, deposit, relaxation, mesh + collider
  excavator.ts  machine: tracks, joints, digging, spilling, visuals
  dirt.ts       dirt particles and static clods
  scenery.ts    sky, light, far terrain, forest, grass, boulders
  render.ts     outline + tone-mapping post-process
  input.ts      keyboard / mouse / gamepad
  hud.ts        HTML overlay
  audio.ts      synthesized engine and hydraulics
  groups.ts     physics collision groups
docs/research.md  research and technical plan
```

## Credits and licences

- Excavator model: ["Excavator 1"](https://sketchfab.com/3d-models/excavator-1-79abe2fa2d8841bc9af49eda02a68148)
  by ✮Unforgettable Name✮ on Sketchfab, licensed **CC BY-NC 4.0** (credit required, no commercial use).
  It is a placeholder: it must be replaced by our own model before any commercial release.
  It is rigged at load time in `src/excavatorModel.ts`; the game falls back to the procedural
  excavator if the file is missing. `tools/inspect.html` is a dev page for inspecting the model's meshes.

## Next up (see roadmap in docs)

1. Physics in a Web Worker; WebGPU compute for terrain relaxation.
2. Dump truck and wheel loader (load mass carried in the bed).
3. Moisture, rain and water flow.
4. Farming layer on the same soil grids.
