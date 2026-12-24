# Hard rock, the rock breaker and the waterfall (native game only)

## The rock

The game's map (`mapgen`, highland) has bare grey rock again: cliffs, ribs and outcrops on steep slopes and mountain sides,
with earth between and over them. About a seventh of the map is bare rock, and three fifths of its steep ground.

- Where it is comes from `rockness()` (steepness, height, noise). Its foot goes on under the earth beside it, ever deeper;
  away from it the ground can still be dug everywhere. 
- A ridge of it (`ridge_depth()`) runs all round the lake, 25 to 35 m out from the shore, its top over the lake's level. On the
  river's side it shows in outcrops, one of them on the mission's suggested way, with a little earth over it between them. It has
  no gap: whatever way a canal is taken, rock has to be broken (about 8 m across, 50 m3, on the suggested way).
- No bucket, blade or ripper takes rock. The rock breaker does.
- It is drawn in flat facets, pale edges and moss on its ledges (`scene.hlsl`, `ground_ps`).

## The rock breaker, RB-36

The seventeenth machine: a tracked excavator with a hydraulic hammer in place of its bucket. Model: `art/HydraulicBreakerExcavator`
(script, Blender file, `.glb`, metadata, textures). Rig: `native/src/machines/breaker_rig.hpp`. It is the same `Excavator` as the
EX-22; the chisel is a part of its own that beats, and its hoses follow the arm.

| Keys | |
|---|---|
| W S A D, Q E, I K, J L | as the excavator |
| U O | tilt the hammer |
| T, G | start, stop the hammer |

What its blows do is `scenery::Breaking`. Rock breaks where the chisel touches it, and only there:

- **Boulders and pieces** are solids (`scenery/polyhedron.hpp`: a rock is a set of convex cells). Two to five blows on one spot,
  by the rock's size, cut a cone-shaped chunk out round the chisel's point; the rest stays where it is and keeps the notch.
  A small rock splits across its length; one under 0.012 m³ is knocked aside.
- **Rocks bedded in the ground** break the same way. What is left stays fixed until it is all broken away.
- **Bare rock in the ground** comes away in small bowls (0.42 m) round the point and lies there as pieces.
- **Nothing is lost:** the parts' volumes add up to the rock's, and their weights too.

The pieces are bodies like the boulders: machines push them, the buckets (hollow to rocks) scoop them up, trucks carry and tip
them. At most 880 boulders and pieces stand on the map, 700 of them cut; then the oldest pieces are used again.

## The waterfall

`mapgen::waterfall()` is its course: a stream off the mountain, two drops, a cove open to the lake. The water is a mesh
(`scenery/waterfall.hpp`, `fall_ps`). The lake's level is held by the water simulation itself, out to near the shore
(`water_init.cpp`), so a canal cut wide open does not lower it.

## Fallen trees

A tree that has come down (driven through, pushed, undermined) lies for 6 s, fades out over 2.5 s and is gone: its pieces, its
stump and their bodies (`Forest::linger`). Standing trees are never touched. On the browser's map (`--browser-map`) they stay, as
in the browser game.

## Limits

- Multiplayer: every player sees the same rocks and pieces (docs/NATIVE_MULTIPLAYER.md). All need the same download.
- Saved games of earlier versions do not load: they do not know the rocks' cut shapes (file version 4).

## Checks

`rock_breaker`, `rock_chisel`, `rock_slew`, `rock_scoop`, `rock_haul`, `rock_hangar`, `lake_level`, `highland`, `arms_ex22`, `arms_ex90`, `save` (ctest);
`app_smoke_breaker`, `app_smoke_fall`, `app_smoke_cliffs` (the game itself, on the software GPU).
