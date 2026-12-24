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

What its blows do is `scenery::Breaking`: bare rock comes away in bowls, at most 0.075 m³ a blow, as pieces from 0.13 to
0.62 m; loose boulders split; the rocks bedded in the ground come apart. The pieces are bodies like the boulders: machines push
them, the buckets (hollow to rocks now) scoop them up, trucks carry and tip them. At most 480 boulders and pieces stand on the
map; then the oldest pieces are used again.

## The waterfall

`mapgen::waterfall()` is its course: a stream off the mountain, two drops, a cove open to the lake. The water is a mesh
(`scenery/waterfall.hpp`, `fall_ps`). The lake's level is held by the water simulation itself, out to near the shore
(`water_init.cpp`), so a canal cut wide open does not lower it.

## Fallen trees

A tree that has come down (driven through, pushed, undermined) lies for 6 s, fades out over 2.5 s and is gone: its pieces, its
stump and their bodies (`Forest::linger`). Standing trees are never touched. On the browser's map (`--browser-map`) they stay, as
in the browser game.

## Limits

- Multiplayer: the ground broken is the same for everybody, but the loose pieces are on the host's screen only, as the boulders'
  movements always were. Both players need the same download (`kVersion` 7).
- Saved games of earlier versions do not load: the map is another.

## Checks

`rock_breaker`, `rock_scoop`, `rock_haul`, `rock_hangar`, `lake_level`, `highland`, `arms_ex22`, `arms_ex90`, `save` (ctest);
`app_smoke_breaker`, `app_smoke_fall`, `app_smoke_cliffs` (the game itself, on the software GPU).
