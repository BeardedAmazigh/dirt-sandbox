# Tracked chain trencher

A game-ready model of a tracked trenching machine, made for Dirt Sandbox from a reference sheet. Own work: no
third-party meshes or textures, no brand names.

- `trencher.glb`: the full model, textured (60k triangles drawn, 29k stored: the track shoes and chain links share meshes).
- `build_trencher.py`, `kit.py`, `finish.py`: build it. Sizes are at the top of each part, in metres.
- `export_game.py`: `trencher.blend` to the native game's kind of model (`native/assets/models/trencher.glb`: vertex
  colours, one node a part). The machine itself: `native/src/machines/trencher.hpp`, `trencher_rig.hpp`; how it plays:
  docs/NATIVE_TRENCHER.md.
- `render.py`: pictures. `check_glb.py`: reads the .glb back and compares it with the .blend.

```bash
blender --background --python build_trencher.py -- .
```

writes `trencher.blend` (not kept here: it is rebuilt from the scripts) and `trencher.glb`. The build stops if the machine
does not stand on the ground or a cylinder leaves its barrel anywhere in its travel, and lists overlapping faces.

## Axes and size

+x the driver's left, +y up, +z towards the digging end, ground at y = 0, metres (as the game's other models).
8.9 m long, 2.8 m wide, 2.95 m high. It trenches driving backwards (-z), the boom trailing.

## Moving parts

Each is a node whose origin is its pivot; turn about x, positive lowers the digging end. The ranges are also in the
root node's extras.

| Node | Parent | Moves |
|---|---|---|
| `dig_boom` | `chassis` | 0 to 50° down: 1.92 m deep |
| `chain_link_00`..`55` | `dig_boom` | run round the loop in `chain_front` / `chain_back` (z, y, radius); teeth repeat every 4 links |
| `chain_sprocket`, `chain_nose_wheel` | `dig_boom` | turn with the chain |
| `crumb_boom` | `chassis` | the yellow arm over the chain, 0 to 50°, on the same axis as `dig_boom` |
| `crumb_slide` | `crumb_boom` | slides out, 0 to 0.45 m |
| `crumb_shoe` | `crumb_slide` | the black shoe that cleans the trench, -25 to 20° |
| `auger_arm` | `chassis` | -25 (up) to 8° |
| `auger_L`, `auger_R` | `auger_arm` | turn: they push the spoil out |
| `lift_cyl_*` / `lift_rod_*`, `crumb_cyl_*` / `crumb_rod_*` | the two parts they join | aim each at the other's `*_eye_*` node (the .blend does it with constraints) |
| `track_shoe_L_00`..`45`, `_R_` | `track_frame_*` | run round `track_front` / `track_back` |
| `track_sprocket_*`, `track_idler_*` | `track_frame_*` | turn with the track |
| `cab_door` | `cab` | 0 to 100° about y |

Clips: `chain_run`, `tracks_forward` (both loop) and `lower_boom` (the cylinders follow).

## Choices where the reference sheet contradicts itself

- The cab is on the left (front, top and left views); the right view shows it on both sides.
- The ladder is under the cab, on the left.
- The rear is the black radiator pack of the side and top views, not the all-yellow one of the rear view.
- The augers between the drive boxes and the chain, and the lift cylinders' lower eyes, are hidden on the sheet: they are
  the likely arrangement, to correct from photographs.
