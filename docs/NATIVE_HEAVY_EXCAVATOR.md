# The heavy excavator (native game only)

The native game's seventeenth machine, EX-90: 90 t, 15 m long, a 3.9 m³ bucket (the EX-22: 2.1 m³). The browser game does
not have it. It starts at (38, 27). Same keys as the excavator.

## How it is made

- **Model:** `art/HeavyExcavator_90T` (its script, Blender file, `.glb` and metadata). `export_game.py` there makes the game's
  copy, `native/assets/models/excavator90.glb`: one node a moving part, vertex colours, repainted with the fleet.
- **Rig:** `native/src/machines/excavator90_rig.hpp`, an `ExcavatorRig` like the EX-22's. Its cylinders have rods of their
  own (the EX-22's are one stretched mesh) and its track is chain links from pin to pin.
- **Machine:** the same `Excavator` as the EX-22 and the walker. What was a fixed number in it is now in
  `ExcavatorBuild`, whose defaults are the EX-22's: the parity tests against the browser still hold bit for bit. The
  EX-90's own numbers are `Driven::excavator90_spec()`.

| | EX-22 | EX-90 |
|---|---|---|
| Mass with arm and bucket | 26 t | 90 t |
| Arm's force | 150 kN | 460 kN |
| Bucket, level | 2.1 m³ | 3.9 m³ |
| Travel, at most | 9.1 km/h | 9 km/h (docs/NATIVE_TRAVEL.md) |
| Swing | 24 °/s | 20 °/s |
| Reach | 12.1 m | 12.7 m |

Two things its size needed:

- **`grip_ease`:** the grousers' resistance sets in over four times the slip. With the EX-22's setting the heavier, taller
  machine overshot at every step and trembled where it stood (3 °/s back and forth; now 0.005).
- **`bucket_shell`:** the earth meets a plain shell, not the drawn bucket. Its top plate reaches over the mouth, and the
  grains took what lay under it as fallen out (`BucketShape`'s `covered`).

Its joints stop where the arm would touch itself, so they reach less far than the EX-22's.

## Checks

`excavator90` (ctest): cylinders within their strokes, the bucket's linkage closed, clear and level ground at the start,
standing still, two bucketfuls dug, swung and tipped out, the earth kept, driving, turning, resting. `--nudge N` starts it
elsewhere, `--spots` lists clear places. `app_smoke_excavator90`: the game itself, `--drive --machine excavator90`.

Multiplayer: `kVersion` went to 3, since the list of machines changed (4 since the heavy bulldozer): both players need the same download.
