# The heavy bulldozer (native game only)

The native game's eighteenth machine, BZ-72: 72 t, 10.5 m long with its ripper, a U-shaped blade 4.9 m wide. The browser
game does not have it. It starts at (48, 16).

Keys: the dozers' (I/K blade lift, U/O pitch, E/Q tilt), and B/N ripper down/up, J/L its teeth's lean.

## How it is made

- **Model:** `art/HeavyBulldozer` (its script, Blender file, `.glb`, metadata and textures). The script's build fails if a
  moving part of any clip in the `.glb` is more than 2 mm from where the live constraints put it. `export_game.py` there
  makes the game's copy, `native/assets/models/dozer72.glb`: one node a moving part, vertex colours, repainted with the
  fleet.
- **Rig:** `native/src/machines/dozer72_rig.hpp`, a `DozerRig` like the BZ-24's, with push arms, tilt cylinders, a ripper on
  four cylinders and chain links over a raised sprocket.
- **Machine:** the same `Dozer` as the BZ-24 and the CZ-7. What it needed is in `DozerSpec`, whose defaults change nothing:
  the parity tests against the browser still hold bit for bit.
  - The blade's wings run up to 0.8 m ahead of its middle (`wing_from`, `wing_out`), so the heap stays in.
  - The ripper breaks native ground loose in three furrows and drags on the machine by its depth. A tooth meets the ground
    just ahead of it: where it is, it has broken it already.

## Checks

`dozer72` (ctest): cylinders within their strokes, the push arms on their pins, the chain's length, clear and level ground at
the start, standing still, a push beside the BZ-24, ripping, the earth kept, driving, turning, resting. In it: 7 m³ cut and
a 4.5 m³ heap still growing after 17 m; teeth 1 m deep at 2 m/s. `--nudge N` starts it elsewhere, `--spots` lists clear
places. `app_smoke_dozer72`: the game itself, `--drive --machine "dozer BZ-72"`.

Multiplayer: `kVersion` is 4, since the list of machines changed: both players need the same download.
