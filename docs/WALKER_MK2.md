# Walker Mk II: four-track conversion

The native game's walking excavator gets four sprung track modules in place of its legs. The web game keeps the walker on
legs; the native one is kept on branch `archive/walker-legs`.

## A. Audit of the walker on legs (before any change)

| Part | Where | Verdict |
|---|---|---|
| House, cab, engine deck, mast, rails, stairs (one mesh, 3 000 triangles) | `walker.glb` `house` | kept |
| Boom, stick, bucket, rocker, link, 6 cylinders, and their pins | `walker.glb`, `walker_rig.hpp` | kept, same pins and same size |
| Slewing base with four open leg sockets | `base` | kept; the sockets are closed and carry the new cross beams |
| Hip, thigh, shin, foot x 4 (16 meshes) | `hipFL` ... `footBR` | removed |
| Arm joints, digging, bucket load, truck loading, slewing | `excavator.hpp` | kept, untouched |
| `Legs`: gait, footfalls, one spring per foot, 320 kN pushes | `legs.hpp` | removed |
| `leg_hulls` (the arm kept off the legs) | `walker_rig.hpp` | replaced by the track modules' outlines |
| `stand_on_legs` | `excavator.hpp` | replaced by the tracked machines' `planted` stance |
| Sounds, controls, HUD, saves, multiplayer | app, net, save | kept; name and running sound follow the tracks |

What the audit found:

- **The legs have no colliders.** Each is one spring to a point on the ground, chosen by a ray when the foot comes down. A foot
  whose ground has changed is pushed out or drawn in at once, which throws the machine up or lets it sink.
- **It stands on three feet while the fourth steps**, 4.1 m up, so its weight is near the edge of what holds it.
- **Cab glass**: the three sides are one continuous surface already, but it is not a glass part: it is the body's mesh with a
  blue painted into it that fades to orange across long triangles, which reads as triangular panels. The lower rear corner of
  each side window is cut off on the slant.

The old walker, measured by the tests of phase E (`tests/walker_ground_tests.cpp`, which use nothing that only the new one has):

| | thrown up at most (m/s) | other |
|---|---|---|
| heaps a metre high | 2.0 | |
| 24 degree slope | 3.0 | slides 0.4 m when stopped |
| trench | 1.6 | |
| 2.6 m drop | 2.0 | does not come to rest: 0.75 m in 6 s |
| 90 s of anything | **5.2** | **sinks 2.0 m**, climbs 2.3 m |
