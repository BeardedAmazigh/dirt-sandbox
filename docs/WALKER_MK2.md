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

How the old walker does in the tests of phase E is in that section's table.

## B. The model

`art/Walker_MkII/Walker_MkII.py` builds everything (Blender 5, `bpy`) from `walker.glb`: the upper works are kept as they are,
the cab's three sides become one real pane of glass, the slewing base is closed and carries four cross beams, and one track
module is modelled once and used four times (linked meshes). `export_game.py` writes `native/assets/models/walker2.glb`, in the
same kind of file as the other machines (29,444 triangles stored, 692 KB). `Walker_MkII.json` has the sizes, pins, travel and
the separate collision solids; nothing reads it at run time.

Each module: a belt of 46 shoes, sprocket behind, idler ahead, five rollers, two carriers, a frame with side plates, a swinging
arm to a reinforced pin on the chassis, a coil spring, a hydraulic damper beside it, and stops. All four point the way the cab
and the arm do.

## C. The physics

**One rigid body.** A module is two numbers in its frame, how far it is pushed up and how it is pitched
(`native/src/machines/track_modules.hpp`). A chain of jointed bodies of 7 and 100 t under motors would need a far smaller time step
than the game's to hold together; this has nothing that can come apart.

1. *Shape.* Under each module the ground is read at seven points along the belt and four up its round ends, props over 400 kg
   included. The tight line over them, held within the travel (0.22 m up and down, 12 degrees), is where the module lies. It
   follows the ground's shape at 1.1 m/s up and 1.6 m/s down at most, however sudden the step.
2. *Load.* A spring that gives 0.15 m under the machine at rest, a damper, and stops that begin 0.13 m up. The force never
   pulls, is never over six times the load at rest, and what the stops took they do not give back, so a hard landing is not a
   launch. With no ground in reach the module hangs, bears nothing and drives nothing.
3. *Drive.* Four motors. The two modules on a side are asked for the same speed, left and right apart (differential steering).
   Each belt slips and shears against the soil under it by the same law as the excavators' tracks. Run away with downhill, a
   motor holds its belt back as the brake does.
4. *Standing.* The other tracked machines' `planted` stance, with slower turning (they scrub) and a softer settling, so that the
   springs are seen to work.
5. *Solids.* The chassis and the house are the body's own solids. The modules' solids meet props, machines and decks but not the
   ground, which the suspension alone feels. The arm is kept off the modules and the chassis.
6. *Aground.* When the modules bear less than half the machine, its belly crushes the crest it hangs on.

100 t with its undercarriage as before: 4 x 6.5 t of modules, 49 t of chassis, 25 t of house, mass centre low. Nothing of the
other machines' physics was changed.

## D. In the game

It takes the walker's place, name for name (`walker` inside; `WALKER MK II`, FOUR-TRACK on screen), with the excavator's keys, its
arm, bucket, digging, loading and hangar bay. The HUD shows its tracks' speed; it sounds like a tracked machine. Saves still load:
the walker is where it was, and drops the 2 m
that its legs held it higher. Multiplayer is protocol 10, so everyone needs the same build.

## E. Tests

`native/tests/walker_ground_tests.cpp`, in the suite as `walker_*`. The same file was built on `archive/walker-legs` for the old
one. "Up" is the fastest the machine was moving upwards; the limit is 1.5 m/s in most parts, 0.6 on
the flat, and higher where it is dropped.

| | on legs | Mk II |
|---|---|---|
| Flat, 10 s forwards / backwards | 6.9 / 6.1 m | 17.5 / 15.6 m |
| Moves after stopping | 0.16 m | 0.00 m |
| Turning on the spot, 8 s | 1.50 rad | 1.39 rad, 0.37 m off the spot |
| Heaps: up, distance | **1.99 m/s**, 18.9 m | 0.43 m/s, 48.5 m |
| 24 degree slope, going up it: up | **2.96 m/s** | 0.65 m/s |
| Stopped on it | slides 0.40 m | 0.00 m |
| Boulders: up | **1.54 m/s** | 0.92 m/s |
| Trench 2.2 m wide, 1.6 m deep: up | **1.64 m/s** | 0.36 m/s |
| 2.6 m drop: up, then moves | **2.01 m/s**, 0.75 m | 0.80 m/s, 0.04 m |
| Dropped from 2.5 m | stands | stands, sinks 0.17 m |
| Set down leaning 29 degrees | stands | stands |
| Arm out, swung round, bucket full | steady | steady |
| Digging, best bucket | 10.3 m3 | 13.5 m3 |
| 90 s of random driving, three runs: up | **5.2, 3.1, 2.5 m/s** | 1.0, 0.8, 0.8 m/s |
| the same: sinks | **2.0, 1.9**, 1.1 m | 0.7, 0.6, 0.9 m |
| Parts passed | 2 of 11 | 11 of 11 |

(Bold: failed the limit.) The Mk II's own part, `springs`: at rest the modules bear 0.999 of its weight; a mound under one
lifts that one 5 to 9 cm and the others less; over a hole one hangs at the end of its travel bearing 0 while the other three
bear 0.995; driven off, it bears again; with all four in the air none pushes; put back by a saved game it does not jump.

### Limits

- The tests run the game's own physics without a player or a graphics card. How it feels to drive is not tested.
- In the worst random run it leaned 44 degrees and came back by itself. Nothing makes it
  impossible to tip over.
- A module's rollers and shoes do not bend round a small stone: the module goes over it whole.
- The modules' rails do not steer; it turns by scrubbing and tears the ground as it does.
- In multiplayer a guest sees the modules move, but not the shoes running, as for every tracked machine.
- One level of detail, as every machine in the game.
