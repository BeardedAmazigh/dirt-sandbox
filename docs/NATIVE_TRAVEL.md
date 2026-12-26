# How fast the heavy tracked machines go (native game only)

Five machines have a top speed of their own, and lose speed to what they drive over and up. The other machines and the browser
game are as they were.

| Measured (km/h) | Walker Mk II | Trencher | EX-90 | Rock breaker | Rock handler |
|---|---|---|---|---|---|
| Top speed before | 7.0 | 6.1 | 7.7 | 8.1 | 7.7 |
| **Top speed** | **9** | **10** | **9** | **11** | **10** |
| Backing up | 8.0 | 9.9 | 8.0 | 9.2 | 8.8 |
| 5 degrees up | 8.3 | 9.3 | 8.4 | 10.4 | 8.8 |
| 10 degrees up | 6.8 | 7.6 | 6.8 | 8.7 | 7.3 |
| 16 degrees up | 5.2 | 5.9 | 5.0 | 6.7 | 5.7 |
| 22 degrees up | 4.1 | 4.5 | 3.9 | 5.4 | 4.4 |
| 20 degrees down | 9.0 | 10.0 | 9.1 | 11.1 | 10.1 |
| 0.25 m of loose fill | 7.8 | 10.0 | 8.2 | 10.7 | 8.9 |
| 0.8 m of loose fill | 6.6 | 8.9 | 7.1 | 9.8 | 7.4 |
| Water 0.3 m deep | 8.3 | 8.9 | 8.2 | 10.6 | 8.7 |
| Water 1.2 m deep | 6.3 | 6.6 | 6.2 | 8.8 | 6.6 |
| Uneven ground (0.5 m) | 8.9 | 8.2 | 8.3 | 11.0 | 9.1 |

The trencher with its boom in the ground: 4.7 km/h at 0.3 m deep, 2.1 at 0.9 m, 1.1 at 1.8 m.

Before, all five kept their full speed over any ground, in water and up 16 degrees.

## How it works

- **The pull** (`TravelLoad`, `tracks.hpp`) is what the tracks' motors give, over the machine's weight. All that holds it back is
  in it: a climb, soft ground, water, bumps, a boulder it shoves, a load it carries. Over what firm, level ground takes, the
  engine has less speed left: 71 % of the top speed at 0.18 of the weight more, and so on down. The force it can pull with is
  unchanged. A lower gear keeps its own speed until the engine cannot hold that either.
- **The ground** (`track_drag`): loose fill takes more, the deeper the more; water too; bare rock a little less.
- **Downhill** the motors hold the machine to its top speed.
- **The trencher:** the chain's pace (0.36 m3/s) and the tracks' are taken together (one over the square of each), so it slows
  evenly from a scratch to a full-depth trench.

Set in `Driven::*_spec()` (`top_speed`, and `firm`: the machine's rolling on firm ground) and in `trencher.hpp` (`TOP`).

## Checks

`travel_*` (ctest), one a machine: every line of the table above, straight, upright and not thrown about.
`dirt_travel_tests ... --machine walker --lane "up 10"` drives one lane.

Is the Walker steadier or less so at 9 km/h than at 7? 90 s of random driving over heaps, holes and boulders, from many seeds
(`dirt_walker_ground_tests ... --seed N --top KMH`, `--top 0`: as before):

| | at 7 km/h | at 9 km/h |
|---|---|---|
| Driving only (`--arm-still`), 18 runs each: most it leaned | 15 degrees | 23 degrees |
| With its arm waved about too, 42 runs each: tipped over | 2 | 4 |

It tips when its own arm has dug the ground from under its tracks, metres deep, at next to no speed; now and then it is thrown
out of such a pit. That was so before.
