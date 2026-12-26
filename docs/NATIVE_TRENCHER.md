# The chain trencher (native game only)

The native game's sixteenth machine, CT-19. The browser game does not have it. The model is made in `art/trencher`; the
machine is `native/src/machines/trencher.hpp` on the dozers' crawler tracks (`crawler.hpp`, the game's ride).

## Playing it

| Keys | |
|---|---|
| K / I | lower / raise the boom; the chain starts and stops by itself |
| S | dig: back away from the boom |
| W, A / D | drive towards the boom, turn (hardly, with the boom deep in the ground) |
| J / L | crumber shoe in / out |
| U / O | crumber arm up / down (it follows the bottom of the trench by itself) |

## How it digs

- Every step, the ground under the boom's outline (the drive shaft, the nose wheel and the teeth round them) is taken
  out, 0.62 m wide, at most 0.36 m³/s with the chain at full speed. The travel and the plunge slow down to that rate, so
  the full 1.9 m goes at about 0.3 m/s and a shallow cut faster (10 km/h with the boom up, docs/NATIVE_TRAVEL.md). Depth and
  cut are measured from the ground plane the machine stands on, so a hillside trench goes no faster than a level one. The terrain rules are the game's own, unchanged: native
  walls steeper than 72° crumble, so a deep trench opens to about 1.4 m at the top.
- Nothing is made or lost: the earth comes out in two rows beside the trench, 15% of it flying as grains, with the stones
  the other machines turn up. Behind the boom the crumber's shoe takes what fell back in.
- Rock under the soil is not cut: the boom rides up over it.
- The boom pushes other machines, logs and boulders with 60 kN at most.

## Checks

`trencher` (ctest): starts on clear, level ground, 24 s of digging, depth and width of the trench, the spoil rows, the
earth kept, leaning and rocking, driving off, resting. `--nudge N` starts it elsewhere. `app_smoke_trencher`: the game
itself, `--drive --machine trencher`.

Multiplayer: `kVersion` went to 2, since the list of machines changed (3 since the heavy excavator, 4 since the heavy bulldozer): both players need the same download.
