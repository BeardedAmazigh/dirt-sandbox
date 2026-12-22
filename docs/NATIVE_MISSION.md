# Native engine: multiplayer and the first mission

The plan, agreed in conversation: the PC version first; up to 7 players in one room working together; the first
mission is to dig a canal that brings water from the lake down to the river, with a briefing, hints, messages
and the win declared when the water arrives; a map view showing where everyone is.

| Step | What | Status |
|---|---|---|
| M1 | The highland lake: the lake, its shore and the land round it moved higher than the river (native map only) | this branch |
| M2 | The map view (minimap and full map) | to do |
| M3 | The mission in single player: briefing, tracker, markers, slope helper, hints, messages, win | to do |
| M4 | Multiplayer groundwork: relay, lobby and join codes, one machine per player, machine sync | to do |
| M5 | Terrain, grain and tree sync; joining mid-game | to do |
| M6 | The mission in multiplayer: shared progress, credit per player, win broadcast | to do |

## M1: the highland lake

On the browser's map the lake (−2.84 m) is lower than every point of the river (−2.55 to +0.12 m), so lake
water could never reach it. The native game's map now lifts the lake area. The browser game is unchanged.

**How:** `mapgen::use_highland(true)` (`native/src/terrain/mapgen.cpp`), called by the game at start:

- The land is lifted 6 m out to lakeD 1.9 (lakeD is the distance from the lake's centre, scaled so the shore is
  at 1), easing back to the original ground by lakeD 3.2. The lake's level is still taken from its shore, as
  before, so it rises with the land: **+3.16 m**.
- A rim 0.8 m above the level runs round the lake between lakeD 1.2 and 2.3, holding the water in. Away from the
  river (north, east, west) it rises 10 m more, a ridge. North-east of the lake a natural valley runs to the
  river's low east end, and without the ridge a short cut there would flood 640 m of map with no further work.
- Only the north-west quarter changes (x < −22, z < −9; up to 17 m higher on the ridge). The river, the yard and
  the old forest are untouched. The north end of the road rises 0.22 m and follows the ground.

**The browser's map stays the default** for everything but the game. Every parity test (map, terrain, water,
trees, rocks, colliders, the whole world) still checks the native code bit for bit against data recorded from the
browser. `dirt_native --browser-map` runs the game on the browser's map, for example to benchmark against it.

**Checked by `highland_tests`** (1 m grid of the final ground):

| Check | Result |
|---|---|
| The lake stands at least 2.5 m above the river's highest level | +3.16 m against +0.12 m |
| Until a canal is cut, the lake's water stays in its basin (a flood fill at the lake's level) | stays within lakeD 1.10 |
| The cheapest canal (3 m wide, floor 0.5 m below the lake's level) | 281 m from the south-east shore to the river, 134 m of it cut, at most 2.22 m deep, about 530 m³ |

`dirt_highland_tests --tune lift full end rim rim0 rim1 wall` tries other shapes; `--dump FILE` writes the 1 m
heights. The Windows smoke run `app_smoke_lake` draws the lake from 140 m away (`ci_lake_frame.bmp` on the
preview release).
