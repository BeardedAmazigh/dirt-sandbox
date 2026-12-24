# Native engine: multiplayer and the first mission

The plan, agreed in conversation: the PC version first; up to 7 players in one room working together; the first
mission is to dig a canal that brings water from the lake down to the river, with a briefing, hints, messages
and the win declared when the water arrives; a map view showing where everyone is.

| Step | What | Status |
|---|---|---|
| M1 | The highland lake: the lake, its shore and the land round it moved higher than the river (native map only) | done |
| M2 | The map view (minimap and full map) | done |
| M3 | The mission in single player: briefing, tracker, markers, slope helper, hints, messages, win | done |
| M4 | Multiplayer groundwork: relay, lobby and join codes, one machine per player, machine sync | in progress: relay and connection done (docs/NATIVE_MULTIPLAYER.md) |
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
| Rock across it (docs/NATIVE_HARD_ROCK.md) | a ridge all round the lake without a gap: 8 m of rock, about 50 m³, on the cheapest way |

`dirt_highland_tests --tune lift full end rim rim0 rim1 wall` tries other shapes; `--dump FILE` writes the 1 m
heights. The Windows smoke run `app_smoke_lake` draws the lake from 140 m away (`ci_lake_frame.bmp` on the
preview release).

## M2: the map view

A minimap at the bottom right shows 160 m round the machine you drive, north up, with every machine as an
arrow pointing the way it faces (yours in gold). **P** (the same key on QWERTY and AZERTY, since the game reads
key positions) opens the whole 512 m map with the machines' names and your coordinates; P or Esc closes it.
The minimap hides while the help panel (H) is open, since both sit at the bottom right.

- **The picture** (`src/app/map_image.hpp`) is 512 x 512 pixels, one per metre. It uses the 3D view's ground
  colours, with hillshade (light from the north-west) and a contour line every 2 m (darker every 10 m). The map
  is split into 8 m blocks, the terrain's own; twice a second only the blocks whose version changed are drawn
  again, so digging shows up on the map without redrawing it all. Water comes from the depths the game
  already reads back from the GPU water (`World::depths()`), blended from light to deep blue.
- **On screen** (`src/app/map_view.cpp`): one 512 x 512 texture, uploaded only when the picture changed, drawn
  by the UI. It costs about 1 MB of video memory and, after a dig, a few blocks' work on the CPU. Benchmarks
  run without it, as the browser has none.
- **Checks:** `map_image` (Linux and Windows) draws the highland map, checks every pixel is drawn, that the lake
  is blue and the yard is not, and that earth dumped in one place redraws only one block. `app_smoke_map` runs
  the game with the map open (`--map`) and checks the texture was uploaded; its last frame is the release's
  `ci_map_ui.bmp`.

## M3: the mission in single player

On the highland map the game now carries its first mission, **Bring the lake to the river**.

- **Briefing:** a card the first time you drive. It says what to do and how: open the lake's rim, keep the
  canal's floor below the lake's surface and sloping down, follow the stakes or find your own line, and keep the
  flow going for 10 s. Enter, Esc or the button closes it.
- **Objective tracker** (top left):
  - the mission's state in words;
  - a progress bar, with the 10 s count over it once the water has reached the river;
  - the slope helper: how far the ground under your machine is above or below the lake's surface;
  - the distance to the river, and the time.
- **Markers in the 3D view:**
  - LAKE and RIVER beacons with their distances, kept at the screen's edge when out of view;
  - the suggested route's stakes (yellow posts within 90 m);
  - once water is in the canal, a WATER FRONT beacon at the water nearest the river.
  - The map (M2) shows the route as a dotted line and the same places.
- **Messages:**
  - "Lake water has entered the canal!";
  - 25, 50 and 75 % of the way;
  - "reached the river, keep it flowing";
  - "the flow was cut";
  - "Mission complete".
- **Tips** (bottom centre, one at a time, hidden while the controls panel is open):
  - switch to a digging machine;
  - follow the LAKE marker or open the map;
  - dig until the floor is below the lake's surface;
  - deepen the high spot where the water stopped.
- **Win:** a card with the time taken. The game goes on afterwards.

**How it decides** (`src/app/mission.hpp`, plain CPU code):
- Twice a second it floods from the lake through every cell of the read-back water deeper than 5 cm (0.5 m
  cells). That region is the lake's water.
- It has reached the river when that region touches a river cell. The lake's springs keep the lake at its
  level, so a joined region means water is flowing.
- The mission is won after 10 s joined without a break.
- Progress is how much nearer the river the lake's water has got than the lake's own shore was: nearness, not
  length of canal. Water half way along the suggested route, which first runs east along the slope, shows
  about 20 %.
- The suggested route is the cheapest canal on the starting ground (3 m wide, its floor 0.5 m below the lake),
  as `highland` measures it. It is 281 m long and needs about 530 m³ dug.
- The flood visits only wet cells joined to the lake (about 23 000 at the start), well under a millisecond.

**Checks:**
- `mission` (Linux and Windows) lays the water by hand on the highland map:
  - the lake alone: no progress and no messages;
  - water down half the route: "entered the canal" and part progress;
  - all the way: milestones and "reached", not yet won;
  - cut before 10 s: "lost", and the count starts again;
  - 9 s joined: not won; over 10 s: won, and it stays won.
- `app_smoke_mission` runs the game with the mission (`--mission`; smoke runs leave it off otherwise, so the
  other pictures are unchanged). Its last frame, with the briefing, is the release's `ci_mission_ui.bmp`.
- Not yet checked: the whole thing played, with real digging and the GPU water running down a canal. That needs
  a real PC: the WARP software GPU on CI is too slow to run water 280 m.
