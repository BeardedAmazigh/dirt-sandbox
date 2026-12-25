# Dirt Sandbox (working title)

A browser earthmoving and farming sandbox: heavy machines, dirt that behaves like a material, and a world that remembers every change.

Status: **Phase 0, feel prototype.** A 512 × 512 m valley, all of it diggable, and twelve machines, an excavator, a wheel loader, a backhoe loader, two crawler dozers, a motor grader, two dump trucks, two cranes and two cars, that dig, carry, spread, dump and lift (plus a walking excavator, a special machine).

Research and full technical plan: [`docs/research.md`](docs/research.md)

## Run it

```bash
npm install
npm run dev
```

Open the printed URL (default http://localhost:5173). `npm run build` produces a static site in `dist/`.

## Controls

The game opens on the **welcome screen**, over the live valley: the camera circles the chosen machine, a rail of cards along the bottom shows the whole fleet (each with a picture taken in the game), and a panel gives the machine's story, weight, top speed, what it runs on, its bucket or blade, and its controls. **←** / **→** or a click browse, **Enter**, a double click or **DRIVE** takes the seat. **Esc** while driving opens the **menu**: the game pauses (physics, simulations and sound) under a dimmed view. From it: *Resume*, *Garage* (the welcome screen, to pick another machine; **Esc** there returns to the machine you were driving), *Reset machine*, and three pages of settings, kept in the browser between visits: **Settings** (graphics quality, shadows, grass, the performance panel, the soil simulation on the CPU or GPU, camera sensitivity and inverted look), **Audio** (master, machines and surroundings volumes, mute) and **Controls** (keyboard layout and every key for the machine you drive). **Esc** steps back a page, or closes the menu.

Keys are read by their position, not their letter, so the controls sit in the same place on every keyboard: on an AZERTY keyboard, drive is **Z**/**S**, turn **Q**/**D**, swing **A**/**E**. The key labels in the welcome screen and the help panel follow the player's layout (from the browser's keyboard layout map where it has one, else from what the keys type); the **KEYS** switch at the top right can set QWERTY or AZERTY by hand. The tables below use the QWERTY letters.

While driving, a **bar along the top** shows every machine as a small picture taken in the game: click one to jump into it (**V** / **Tab** still cycle through them).

Reversing steers like a car on every machine: on tracks and legs too, **S** + **D** backs the machine round to the right and **S** + **A** to the left (on AZERTY, **S** + **Q**).

**V** or **Tab** switches between the excavator, the wheel loader, the backhoe loader, the bulldozer, the crawler dozer, the motor grader, the dump truck, the haul truck, the truck crane, the mobile crane, the recovery crane, the transporter, the site car, the crew wagon and the walking excavator (gamepad: Back/View button). The machine you leave parks with its brakes on.

Every machine has four gears, **1**–**4** (gamepad X / B: down / up), each a share of its top speed (25 / 50 / 75 / 100 %); it starts in 4th. In a low gear full stick is a steady crawl, for even pushes with a blade or careful work by a trench; trucks keep their pedal and the governor holds them to the gear's speed. **F** (gamepad A) is cruise control: the machine drives on at its gear's speed with no key held, until **S** (or **F** again). Each machine keeps its own gear and the HUD shows it.

Excavator:

| Key | Action |
|---|---|
| W / S | drive forward / back |
| A / D | turn (skid steer) |
| Q / E | swing the house |
| I / K | boom up / down |
| J / L | stick in / out |
| U / O | bucket curl / dump |
| R | reset machine upright |
| H | show / hide controls |
| M | mute |
| P | simulation on CPU threads / GPU (soil and water) |
| Mouse drag / wheel | orbit / zoom camera |

Gamepad (ISO layout): left stick = swing + stick, right stick = boom + bucket, RT/LT = drive, RB/LB = turn.

Wheel loader:

| Key | Action |
|---|---|
| W / S | drive forward / reverse (about 11 km/h top speed) |
| A / D | steer (articulated frame, self-centring) |
| I / K | lift arm up / down |
| U / O | bucket curl / dump |

The bucket keeps its angle to the ground while the arm moves (self-levelling), as on a real loader.

Backhoe loader:

| Key | Action |
|---|---|
| C | turn the seat round: loader end / backhoe end (gamepad: Menu/Start) |
| T / G | stabiliser legs down / up (either seat) |
| *Facing the loader* | |
| W / S | drive forward / reverse (about 10 km/h top speed) |
| A / D | steer (front wheels) |
| I / K | loader arm up / down |
| U / O | bucket roll back / dump |
| *Facing the backhoe* (the machine is braked) | |
| Q / E | swing the backhoe left / right |
| I / K | boom up / down |
| J / L | dipper in / out |
| U / O | bucket curl / dump |

Let the stabilisers down before digging with the backhoe: they swing out and press their pads on the ground until the rear tyres are just clear, so the machine stays put. The panel shows the bucket of the end you face.

Bulldozer and crawler dozer:

| Key | Action |
|---|---|
| W / S | drive forward / reverse (about 11 km/h top speed; the crawler dozer about 9) |
| A / D | turn (one track faster than the other; on the spot when standing) |
| I / K | blade up / down |
| U / O | blade pitch back / forward |
| Q / E | tilt the blade (left / right end up) |

Lower the blade a hand's width into the ground, let go of the key and drive: the blade holds that depth below the ground ahead, and the earth piles up in front of it and rides along. It eases up by itself if the tracks start to slip; raise it to carry the heap without cutting deeper. The panel's BLADE bar shows the heap in front of the blade.

Motor grader:

| Key | Action |
|---|---|
| W / S | drive forward / reverse (about 14 km/h top speed) |
| A / D | steer (front wheels, self-centring) |
| I / K | moldboard up / down |
| U / O | bank the moldboard (left / right end up) |
| J / L | turn the circle (blade angle) |
| Q / E | side-shift the moldboard left / right |
| T / G | front push blade up / down (gamepad: D-pad up / down) |
| B / N | ripper up / down (gamepad: D-pad left / right) |

Dump truck:

| Key | Action |
|---|---|
| W / S | drive forward / reverse (about 40 km/h top speed); against the motion, brake |
| A / D | steer (front wheels; less lock at speed) |
| I / K | tip the body up / lower it |

Park it next to the excavator or the loader and drop earth into the body; drive to where it is wanted and tip it out. Pull forward while it pours to spread the load.

Truck crane:

| Key | Action |
|---|---|
| W / S | drive forward / reverse; against the motion, brake |
| A / D | steer |
| T / G | outriggers: beams out, then jacks down and level / jacks up, then beams in |
| Q / E | slew the house left / right (with the boom raised off its rest) |
| I / K | boom up / down |
| J / L | hoist the hook up / lower it |
| U / O | hook onto the load under the hook / release it |

Set it up on its outriggers before a heavy lift: it lifts several times as much on them as on its tyres. Lower the hook onto a loose thing (a boulder, a log, a pipe, a bale, a barrier), press U, hoist and slew it where it's wanted, lower it and press O. The panel shows the load against what the crane may lift where the boom points now; the limiter stops the motions that would overload it.

Walking excavator (special machine):

| Key | Action |
|---|---|
| W / S | walk forward / back (about 2 km/h) |
| A / D | turn on the spot |
| Q / E, I / K, J / L, U / O | swing, boom, stick, bucket, as on the excavator |

It is marked **SPECIAL** in the panel. Special machines are meant to be unlocked later through missions or bought; for now `SPECIALS_UNLOCKED` in `src/main.ts` puts it in the fleet from the start.

## What's in the prototype

- **Map** (`src/mapgen.ts`): a 512 m valley ringed by mountains, with areas of its own: rolling meadows round the start, a rocky massif and a ridge, a quarry cliff by the start, a lake in a basin to the north-west (real, simulated water held up by springs, with pale sand beaches), an old forest of big trees in the far west, a sandy heath with low dunes, heather and a few pines to the south-west, the contractor's yard, and farmland across the river (the farm and five fields of corn and wheat), and a river that runs down the valley at a steadily falling level. The river is shallow with shelving shores, so the excavator can ford it. Soil is deep in the meadows and thin on steep or high ground, where bare rock shows. Beyond the playable square a far-terrain ring of wooded peaks (with snow) closes the horizon.
- **Roads, yard and farm** (`src/mapgen.ts`, `src/props.ts`): a gravel road with wheel ruts runs from the quarry bench past the contractor's yard, crosses the river on a girder bridge, passes the farm and leaves down the river valley. The land under the road and the yards is levelled into it, and it stays diggable. Gravel takes traffic without tearing up; meadows and crops don't. The yard has stacked site cabins with a stair, storage containers, toilets, a bunded fuel tank, a light tower, concrete pipes, pallets of blocks, aggregate bays and a temporary mesh fence with a gate and a site sign. The farm has a gambrel-roofed barn, a silo and a farmhouse, post-and-rail fences, and a corn field and a wheat field whose plants are flattened where a machine drives. A power line on wooden poles follows the road. Traffic cones, 1.8 t concrete barriers and round bales are loose rigid bodies that machines can shove about. The bridge deck counts as ground, so wheels and tracks drive across it.
- **Pushable and breakable objects** (`src/props.ts`): everything in the yard is a rigid body with its real weight and can be shoved, toppled or stacked: 3.5 t site cabins (the stacked one falls off if you push the one below), 3.8 t containers, toilets, the fuel tank, the light tower, 2.7 t concrete pipes that roll, pallets of blocks, the bay blocks and the mesh fence panels on their concrete feet. Light things go when a machine hits them: post-and-rail fence bays splinter into boards and posts that fly off ahead of the blow and tumble; the site sign topples; a wooden power pole snaps at the ground, falls away from the machine and takes its wires down with it. A bucket or blade swung into a fence breaks it too, and so does a heavy object (a rolling pipe, a shoved barrier, a falling tree) crashing into it. Digging out from under a fence, or burying it, knocks it over. Splinters land on the ground but don't snag wheels or tracks; buckets and blades push them around. The barn, silo, farmhouse and bridge are built to stay put.
- **Layered terrain** (`src/terrain.ts`): the whole map on a 25 cm grid (2049 × 2049 vertices), rendered in 64-cell chunks with four levels of detail and rebuilt only where it changes. Every vertex stores rock / native soil / loose fill. Loose fill starts to slide above 38° and stops at 34°, so a pile slumps and then holds; native soil holds steep walls (~72°) until undercut, then collapses into loose fill. Under water, loose fill turns to mud: it slides above 14° and stops at 11°, so earth dumped into a pond or river spreads into a low, wide fan instead of a cone. Dig as deep as you like: under the topsoil (2–3 m) the ground goes on down as weathered rock, stonier but no harder to dig; only bare crags and the quarry face are solid rock. The physics collider is split into 16 m tiles, so a dig only rebuilds the tiles it touched.
- **Excavator physics** (`src/excavator.ts`): a 22 t rigid body. The hydraulic joints ramp up and slow down under load. Arm and payload weight act where they really are, so a loaded bucket at full reach leans the machine forward on its suspension. The overturning moment of the arm and load is capped below the machine's own stabilising moment, so no load can tip it over. The arm can still lever the machine: every force pushing back on the bucket (the ground under it, a rock face, a boulder it shoves) reaches the machine through the hydraulics. That force is capped at the rams' force, the swing motor's torque and a tilt limit (relief valves). Pressing the bucket down lifts the front, and pushing into a cliff tilts the machine back. The joints stall instead of driving through. A boulder too heavy to shove stalls the swing.
- **Crawler tracks**: long, wide low-ground-pressure tracks (about 0.8 m shoes on a widened gauge, the machine about 3.7 m across). Each track touches the ground at every bottom roller, the idler and the sprocket, and also at three points round the front of the idler and the back of the sprocket, where the belt curves up. Those end contacts push up and back, and the belt pulls along the curve, so the track wraps over the edge of a ledge or the toe of a slope and hauls the machine up it, as a real track does: it climbs a 0.6 m step, 30° slopes and out of a pit, crosses a 1.4 m trench and drives over a loose spoil heap. The carbody has real ground clearance and ploughs loose fill aside; the track frames are rounded and slide over crests instead of catching. Each track is a belt driven by a flow-controlled hydraulic travel motor (5.4 km/h, ~100 kN drawbar per side, power-limited so steep climbs are slower) with a holding brake, so a parked machine doesn't creep on slopes. Grip comes from soil shear (Janosi–Hanamoto): it builds up with shear displacement to cohesion·area + load·tanφ, and differs for compact soil, loose fill and bare rock. Sideways grip drops while a track is spinning, and is small round the curved ends, so the machine pivots freely. A blocked machine spins its tracks, which scuff a shallow trough and throw soil backwards. Loose fill is pressed out into ruts with berms, less under wide shoes. Native ground gives too: under a track's pressure the soil is pressed down a few centimetres (deeper for the heavy machines, at most once per spot) and squeezed out into low berms either side, so a dozer leaves visible track marks across a meadow; paved and gravel ground keeps its shape and the soil's volume is kept. The belts are commanded the same way on all three tracked machines (`src/tracks.ts`): the shared drive ramps the two tracks' mean speed and their difference separately, so steering takes effect at once even while the machine is speeding up, the inner track waits rather than spinning backwards when moving off in a turn, and the command never runs more than a short way ahead of the belt, so letting go stops the machine within a body length instead of letting a wound-up command carry it on. Grousers bite into the ground as well as shearing it: along the track and especially across it, the shoes plough the soil, which adds grip that grows with load, so on a side slope or in a pivot a heavy machine stays where its tracks put it instead of sliding sideways or spinning on downhill. On a 25° compacted slope the bulldozer parks without creeping, climbs at about 1 m/s, drifts under half a metre downhill crossing 6 m of it, and stops within 0.3 m going up and under 2 m coming down. The shoe chain, sprocket, idler and rollers animate at belt speed, and the clank follows the shoe rate.
- **Digging** (`src/granular.ts`, `src/excavator.ts`): the bucket is a solid. Its envelope (side plates plus the convex outline of its cross-section, measured from the model) is clipped against every ground column under it each step, and exactly the earth its steel now occupies leaves the ground. Earth inside the cavity was cut: it becomes grains where it was, in the bucket. Earth where the shell now is was pushed by the back, bottom or sides: it becomes grains just outside the shell. A buried bucket only cuts what it newly sweeps, because the earth over it rests on it. The rams cut into the mouth readily and slow down (never below 70% speed) the more earth they move. Shoving earth with the back or sides is harder, but loose spoil counts a tenth as much as undisturbed ground. Only a really heavy shove of firm ground stalls the arm. Then the bucket bears on the ground and levers the machine up (limited so it never flips). When all grains are in use, extra earth the bucket displaces heaves aside as a low berm instead of blocking the bucket, and grains never merge back into ground the bucket occupies. Every scoop leaves a hole of exactly the volume it took out.
- **Soil grains** (`src/granular.ts`, `src/sim/`, `src/gpu/grainsGpu.ts`): all moving earth is simulated as grains with position-based dynamics, solved on the processor's worker threads (see *Simulation* below): ~16 cm grains (4.1 L each), as many as the threads keep up with (about 4000–5000 on a 4-core machine, up to 32,768 at once on the GPU: 134 m³ of earth on the move), 2 substeps × 4 iterations (the longest-resting grains merge into the ground when switching to a smaller capacity). Either way: a spatial hash for grain–grain contacts, and static/kinetic Coulomb friction against other grains, the moving steel and the ground. The bucket's cavity comes from the model: its mesh is sliced, turned into a distance field, and the hollow is flood-filled from the mouth. Grains fill the cavity under gravity, heap over the rim, ride along by friction, and pour over the lip when the bucket tips. They land without bouncing. Once a grain has come to rest on the ground it merges back into the heightfield as loose fill, which then slumps to its angle of repose. Volume is conserved exactly, from the hole through the bucket to the dump pile.
- **Trees** (`src/trees.ts`, `src/vegetation.ts`): pines, broadleaves and birches, three shapes each, faceted low-poly models (see Credits) recoloured to the game's palette and tinted per tree, with near, far and distant levels of detail, about 3,700 in the playable area, with forests and clearings. Every tree has a trunk collider. Trees have weight and strength: a standing trunk holds a steady push up to what its roots can take (about 30 kN for a 30 cm trunk, 100 kN for a 45 cm one), so a car stalls against a pine while a dozer leans on it for a moment and it goes over; a bucket pushed into it takes a second or so, a hard swing or a fast machine snaps it at once. A tree pushed or struck over snaps above the ground and leaves a stump; one dug out from under falls roots and all. The trunk falls as a heavy physics log (650 kg/m³) with its crown, and logs on the ground break in turn: where a heavy machine drives over one, a blade or a bucket bends it, or a boulder lands on it, it snaps into pieces, each a body of its own that can snap again while it is longer than about two metres. Every break shows the wood inside: torn end grain with bark, a pale cambium line, sapwood and growth rings round a darker heart, drying checks and splinters standing out of the rim, and wood chips fly (`src/woodcut.ts`). Wheels and tracks press on logs with the machine's weight (`src/propLoad.ts`). Trees between the camera and the machine are hidden.
- **Water** (`src/water.ts`, `src/gpu/waterGpu.ts`): all water on the map is simulated on its own CPU thread (or on the GPU) on a 0.25 m grid (one cell per terrain cell, 2.4 million cells, two 1/60 s steps per 30 Hz tick; on a 0.5 m grid on the CPU where WebGL2 can't render into float textures) with a shallow-water "virtual pipe" model: each cell trades water with its four neighbours, driven by the difference in surface height and limited so no cell gives more than it holds), with bed friction that grows with the square of the speed, as in real channels. The river is real water too: it is fed at the west edge of the map and runs off the east edge at about 0.5 m/s (its bed is rougher in the rapids and smoother in the pools, so it keeps its course and levels). Dam it with earth and it backs up, spills over its banks and finds its way round; downstream it runs low. Cut its bank and it runs down your trench, fills pits, pours over drops and runs off the edge of the map if you dig a channel there. Water is otherwise conserved: it runs downhill, pools, sloshes flat and spills over when a pool is full; dump earth into a pond and its level rises. Thin films soak away and the ground they wet stays dark and glossy for about a minute. On the GPU every cell is computed every step; on the CPU (its thread) only 16×16-cell tiles where the water is changing are, and still water goes to sleep. The look: clear teal water, lighter and greener over shallow beds, crossed by crisp white slashes that ride the simulated current (long and dense on fast water, short and sparse drifting with the breeze on still water), small waves carried by the current, a sun glint and a little sky at low angles, foam at the shore and where water tumbles down. Waterfalls throw faceted droplets and ripple rings. Machines drag the water they move through towards a share of their own speed, raising a bow wave of about 20 cm at full speed, with ripples, foam and a little spray from tracks and wheels; buckets, the walker's feet and clods of earth splash where they break the surface.
- **Rocks and boulders** (`src/scenery.ts`): stylised faceted rocks in eleven shapes (see Credits), about 190 loose boulders (quarry rubble, scree, river stones) that roll and can be shoved with the bucket, up to 160 more stones that digging turns up out of the ground (the oldest go when there are more), plus bedded rock outcrops that can't be moved.
- **Wheel loader** (`src/loader.ts`, `src/loaderModel.ts`): a 19 t articulated loader. One rigid body carries the rear frame; the front frame, its tyres and the lift arm swing about the centre hinge. Each tyre is a spring-damper ray contact; the rear axle oscillates, so its two tyres share their load. Each wheel has its own hydrostatic drive, with speeds set by the turning circle, and the same soil shear grip as the excavator's tracks. The Z-bar linkage (lift arm, bellcrank, tilt link and rams) is solved from its real pin positions each frame. The bucket uses the same grain simulation as the excavator's: drive it into a pile and it fills, curl and lift to carry, dump to tip. Pressing the bucket into firm ground lifts the front axle; the tipping moment of the arm is capped, so the loader never flips forward.
- **Backhoe loader** (`src/backhoe.ts`, `src/backhoeModel.ts`): an 8.5 t backhoe loader with a 0.9 m³ loader bucket in front and a backhoe on a swing post at the back. Four ray-contact tyres with soil-shear grip and hydrostatic four-wheel drive, as on the wheel loader; the front axle oscillates, and the front wheels steer with Ackermann geometry. The operator works one end at a time. Facing forward, the loader digs and carries like the wheel loader, its bucket self-levelling as the arm lifts; its four-bar tilt linkage, lift rams and levelling link follow the pins. Facing back, the machine is braked and the backhoe swings (±88°), and its boom, dipper and bucket move like an excavator's arm. The bucket ram works through a rocker and link, solved from the real pins, and every ram telescopes. Both buckets dig with the grain simulation, and the earth, rock and other machines push back through the rams. The two stabiliser legs swing down about their pins and press pads onto the ground. Each leg stops once its pad bears and the rear tyre beside it is clear, and the pads grip sideways. Pressing the backhoe bucket down lifts the rear until the rams stall a few degrees up. The backhoe can't fold or swing into the machine: a move that takes its bucket further into the rear frame, the wheels or a stabiliser leg is not made.
- **Dozers** (`src/dozer.ts`, `src/dozerModel.ts`): a ~24 t bulldozer with a 3.9 m straight blade, and a ~7 t crawler dozer with a 2.6 m blade, each on push arms raised by lift cylinders that follow the blade. Their tracks work like the excavator's (soil-shear grip at every roller and round the idler and sprocket), with grousers that bite: on firm ground a dozer pulls about its own weight before the tracks spin, each with its own engine's drawbar pull (power-limited at speed). The belts run: every shoe and link moves round the loop of idlers and sprocket with the track. Automatic blade control (as on real dozers' grade control) holds the cut depth below the ground ahead while the blade key is off, so the machine pitching or dropping into its own cut doesn't drive the edge deeper, and eases the blade up when the tracks start to slip. The blade works the ground directly (`Terrain.bladeCut`): whatever stands above its cutting edge is shoved ahead, where it piles up into a heap that rides in front of the blade, slumps at its angle of repose, rolls off the blade's ends into windrows and, heaped as high as the blade, spills off its ends too, beside the machine and clear of the tracks; backing up with the blade down drags earth along behind. Loose earth that slumps round the blade's corners into the tracks' way is shoved out sideways into the windrow by the track's front, so the machine keeps running level on the ground it cuts. It is heavy and stiff: the rollers feel the ground averaged over each steel shoe, straight from the height grid as it is dug (never a collider catching up a few times a second), stones and clods are pressed into the soil rather than lifting it, and it cannot hop or rock faster than a 20 t machine would. The machine feels the edge cutting native soil (by the area of the cut, ~28 kPa), loose fill, and the heap's weight dragged over the ground, so a growing heap slows it until the tracks spin, and an edge run too deep stalls it; pressed down standing still, the blade lifts the nose. Bare rock (crags, the quarry face) stops the edge. Clods break off the heap's crest and roll down its front. Boulders in the way go with the heap: they ride the blade on low friction, plough the loose soil aside as they roll, and push back on the machine through the blade's arms at the trunnions, on its centre line, so an uneven load doesn't slew it; their lift on the blade is capped, so they can't rock the machine up over the heap or the slope of a fresh cut.
- **Stones in the ground** (`src/stones.ts`): native soil holds stones, more where it is thin over rock. Every machine that digs native ground turns a few up, about one per 2–8 m³ cut and mostly fist- to football-sized: the buckets (through `GranularSim.excavate`) bring them up with the earth they cut, the blades push them up onto the heap, where they ride on top, tumble down its face and roll off its sides. They are loose, earthy-coloured boulders that can be shoved and scooped; stones buried by a moving heap work their way back up to its surface.
- **Motor grader** (`src/grader.ts`, `src/graderModel.ts`): a 16 t grader with a 3.5 m moldboard, a front push blade and a rear ripper. Six ray-contact tyres: the front axle oscillates and each side's tandem rocks on its pivot, so each pair shares its load. The four tandem wheels drive; the front wheels roll free and steer with Ackermann geometry. The moldboard hangs from a drawbar on a ball joint: the lift cylinders pitch it (blade up and down) and roll it (bank), the circle turns it and it side-shifts; the cylinders telescope to follow. The moldboard and the push blade cut and shove earth with the same grain simulation as the buckets, but open-ended: with the blade angled, the earth rolls off its trailing end into a windrow. The earth pushes back on the blade's face, so an angled blade also pulls the machine sideways (side draft), and a heap shoved ahead of a blade drags on the machine. The ripper's shanks turn native soil into loose soil to their depth (it then blades off far more easily) and drag in proportion to their depth; rock stops them.
- **Dump truck** (`src/truck.ts` on `src/chassis.ts`, `src/truckModel.ts`): a 6×4 truck, 11.7 t empty, carrying up to ~13 m³ (over 20 t) of earth. Six ray-contact wheels on springs that settle ~4 cm empty and ~10 cm loaded, damped so a bump is gone in one swing; each side's rear tandem rocks on its pivot and the front pair shares most of its load through the frame's twist. It drives like an automatic truck: the pedal calls up engine torque (spooling up over a moment), limited by the engine's power at road speed (110 kW at the wheels) and a governor at 40 km/h, so an empty truck is lively and a loaded one pulls away slowly and crawls up a 17° ramp at walking pace. Pedal up, it coasts against engine braking and rolling resistance (higher in soft fill); pedal against the motion brakes all six wheels in proportion, about 0.6 g empty. The four tandem wheels are driven through diff locks, so one wheel off the ground or on a slick patch can't take all the drive. Tyres build side grip with slip angle and relax as they roll, so the truck corners progressively, the tandem scrubs round tight turns, and it turns on a ~10 m circle at full lock. The cab, bumper and frame are shaped for ~30° approach and departure angles and ~0.5 m clearance between the axles, and the frame ploughs a windrow of loose spoil aside instead of grounding on it. Earth dropped into the body settles into a heap (`Bed` in `src/granular.ts`), so a full load costs no more to simulate than an empty truck. The heap's weight sits on the frame where the heap is, so a loaded truck is heavy to start, stop and turn. The heap keeps to its angle of repose with gravity as it points in the body's frame: tip the body and the load slides back and pours over the tail as grains, which pile up behind the truck. A load heaped too high spills off the back or over the sides by itself. The body is lifted by a two-stage ram that telescopes to follow.
- **Haul truck** (HT-30, same code with its own measurements in `src/truckModel.ts`): a bigger forward-control 6×4 with a flat-fronted cab over the engine, ~14.6 t empty, carrying about 20 m³ in a deep body with a cab guard. Its tyres, engine and brakes are a quarter stronger to match. Its body is lifted by a four-stage ram standing behind the cab, whose stages slide out of each other as the body rises.
- **Truck crane** (`src/crane.ts`, `src/craneModel.ts`): a ~26 t crane (with a 5 t counterweight on its house) on the same six-wheeled chassis as the dump truck (the tyres, drivetrain, steering and frame plough are shared, in `src/chassis.ts`), rated 16 t. The house slews and the boom luffs as parts of the truck's rigid body, so where they point moves its centre of mass and it leans on its springs with the boom over the side. The hook block is a body of its own hung from the boom head by a rope joint (taut or slack, never stretched), so it swings when the crane slews or the truck brakes; the winch pays it out and reels it in, taking up slack. The hook takes hold of a loose body it touches, slung straight above the load's centre of mass when that is within reach (so it hangs level), and the sling goes on where hook and load meet, with no jerk; and the pull of the rope acts on the boom head: a load too heavy for the reach tips the crane over. The outriggers slide out and their jacks press pads onto the ground until they carry the truck, tyres just clear, levelling it as they go; the pads grip the ground sideways up to their friction. A load-moment limiter works out what the crane may lift where the boom points from its actual stability: the load that would tip it about the nearest edge of what it stands on (the pads, or the tyres' centre lines), from where its centre of mass is with the house and boom as they are, with the rating rules' margins (85% on outriggers, 60% on tyres), capped by the boom's 16 t and 70 t·m. It is the yard crane: rocks and boulders (about 5–8 t at a middling reach on outriggers, 2–4 t on its tyres), logs, pipes, containers, cabins and bales; it won't hook the machines. So it lifts most over the back and the sides, less over the cab, and a fraction on its tyres. It stops hoisting up, lowering the boom and slewing (looking ahead by the distance it takes to stop) wherever those would overload it.
- **Mobile crane** (`src/crane.ts`, `src/craneModel.ts`): a ~76 t lattice-boom crane (45 t of it counterweight slabs on the back of the house) on its own two-axle, four-wheel-drive carrier, driven from the cab on the house. It works like the truck crane (the same slew, luff, hoist rope, hook, outriggers and load-moment limiter, set up from its own geometry in `CRANE_MC25`), with a 22 m boom that travels lowered forward over the carrier and a 60 t, 330 t·m rating. It is the heavy lifter: it hooks the machines too. On outriggers it takes 12–16 t with the boom at 40° (a wheel loader), 17–25 t at 55° (the bulldozer over the side) and 36–46 t with the boom steep; a car anywhere it reaches. The walking excavator (100 t) is beyond it: the limiter won't hoist.
- **Recovery crane** (`src/recovery.ts`, `src/recoveryModel.ts`, `src/crawler.ts`): a 54 t crane on long tracks (the same track model as the dozers, shared in `Crawler`), with a house that slews right round, a short luffing A-frame boom and two hooks hung side by side from its head on one winch. It goes where wheels sink, and lifts level from both hooks: **U** hooks each free hook onto what hangs under it (one hook alone slings over the load's balance point when it can reach it), **O** lets go. Rated 30 t, 100 t·m, and checked for tipping over its tracks: about 22 t with the boom forward, 18 t with it down, 29 t with it steep, so it lifts the cars, the trucks' loads and the lighter machines out of a hole. Parked, it and its hooks sleep with the rest of the map.
- **Transporter** (`src/transporter.ts`, `src/transporterModel.ts`): a TL-60 low-loader rig, an 8×8 tractor (26 t, with a loader crane behind the cab) towing a six-axle low trailer (16 t) on a drawbar, rated 60 t. The tractor runs on the trucks' chassis (all eight wheels driven, the front four steered); the trailer is a body of its own, held to the hitch fore-and-aft and sideways and sprung up and down, on twelve twin-tyre contacts whose bogies build side grip like a tyre, so it tracks behind round a corner and cuts in on a tight one. **K** lowers the two folding ramps at the back until their tips rest on the ground (or a bridge, or another deck), **I** raises them. The timber deck and the ramps are ground to the machines: wheels and tracks grip them, take their speed from them and leave no prints on them, so a machine driven up the ramps stands on the deck and rides along; the HUD shows the tonnes on the deck and the distance it has hauled them. Parked, the tractor and trailer sleep together.
- **Site car** (`src/car.ts`, `src/carModel.ts`): a 2.3 t two-axle utility car on the trucks' running gear (rear-wheel drive), quick across the site; it carries nothing, and the HUD shows the distance driven.
- **Crew wagon** (`src/car.ts`, `src/carModel.ts`): an old 2.5 t two-tone estate with four-wheel drive, a smaller engine, softer springs and small tyres: slower than the site car on the flat, surer in loose fill and up wet banks, and its low sills scrape over spoil.
- **Car handling** (`src/chassis.ts`, `src/car.ts`): the cars run on road tyres (stiff sidewalls, short relaxation length), so they answer the wheel without the long lazy slide of a truck tyre. A little more side grip at the rear makes them understeer gently at the limit; the brakes are biased to the front, with a quick anti-lock that works near the tyres' peak grip; and traction control eases the drive off a spinning wheel. They hold their line braking hard in a turn and don't swing round under full throttle. Their bodies are solid: the paint is drawn on both sides (the inner face darker, as in shade) and a floor pan closes the cabin, so you never see the ground through them.
- **Tyre and track prints** (`src/traces.ts`, `src/tracks.ts`): every wheel and track that bears on the ground leaves a print along the path it actually took: a tyre its chevron lugs, a crawler the bars of its grousers, as lit relief in pressed, darker soil. On native soil a tyre also presses a shallow rut (a crawler a deeper one). Prints fade over a few minutes, and vanish where the ground under them is dug, filled or washed away.
- **One fleet look** (`src/paint.ts`): every machine is repainted onto the same worn ochre at the same brightness, its metal onto the same dark greys, with the same grime and soil thrown up from the ground. The cars keep their own colours, toned to sit with the fleet: the site car a weathered off-white, the crew wagon a faded terracotta and cream. No part is brighter or louder than the fleet's limits.
- **Sky, light and water** (`src/scenery.ts`, `src/render.ts`, `src/watershade.ts`): a deep blue sky that hazes to the horizon and warms round the sun; drifting fair-weather cumulus, sunlit on top and grey-blue beneath, with silver edges near the sun, under thin high cirrus. A warm afternoon sun with a blue sky fill, and a gentle grade (cool shadows, warm highlights, a soft S-curve). The water reflects the same sky and throws a broken glitter of sunlight off its ripples.
- **Driving** (all the wheeled machines, `src/chassis.ts`): the ground pushes back. Grass and firm dirt roll with a few per cent of the load against the tyres, loose fill with more the deeper they sink into it, bare rock with little, and wet ground is slippery and draggy. Engine power goes by how fast the driven wheels turn, so a wheel on a slick patch spins up and runs out of power instead of racing away; limited-slip differentials let the wheels turn at their own speeds in a bend and only bite when one starts to spin. Pedal up, a machine slows on its engine and, down to a walk, the driver brakes it to a stop and holds it there, on a hill too (and never lets it roll back against its gear); pulling away, the brake comes off as the engine takes up. Braking is anti-locked, so a machine braked hard in a bend still steers. Steering is full lock at a crawl and, with speed, as much as turns the machine at the sideways pull it can take (about a quarter of a g for a dump truck), as a driver would. The bodies have real approach and departure angles, so they nose into banks rather than grounding on them. A machine driven into a tree with the energy to snap it goes through: the trunk is flung over ahead and the machine loses the work it took (`src/trees.ts`, a contact filter in the physics step); one too slow or light meets it as a wall and has to lean on it.
- **Machines against machines** (`src/machineContact.ts`): the machines' bodies collide with one another, and so do the excavator's bucket, stick and boom, the loader's bucket and the grader's blades. They are driven to where the controls put them, so each step the overlap they make with another machine is turned into a stiff, damped contact force with friction, which pushes that machine at the point of contact. The reaction goes back through the arm onto the machine doing the pushing, up to what its rams can give, and past that the arm stalls, as it does against rock. Driven into the other machine on its tracks or wheels, the frame takes the rest of a level push. A truck being pushed lets off its parking brakes and rolls in neutral, so you can shove a stuck dump truck out of a dip with the bucket against its tailgate, or nudge it with the loader. Pressing down on another machine lifts the one pressing, as digging into hard ground does.
- **Sound** (`src/audio.ts`, `public/sounds/`): built from real field recordings, all CC0 (public domain) from Freesound and listed in `public/sounds/CREDITS.txt`. Every machine has its own engine voice placed where it stands: a recorded diesel idle and a recorded excavator working hard, cross-faded and pitch-shifted together so the firing rate follows the revs. The revs rise with the levers and the throttle and sag when the bucket bites, and each machine has its own pitch and idle (the loader and grader a deep tractor-like idle, the truck a truck's, the backhoe a smaller, faster engine). The hydraulic pump whines with the flow, and the relief valve squeals when the arm stalls or a ram is held against its stop. Track shoes clank over the sprockets; the walking excavator's feet thump down; tyres crunch over dirt. The bucket grinds through earth, with a bite as it goes in and now and then a stone. A bucketful let go breaks up as it drops, earth pours where grains fall and clods thump where they land. The truck's body pump runs while it tips; it beeps reversing, and air brakes hiss when it stops. Splashes where earth, feet and buckets break the water. A river you hear louder as you get near the water, and birds over the meadow. Busy moments go through a compressor so they don't clip; sound pauses when the tab is hidden. `tools/build-sounds.py` makes the loops and one-shots from the recordings.
- **Contour lines** (`src/terrain.ts`, the ground shader): topographic lines drawn on the ground from each pixel's height, every 1 m by default (0.5 m or 2 m in the menu's Settings) with a bolder index line every five, so they reshape in real time as the ground is dug, dumped, graded or rutted. Dark ink on turf and rock, a pale line on bare earth; they fade where they would crowd (cliff faces, far away). **X** or the menu turns them on and off; the choice is kept in the browser.
- **Look** (`src/render.ts`, `src/scenery.ts`, `src/paint.ts`): all the machines wear the same worn ochre paint on dark metal, flat-faceted and matte, with grime and soil baked into the lower parts (the excavator, truck and crane models are repainted to match the loader and grader when they load; the crane keeps its grey carrier and red warning bands); ink-outline post-process on trees, rocks and machines; a sky with sun glow and drifting cumulus; aerial haze; faceted pines; instanced grass, tinted drier in patches and dotted with wild flowers, that disappears where the ground is disturbed; dug ground drawn as crumbly earth: soil split into irregular clods with dark gaps and crumbs between them (on flat ground and down trench walls), a darker ragged edge where turf is torn, and grass mottled where it is not; small faceted clods of earth scattered over spoil heaps, freshly cut ground and the turf beside a dig (more and bigger on dumped fill); procedural ground detail and concavity shading. Bare rock is drawn in world space in the shader (bedding, joints, gullies, cracks, iron staining, lichen), so cliffs stay crisp up close and far away.

Stack: TypeScript, Vite, three.js (WebGL2), Rapier (WASM).

- **Walking excavator** (`src/legs.ts`, `src/walkerModel.ts`): a massive 100 t excavator on four legs instead of tracks, built at 1.5 times the size it was first fitted at (`WALKER_SCALE` = 1.5 in `src/walkerModel.ts` scales the model, its colliders and its gait together): its body stands over 4 m up, its feet span about 12 m, and its arm reaches about 14 m with an 11.8 m³ bucket; the house, arm, digging and machine contacts are the excavator's, scaled to its bucket: what the rams cut and shove before they slow or stall goes up with the bucket's size (on its much stronger rams), so it takes a full bite and curls through the ground as readily as the small machine. Its deep bucket opens to 65° past the stick line (the excavator's 12°), so it dumps clean. Each leg is a hip, thigh, shin and foot posed by two-bone IK. A planted foot is a vertical spring-damper actuator that holds its hip at standing height within the leg's reach, and it pushes the body sideways by grip on the ground (friction-limited, so a foot overloaded sideways slides). It walks with a crawl gait, one leg at a time (back left, front left, back right, front right), and before each step it sways the body so the whole machine's centre of mass, arm and load included, sits inside the triangle of the three feet that stay down. Swinging feet lift on an arc and land where the stride will need them, on the ground they find; landing presses loose fill down. It turns on the spot, steps over trenches and up ledges (the smaller first version managed a 1.1 m trench and a 0.6 m ledge; its stride and step height have grown with it), climbs 30° slopes and walks into and out of a pit.
## Running well on slower computers

- **Graphics AUTO** (the default) picks MEDIUM on a graphics chip built into the processor
  (Intel HD/UHD/Iris, AMD Radeon Vega/“Radeon Graphics” APUs) and HIGH on a graphics card. It also
  watches the frame time: when frames run late while the game's own code takes well under the
  frame, the graphics chip is what's slow, and the scene is drawn at a lower resolution (down to
  60%), climbing back when there's room. If the processor is what's slow, it leaves the resolution
  alone. Settings → Graphics shows the level it chose and the resolution.
- **LOW / MEDIUM / HIGH** set smoothing (none / 2× / 4×), the ink outlines (off on LOW), the
  shadow map, how far trees and machines cast shadows, and grass density.
- **Physics sleep.** Loose things that have come to rest (boulders, logs, the yard's blocks and
  cabins, parked machines) are put to sleep and cost nothing until something touches them, the
  ground under them is dug, or a woken neighbour moves. The map starts asleep. On a 4-core
  processor this took the physics step at rest from ~12 ms to ~1 ms, and while digging from ~10 ms
  to ~3–4 ms, which matters most: the game runs up to two physics steps a frame.

## Windows desktop version (installable EXE)

`desktop/` wraps the same game in Electron and packs it into a per-user Windows
installer (`DirtSandbox-Setup-<version>.exe`, 64-bit, no admin rights needed). It
installs to `%LOCALAPPDATA%\Programs\Dirt Sandbox`, adds desktop and Start-menu
shortcuts and an entry in *Apps & features* for uninstalling.

What the desktop build unlocks compared with a browser tab:

- **GPU**: asks Windows for the high-performance GPU on laptops with two, ignores
  the browser GPU blocklist and turns WebGPU on (D3D12/Vulkan), so the optional GPU
  grain solver (P) is available.
- **CPU**: the page is cross-origin isolated (served from its own `app://`
  scheme with COOP/COEP headers), and the soil solver uses every core but one
  (up to 32 threads) instead of leaving two free.
- **RAM**: the JavaScript heap limit is raised to half the PC's memory
  (between 4 and 16 GB).
- No frame-rate throttling when the window is in the background; F11 toggles
  fullscreen.

Build it (Node 20+):

```
cd desktop
npm install
npm run dist          # on Windows, needs NSIS (makensis) on PATH
npm run dist:linux-host   # same, from Linux/macOS with makensis installed
```

`npm start` runs the desktop build without packing it. The installer is not
code-signed, so Windows SmartScreen shows "Windows protected your PC" the first
time: *More info* → *Run anyway*.

## Simulation: CPU threads by default, GPU optional

By default the soil and the water are simulated on the processor, spread over its cores, and the graphics card only draws. The **SIMULATION GPU / CPU** switch under the stats in the top-right corner (or the **P** key) moves both to the graphics card and back while playing, carrying on from the earth and water as they are; the choice is remembered. The HUD's top-right corner says where each runs and how many threads the soil uses.

What runs where:

- **Worker threads (CPU):** the soil grains, on a pool of `hardwareConcurrency − 2` threads (at most 16; two cores are left for the main thread and the browser's own rendering), and the water, on a thread of its own.
- **Main thread (CPU):** the rigid bodies (Rapier), the machines, the terrain (cutting, deposit, slumping, its mesh and colliders), and the game logic around the grains (which grains are in which bucket, which have come to rest and merge into the ground).
- **Graphics card:** drawing everything: terrain, machines, grains (instanced), the water surface, shadows.

- **Soil grains on worker threads** (`src/sim/grainsWorker.ts`, `src/sim/grainWorker.ts`, `src/sim/grainSlab.ts`). Every physics step the main thread sends thread 0 what it changed in the grain list, each bucket's and truck body's pose for each substep and any ground that changed (every thread keeps its own copy of the heights). Thread 0 cuts the grains into slabs along the direction they spread most, one slab per thread, each with a margin of "ghost" grains from its neighbours. Every thread solves its slab: a spatial hash, then per substep the grain–grain contacts with Coulomb friction (Gauss–Seidel, pair by pair, as on the main thread), the buckets' shells and cavities, the truck bodies and the ground. After every iteration the threads swap their edge grains directly with each other (message channels between all the threads), so a pile that straddles two slabs behaves as one. Positions and velocities come back to the main thread a step or two later, as from the GPU (see below). The number of threads used goes with the load: a few hundred grains run on one (sharing so few costs more in messages than it saves), thousands on all of them. How many grains are in play at once is fitted to the threads' speed as they run: the threads time every step, and the grains are kept to as many as they solve in 70% of a physics step (at least 2500, at most 3000 per thread and 32,768 in all); past that, digging heaves the earth aside as ground and the longest-resting grains merge into the ground sooner. If the threads still fall behind (a busy machine), steps are never dropped: the next step carries the time of the held ones and the buckets' whole path, in coarser substeps, so the earth stays with the buckets. `?threads=N` in the address sets the number of threads.
- **Water on a worker thread** (`src/sim/waterWorker.ts`, `src/sim/waterCore.ts`). The thread runs the same pipes model as the main-thread version (only 16×16-cell tiles where water is changing are computed) and sends back the depth and flows of the tiles it computed; the main thread keeps a copy for the surface, splashes, mud and sound, and sends it the ground wherever it is dug or filled.
- `?sim=cpu` (threads), `?sim=gpu` or `?sim=main` (the old single-threaded solvers on the main thread) in the address override the remembered choice. Browsers without Web Workers use `main`.
- **Rust simulation core (being phased in):** `?core=rust` runs the soil threads' slab solver from `engine/` (Rust, built to WebAssembly) instead of `grainSlab.ts`, and thread 0's slab planner; each thread then holds only tiles of the ground round the grains instead of the whole map (about 200 MB less with 6 threads). It computes the same grains bit for bit, about 1.3× faster per thread. `?core=check` runs both and reports any difference. The TypeScript solver stays the default until the switch has been tried on more machines. Details, measurements and the plan: `docs/ENGINE_MIGRATION.md`.

### GPU simulation (optional)

Browsers that offer neither WebGPU nor float render targets can't choose it and the switch is greyed out.

- **Soil grains: WebGPU compute** (`src/gpu/grainsGpu.ts`). Every physics step the CPU sends the GPU what it changed in the grain list (grains made by a bucket, merged back into the ground, poured from a truck), each bucket's and truck body's pose for each substep, the heaps in the truck bodies and any ground that changed. The GPU then runs the whole solver for every grain at once: a counting sort of the grains into a spatial hash, then per substep the grain–grain contacts with Coulomb friction (Jacobi iterations, averaged and over-relaxed), the buckets' shells and cavities (their distance fields and masks live on the GPU), the truck bodies and the ground (its heights live on the GPU too, updated row by row as it changes), and the new velocities. Positions and velocities come back asynchronously, a step or two later, into the CPU's copy, which still runs the game logic: which grains are in which bucket, which have come to rest and merge into the ground. The CPU replays the edits it made since the step a read-back shows, so both sides always agree on every grain. The positions in hand are therefore a few steps old, so the CPU judges them against where each bucket and truck body was at that step (kept per step), not where it is now; and it draws grains in a bucket carried along with the bucket's motion since then, and grains in flight carried on along their paths, so nothing seems to trail behind a fast-moving arm. A grain pouring off a lip has its speed clamped on the GPU, not overwritten with the CPU's older copy. If the GPU is still busy with four steps, a step is held back and its time carried into the next one, which takes more substeps: the buckets' motion is never skipped.
- **Water: WebGL2 render-to-texture** (`src/gpu/waterGpu.ts`). The pipes model runs in fragment shaders on float textures (flows, depths and wet ground, double-buffered), and the surface is drawn straight from them: one instanced 8 m grid, a copy per tile with water, displaced in its vertex shader, with foam from fast and falling water worked out there too. A 0.5 m summary (depth, flow, falls) is read back a band at a time without stalling, for the rest of the game: wheels and tracks in water, mud, splashes, flow lines and sound. Ground that is dug or filled goes up to the bed texture as just the changed rectangle, once per tick.
- If the GPU is lost mid-game (a driver reset), the soil carries on on the CPU by itself.

## Layout

```
src/
  main.ts       bootstrap, fixed 60 Hz physics loop, camera
  welcome.ts    welcome screen and garage: the fleet, machine details, card pictures
  keys.ts       key labels for the player's keyboard layout
  tracks.ts     shared crawler track drive: belt commands, ploughing grip, ruts
  topbar.ts     the bar along the top: machine pictures
  terrain.ts    layered heightfield, cutting, deposit, relaxation, mesh + collider
  excavator.ts  machine: tracks, joints, cutting forces, visuals
  loader.ts     wheel loader: tyres, articulated steering, Z-bar arm, digging
  loaderModel.ts  loads and rigs the wheel loader model
  dozer.ts      bulldozer and crawler dozer: tracks, blade sweep, heap, stones turned up
  dozerModel.ts  loads and rigs the two dozer models
  stones.ts     stones that digging turns up out of native ground
  grader.ts     motor grader: tyres, steering, moldboard, push blade, ripper
  graderModel.ts  loads and rigs the motor grader model
  chassis.ts    six-wheeled truck running gear: tyres, steering, drive and brakes, plough
  truck.ts      dump truck: chassis and tipping body
  truckModel.ts  loads and rigs the dump truck and haul truck models
  crane.ts      truck crane: slew, luff, hoist rope and hook, outriggers, load-moment limiter
  craneModel.ts  loads and rigs the truck crane and mobile crane models
  crawler.ts    shared tracked-machine base: tracks, belly, ground contact (the dozers and the recovery crane)
  recovery.ts   recovery crane: tracks, slewing house, luffing boom, two hooks on one winch
  recoveryModel.ts  loads and rigs the recovery crane model and its track belts
  transporter.ts  transporter: 8×8 tractor, drawbar trailer with its own contacts, folding ramps, deck that carries machines
  transporterModel.ts  loads and rigs the transporter model (steered wheels, instanced axles, ramps, deck boards)
  car.ts        the site car and the crew wagon: light two-axle cars on the trucks' running gear
  traces.ts     tyre and track prints on the ground
  carModel.ts   loads and rigs the site car and crew wagon models
  granular.ts   soil grains (PBD; on CPU worker threads, as many as they keep up with, or the GPU up to 32,768; switchable while running), buckets and blades as colliders, digging, truck beds
  sim/          grid.ts, grainLayout.ts (shared records), grainsWorker.ts + grainWorker.ts + grainSlab.ts (grain thread pool), coordPlan.ts (slab planner), groundTiles.ts (ground tiles), rustSlab.ts + coreWasm.ts + wasm/ (the same solver and planner from the Rust core), waterCore.ts + waterWorker.ts (water thread)
  gpu/          device.ts (WebGPU device), grainsGpu.ts (grain solver kernels), waterGpu.ts (water on float textures and its surface)
  dirt.ts       static clods on disturbed ground
  mapgen.ts     landform: mountains, river, quarry, soil depth, road, yards, fields
  paint.ts      the fleet's shared paint: recolours a model to the worn ochre finish
  props.ts      buildings, yard and farm kit, fences, power line, bridge, crops, movable and breakable props
  trees.ts      forest: instanced trees, colliders, felling, logs breaking into pieces
  woodcut.ts    broken wood: end-grain faces, a tree model cut into pieces, wood chips
  propLoad.ts   loads wheels and tracks put on loose props (logs)
  menu.ts       pause menu and settings (graphics, audio, controls)
  vegetation.ts loads the tree, bush, grass, flower and rock models
  scenery.ts    sky, light, far terrain, river water, grass, bushes, boulders, rocks
  rubble.ts     faceted clods of earth scattered on dug and dumped ground near the camera
  water.ts      free water: shallow-water simulation, surface, foam, splashes
  watershade.ts the look shared by river and free water: waves, glint, sky reflection
  render.ts     outline + tone-mapping post-process
  input.ts      keyboard / mouse / gamepad
  hud.ts        HTML overlay
  audio.ts      sound: engine voices, hydraulics, tracks, digging, earth, water and surroundings, from recordings
  groups.ts     physics collision groups
  machineContact.ts  buckets, blades and arms pressing on the other machines
  legs.ts       walking excavator's legs: stance forces, crawl gait, body sway, foot IK
  walkerModel.ts  loads and rigs the walking excavator model
  backhoe.ts    backhoe loader: tyres, front steering, loader and backhoe digging, stabilisers, seat
  backhoeModel.ts  loads and rigs the backhoe loader model
tools/prep-loader.mjs  converts the source loader model into public/models/loader.glb
tools/prep-grader.mjs  converts the source grader model into public/models/grader.glb
tools/prep-truck.mjs  converts the source truck model into public/models/truck.glb
tools/prep-truck2.mjs  converts the source haul truck model into public/models/truck2.glb
tools/prep-crane2.mjs  converts the source mobile crane model into public/models/crane2.glb
tools/prep-recovery.mjs  converts the source tracked crane model into public/models/recovery.glb
tools/prep-transporter.mjs  converts the source low-loader model into public/models/transporter.glb, painted after a reference photo
tools/prep-car.mjs  converts the source car model into public/models/car.glb
tools/prep-wagon.mjs  converts the source wagon model into public/models/wagon.glb
tools/lib-prep.mjs  shared steps for the newer prep scripts: texture baking, welding, splitting, simplifying
engine/        the Rust simulation core (Cargo workspace): dirt_core (the grain slab solver, ground tiles, slab planner), dirt_wasm (its browser build);
               build.sh builds it into src/sim/wasm, check/run.sh proves it matches grainSlab.ts bit for bit
native/         the native Windows engine (C++23, SDL3, Direct3D 12, HLSL, Dear ImGui, Tracy), linking
               engine/dirt_ffi (Rapier and dirt_core behind a C ABI); audit: docs/NATIVE_ENGINE_AUDIT.md; foundation:
               docs/NATIVE_PHASE2.md; the game on it (world, 3D view, 18 machines, among them a rock handler with two grapples, a rock breaker, a chain trencher, a 90-tonne excavator and a 72-tonne bulldozer of its own): docs/NATIVE_PHASE6.md; its hangar, digging everywhere and saved games: docs/NATIVE_SAVES.md; hard rock and the waterfall: docs/NATIVE_HARD_ROCK.md; validation
               (correctness suite, benchmark against this browser build, GPU checks, GRAPHICS presets, installer):
               docs/NATIVE_PHASE7.md. Builds, tests and the installer come from .github/workflows/native.yml
tools/prep-crane.mjs  converts the source crane model into public/models/crane.glb
tools/prep-walker.mjs  converts the source walking excavator model into public/models/walker.glb
tools/prep-backhoe.mjs  converts the source backhoe loader model into public/models/backhoe.glb
docs/research.md  research and technical plan
```

## Credits and licences

- Sounds: cut, looped and mixed from 21 field recordings on [Freesound](https://freesound.org), every one
  released under **CC0** (public domain, no credit required). We credit the recordists anyway, with thanks:
  Ryding, ibirdfilm, Disasteradio, worthahep88, adamgryu, dr19, brunoboselli, RavenWolfProds, leonelmail,
  cpark12, rsellick, benj500, C-V, eZZin, EminYILDIRIM, kyles, 7of9Designs, Garuda1982, flumpytripod and
  MillennialGhost. Each recording, with its link, is listed in `public/sounds/CREDITS.txt`.

- Excavator model: ["Excavator 1"](https://sketchfab.com/3d-models/excavator-1-79abe2fa2d8841bc9af49eda02a68148)
  by ✮Unforgettable Name✮ on Sketchfab, licensed **CC BY-NC 4.0** (credit required, no commercial use).
  It is a placeholder: it must be replaced by our own model before any commercial release.
  It is rigged at load time in `src/excavatorModel.ts`; the game falls back to the procedural
  excavator if the file is missing. `tools/inspect.html` is a dev page for inspecting the model's meshes.

- Wheel loader model: derived from ["bulldozers"](https://sketchfab.com/3d-models/bulldozers-3ecef2b424674831bae97a48c03a5306)
  by [wzah520](https://sketchfab.com/wzah520) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-loader.mjs` bakes its textures into blurred vertex colours (no brand markings remain),
  simplifies it to about 98k triangles, and splits it into rigged parts.
- Motor grader model: derived from ["Caterpillar 140H Motor Grader"](https://sketchfab.com/3d-models/caterpillar-140h-motor-grader-9ae93444540648c981dc4bc500c691e5)
  by [Stanz](https://sketchfab.com/arxwizard) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-grader.mjs` bakes its textures into blurred vertex colours (no brand markings or model numbers remain),
  simplifies it to about 64k triangles, and splits it into rigged parts.
- Dump truck model: derived from ["Kraz 250 dump truck"](https://sketchfab.com/3d-models/kraz-250-dump-truck-eaa14e4b77e544dcb10b6db2f378dabe)
  by [Randonavt](https://sketchfab.com/Randonavt) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-truck.mjs` bakes its textures into blurred vertex colours and drops the number plates and
  stickers (no brand markings remain), simplifies it to about 58k triangles, and splits it into rigged parts.
- Haul truck model: derived from ["Magirus 290 dump truck"](https://sketchfab.com/3d-models/magirus-290-dump-truck-6cba526e6b98422db22f2a788628182b)
  by [Randonavt](https://sketchfab.com/Randonavt) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-truck2.mjs` bakes its textures into blurred vertex colours and drops the maker's badges and name,
  the number plate and cab clutter (no brand markings remain), splits the body from its subframe and the hoist
  ram into its four stages, simplifies it to about 93k triangles, and splits it into rigged parts.
- Mobile crane model: derived from ["KS-5363 mobile crane"](https://sketchfab.com/3d-models/ks-5363-mobile-crane-c19ad1b8c1d2498eaed980a1f7ef5385)
  by [Randonavt](https://sketchfab.com/Randonavt) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-crane2.mjs` bakes its textures into blurred vertex colours, lowers the boom onto its rest, stows
  the outriggers, drops the ropes, jack screws, mats and cab clutter, and splits it into rigged parts (about 22k triangles).
- Recovery crane model: derived from ["Military "HDTT" Goliath Transport"](https://sketchfab.com/3d-models/military-hdtt-goliath-transport-55bda96d4c61471daa10ad78b0e71788)
  by Lwifff on Sketchfab, licensed **CC BY 4.0** (credit required). `tools/prep-recovery.mjs` turns and scales it
  to metres, splits it into hull, running gear, house, boom and hook blocks, drops the falls, the deck gun and the
  track links (the game runs its own belts), paints it in the fleet's yellow, dark deck and steel, and simplifies it
  to about 42k triangles.
- Transporter model: derived from ["STL56_ Trailer"](https://sketchfab.com/3d-models/stl56--trailer-5caca764254440ddb5c43ed864528e41)
  by ALI1388 on Sketchfab, licensed **CC BY 4.0** (credit required). The model has no textures:
  `tools/prep-transporter.mjs` turns and scales it to metres, sets the trailer back on its drawbar, splits it into
  tractor, trailer, ramps, wheels and axles, drops the ramp chains and specks, and paints it in vertex colours after a
  reference photo (yellow body, dark frame, timber deck, red and white chevrons, glass), simplified to about 60k triangles.
  The game draws its ramps half as long again.
- Crew wagon model: derived from ["1970 Truck"](https://sketchfab.com/3d-models/1970-truck-e0953a2cfb7349dab78fa363fe6545e8)
  by [Raphael Escamilla](https://sketchfab.com/Raffey) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-wagon.mjs` bakes its textures into blurred vertex colours (the number plates come out blank), drops
  the engine card, suspension arms and small cab parts, splits the wheels apart, simplifies it to about 17k
  triangles and scales it to metres.
- Site car model: derived from ["1989 Chevrolet Suburban"](https://sketchfab.com/3d-models/1989-chevrolet-suburban-44bdb8317f0840b3bc858e606f86db6b)
  by [Randomness](https://sketchfab.com/jvfrhrbf9435793) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-car.mjs` bakes its textures into blurred vertex colours, removes the maker's badges, emblem and name
  (the grille emblem is covered with a plain plate), the number plates, the engine and most of the interior,
  splits the wheels apart, simplifies it to about 38k triangles and scales it to metres.
- Truck crane model: derived from ["Kraz 250 KS-4562"](https://sketchfab.com/3d-models/kraz-250-ks-4562-2d21be86e41c45d6ab999026bf573a15)
  by [Randonavt](https://sketchfab.com/Randonavt) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-crane.mjs` bakes its textures into blurred vertex colours and drops the number plates, stickers,
  cab clutter and ropes (no brand markings remain; the game draws its own ropes), simplifies it to about
  66k triangles, and splits it into rigged parts.
- Walking excavator model: derived from ["Interplanetary Excavator"](https://sketchfab.com/3d-models/interplanetary-excavator-75fc66665f20415cbf04c033cbb5beee)
  by [Nordban](https://sketchfab.com/Nordban) on Sketchfab, licensed **CC BY-NC 4.0** (credit required, no commercial use).
  Like the excavator, it is a placeholder: it must be replaced, or licensed from the author, before any
  commercial release, and before it is sold as an in-game purchase. `tools/prep-walker.mjs` bakes its
  textures into vertex colours, simplifies it to about 23k triangles, and splits it into rigged parts.
- Backhoe loader model: derived from ["JCB Backhoe loader"](https://sketchfab.com/3d-models/jcb-backhoe-loader-2a61c987f8b048f592e084b4eefc1dd1)
  by [sarvesh12](https://sketchfab.com/sarvesh903) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-backhoe.mjs` colours each triangle with its texture averaged over the triangle, which removes the
  maker's lettering (no brand markings remain; in the game it is a generic "BL-8"), simplifies it to about 42k
  triangles, and splits it into rigged parts (cab glass becomes its own translucent part).
- Bulldozer model: derived from ["Bulldozer"](https://sketchfab.com/3d-models/bulldozer-b06a715d23a7450babac383b8bb7fb0a)
  by [semyon.kan](https://sketchfab.com/semyon.kan) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-dozer.mjs` bakes its textures into blurred vertex colours (no lettering or badges remain; in the game
  it is a generic "BZ-24"), splits the blade assembly into the moldboard, push arms and lift cylinders, and
  simplifies it to about 48k triangles.
- Crawler dozer model: derived from ["DT 75"](https://sketchfab.com/3d-models/dt-75-e75ef392a2244b169cfc1a9bf6d44bce)
  by [Stanz](https://sketchfab.com/arxwizard) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-crawler.mjs` bakes its textures into blurred vertex colours (no lettering or badges remain; in the game
  it is a generic "CZ-7"), splits the blade assembly into the moldboard, push arms and lift cylinder, and
  simplifies it from 275k to about 65k triangles.
- Trees, bushes, grass and flowers: derived from ["Low Poly Forest"](https://sketchfab.com/3d-models/low-poly-forest-74e0a8f713bb4998a678bffe0e40a455)
  by [mikeW](https://sketchfab.com/mikewee) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-vegetation.mjs` picks nine trees (three each for the game's pines, broadleaves and birches), a bush,
  two flowers and a grass tuft out of the diorama, recolours them to the game's palette with flat per-face
  shading (birches get white bark with dark bands), and makes three levels of detail for each tree.
  If the file is missing the game falls back to its procedural shapes.
- Rocks and boulders: derived from ["Free Pack - Rocks Stylized"](https://sketchfab.com/3d-models/free-pack-rocks-stylized-7c60b4d1b8ab4187965f30c5e0212fc0)
  by [PolyOne Studio](https://sketchfab.com/polyone) on Sketchfab, licensed **CC BY 4.0** (credit required).
  `tools/prep-rocks.mjs` keeps the eleven rock shapes, scales them to a common size, and replaces the painted
  texture with flat per-face colours from the game's rock palette, using the painting's brightness as the shade.
  If the file is missing the game falls back to its procedural shapes.

## Next up (see roadmap in docs)

1. Rigid-body physics in a Web Worker; terrain relaxation on the GPU.
2. Trucks: tailgate, and loading guidance (where to park for the excavator).
3. Rain, soil moisture and erosion by running water; buoyancy and drag on machines in water; a lake or swamp to drain.
4. Farming layer on the same soil grids.
