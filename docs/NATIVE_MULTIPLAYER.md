# Multiplayer (native game)

Up to 7 players in one room, playing one session together (the first mission: docs/NATIVE_MISSION.md).

## How it works

- **Host-authoritative.** The player who creates the room runs the real simulation: machines, digging, soil,
  water and the mission's rules. The others ("guests") send their controls and are sent back what happened.
  Lockstep (everyone simulating the same inputs) cannot work here, because the GPU soil solver does not give
  bit-identical results from one PC to another.
- **What goes over the wire:**
  - guest to host: the controls of the guest's machine, about 20 times a second;
  - host to all: the machines' states (about 12 KB/s for 15 machines), the ground's changed tiles (compressed),
    and events (mission messages, the win).
- **On the guests' PCs:** the soil grains are shown from the ground's changes. The water runs on each PC from
  the same ground. The mission's rules are decided on the host's PC alone.
- **Joining mid-game:** the base map comes from the shared seed, so only the tiles changed so far are sent.
- **Limits:**
  - a guest's own machine answers after one round trip to the host (typically 30 to 120 ms);
  - if the host leaves, the session ends for everyone.

## The relay

Players' PCs are usually behind home routers, so they cannot reach each other directly. A small relay passes
the messages on, rooms are found by a 6-character join code, and it never looks inside the game's messages.

- **What it runs on:** Cloudflare Workers with Durable Objects (one per room), on Cloudflare's free plan. That
  plan allows 100 000 requests a day. A game uses one request per player joining, plus a little for
  WebSocket traffic, so it is free at this scale.
- **The code:**
  - `relay/src/room.js`: the room's rules (7 players, the host is id 0, guests' messages go to the host only, the
    host's go to one guest or to all, the host leaving ends the room);
  - `relay/src/worker.js`: the Cloudflare Worker;
  - `relay/local.js`: the same rules on any PC (`node relay/local.js`), for tests and for LAN play.
- **Tests:** `relay/test.js` runs on every change (workflow Relay). It checks those rules over real WebSockets
  with 8 players: 7 join and the eighth is refused.
- **Messages:** binary, `[kind u8][peer u8][payload]`. Kind 0 is the relay's own (JSON: welcome, join, leave,
  full, closed, error).

### Setting up the relay (once)

1. Create a free account at cloudflare.com (no card is needed for the free plan).
2. In the Cloudflare dashboard, open **Workers & Pages** once so that a `workers.dev` subdomain is created for
   the account.
3. Create an API token: My Profile → API Tokens → Create Token → template **Edit Cloudflare Workers** → Create.
4. Copy the account ID: it is on the right of the Workers & Pages overview page.
5. In the GitHub repository: Settings → Secrets and variables → Actions → New repository secret. Add:
   - `CLOUDFLARE_API_TOKEN`: the token;
   - `CLOUDFLARE_ACCOUNT_ID`: the account ID.
6. Run the workflow **Relay** by hand (Actions → Relay → Run workflow), or merge to main. Its summary shows the
   relay's address (`https://dirt-sandbox-relay.<subdomain>.workers.dev`), which the game is built to use.

## The game's connection

`src/net/link.hpp`: one WebSocket to the relay, opened and read on a background thread. The game polls the
messages that arrived once a frame and sends without waiting on the network.
- On Windows it uses WinHTTP, which is part of Windows and does `wss://` with the system's TLS, so no new
  library is shipped.
- On Linux a small plain `ws://` client exists only so CI can test the same code there.
- Test `net` starts the local relay with Node and checks:
  - a host and six guests join, and get ids 0 to 6;
  - a guest's message reaches the host marked with its id;
  - a 20 kB message from the host reaches every guest intact;
  - a message for one guest reaches only that guest;
  - an eighth player is refused;
  - the host leaving closes every guest's connection.
  It runs on Windows (WinHTTP) and Linux. It is skipped where Node or the relay's packages are missing.

## Playing together

- **Create a room:** MULTIPLAYER (in the garage or behind Esc), type a name, CREATE A ROOM. Its page lists every vehicle with
  its picture: − and + say how many of each the room has (0 to 7, 24 in all); a click on a name leaves that vehicle out or
  takes it back in. ONE OF EACH and NONE set the whole list. The page says how many players that seats. CREATE THE ROOM makes
  a new world with exactly those vehicles; the list is remembered for the next room.
- OPEN THIS GAME INSTEAD lets others into the world being played, with the vehicles it has: for going on with a saved game.
- The room's code shows in the menu and at the top right of the screen; COPY THE CODE puts it on the clipboard to send to friends.
- **Join:** MULTIPLAYER, type the 6-letter code, JOIN. Each player needs the same version of the game. If the room has other
  vehicles than the joining player's world, or things were done in that world, it is loaded again with the room's, by itself.
  Save before, to keep yours.
- Each player drives one vehicle. A newcomer is given the next free one; V and Tab go to the next free one.
- Picking a type that someone else drives (top bar, garage) gives another free one of that type. If all of them are taken the
  game says so, and the player keeps their own. The top bar shows how many there are of each (×2) and how many are free.
- With fewer vehicles than players, those without one look on and get the first that comes free.
- Vehicles are neither added nor removed while a room is open, so every computer has the same list from the start.
- A copy starts before the free hangar door nearest its type's, or in front of the first one when no door is free. Shift+R (back
  to the hangar) puts a vehicle before its own door, or in front of what stands there.
- A world made for a room with its own vehicles cannot be saved (saved games hold one of each); NEW GAME in the menu goes back.
- Other players' names float over their machines, and they show in gold on the map.
- When the host leaves, the room closes; each guest is told so, and can go on alone from where things stood or join again.
- From the command line (tests, LAN play): `--host [CODE]`, `--fleet "excavator=2,loader"` (the room's vehicles), `--join CODE`, `--relay URL` (for example a relay on
  this network: `node relay/local.js 8787`, then `--relay http://192.168.1.10:8787`), `--name NAME`.

## What goes over the network

The host's game is the only one that simulates the machines and digs (`src/app/net_session.hpp`).

| Message | Direction | How often | What |
|---|---|---|---|
| hello | guest to host | on joining | version, map, name, how many of each vehicle its world has and whether it is as new; a guest on another version or map is refused, with the reason |
| fleet | host to guest | in answer to hello | how many of each vehicle the room has, when the guest's world will not do: it makes it again and comes back |
| game | host to all | on change | who plays, the machine each drives |
| controls | guest to host | 15 a second while they change, 2 a second otherwise | the 8 sticks (a byte each), gear, cruise |
| poses | host to all | 15 a second | each placement's root and the rig nodes that moved (`src/net/machine_sync.hpp`) |
| scene | host to all | 15 a second, what changed | loose things, boulders, pieces of rock, broken props, felled trees (`src/net/scene_sync.hpp`) |
| blocks | host to all | 5 a second, up to 16 blocks | the ground's changed 8 m blocks (`src/net/terrain_sync.hpp`) |
| telemetry | host to all | 5 a second | each machine's body pose, speed, load, earth moved (the HUD) |
| mission | host to all | 2 a second and on events | the mission's state and its messages |
| score | host to all | once a second, when it changed | the earth each player has moved |
| select, reset | guest to host | when pressed | another machine; R |

- **Machines.** Every machine is drawn from its rig of nodes (position, rotation, scale, shown). The host sends
  what changed since its last send. Each message carries the host's time; a guest shows the machines 120 ms behind
  it, on the way between two messages (`net::Playback`), so uneven delivery does not make them jerk. This works for every machine with no machine-specific code. A guest's
  copy of each machine's physics body is put where the host's is, so the boulders, trees and grains on the
  guest's side meet it. Not yet sent: the dozers' track belts running round (they stand still on guests).
- **Loose things.** What a crane lifts or a machine pushes, the boulders, and every piece the rock breaker cuts: the host
  moves them, a guest shows them where they were at the same moment as the machines, so a load stays on its hook. A cut
  rock is sent once, as its shape; then only its place, while it moves. Broken props, broken rocks and felled trees are
  sent as events. A newcomer is sent all that is not as the map has it (about 14 kB with 30 cut pieces).
- **Ground.** A block (33 x 33 vertices: rock, soil and loose to the millimetre, disturbed, pressed, fresh) goes
  whole the first time, each value predicted from its neighbours: about 2 kB for a dug block. After that only the
  difference from what was last sent goes, in which unchanged ground is a run of zeros: a few dozen bytes. A
  guest writes the values into its own terrain (`TerrainT::set_vertex`), so its view, colliders and water take
  them like any cut.
- **Joining mid-game.** The newcomer gets the machines whole, then every changed block whole. Its map is the
  same generated map, so nothing else is needed.
- **Water** runs on each player's own computer, on the same ground. **The mission** is decided by the host: its
  progress, the water front and the win are the host's, sent to everyone.
- **The score board** (top right, most first) counts m³ of earth: what a digging machine digs, loads or pushes, and what
  a dump truck tips out, for whoever drives it (`src/net/score.hpp`). The cranes' and the transporter's tonnes do not
  count. A player who comes back under the same name finds their score.
- **Not yet shared:** a felled tree's logs once it is down (each player's game lets its own fall; they are gone after
  8 s), the grains in flight (they land as ground, which is sent), and the sound of other players' machines.
- **The relay's free plan.** Cloudflare counts the messages that reach the relay (20 count as one request;
  100,000 requests a day are free). With 7 players all driving that is about 6 requests a second: roughly 4 to 5
  hours of 7-player play a day, much more with fewer players or idle machines.

## Tests

- `sync` (Linux and Windows): a host's machines and ground copied to a guest and to a late joiner, through the
  messages; sizes printed.
- `app_smoke_net` (Windows CI): the local relay, then a host and a guest game side by side, both driving. The host
  must see the guest; the guest must receive machine poses and ground blocks, and its own machine (driven by its
  controls on the host) must move more than 2 m. The host's room has
  two excavators, a loader and a bulldozer: the guest starts with the usual vehicles, so it must load again with the room's; then
  it picks the host's excavator and must get the other one. Both take the garage's pictures, as a player's game does.
- `multi_scene` (Linux and Windows): a host's world and a guest's: a container carried through the air, one pushed, boulders
  chiselled, bedded rocks and props broken, trees felled, before and after the guest joins, messages arriving 30 to 110 ms
  late. The guest must have the same things in the same places, to the last cut.
- `multi_copies`: a further machine of every type: where it is put, that it stands still, that two of a type drive at once,
  that a guest draws them right, and the hard reset.
- `multi_full`: rooms with as many vehicles as there may be: all fit before the hangar, clear of each other, and stand still.
- `multi_room`: the game's own session, a host and up to four guests with a world each, through the local relay: a guest with other
  vehicles, two players taking the same type, every one of a type taken, two picking the same vehicle at once, more players
  than vehicles, someone leaving, the host closing the room. All must agree on who drives what.
- `app_smoke_room` (Windows CI): the CREATE A ROOM page, drawn.

- `session` (Linux and Windows): three players change machine until all have been driven with every control, on a host's
  world with a guest's fleet following. The renderer writes the machines into slots made at the start: each slot must
  keep its mesh throughout. When a mobile crane put its outriggers out, parts were shown and hidden, the list's length
  changed, the renderer skipped it, and every machine stood still on every player's screen for the rest of the session.
  Hidden parts now keep their slots (`Fleet::draws`).

## Status

| Part | State |
|---|---|
| Relay: rooms, join codes, 7 players, tests, Cloudflare deploy workflow | done, deployed and checked live |
| Game client: WebSocket over WinHTTP (built into Windows, TLS by the system); test `net` against the local relay | done |
| Lobby: host / join with a code, player names | done |
| Several players in the same type of machine | done |
| Boulders, pieces of rock, loose things and felled trees shared | done |
| Machine sync, ground sync, joining mid-game | done |
| The mission in multiplayer: shared progress and the win for everyone | done |
| Score board: the earth each player moved, all the time and on the win card | done |
| Other machines' sounds, track belts on guests | to do |
| A test with real players over the internet | three players; found the frozen machines, now fixed |
