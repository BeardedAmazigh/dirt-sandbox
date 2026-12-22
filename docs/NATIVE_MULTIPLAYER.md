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

## Machine sync: the plan

Every machine is drawn from a rig of nodes (`src/machines/rig.hpp`: each with a position and a rotation under
its parent). The plan:
- **On the host:** about 20 times a second, send each machine's root pose and the nodes that moved since the
  last send. Positions go as 16-bit fixed point, rotations as 16-bit quaternions, and each message says which
  nodes it holds. This works for all 15 machines with no machine-specific code: arms, blades, tracks, cranes'
  booms and hooks, the transporter's ramps.
- **On a guest:** machines are not simulated. Their rigs are posed from the latest two messages, drawn about
  100 ms behind and blended between them for smooth motion. Their physics bodies follow as kinematic bodies.
- **Sounds and wheel or track prints** come from the same data: speed from the root's motion, engine load from
  the driver's controls.
- **The ground:** the host sends the terrain's changed 8 m blocks (rock, soil, loose), compressed. Guests apply
  them and their grains and water follow from there.

## Status

| Part | State |
|---|---|
| Relay: rooms, join codes, 7 players, tests, Cloudflare deploy workflow | done (deploy waits for the secrets) |
| Game client: WebSocket over WinHTTP (built into Windows, TLS by the system); test `net` against the local relay | done (Windows check pending) |
| Lobby: host / join with a code, player names, one machine per player | to do |
| Machine sync, ground sync, joining mid-game | to do |
| The mission in multiplayer: shared progress, credit per player, the win for everyone | to do |
