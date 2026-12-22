// A game room on the relay (docs/NATIVE_MULTIPLAYER.md): up to 7 players, the first is the host. The relay only
// passes messages on; the host's game is the one that decides (host-authoritative). Shared by the Cloudflare
// Worker (src/worker.js) and the local relay used by tests (local.js), so both behave the same.
//
// Every message is binary: [kind u8][peer u8][payload...].
//   From a guest: the relay sets peer to the guest's id and passes it to the host only.
//   From the host: peer is the guest it is for (255: every guest); the relay sets peer to 0 (the host).
//   kind 0 is the relay's own: its payload is JSON text: welcome, join, leave, full, closed, error.

export const MAX_PLAYERS = 7;
export const ALL = 255;
export const SYS = 0;
const enc = new TextEncoder();

export function sys(obj) {
  const body = enc.encode(JSON.stringify(obj));
  const out = new Uint8Array(2 + body.length);
  out[0] = SYS;
  out[1] = 0;
  out.set(body, 2);
  return out;
}

/** The room's rules over abstract sockets: { send(Uint8Array), close(code, reason) }. */
export class Room {
  constructor(code) {
    this.code = code;
    this.players = new Map(); // id -> { socket, name }
    this.closed = false;
  }

  /** A player arrives; returns its id, or -1 if refused (the socket is told why and closed). */
  join(socket, name, wantHost) {
    if (this.closed) return refuse(socket, "closed", "this room has closed");
    const host = this.players.get(0);
    if (wantHost && host) return refuse(socket, "error", "this room already has a host");
    if (!wantHost && !host) return refuse(socket, "error", "no game with this code");
    if (this.players.size >= MAX_PLAYERS) return refuse(socket, "full", `the room is full (${MAX_PLAYERS} players)`);
    let id = 0;
    if (!wantHost) for (id = 1; this.players.has(id); ++id);
    name = String(name || `Player ${id + 1}`).slice(0, 24);
    this.players.set(id, { socket, name });
    const list = [...this.players].map(([i, p]) => ({ id: i, name: p.name }));
    socket.send(sys({ t: "welcome", code: this.code, id, players: list }));
    for (const [i, p] of this.players) if (i !== id) p.socket.send(sys({ t: "join", id, name }));
    return id;
  }

  /** A message from player `id`. */
  message(id, data) {
    const p = this.players.get(id);
    if (!p || !(data instanceof Uint8Array) || data.length < 2 || data[0] === SYS) return;
    if (id === 0) {
      const to = data[1];
      const out = data.slice();
      out[1] = 0;
      if (to === ALL) { for (const [i, q] of this.players) if (i !== 0) q.socket.send(out); }
      else this.players.get(to)?.socket.send(out);
    } else {
      const out = data.slice();
      out[1] = id;
      this.players.get(0)?.socket.send(out);
    }
  }

  /** Player `id` left (or its connection dropped). The host leaving ends the room. */
  leave(id) {
    if (!this.players.delete(id)) return;
    if (id === 0) {
      this.closed = true;
      for (const [, p] of this.players) { p.socket.send(sys({ t: "closed", reason: "the host left the game" })); p.socket.close(1000, "host left"); }
      this.players.clear();
    } else {
      for (const [, p] of this.players) p.socket.send(sys({ t: "leave", id }));
    }
  }
}

function refuse(socket, t, reason) {
  socket.send(sys({ t, reason }));
  socket.close(1008, reason);
  return -1;
}

// Join codes: 6 characters with no look-alikes (no 0/O, 1/I/L).
const ALPHABET = "ABCDEFGHJKMNPQRSTUVWXYZ23456789";
export function newCode(random = Math.random) {
  let s = "";
  for (let i = 0; i < 6; ++i) s += ALPHABET[Math.floor(random() * ALPHABET.length)];
  return s;
}
export function validCode(c) { return typeof c === "string" && /^[A-HJKMNP-Z2-9]{6}$/.test(c); }
