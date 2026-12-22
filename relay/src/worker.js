// The relay on Cloudflare (Workers + Durable Objects, free plan): one Durable Object per room, holding its
// players' WebSockets. GET /new gives a fresh code; /room/<CODE>?name=..&host=1 opens the WebSocket.
import { Room, newCode, validCode } from "./room.js";

export default {
  async fetch(req, env) {
    const url = new URL(req.url);
    if (url.pathname === "/" || url.pathname === "/health") return new Response("dirt-sandbox relay\n");
    if (url.pathname === "/new") return Response.json({ code: newCode() });
    const m = url.pathname.match(/^\/room\/([A-Z0-9]+)$/);
    if (!m || !validCode(m[1])) return new Response("not found", { status: 404 });
    if (req.headers.get("Upgrade") !== "websocket") return new Response("expected a WebSocket", { status: 426 });
    const stub = env.ROOMS.get(env.ROOMS.idFromName(m[1]));
    return stub.fetch(req);
  },
};

export class RoomObject {
  constructor(state) {
    this.state = state;
    this.room = null;
    this.ids = new Map(); // WebSocket -> player id
  }
  async fetch(req) {
    const url = new URL(req.url);
    const code = url.pathname.split("/").pop();
    if (!this.room || this.room.closed) { this.room = new Room(code); this.ids.clear(); }
    const [client, server] = Object.values(new WebSocketPair());
    server.accept();
    const socket = {
      send: (d) => { try { server.send(d); } catch { /* gone */ } },
      close: (c, r) => { try { server.close(c, r); } catch { /* gone */ } },
    };
    const id = this.room.join(socket, url.searchParams.get("name"), url.searchParams.get("host") === "1");
    if (id >= 0) {
      const room = this.room;
      server.addEventListener("message", (e) => {
        if (typeof e.data !== "string") room.message(id, new Uint8Array(e.data));
      });
      const gone = () => room.leave(id);
      server.addEventListener("close", gone);
      server.addEventListener("error", gone);
    }
    return new Response(null, { status: 101, webSocket: client });
  }
}
