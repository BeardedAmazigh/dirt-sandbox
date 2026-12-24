// The relay on this machine, for tests and LAN play: the same rooms (src/room.js) over the `ws` package.
//   node relay/local.js [port]      (default 8787)
import http from "node:http";
import { pathToFileURL } from "node:url";
import { WebSocketServer } from "ws";
import { Room, newCode, validCode } from "./src/room.js";

export function startRelay(port = 8787) {
  const rooms = new Map();
  const server = http.createServer((req, res) => {
    const url = new URL(req.url, "http://x");
    if (url.pathname === "/new") { res.setHeader("content-type", "application/json"); res.end(JSON.stringify({ code: newCode() })); return; }
    res.end("dirt-sandbox relay (local)\n");
  });
  server.hosted = (code) => !!rooms.get(code)?.players.size;  // (only a host opens a room)
  const wss = new WebSocketServer({ noServer: true });
  server.on("upgrade", (req, sock, head) => {
    const url = new URL(req.url, "http://x");
    const m = url.pathname.match(/^\/room\/([A-Z0-9]+)$/);
    if (!m || !validCode(m[1])) { sock.destroy(); return; }
    wss.handleUpgrade(req, sock, head, (ws) => {
      let room = rooms.get(m[1]);
      if (!room || room.closed) { room = new Room(m[1]); rooms.set(m[1], room); }
      const socket = { send: (d) => ws.readyState === 1 && ws.send(d), close: (c, r) => ws.close(c, r) };
      const id = room.join(socket, url.searchParams.get("name"), url.searchParams.get("host") === "1");
      if (id < 0) return;
      ws.on("message", (d, binary) => { if (binary) room.message(id, new Uint8Array(d)); });
      ws.on("close", () => { room.leave(id); if (room.closed || room.players.size === 0) rooms.delete(m[1]); });
    });
  });
  return new Promise((ok) => server.listen(port, () => ok(server)));
}

// Run directly (on Windows too, where the path has a drive letter and backslashes).
if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const port = Number(process.argv[2] || 8787);
  startRelay(port).then(() => console.log(`relay listening on ws://localhost:${port}`));
}
