// The relay's rules, over real WebSockets on the local relay (local.js): node relay/test.js
import WebSocket from "ws";
import { startRelay } from "./local.js";
import { ALL, SYS } from "./src/room.js";

let checks = 0, failures = 0;
const check = (ok, what) => { ++checks; if (!ok) ++failures; console.log(`  ${ok ? "ok  " : "FAIL"}  ${what}`); };
const port = 18787 + Math.floor(Math.random() * 1000);
const server = await startRelay(port);
const code = (await (await fetch(`http://localhost:${port}/new`)).json()).code;

function connect(name, host = false) {
  const ws = new WebSocket(`ws://localhost:${port}/room/${code}?name=${encodeURIComponent(name)}${host ? "&host=1" : ""}`);
  ws.binaryType = "nodebuffer";
  const c = { ws, sys: [], data: [], id: -1 };
  ws.on("message", (d) => {
    const b = new Uint8Array(d);
    if (b[0] === SYS) { const m = JSON.parse(new TextDecoder().decode(b.subarray(2))); c.sys.push(m); if (m.t === "welcome") c.id = m.id; }
    else c.data.push(b);
  });
  c.closed = new Promise((ok) => ws.on("close", ok));
  c.open = new Promise((ok, no) => { ws.on("open", ok); ws.on("error", no); });
  return c;
}
const wait = (ms) => new Promise((ok) => setTimeout(ok, ms));

console.log(`room ${code} on port ${port}`);
const lonely = connect("nobody");
await lonely.closed;
check(lonely.sys[0]?.t === "error", "joining a code with no host is refused");

const host = connect("Host", true);
await host.open; await wait(100);
check(host.id === 0 && host.sys[0]?.code === code, "the host gets id 0 and the room's code");
const guests = [];
for (let i = 1; i <= 6; ++i) { guests.push(connect(`G${i}`)); await guests.at(-1).open; await wait(30); }
await wait(150);
check(guests.map((g) => g.id).join() === "1,2,3,4,5,6", "six guests get ids 1 to 6");
check(guests[5].sys[0].players.length === 7, "the last one is told of all seven players");
check(host.sys.filter((m) => m.t === "join").length === 6, "the host hears every join");
const eighth = connect("G7");
await eighth.closed;
check(eighth.sys[0]?.t === "full", "an eighth player is refused: the room is full");
const second = connect("Host2", true);
await second.closed;
check(second.sys[0]?.t === "error", "a second host is refused");

// A guest's message goes to the host only, marked with the guest's id.
guests[2].ws.send(new Uint8Array([7, 99, 1, 2, 3]));
await wait(100);
check(host.data.length === 1 && host.data[0][1] === 3 && host.data[0][0] === 7 && host.data[0].length === 5, "a guest's message reaches the host, marked with its id");
check(guests.every((g) => g.data.length === 0), "and no other guest");
// The host's to one guest, then to all.
host.ws.send(new Uint8Array([9, 2, 42]));
await wait(100);
check(guests[1].data.length === 1 && guests[1].data[0][2] === 42 && guests[1].data[0][1] === 0, "the host's message to guest 2 reaches it only");
check(guests.filter((g) => g.data.length).length === 1, "and no one else");
host.ws.send(new Uint8Array([9, ALL, 43]));
await wait(100);
check(guests.every((g) => g.data.at(-1)?.[2] === 43), "the host's message to all reaches every guest");
guests[0].ws.send(new Uint8Array([SYS, 0, 1]));
await wait(100);
check(host.data.length === 1, "a guest cannot send the relay's own kind");

// A guest leaves; then the host leaves and the room ends.
guests[3].ws.close();
await wait(150);
check(host.sys.some((m) => m.t === "leave" && m.id === 4), "the host hears a guest leave");
const back = connect("Back");
await back.open; await wait(100);
check(back.id === 4, "a newcomer takes the free id");
host.ws.close();
await Promise.all([...guests.filter((_, i) => i !== 3), back].map((g) => g.closed));
check([...guests.filter((_, i) => i !== 3), back].every((g) => g.sys.at(-1)?.t === "closed"), "the host leaving closes the room for everyone");

server.close();
console.log(`${checks} checks, ${failures} failed`);
process.exit(failures ? 1 : 0);
