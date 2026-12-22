// A check of the deployed relay (run by workflow Relay after deploying): node live.js https://<relay>
// A host and a guest join a fresh room over wss://, a message goes each way, the host leaves.
import WebSocket from "ws";

const base = (process.argv[2] || "").replace(/\/$/, "");
if (!/^https:\/\//.test(base)) { console.log("usage: node live.js https://<relay address>"); process.exit(2); }
const wss = base.replace(/^https/, "wss");
let failures = 0;
const check = (ok, what) => { if (!ok) ++failures; console.log(`  ${ok ? "ok  " : "FAIL"}  ${what}`); };
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const text = (m) => JSON.parse(new TextDecoder().decode(m.subarray(2)));

const health = await fetch(base + "/health");
check(health.ok, `the relay answers (${health.status})`);
const { code } = await (await fetch(base + "/new")).json();
check(/^[A-Z2-9]{6}$/.test(code), `a join code: ${code}`);
const open = (q) => new Promise((ok, no) => {
  const w = new WebSocket(`${wss}/room/${code}?${q}`);
  w.binaryType = "nodebuffer";
  w.msgs = [];
  w.on("message", (d) => w.msgs.push(new Uint8Array(d)));
  w.on("open", () => ok(w));
  w.on("error", no);
});
const host = await open("host=1&name=Host");
await wait(500);
check(host.msgs[0] && text(host.msgs[0]).t === "welcome" && text(host.msgs[0]).id === 0, "the host is welcomed as player 0");
const guest = await open("name=Guest");
await wait(500);
check(guest.msgs[0] && text(guest.msgs[0]).id === 1, "the guest is welcomed as player 1");
let t = Date.now();
guest.send(new Uint8Array([7, 0, 42]));
while (!host.msgs.some((m) => m[0] === 7) && Date.now() - t < 5000) await wait(2);
const up = Date.now() - t;
const got = host.msgs.find((m) => m[0] === 7);
check(got && got[1] === 1 && got[2] === 42, `guest to host (${up} ms)`);
t = Date.now();
host.send(new Uint8Array([9, 255, 43]));
while (!guest.msgs.some((m) => m[0] === 9) && Date.now() - t < 5000) await wait(2);
check(guest.msgs.some((m) => m[0] === 9 && m[2] === 43), `host to guest (${Date.now() - t} ms)`);
host.close();
await wait(1000);
check(guest.msgs.length && text(guest.msgs.at(-1)).t === "closed", "the host leaving closes the room");
guest.close();
console.log(failures ? `${failures} failed` : "the deployed relay works");
process.exit(failures ? 1 : 0);
