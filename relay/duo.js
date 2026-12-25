// Two games on this machine through the local relay (docs/NATIVE_MULTIPLAYER.md): a host and a guest, both
// smoke runs that drive, check what they must have seen of each other, and write their reports. The host's room has two
// excavators, a loader and a bulldozer: the guest, started as usual, must make its world again with those, and picks the type
// the host drives.
//   node relay/duo.js <dirt_native> <report dir> [--hardware]   (--hardware: on the graphics card, not the software GPU)
// Exit 0 when both runs passed, 77 when the relay's packages are missing (the test is then skipped).
import { spawn } from "node:child_process";
import path from "node:path";

let startRelay;
try {
  ({ startRelay } = await import("./local.js"));
} catch {
  console.log("relay packages missing (npm ci in relay/): skipped");
  process.exit(77);
}
const hardware = process.argv.includes("--hardware");
const [exe, out = "."] = process.argv.slice(2).filter((a) => !a.startsWith("--"));
if (!exe) { console.error("usage: node duo.js <dirt_native> [report dir]"); process.exit(2); }

const port = 18000 + Math.floor(Math.random() * 2000);
const server = await startRelay(port);
const relay = `http://127.0.0.1:${port}`;
const code = "TEST23";

function run(name, args) {
  return new Promise((done) => {
    const child = spawn(exe, args, { stdio: ["ignore", "pipe", "pipe"] });
    const tag = (s) => s.toString().split(/\r?\n/).filter(Boolean).map((l) => `[${name}] ${l}`).join("\n");
    child.stdout.on("data", (d) => console.log(tag(d)));
    child.stderr.on("data", (d) => console.log(tag(d)));
    child.on("close", (c) => { console.log(`[${name}] exit ${c}`); done(c); });
    child.on("error", (e) => { console.log(`[${name}] ${e.message}`); done(1); });
  });
}
const common = [...(hardware ? [] : ["--warp"]), "--drive", "--size", "800", "450", "--relay", relay];
// A graphics card draws the host's frames in seconds: enough of them for the guest to come, load the room and drive.
const host = run("host", ["--smoke", hardware ? "3000" : "600", ...common, "--host", code, "--fleet", "excavator=2,loader,dozer BZ-72", "--name", "Host", "--report", path.join(out, "smoke_net_host.json")]);
// The guest comes once the host's room is open: a busy machine takes its time to load the world.
let gone = false;
host.then(() => { gone = true; });
for (const until = Date.now() + 300000; !server.hosted(code) && !gone && Date.now() < until;) await new Promise((r) => setTimeout(r, 200));
console.log(server.hosted(code) ? "the host's room is open" : "the host never opened its room");
const guest = run("guest", ["--smoke", "160", ...common, "--join", code, "--name", "Guest", "--report", path.join(out, "smoke_net_guest.json")]);
const [h, g] = await Promise.all([host, guest]);
server.close();
console.log(`host ${h === 0 ? "passed" : "FAILED"}, guest ${g === 0 ? "passed" : "FAILED"}`);
process.exit(h === 0 && g === 0 ? 0 : 1);
