// A long multiplayer session without a network (docs/NATIVE_MULTIPLAYER.md): three players change machine every few
// seconds until every machine has been driven with all its controls, on the host's world; a guest's fleet takes
// the poses the host sends. The renderer writes the machines' instances into slots made at the start
// (Renderer::record, machine_draws_): every frame, on both sides, each slot must still hold the same mesh. When a
// machine showed or hid a part (the mobile crane's outriggers), the list changed and no machine moved on screen
// any more, for any player.
#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "net/machine_sync.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <set>
#include <string>

namespace {
std::vector<const machines::Mesh*> slots(machines::Fleet& f) {
    std::vector<const machines::Mesh*> out;
    for (const auto& d : f.draws()) out.push_back(d.mesh);
    return out;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string models = argc > 1 ? argv[1] : "../public/models", own = argc > 2 ? argv[2] : "assets/models";
    const double turn = argc > 3 ? std::atof(argv[3]) : 16;  // seconds on each machine
    core::Jobs jobs;
    mapgen::use_highland(true);
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    auto host = machines::build_fleet(W.terrain(), models, own), guest = machines::build_fleet(W.terrain(), models, own);
    if (!host->errors.empty()) { std::printf("FATAL fleet: %s\n", host->errors[0].c_str()); return 2; }
    machines::Driven driven(W, *host);
    const auto host_slots = slots(*host), guest_slots = slots(*guest);
    int bad = 0;
    auto expect = [&](bool ok, const std::string& what) {
        std::printf("  %-4s %s\n", ok ? "ok" : "FAIL", what.c_str());
        bad += !ok;
    };
    const size_t n = driven.size();
    const int per = int(turn * 60), rounds = int((n + 2) / 3);
    int step = 0;
    machines::Input in;
    W.before_step = [&](sim::World&) {
        // Every control, out for the first two thirds of the turn and back in the last.
        const double t = double(step % per) / per, out = t < 0.66 ? 1 : -1;
        in = {};
        in.throttle = t < 0.2 ? 1 : 0;
        in.steer = t < 0.2 ? 0.3 : 0;
        in.swing = t > 0.75 ? 0.4 : 0;
        in.boom = t > 0.3 ? out * 0.5 : 0;
        in.stick = out * 0.4;
        in.bucket = out * 0.5;
        in.aux1 = out;
        in.aux2 = out;
        const size_t r = size_t(step / per) % size_t(rounds);
        for (size_t i = 0; i < n; ++i) driven.release(i);
        driven.select(r * 3 % n);
        for (size_t g = 1; g < 3; ++g)
            if (r * 3 + g < n) driven.drive_remote(r * 3 + g, in);
        driven.step(sim::World::STEP, in);
        ++step;
    };
    net::PoseSender tx;
    net::PoseReceiver rx;
    std::set<std::string> toggled;
    std::vector<std::vector<char>> seen;
    for (const auto& p : host->placed) {
        seen.emplace_back();
        for (const auto& nd : p.rig->nodes) seen.back().push_back(nd.visible);
    }
    int host_changed = -1, guest_changed = -1, refused = 0, not_finite = 0;
    for (int f = 0; f < per * rounds; ++f) {
        if (auto r = W.frame(sim::World::STEP); !r) { std::printf("FATAL frame: %s\n", r.error().message.c_str()); return 2; }
        driven.sync();
        if (f % 4 == 0)
            if (const auto d = tx.delta(host->placed); !d.empty()) refused += !rx.read(d);
        rx.apply(guest->placed, 1.0 / 60, 0.08);
        for (size_t i = 0; i < host->placed.size(); ++i)
            for (size_t k = 0; k < seen[i].size(); ++k)
                if (seen[i][k] != char(host->placed[i].rig->nodes[k].visible)) toggled.insert(host->placed[i].name);
        if (f % 10) continue;
        if (host_changed < 0 && slots(*host) != host_slots) host_changed = f;
        if (guest_changed < 0 && slots(*guest) != guest_slots) guest_changed = f;
        for (const auto& d : guest->draws())
            for (double v : d.world.e) not_finite += !std::isfinite(v);
    }
    for (int k = 0; k < 90; ++k) {  // the last poses reach the guest
        if (const auto d = tx.delta(host->placed); !d.empty()) (void)rx.read(d);
        rx.apply(guest->placed, 1.0 / 60, 0.08);
    }
    double off = 0;
    size_t moved = 0;
    for (size_t i = 0; i < host->placed.size(); ++i)
        for (int k = 12; k < 15; ++k) off = std::max(off, std::fabs(host->placed[i].root.e[size_t(k)] - guest->placed[i].root.e[size_t(k)]));
    for (const auto& e : driven.entries()) moved += machines::Driven::travelled(e) > 0.5;
    std::string names;
    for (const auto& t : toggled) names += (names.empty() ? "" : ", ") + t;
    std::printf("%zu machines, %.0f s of play, %zu slots; parts shown or hidden on: %s\n", n, per * rounds / 60.0, host_slots.size(), names.c_str());
    expect(!toggled.empty(), "some machine showed or hid a part (else this tests nothing)");
    expect(host_changed < 0, "the host's drawing slots kept their meshes" + (host_changed < 0 ? "" : " (lost at " + std::to_string(host_changed / 60) + " s)"));
    expect(guest_changed < 0, "the guest's drawing slots kept their meshes" + (guest_changed < 0 ? "" : " (lost at " + std::to_string(guest_changed / 60) + " s)"));
    expect(refused == 0 && not_finite == 0, "every message read, every matrix finite");
    expect(off < 0.01, "the guest's machines stand where the host's do (worst " + std::to_string(off) + " m)");
    expect(moved >= n / 2, std::to_string(moved) + " machines travelled");
    std::printf("session: %s\n", bad ? "FAILED" : "ok");
    return bad ? 1 : 0;
}
