// The heavy bulldozer (BZ-72) at work in the game's loop, on open ground: its cylinders stay in their barrels and its chain
// on the wheels; it must start on clear, level ground; push a far bigger heap than the BZ-24 from the same ground; rip
// the ground, which then cuts easier; keep every bit of the earth; stand steady; drive off, turn and stop.
// Usage: dirt_dozer72_tests <its model's dir> <the other models' dir> [--verbose] [--nudge N] [--highland] [--spots] [--at X Z DEGREES]
#include "core/jobs.hpp"
#include "machines/fleet.hpp"
#include "machines/driven.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
#include "scenery/forest.hpp"
#include "scenery/props.hpp"
#include "scenery/rocks.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
    const std::string models = argc > 1 ? argv[1] : "assets/models", others = argc > 2 ? argv[2] : "../public/models";
    bool verbose = false, spots = false;
    int nudge = 0;
    double where[3] = {-12, -44, 135};  // where on the game's map: --at X Z DEGREES
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--spots")) spots = true;
        if (!std::strcmp(argv[k], "--highland")) mapgen::use_highland(true);  // the game's map
        if (!std::strcmp(argv[k], "--nudge") && k + 1 < argc) nudge = std::atoi(argv[k + 1]);
        if (!std::strcmp(argv[k], "--at") && k + 3 < argc)
            for (int c = 0; c < 3; ++c) where[c] = std::atof(argv[k + 1 + c]);
    }
    int bad = 0;
    auto expect = [&](bool ok, const char* what, double v) {
        std::printf("  %-4s %-58s %9.4f\n", ok ? "ok" : "FAIL", what, v);
        bad += !ok;
    };
    using machines::Dozer;
    constexpr double DEG = 3.141592653589793 / 180;
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    auto& T = W.terrain();
    std::string err;
    auto rig = machines::load_dozer72_rig(models + "/dozer72.glb", &err);
    if (!rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }

    // The rig: pin to pin over the whole reach, against the barrels and what the rods let out (HeavyBulldozer.json).
    {
        auto& g = rig->rig;
        const auto& S = rig->spec;
        double off = 0, arm = 0;
        auto len = [&](int a, int b) { return g.at(a).position.distance_to(g.at(b).position); };
        for (int a = 0; a <= 6; ++a)
            for (int b = 0; b <= 6; ++b)
                for (int k = 0; k <= 6; ++k) {
                    auto mix = [](double lo, double hi, int i) { return (lo + (hi - lo) * i / 6) * DEG; };
                    rig->pose({mix(S.lift_min, S.lift_max, a), mix(S.pitch_min, S.pitch_max, b), mix(-S.tilt_max, S.tilt_max, k), mix(S.ripper->min - S.ripper->max, 0, a),
                               mix(-S.ripper->tilt, S.ripper->tilt, b)});
                    auto within = [&](double l, double lo, double hi) { off = std::max({off, lo - l, l - hi}); };
                    for (const auto& c : rig->cyl) within(len(c.barrel, c.rod), 0.84, 2.441);
                    for (size_t i = 0; i < rig->aims.size(); ++i) {
                        const auto& c = rig->aims[i];
                        if (i % 3 == 0) within(len(c.part, c.rod), 2.1, 2.411);
                        else if (i % 3 == 1) within(len(c.part, c.rod), 1.43, 2.263);
                        else within(len(c.part, c.rod), 1.405, 1.656);
                    }
                    // The push arms are not cylinders: from trunnion to blade pin they keep their length.
                    g.update_world();
                    for (const auto& p : rig->push_arms) {
                        const auto &u = g.at(p.from).world.e, &v = g.at(p.to).world.e;
                        arm = std::max(arm, std::fabs(std::hypot(u[12] - v[12], u[13] - v[13], u[14] - v[14]) - std::hypot(0.62 - 0.72, 3.8 + 1.05)));
                    }
                }
        expect(off < 0.01, "cylinders: farthest outside their stroke (m)", off);
        expect(arm < 0.035, "push arms: most play at their pins (m)", arm);
        expect(std::fabs(rig->chain.length() - 12.8557) < 0.01, "chain length as modelled (m)", rig->chain.length());
        const auto& inst = g.meshes[size_t(g.at(rig->chain.mesh).mesh)].instances;
        double low = 9, high = -9;
        for (const auto& m : inst) { low = std::min(low, double(m[13])); high = std::max(high, double(m[13])); }
        expect(low + S.ride > 0.12 && low + S.ride < 0.2 && high + S.ride > 1.95 && high + S.ride < 2.06, "chain: over the sprocket (its highest link, m)", high + S.ride);
        rig->pose({});
    }

    // On the game's map a clear stretch of the meadow (its own spot is on the hangar's apron, dead level and hard).
    const machines::Spot own_spot{machines::DOZER72_SPOT[0], machines::DOZER72_SPOT[1], machines::DOZER72_SPOT[2]};
    const auto [sx, sz, syaw] = mapgen::highland() ? machines::Spot{where[0], where[1], where[2] * DEG} : own_spot;
    const double x0 = sx + 0.07 * nudge, z0 = sz - 0.05 * nudge, yaw = syaw + 0.11 * nudge;
    auto fleet = machines::build_fleet(T, others, models);
    if (!fleet->dozer72) { std::printf("FATAL fleet\n"); return 2; }
    // As app.cpp: the forest, the boulders (the stones dug up come out as some), the bedded rocks, the props.
    const auto veg = render::load_model_pack(others + "/vegetation.glb", &err), pack = render::load_model_pack(others + "/rocks.glb", &err);
    if (!veg || !pack) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    std::vector<scenery::RockShape> shapes;
    for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) {
        const auto& g = pack->geo.at("rock" + std::to_string(v));
        shapes.push_back({&g.position, scenery::hull_source(g.position, g.colour)});
    }
    const auto trees = scenery::place_trees(T);
    scenery::Forest forest(W.physics(), T, trees, *veg, [] { return 0.5; });
    scenery::Boulders boulders(W.physics(), T, shapes);
    boulders.dug_groups = scenery::Boulders::DUG_DEBRIS;
    scenery::Rocks rocks(W.physics(), T, shapes);
    scenery::Props props(W.physics(), T);
    // Room to work: how near the nearest tree, boulder, prop or other machine is to a place, and the ground's fall there.
    struct Spot { double room, fall; };
    auto spot = [&](double x, double z, double r) {
        Spot s{99, 0};
        auto from = [&](double ox, double oz, double size) { s.room = std::min(s.room, std::hypot(ox - x, oz - z) - size); };
        for (const auto& a : trees) from(a.x, a.z, 0.4);
        for (const auto& b : boulders.items) {
            float p[7];
            (void)W.physics().read_poses(std::span(&b.body, 1), p);
            from(p[0], p[2], b.size);
        }
        for (const auto& p : fleet->placed)
            if (p.rig != &fleet->dozer72->rig && !p.name.ends_with("ropes")) from(p.root.e[12], p.root.e[14], p.name.find("transporter") == 0 ? 9 : 5);
        const float middle[3] = {float(x), float(T.height_at(x, z) + 1), float(z)};
        if (const auto met = W.physics().ball_bodies(middle, float(r), {}); !met || !met->empty()) s.room = std::min(s.room, r);
        double lo = 1e9, hi = -1e9;
        for (double a = -r; a <= r; a += 1)
            for (double b = -r; b <= r; b += 1)
                if (a * a + b * b < r * r) { lo = std::min(lo, double(T.height_at(x + a, z + b))); hi = std::max(hi, double(T.height_at(x + a, z + b))); }
        s.fall = W.depth_at(x, z) > 0.02 ? 99 : hi - lo;
        return s;
    };
    if (spots) {  // clear places near the yard with 20 m clear ahead
        for (double x = -45; x <= 65; x += 3)
            for (double z = -50; z <= 60; z += 3) {
                const auto s = spot(x, z, 7);
                if (s.room < 7.5 || s.fall > 0.9 || std::hypot(x - 10, z - 4) > 55) continue;
                for (int q = 0; q < 8; ++q) {
                    double room = 1e9, fall = 0;
                    for (double d = 5; d <= 20; d += 2.5) {
                        const auto a = spot(x + std::sin(q * 45 * DEG) * d, z + std::cos(q * 45 * DEG) * d, 4);
                        room = std::min(room, a.room);
                        fall = std::max(fall, a.fall);
                    }
                    if (room > 5 && fall < 1) std::printf("  spot %.0f %.0f heading %d: %.1f m clear, %.1f m along the way, %.2f m fall, %.0f m from the yard\n", x, z, q * 45, s.room, room, fall, std::hypot(x - 10, z - 4));
                }
            }
        return 0;
    }
    const auto here = spot(x0, z0, 7);
    if (nudge == 0 || verbose) {
        expect(here.room > 7, "nearest tree, boulder, prop or machine (m)", here.room);
        expect(here.fall < 1.2, "ground within 7 m: high to low (m)", here.fall);
    }
    machines::Stones stones(T);
    stones.rate = 0.6;
    stones.spawn_boulder = [&](double x, double y, double z, double s, double vx, double vy, double vz) {
        return boulders.spawn(x, y, z, s, vx, vy, vz) != nullptr;
    };
    W.after_physics = [&](sim::World& w) { boulders.surface(w.terrain(), sim::World::STEP); };
    W.grains().on_native_cut = nullptr;
    machines::PushedRegistry pushed;
    Dozer m(W, stones, *rig, x0, z0, yaw);
    m.pushed = &pushed;
    m.game_tuning();
    auto small = machines::load_dozer_rig(others + "/dozer.glb", machines::dozer_bz24(), &err);
    if (!small) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    // The BZ-24 beside it, on the same ground, doing the same.
    Dozer bz(W, stones, *small, x0 + 7 * std::cos(yaw), z0 - 7 * std::sin(yaw), yaw);
    bz.pushed = &pushed;
    bz.game_tuning();
    auto earth = [&] { return T.total_material() + W.grains().count() * sim::grain::VOL; };
    const double earth0 = earth();

    double t = 0, tilt = 0, rock = 0, worst = 0, top_load = 0, top_bz = 0;
    int n = 0;
    bool finite = true;
    machines::Input in, in_bz;
    W.before_step = [&](sim::World&) { m.step(sim::World::STEP, in); bz.step(sim::World::STEP, in_bz); };
    const double hz = 1 / sim::World::STEP;
    auto edge_over = [&](const Dozer& m) {  // the blade's edge over the ground at its middle
        machines::Vec3 q{0, 0, 0.1};
        q.apply_matrix4(m.blade_h.world);
        return q.y - T.height_at(q.x, q.z);
    };
    auto run = [&](double seconds, const machines::Input& with, const machines::Input& with_bz, const char* what) {
        in = with;
        in_bz = with_bz;
        for (int k = 0; k < int(std::lround(seconds * hz)); ++k) {
            if (auto r = W.frame(sim::World::STEP); !r) { std::printf("FATAL frame: %s\n", r.error().message.c_str()); std::exit(2); }
            m.update_visual();
            t += sim::World::STEP;
            const auto& e = m.root.e;
            for (double v : e) finite = finite && std::isfinite(v);
            float v[6];
            (void)W.physics().read_velocities(std::span(&m.body, 1), v);
            tilt = std::max(tilt, std::acos(std::clamp(e[5], -1.0, 1.0)) / DEG);
            if (t > 2) { rock += std::hypot(v[3], v[5]) / DEG; ++n; worst = std::max(worst, double(std::fabs(v[1]))); }
            top_load = std::max(top_load, m.load);
            top_bz = std::max(top_bz, bz.load);
            if (verbose && k % (int(hz) / 2) == 0)
                std::printf("    %5.1f s %-8s at %.2f %.2f %.2f (%.2f over)  %.2f m/s slip %.2f  lift %.1f rip %.0f %.2f m deep  edge %.2f heap %.1f (BZ-24 %.1f) cut %.1f ripped %.1f tilt %.1f%s\n",
                            t, what, e[12], e[13], e[14], e[13] - T.height_at(e[12], e[14]), m.speed(), m.slip[0], m.j[0] / DEG, m.rip_j[0] / DEG, m.rip_depth, edge_over(m), m.load, bz.load, m.moved,
                            m.ripped, std::acos(std::clamp(e[5], -1.0, 1.0)) / DEG, m.cutting ? " cutting" : "");
        }
    };
    run(2, {}, {}, "settle");
    const double ride = m.root.e[13] - T.height_at(m.root.e[12], m.root.e[14]);
    expect(ride > 0.3 && ride < 0.6, "it stands on its tracks (its frame above the ground, m)", ride);
    double drift = 0, shake = 0;  // over a second: the ground under it is refreshed now and then, and it stirs a little then
    for (int k = 0; k < int(hz); ++k) {
        run(sim::World::STEP, {}, {}, "stand");
        float v[6];
        (void)W.physics().read_velocities(std::span(&m.body, 1), v);
        drift += std::hypot(v[0], v[2]) / hz;
        shake += std::hypot(v[3], v[5]) / DEG / hz;
    }
    expect(drift < 0.01 && shake < 0.2, "it stands still, no trembling (deg/s)", shake);
    // Both push: the blade lowered to the ground, then on into it as they set off (standing, a wide blade hardly sinks), 8 s ahead.
    const double from[2] = {m.root.e[12], m.root.e[14]};
    for (int k = 0; k < 16; ++k) {
        run(0.1, {.boom = edge_over(m) > -0.3 ? -1.0 : 0.0}, {.boom = edge_over(bz) > -0.3 ? -1.0 : 0.0}, "lower");
    }
    run(1.5, {.throttle = 1, .boom = -0.6}, {.throttle = 1, .boom = -0.6}, "push");
    run(6.5, {.throttle = 1}, {.throttle = 1}, "push");
    const double went = std::hypot(m.root.e[12] - from[0], m.root.e[14] - from[1]);
    expect(went > 6, "how far it pushed in 8 s (m)", went);
    expect(top_load > 1.5 * top_bz && top_load > 4, "the heap it pushed (m3)", top_load);
    std::printf("       the BZ-24's %.2f m3\n", top_bz);
    run(1, {.boom = 1}, {.boom = 1}, "raise");
    run(1.5, {.boom = 1}, {}, "raise");
    // Ripping: back where it was, the ripper down, then ahead again with the blade up.
    run(6, {.throttle = -1}, {}, "back");
    const double ripped0 = m.ripped;
    run(4, {.aux2 = -1}, {}, "sink");
    const double deep = m.rip_depth, lay = std::hypot(m.root.e[12], m.root.e[14]);
    expect(m.ripped - ripped0 < 0.5, "standing, the teeth only sink in (m3 loosened)", m.ripped - ripped0);
    run(5, {.throttle = 1, .aux2 = -1}, {}, "rip");
    // The limits hold for any place it stops at (--nudge 0..7: teeth 0.45 to 0.69 m deep, 0.35 to 1.6 m/s ripping; raised, the
    // points still touch up to 0.3 m of the ground it has turned up behind it).
    expect(deep > 0.4, "the teeth's depth (m)", deep);
    expect(m.ripped - ripped0 > 4, "ground broken loose in 5 s (m3)", m.ripped - ripped0);
    expect(std::fabs(std::hypot(m.root.e[12], m.root.e[14]) - lay) > 0 && m.speed() > 0.3, "speed while ripping (m/s)", m.speed());
    run(4, {.aux2 = 1}, {}, "raise");
    // Right up, it may still brush a lump it has just turned up: it works the ground from 5 cm (dozer.hpp, cutting).
    expect(m.rip_depth < 0.7 * deep && m.rip_j[0] > -0.01, "the ripper is up (what its points still touch, m)", m.rip_depth);
    expect(std::fabs(earth() - earth0) < 0.02, "earth lost or made (m3)", earth() - earth0);
    expect(tilt < 14, "most it leaned (deg)", tilt);
    expect(rock / n < 4, "how much it rocks (deg/s, mean)", rock / n);
    expect(worst < 1.2, "fastest it dropped or rose (m/s)", worst);
    const double at[2] = {m.root.e[12], m.root.e[14]};
    double fastest = 0;
    for (int k = 0; k < 6; ++k) { run(1, {.throttle = -1}, {}, "leave"); fastest = std::max(fastest, m.speed()); }
    expect(std::hypot(m.root.e[12] - at[0], m.root.e[14] - at[1]) > 8, "it drives off (m in 6 s)", std::hypot(m.root.e[12] - at[0], m.root.e[14] - at[1]));
    expect(fastest > 2.2 && fastest < 3.1, "top speed (m/s)", fastest);
    run(3, {}, {}, "stop");
    const double yaw0 = std::atan2(m.root.e[8], m.root.e[10]);
    run(3, {.steer = 1}, {}, "turn");
    const double turned = std::fabs(std::remainder(std::atan2(m.root.e[8], m.root.e[10]) - yaw0, 2 * 3.141592653589793)) / DEG;
    expect(turned > 18, "it turns on the spot (deg in 3 s)", turned);
    run(3, {}, {}, "rest");
    expect(m.speed() < 0.05, "at rest it stays put (m/s)", m.speed());
    expect(finite, "every number finite", finite);
    std::printf("dozer72: %s (%.1f m3 cut, %.1f m3 ripped, %d stones)\n", bad ? "FAILED" : "all passed", m.moved, m.ripped, m.stones);
    return bad ? 1 : 0;
}
