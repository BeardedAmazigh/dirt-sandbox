// The heavy excavator (EX-90) at work in the game's loop, at its spawn spot: its cylinders stay in their barrels and its chain
// on the wheels; it must start on clear, level ground; fill its bucket, swing it round and empty it, nearly twice what
// the EX-22 takes; keep every bit of the earth; stand steady; drive off and stop. The trees, boulders, rocks and props are there.
// Usage: dirt_excavator90_tests <its model's dir> <the other models' dir> [--verbose] [--nudge N] [--highland] [--spots]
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
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--spots")) spots = true;
        if (!std::strcmp(argv[k], "--highland")) mapgen::use_highland(true);  // the game's map
        if (!std::strcmp(argv[k], "--nudge") && k + 1 < argc) nudge = std::atoi(argv[k + 1]);
    }
    int bad = 0;
    auto expect = [&](bool ok, const char* what, double v) {
        std::printf("  %-4s %-58s %9.4f\n", ok ? "ok" : "FAIL", what, v);
        bad += !ok;
    };
    using machines::Excavator;
    constexpr double DEG = 3.141592653589793 / 180;
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    auto& T = W.terrain();
    std::string err;
    auto rig = machines::load_excavator90_rig(models + "/excavator90.glb", &err);
    if (!rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }

    // The rig: pin to pin over the whole reach, against the barrels and what the rods let out (HeavyExcavator_90T.json).
    {
        auto& g = rig->rig;
        const double closed[4] = {2.14, 2.14, 2.784, 1.959}, open[4] = {3.436, 3.436, 4.227, 3.01};
        double off = 0, link = 0;
        const auto spec = machines::Driven::excavator90_spec();
        const auto& j = *spec.joints;
        for (int a = 0; a <= 8; ++a)
            for (int b = 0; b <= 8; ++b)
                for (int k = 0; k <= 8; ++k) {
                    g.set_rotation_x(rig->boom, -((j[1].min + (j[1].max - j[1].min) * a / 8) * DEG - rig->rest_boom));
                    g.set_rotation_x(rig->stick, -((j[2].min + (j[2].max - j[2].min) * b / 8) * DEG - rig->rest_stick));
                    g.set_rotation_x(rig->bucket, -((j[3].min + (j[3].max - j[3].min) * k / 8) * DEG - rig->rest_bucket));
                    rig->update();
                    g.update_world();
                    for (size_t c = 0; c < 4; ++c) {
                        const double len = g.at(rig->cyls[c].rod).position.distance_to(g.at(rig->cyls[c].obj).position);
                        off = std::max({off, closed[c] - len, len - open[c]});
                    }
                    // The link's far end on the rocker's pin.
                    machines::Vec3 p = rig->j_prev, q{0, 2.18 - 1.56, 10.07 - 9.98};
                    p.apply_matrix4(g.at(rig->stick).world);
                    q.apply_matrix4(g.at(rig->hlink).world);
                    link = std::max(link, p.distance_to(q));
                }
        expect(off < 0.01, "cylinders: farthest outside their stroke (m)", off);
        expect(link < 0.002, "the bucket's linkage: widest gap at its pin (m)", link);
        expect(std::fabs(rig->loop_len - 13.8393) < 0.005, "chain length as modelled (m)", rig->loop_len);
        const auto& inst = g.meshes[size_t(g.at(rig->chain).mesh)].instances;
        double low = 9, high = -9;
        for (const auto& m : inst) { low = std::min(low, double(m[13])); high = std::max(high, double(m[13])); }
        expect(low > 0.12 && low < 0.2 && high > 1.05 && high < 1.25, "chain: its lowest and highest links' height (m)", low);
    }

    const auto [sx, sz, syaw] = machines::spot("excavator90", {machines::EXCAVATOR90_SPOT[0], machines::EXCAVATOR90_SPOT[1], machines::EXCAVATOR90_SPOT[2]});
    const double x0 = sx + 0.07 * nudge, z0 = sz - 0.05 * nudge, yaw = syaw + 0.11 * nudge;
    auto fleet = machines::build_fleet(T, others, models);
    if (!fleet->excavator90) { std::printf("FATAL fleet\n"); return 2; }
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
        if (!mapgen::highland())  // there the machines stand in a line before the hangar, a bay each
            for (const auto& p : fleet->placed)
            if (p.rig != &fleet->excavator90->rig && !p.name.ends_with("ropes")) from(p.root.e[12], p.root.e[14], p.name.find("transporter") == 0 ? 9 : 5);
        const float middle[3] = {float(x), float(T.height_at(x, z) + 1), float(z)};
        if (const auto met = W.physics().ball_bodies(middle, float(r), {}); !met || !met->empty()) s.room = std::min(s.room, r);
        double lo = 1e9, hi = -1e9;
        for (double a = -r; a <= r; a += 1)
            for (double b = -r; b <= r; b += 1)
                if (a * a + b * b < r * r) { lo = std::min(lo, double(T.height_at(x + a, z + b))); hi = std::max(hi, double(T.height_at(x + a, z + b))); }
        s.fall = W.depth_at(x, z) > 0.02 ? 99 : hi - lo;
        return s;
    };
    if (spots) {
        for (double x = -70; x <= 80; x += 3)
            for (double z = -70; z <= 70; z += 3)
                if (const auto s = spot(x, z, 9); s.room > 9 && s.fall < 1.2) std::printf("  spot %.0f %.0f: %.1f m clear, %.2f m fall, %.0f m from the yard\n", x, z, s.room, s.fall, std::hypot(x - 10, z - 4));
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
    Excavator m(W, *rig, x0, z0, yaw, machines::Driven::excavator90_spec());
    m.pushed = &pushed;
    auto small = machines::load_excavator_rig(others + "/excavator.glb", &err);
    if (!small) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    Excavator ex22(W, *small, 4, 6, 3.141592653589793 * 0.85);
    ex22.pushed = &pushed;
    auto earth = [&] { return T.total_material() + W.grains().count() * sim::grain::VOL; };
    const double earth0 = earth();

    double t = 0, tilt = 0, rock = 0, worst_down = 0, top_load = 0;
    int n = 0, stalled = 0;
    bool finite = true;
    machines::Input in;
    W.before_step = [&](sim::World&) { m.step(sim::World::STEP, in); ex22.step(sim::World::STEP, {}); };
    const double hz = 1 / sim::World::STEP;
    auto run = [&](double seconds, const machines::Input& with, const char* what) {
        in = with;
        for (int k = 0; k < int(std::lround(seconds * hz)); ++k) {
            if (auto r = W.frame(sim::World::STEP); !r) { std::printf("FATAL frame: %s\n", r.error().message.c_str()); std::exit(2); }
            m.update_visual();
            t += sim::World::STEP;
            const auto& e = m.root.e;
            for (double v : e) finite = finite && std::isfinite(v);
            float v[6];
            (void)W.physics().read_velocities(std::span(&m.body, 1), v);
            tilt = std::max(tilt, std::acos(std::clamp(e[5], -1.0, 1.0)) / DEG);
            if (t > 2) { rock += std::hypot(v[3], v[5]) / DEG; ++n; worst_down = std::max(worst_down, double(std::fabs(v[1]))); }
            top_load = std::max(top_load, m.load());
            stalled += m.relief > 0.1;
            if (verbose && (k % (int(hz) / 2) == 0) && std::fmod(t, 0.5) < 0.02)
                std::printf("    %5.1f s %-8s at %.2f %.2f %.2f (%.2f over the ground)  %.2f m/s  swing %.0f boom %.0f stick %.0f bucket %.0f  load %.2f dug %.2f resist %.2f grains %u tilt %.1f%s\n",
                            t, what, e[12], e[13], e[14], e[13] - T.height_at(e[12], e[14]), m.speed(), m.swing.angle / DEG, m.boom_j.angle / DEG, m.stick_j.angle / DEG,
                            m.bucket_j.angle / DEG, m.load(), m.moved, m.cut_resist(), W.grains().count(), std::acos(std::clamp(e[5], -1.0, 1.0)) / DEG, m.cutting ? " cutting" : "");
        }
    };
    // The levers towards a pose (deg), let go when it is there.
    auto go = [&](double boom, double stick, double bucket, double seconds, const char* what) {
        auto lever = [](double to, const Excavator::Joint& j) { return std::clamp((to - j.angle / DEG) / 4, -1.0, 1.0); };
        for (int k = 0; k < int(seconds * 10); ++k)
            run(0.1, {.boom = lever(boom, m.boom_j), .stick = lever(stick, m.stick_j), .bucket = lever(bucket, m.bucket_j)}, what);
    };
    run(3, {}, "settle");
    const double ride = m.root.e[13] - T.height_at(m.root.e[12], m.root.e[14]);
    expect(ride > 0.35 && ride < 0.6, "it stands on its tracks (its frame above the ground, m)", ride);
    expect(m.bucket_capacity() > 1.4 * ex22.bucket_capacity(), "bucket against the EX-22's (times)", m.bucket_capacity() / ex22.bucket_capacity());
    std::printf("       bucket %.2f m3, the EX-22's %.2f m3\n", m.bucket_capacity(), ex22.bucket_capacity());
    const auto speed_of = [&](const Excavator& e) {
        float v[6];
        (void)W.physics().read_velocities(std::span(&e.body, 1), v);
        return std::array<double, 2>{std::hypot(v[0], v[2]), std::hypot(v[3], v[5]) / DEG};
    };
    expect(speed_of(m)[0] < 0.01 && speed_of(m)[1] < 0.2, "it stands still, no trembling (deg/s)", speed_of(m)[1]);
    const double from[2] = {m.root.e[12], m.root.e[14]};
    double emptied = 1e9;
    for (int pass = 0; pass < 2; ++pass) {
        top_load = 0;
        // An operator: out and down, in with the stick, the bucket rolled till its mouth is up (its opening is up when the
        // three angles add up to -178), then up.
        go(20, -65, -60, 4.5, "reach");
        go(9 - 7 * pass, -70, -55, 2.5, "lower");  // the second bite from the bottom of the first
        go(13 - 7 * pass, -100, -75, 3, "drag");
        go(16, -105, -89, 2, "curl");
        go(35, -105, -108, 3, "lift");
        const double carried = m.load();
        expect(carried > 0.6 * m.bucket_capacity(), "carried up in the bucket (m3)", carried);
        run(4.0, {.swing = 1}, "swing");
        go(42, -70, 3, 4.5, "dump");
        emptied = m.load();
        expect(emptied < 0.25 * carried, "left in the bucket after tipping it out (m3)", emptied);
        run(4.0, {.swing = -1}, "back");
    }
    const double crept = std::hypot(m.root.e[12] - from[0], m.root.e[14] - from[1]);
    expect(crept < 0.6, "how far the digging pulled it (m)", crept);
    expect(std::fabs(earth() - earth0) < 0.02, "earth lost or made (m3)", earth() - earth0);
    expect(tilt < 12, "most it leaned (deg)", tilt);
    expect(rock / n < 1.5, "how much it rocks (deg/s, mean)", rock / n);
    expect(worst_down < 1, "fastest it dropped or rose (m/s)", worst_down);
    const double at[2] = {m.root.e[12], m.root.e[14]};
    double fastest = 0;
    in = {.throttle = -1};
    for (int k = 0; k < 6; ++k) { run(1, {.throttle = -1}, "leave"); fastest = std::max(fastest, m.speed()); }
    expect(std::hypot(m.root.e[12] - at[0], m.root.e[14] - at[1]) > 5, "it drives off (m in 6 s)", std::hypot(m.root.e[12] - at[0], m.root.e[14] - at[1]));
    expect(fastest > 1.5 && fastest < 2.1, "top speed backing up (m/s)", fastest);
    run(3, {}, "stop");
    const double yaw0 = std::atan2(m.root.e[8], m.root.e[10]);
    run(3, {.steer = 1}, "turn");
    const double turned = std::fabs(std::remainder(std::atan2(m.root.e[8], m.root.e[10]) - yaw0, 2 * 3.141592653589793)) / DEG;
    expect(turned > 18, "it turns on the spot (deg in 3 s)", turned);
    run(4, {}, "rest");
    expect(m.speed() < 0.05, "at rest it stays put (m/s)", m.speed());
    expect(finite, "every number finite", finite);
    std::printf("excavator90: %s (%.1f m3 dug, stalled %.1f s)\n", bad ? "FAILED" : "all passed", m.moved, stalled / hz);
    return bad ? 1 : 0;
}
