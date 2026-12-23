// The chain trencher at work in the game's loop, at its spawn spot: it must start on clear, level ground; lower its boom;
// back away leaving a trench of the asked depth with the spoil in rows beside it; keep every bit of the earth; stay
// steady; climb out and drive off. The trees, boulders, rocks and props are there, as in the game.
// Usage: dirt_trencher_tests <its model's dir> <the other models' dir> [--verbose] [--nudge N]
#include "core/jobs.hpp"
#include "machines/fleet.hpp"
#include "machines/trencher.hpp"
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
    bool verbose = false;
    int nudge = 0;
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--nudge") && k + 1 < argc) nudge = std::atoi(argv[k + 1]);
    }
    int bad = 0;
    auto expect = [&](bool ok, const char* what, double v) {
        std::printf("  %-4s %-58s %9.4f\n", ok ? "ok" : "FAIL", what, v);
        bad += !ok;
    };
    using machines::Trencher;
    using machines::TrencherRig;
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    auto& T = W.terrain();
    std::string err;
    auto rig = machines::load_trencher_rig(models + "/trencher.glb", &err);
    if (!rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }

    // The rig: the cylinders stay in their barrels over the whole travel, the chain's links on the boom.
    double reach[2] = {9, 0};
    for (int a = -8; a <= 50; a += 2) {
        rig->pose({a * Trencher::DEG, a * Trencher::DEG * (a < 0 ? 1 : 0.65), 0.2, 0, 0});
        for (const auto& c : rig->cylinders) {
            const auto& e = rig->rig.at(c.eye_b).world.e;
            const double d = std::hypot(e[12] - c.a.x, e[13] - c.a.y, e[14] - c.a.z);
            reach[0] = std::min(reach[0], d / (c.barrel == rig->cylinders[0].barrel || c.barrel == rig->cylinders[1].barrel ? 1.06 : 1.36));
            reach[1] = std::max(reach[1], d / (c.barrel == rig->cylinders[0].barrel || c.barrel == rig->cylinders[1].barrel ? 1.06 + 1.0 : 1.36 + 1.3));
        }
    }
    expect(reach[0] > 1 && reach[1] < 1, "cylinders: shortest over the barrel, longest under rod and barrel", reach[1]);
    expect(std::fabs(rig->chain.length - 8.467258543550647) < 1e-9, "chain length as modelled", rig->chain.length);

    const double x0 = machines::TRENCHER_SPOT[0] + 0.07 * nudge, z0 = machines::TRENCHER_SPOT[1] - 0.05 * nudge, yaw = machines::TRENCHER_SPOT[2] + 0.11 * nudge;
    double lo = 1e9, hi = -1e9;
    for (double a = -4; a <= 6.5; a += 0.5)
        for (double s = -2; s <= 2; s += 0.5) {
            const double h = T.height_at(x0 + std::sin(yaw) * a + std::cos(yaw) * s, z0 + std::cos(yaw) * a - std::sin(yaw) * s);
            lo = std::min(lo, h);
            hi = std::max(hi, h);
        }
    expect(hi - lo < 1.2, "ground under it at the start: high to low (m)", hi - lo);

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
    // Room to work: nothing within 5 m of the machine, nor of the 10 m it digs.
    double nearest = 99;
    auto clear = [&](double x, double z, double r) {
        const double dx = x - x0, dz = z - z0, along = std::clamp(-(dx * std::sin(yaw) + dz * std::cos(yaw)), -3.0, 12.0);
        nearest = std::min(nearest, std::hypot(dx + std::sin(yaw) * along, dz + std::cos(yaw) * along) - r);
    };
    for (const auto& a : trees) clear(a.x, a.z, 0.4);
    for (const auto& b : boulders.items) {
        float p[7];
        (void)W.physics().read_poses(std::span(&b.body, 1), p);
        clear(p[0], p[2], b.size);
    }
    const float middle[3] = {float(x0 - std::sin(yaw) * 4), float(T.height_at(x0, z0) + 1), float(z0 - std::cos(yaw) * 4)};
    const auto met = W.physics().ball_bodies(middle, 9, {});
    if (nudge == 0 || verbose) expect(nearest > 3, "nearest tree or boulder to where it works (m)", nearest);
    if (nudge == 0) expect(met && met->empty(), "loose things within 9 m of there", met ? double(met->size()) : -1);
    machines::Stones stones(T);
    stones.rate = 0.6;
    stones.spawn_boulder = [&](double x, double y, double z, double s, double vx, double vy, double vz) {
        return boulders.spawn(x, y, z, s, vx, vy, vz) != nullptr;
    };
    W.after_physics = [&](sim::World& w) { boulders.surface(w.terrain(), sim::World::STEP); };
    machines::PushedRegistry pushed;
    Trencher m(W, stones, *rig, x0, z0, yaw);
    m.pushed = &pushed;
    std::vector<double> before(size_t(T.V) * T.V);
    for (size_t i = 0; i < before.size(); ++i) before[i] = T.height(i);
    // The earth: the ground's, the grains', what is on the chain.
    auto earth = [&] { return T.total_material() + W.grains().count() * sim::grain::VOL + m.carried(); };
    const double earth0 = earth();

    double t = 0, tilt = 0, rate = 0, dig_from[2] = {0, 0}, dig_to[2] = {0, 0}, worst_down = 0, chain_dig = 0;
    int n = 0;
    bool finite = true;
    machines::Input in;
    W.before_step = [&](sim::World&) { m.step(sim::World::STEP, in); };
    const double hz = 1 / sim::World::STEP;
    auto run = [&](double seconds, const machines::Input& with, const char* what) {
        in = with;
        for (int k = 0; k < int(seconds * hz); ++k) {
            if (auto r = W.frame(sim::World::STEP); !r) { std::printf("FATAL frame: %s\n", r.error().message.c_str()); std::exit(2); }
            m.update_visual();
            t += sim::World::STEP;
            const auto& e = m.root.e;
            for (double v : e) finite = finite && std::isfinite(v);
            float v[6];
            (void)W.physics().read_velocities(std::span(&m.body, 1), v);
            tilt = std::max(tilt, std::acos(std::clamp(e[5], -1.0, 1.0)) / Trencher::DEG);
            if (t > 2) { rate += std::hypot(v[3], v[5]) / Trencher::DEG; ++n; }
            if (t > 2) worst_down = std::max(worst_down, double(std::fabs(v[1])));
            if (verbose && k % int(hz) == 0)
                std::printf("    %5.1f s %-8s at %.2f %.2f %.2f  %.2f m/s  boom %.0f crumb %.0f  chain %.1f  depth %.2f  dug %.2f  carried %.3f grains %u tilt %.1f%s\n", t, what, e[12], e[13], e[14],
                            m.speed(), m.boom / Trencher::DEG, m.crumb / Trencher::DEG, m.chain, m.depth, m.moved, m.carried(), W.grains().count(),
                            std::acos(std::clamp(e[5], -1.0, 1.0)) / Trencher::DEG, m.cutting ? " cutting" : "");
        }
    };
    run(3, {}, "settle");
    const double chain_idle = m.chain;
    run(14, {.boom = -1}, "lower");
    expect(m.boom > 48 * Trencher::DEG, "the boom is all the way down after 14 s (deg)", m.boom / Trencher::DEG);
    dig_from[0] = m.root.e[12]; dig_from[1] = m.root.e[14];
    chain_dig = m.chain;
    run(24, {.throttle = -1}, "dig");
    dig_to[0] = m.root.e[12]; dig_to[1] = m.root.e[14];
    const double went = std::hypot(dig_to[0] - dig_from[0], dig_to[1] - dig_from[1]);
    expect(chain_idle == 0 && chain_dig > 2.4, "the chain rests until the boom goes down, then runs (m/s)", chain_dig);
    expect(went > 4 && went < 14, "trench dug in 24 s at full throttle (m)", went);

    // The trench behind the boom, across its line: how deep against the ground as it was, and how wide at the top.
    const double fx = (dig_from[0] - dig_to[0]) / went, fz = (dig_from[1] - dig_to[1]) / went;
    double deep = 0, shallow = 9, wide = 0, row[2] = {0, 0};
    int sections = 0;
    for (double a = 4.8; a < went + 1.2; a += 0.5) {
        double low = 0, w = 0, top[2] = {0, 0};
        for (double s = -3.5; s <= 3.5; s += 0.125) {
            const double x = dig_to[0] + fx * a - fz * s, z = dig_to[1] + fz * a + fx * s;
            const size_t i = T.index(int(std::lround(T.to_grid(x))), int(std::lround(T.to_grid(z))));
            const double d = T.height(i) - before[i];
            low = std::min(low, d);
            w += d < -0.15 ? 0.125 : 0;
            top[s > 0] = std::max(top[s > 0], d);
        }
        deep = std::max(deep, -low);
        shallow = std::min(shallow, -low);
        wide += w;
        row[0] += top[0];
        row[1] += top[1];
        ++sections;
        if (verbose) std::printf("    section %.1f: %.2f deep, %.2f wide, rows %.2f %.2f\n", a, -low, w, top[0], top[1]);
    }
    expect(shallow > 1.3 && deep < 2.5, "trench depth, shallowest of its sections (m)", shallow);
    expect(wide / sections > 0.4 && wide / sections < 2.2, "trench width at the top (m)", wide / sections);
    expect(row[0] / sections > 0.25 && row[1] / sections > 0.25, "rows of spoil beside it, the lower one's height (m)", std::min(row[0], row[1]) / sections);
    expect(std::fabs(earth() - earth0) < 0.02, "earth lost or made (m3)", earth() - earth0);
    expect(tilt < 12, "most it leaned (deg)", tilt);
    expect(rate / n < 2.5, "how much it rocks (deg/s, mean)", rate / n);
    expect(worst_down < 1, "fastest it dropped or rose (m/s)", worst_down);

    run(8, {.boom = 1}, "raise");
    expect(m.boom < -7.9 * Trencher::DEG, "the boom is up again (deg)", m.boom / Trencher::DEG);
    const double at[2] = {m.root.e[12], m.root.e[14]};
    run(6, {.throttle = -1}, "leave");
    expect(std::hypot(m.root.e[12] - at[0], m.root.e[14] - at[1]) > 5, "it drives off (m in 6 s)", std::hypot(m.root.e[12] - at[0], m.root.e[14] - at[1]));
    run(12, {}, "rest");
    expect(m.chain < 0.01 && m.speed() < 0.05, "at rest the chain stops and it stays put (m/s)", m.speed());
    expect(finite, "every number finite", finite);
    std::printf("trencher: %s (%.1f m3 dug, %d stones)\n", bad ? "FAILED" : "all passed", m.moved, m.stones);
    return bad ? 1 : 0;
}
