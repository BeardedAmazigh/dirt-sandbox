// The game's loose things come to rest: the yard's cabins, containers, pipes and light tower, its blocks, cones and barriers,
// left alone, lie still (a light tower that rocks on its wheels for ever is a bug).
// Usage: dirt_rest_tests [--verbose]
#include "core/jobs.hpp"
#include "scenery/props.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

int main(int argc, char** argv) {
    const bool verbose = argc > 1 && !std::strcmp(argv[1], "--verbose");
    mapgen::use_highland(true);
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 2, {}});
    if (!made) { std::printf("FATAL %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    scenery::Props props(W.physics(), W.terrain());
    const std::vector<scenery::TreeHitter> nobody;
    W.after_physics = [&](sim::World&) { props.step(sim::World::STEP, nobody); };
    std::vector<DirtBody> all;
    for (const auto& m : props.movers) all.push_back(m.body);
    const size_t movers = all.size();
    for (const auto& l : props.loose) all.push_back(l.body);
    std::vector<float> from(all.size() * 7), low, high, now(all.size() * 7);
    int bad = 0;
    double t = 0;
    for (int k = 0; k < int(30 / sim::World::STEP); ++k, t += sim::World::STEP) {
        if (auto r = W.frame(sim::World::STEP); !r) { std::printf("FATAL %s\n", r.error().message.c_str()); return 2; }
        if (t < 20) continue;
        (void)W.physics().read_poses(all, now);
        if (low.empty()) { low = high = now; continue; }
        for (size_t i = 0; i < now.size(); ++i) low[i] = std::min(low[i], now[i]), high[i] = std::max(high[i], now[i]);
    }
    std::vector<uint8_t> asleep(all.size());
    (void)W.physics().read_sleeping(all, asleep);
    for (size_t b = 0; b < all.size(); ++b) {
        double move = 0, turn = 0;
        for (int c = 0; c < 3; ++c) move = std::max(move, double(high[b * 7 + size_t(c)] - low[b * 7 + size_t(c)]));
        for (int c = 3; c < 7; ++c) turn = std::max(turn, 2.0 * double(high[b * 7 + size_t(c)] - low[b * 7 + size_t(c)]));
        const bool ok = move < 0.004 && turn < 0.004;
        if (!ok || verbose) std::printf("  %-4s %s %zu: moves %.4f m, turns %.4f rad in ten seconds%s\n", ok ? "ok" : "FAIL", b < movers ? "mover" : "loose", b < movers ? b : b - movers, move, turn, asleep[b] ? ", asleep" : "");
        bad += !ok;
    }
    // What is held still goes when a machine pushes it slowly.
    for (const int m : {9, 10}) {
        const DirtBody b = props.movers[size_t(m)].body;
        float p0[7], p1[7];
        (void)W.physics().read_poses(std::span(&b, 1), p0);
        W.before_physics = [&](sim::World&) {
            float v[6];
            (void)W.physics().read_velocities(std::span(&b, 1), v);
            v[0] = 0.25f;
            (void)W.physics().set_velocities(std::span(&b, 1), v, true);
        };
        for (int k = 0; k < int(4 / sim::World::STEP); ++k) (void)W.frame(sim::World::STEP);
        W.before_physics = nullptr;
        (void)W.physics().read_poses(std::span(&b, 1), p1);
        const bool ok = p1[0] - p0[0] > 0.5;
        std::printf("  %-4s mover %d pushed at 0.25 m/s for four seconds goes %.2f m\n", ok ? "ok" : "FAIL", m, double(p1[0] - p0[0]));
        bad += !ok;
    }
    std::printf("rest: %zu bodies, %d still moving, %d awake\n", all.size(), bad, int(std::count(asleep.begin(), asleep.end(), 0)));
    return bad ? 1 : 0;
}
