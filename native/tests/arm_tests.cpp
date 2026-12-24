// The game's excavators never get stuck with the bucket deep in the ground: each digs its deepest, works the bucket about
// down there (earth slumped over it, stones round it), and then, on "boom up" alone, comes out and stays up.
// Usage: dirt_arm_tests <the game's own models' dir> <the other models' dir> [--verbose] [--only NAME]
#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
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
    std::string only;
    int first = 0, step = 1;
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--only") && k + 1 < argc) only = argv[++k];
        else if (!std::strcmp(argv[k], "--way") && k + 1 < argc) { first = std::atoi(argv[++k]); step = 5; }
    }
    int bad = 0;
    auto expect = [&](bool ok, const std::string& what, double v) {
        std::printf("  %-4s %-66s %9.3f\n", ok ? "ok" : "FAIL", what.c_str(), v);
        bad += !ok;
    };
    mapgen::use_highland(true);
    constexpr double DEG = 3.141592653589793 / 180, STEP = sim::World::STEP;
    core::Jobs jobs;
    const auto map = mapgen::build_map(&jobs);
    std::string err;
    const auto pack = render::load_model_pack(others + "/rocks.glb", &err);
    if (!pack) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    std::vector<scenery::RockShape> shapes;
    for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) {
        const auto& g = pack->geo.at("rock" + std::to_string(v));
        shapes.push_back({&g.position, scenery::hull_source(g.position, g.colour)});
    }
    using machines::Excavator;
    for (const std::string name : {"excavator", "excavator90"}) {
        if (!only.empty() && only != name) continue;
        for (int way = first; way < 5; way += step) {  // the bucket out, under the machine, beside it, and pressed straight down
            auto made = sim::World::create(map, {&jobs, 4, {}});
            if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
            sim::World& W = **made;
            auto& T = W.terrain();
            const bool big = name == "excavator90";
            auto rig = big ? machines::load_excavator90_rig(models + "/excavator90.glb", &err) : machines::load_excavator_rig(others + "/excavator.glb", &err);
            if (!rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
            scenery::Boulders boulders(W.physics(), T, shapes);
            boulders.dug_groups = scenery::Boulders::DUG_DEBRIS;
            machines::Stones stones(T);
            stones.rate = 0.6;
            stones.spawn_boulder = [&](double x, double y, double z, double s, double vx, double vy, double vz) { return boulders.spawn(x, y, z, s, vx, vy, vz) != nullptr; };
            W.grains().on_native_cut = [&](double x, double y, double z, double vol, double spread) { stones.from_bucket(x, y, z, vol, spread); };
            W.after_physics = [&](sim::World& w) { boulders.surface(w.terrain(), STEP); };
            Excavator m(W, *rig, way == 4 ? 5 : 20, way == 4 ? -40 : 36, way == 4 ? 0 : 1.5707963 + 0.1 * way, big ? machines::Driven::excavator90_spec() : machines::Driven::excavator_spec());
            machines::PushedRegistry pushed;
            m.pushed = &pushed;
            machines::Input in;
            W.before_step = [&](sim::World&) { m.step(STEP, in); };
            double t = 0;
            auto tip = [&] { machines::Vec3 v = rig->tip_local; return v.apply_matrix4(rig->rig.at(rig->bucket).world); };
            auto tilt = [&] { return std::acos(std::clamp(m.root.e[5], -1.0, 1.0)) / DEG; };
            auto run = [&](double seconds, const machines::Input& with, const char* what) {
                in = with;
                for (int k = 0; k < int(std::lround(seconds / STEP)); ++k) {
                    if (auto r = W.frame(STEP); !r) { std::printf("FATAL frame: %s\n", r.error().message.c_str()); std::exit(2); }
                    m.update_visual();
                    t += STEP;
                    if (verbose && k % 30 == 0) {
                        const auto p = tip();
                        std::printf("    %5.1f s %-7s boom %6.1f stick %6.1f bucket %6.1f vel %5.1f  tip %.2f (ground %.2f)  body %.2f tilt %.1f load %.2f resist %.2f%s by %d stones %d react %.0f %.0f %.0f kN\n", t, what, m.boom_j.angle / DEG,
                                    m.stick_j.angle / DEG, m.bucket_j.angle / DEG, m.boom_j.vel / DEG, p.y - m.root.e[13], T.height_at(p.x, p.z) - m.root.e[13], m.root.e[13], tilt(), m.load(), m.cut_resist(), m.relief > 0.1 ? " STALL" : "", m.stalled_by, stones.count, m.reaction.x / 1000, m.reaction.y / 1000, m.reaction.z / 1000);
                        m.reaction = {};
                    }
                }
            };
            auto go = [&](double boom, double stick, double bucket, double seconds, const char* what) {
                auto lever = [](double to, const Excavator::Joint& j) { return std::clamp((to - j.angle / DEG) / 4, -1.0, 1.0); };
                for (int k = 0; k < int(seconds * 10); ++k)
                    run(0.1, {.boom = lever(boom, m.boom_j), .stick = lever(stick, m.stick_j), .bucket = lever(bucket, m.bucket_j)}, what);
            };
            run(1.5, {}, "settle");
            for (int pass = 0; pass < (way == 4 ? 2 : 3); ++pass) {  // a hole as deep as the arm goes
                const double low = 4 - 14 * pass;
                go(low, -62, -60, big ? 4 : 2.5, "reach");
                go(low - 4, -110, -85, big ? 4 : 2.5, "drag");
                go(low - 2, -112, -120, big ? 2 : 1.3, "curl");
                go(40, -100, -120, big ? 4 : 2.5, "lift");
                run(big ? 3 : 2.2, {.swing = 1}, "swing");
                go(40, -70, 0, big ? 3.5 : 2, "dump");
                run(big ? 3 : 2.2, {.swing = -1}, "back");
            }
            // As deep as it goes, any way a player forces it.
            if (way == 0 || way == 4) { go(-44, -60, -40, 6, "deep"); go(-44, -45, -20, 3, "out"); }
            if (way == 1) { go(-44, -110, -60, 6, "deep"); go(-44, -140, -100, 4, "under"); }
            if (way == 2) { go(-44, -80, -60, 6, "deep"); run(3, {.swing = 1, .boom = -1}, "side"); }
            if (way == 3) { go(-44, -100, 5, 7, "press"); run(3, {.boom = -1, .bucket = 1}, "force"); }
            run(3, {}, "wait");
            const double from = tip().y - m.root.e[13], boom0 = m.boom_j.angle / DEG;
            double falls = 0, last = boom0, slow = 0;
            for (int k = 0; k < 80; ++k) {
                run(0.1, {.boom = 1}, "UP");
                const double b = m.boom_j.angle / DEG;
                falls = std::max(falls, last - b);
                last = b;
                if (b < 30) slow += 0.1;
                else if (!verbose) break;
            }
            const std::string who = name + (way == 0 ? " far out" : way == 1 ? " under itself" : way == 2 ? " sideways" : way == 3 ? " pressed down" : " on uneven ground");
            expect(true, who + ": tip below its tracks before (m)", from);
            expect(slow < (30 - boom0) / (big ? 14 : 18) * 2.0 + 1, who + ": boom up to 30 deg (s)", slow);
            expect(falls < 0.3, who + ": most it sank while told up (deg in 0.1 s)", falls);
            // It stands at the edge of the hole it dug, which may give way a little under it.
            // Having dug under its own tracks it hangs over a pit, and may roll into it some way: it must end up on its tracks.
            expect(tilt() < (way == 1 ? 35 : 22), who + ": leaning after (deg)", tilt());
        }
    }
    std::printf("arms: %s\n", bad ? "FAILED" : "all passed");
    return bad ? 1 : 0;
}
