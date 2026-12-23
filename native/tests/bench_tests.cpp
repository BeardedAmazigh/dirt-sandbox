// The benchmark's scenarios (src/app/bench.hpp, the browser's src/bench.ts) played headless in the native game
// loop, shortened: every scenario runs, in the browser's order, and does what it says (the excavator digs, the
// dozer goes back and forth, the transporter hauls the loader on its deck, the trench lets the river in, the
// pours keep their grains in play), and the report holds a result for each. Its timings mean nothing here.
// Portable (Windows, Linux). Usage: dirt_bench_tests <models dir> [scale]
#include "app/bench.hpp"
#include "core/jobs.hpp"
#include "machines/fleet.hpp"
#include "terrain/mapgen.hpp"

#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>

int main(int argc, char** argv) {
    const std::string models = argc > 1 ? argv[1] : "../public/models";
    const double scale = argc > 2 ? std::atof(argv[2]) : 0.1;
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    auto fleet = machines::build_fleet(W.terrain(), models, models + "/../../native/assets/models");
    if (!fleet->errors.empty()) { std::printf("FATAL fleet: %s\n", fleet->errors[0].c_str()); return 2; }
    std::unique_ptr<machines::Driven> driven;
    try {
        driven = std::make_unique<machines::Driven>(W, *fleet);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    int bad = 0;
    auto expect = [&](bool ok, const std::string& what) {
        if (!ok) { std::printf("  FAIL %s\n", what.c_str()); ++bad; }
    };
    auto entry = [&](const std::string& name) -> machines::Driven::Entry* {
        for (size_t i = 0; i < driven->size(); ++i)
            if (driven->at(i).name == name) return &driven->at(i);
        return nullptr;
    };

    app::bench::Bench bench(W, *driven, {"all"}, scale);
    expect(bench.total() == 9 && bench.unknown().empty(), "nine scenarios");
    {
        app::bench::Bench b2(W, *driven, {"dig", "flood"}, scale);
        expect(b2.total() == 1 && b2.unknown().size() == 1 && b2.unknown()[0] == "flood", "unknown names reported");
    }
    machines::Input in;
    W.before_step = [&](sim::World&) {
        in = bench.before_step();
        driven->step(sim::World::STEP, in);
    };
    W.after_step = [&](sim::World&) { bench.after_step(); };

    // What each scenario must have done, read when it ends.
    std::string seen;
    double dug0 = 0, dozer_far = 0, haul_from[2] = {}, river_level = 0;
    std::array<double, 3> dozer_from{};
    uint32_t max_grains = 0;
    const auto* excavator = entry("excavator");
    const auto* dozer = entry("dozer BZ-24");
    const auto* transporter = entry("transporter");
    const auto* loader = entry("loader");
    if (!excavator || !dozer || !transporter || !loader) { std::printf("FATAL machines missing\n"); return 2; }
    const app::bench::Scenario* last = nullptr;
    bool checked = false;
    int frames = 0;
    while (!bench.done() && frames < 200000) {
        const app::bench::Scenario* cur = bench.current();
        if (cur != last) {
            // A scenario begins.
            seen += std::string(seen.empty() ? "" : ",") + cur->name;
            const std::string_view n = cur->name;
            expect(&driven->active() == (n == "dozer" ? dozer : n == "haul" ? transporter : excavator), std::string(cur->name) + ": its machine drives");
            if (n == "dig") dug0 = excavator->excavator->moved;
            if (n == "dozer") dozer_from = dozer->machine->translation();
            if (n == "haul") {
                const auto t = transporter->machine->translation();
                haul_from[0] = t[0];
                haul_from[1] = t[2];
            }
            if (n == "water") river_level = bench.trench_[1] + 1.2;
            max_grains = 0;
            checked = false;
            last = cur;
        }
        const auto t0 = std::chrono::steady_clock::now();
        if (auto r = W.frame(sim::World::STEP); !r) { std::printf("FATAL frame: %s\n", r.error().message.c_str()); return 2; }
        driven->sync();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        max_grains = std::max(max_grains, W.grains().count());
        if (cur->name == std::string_view("dozer")) {
            const auto t = dozer->machine->translation();
            dozer_far = std::max(dozer_far, std::hypot(t[0] - dozer_from[0], t[2] - dozer_from[2]));
        }
        const bool ending = bench.measuring() && bench.seconds_left() <= 1.0 / 60 + 1e-9;
        if (ending && !checked) {
            checked = true;
            const std::string_view n = cur->name;
            if (n == "dig") expect(excavator->excavator->moved > dug0, std::format("dig: the excavator dug ({:.3f} m3)", excavator->excavator->moved - dug0));
            if (n == "dozer") expect(dozer_far > 0.5, std::format("dozer: it went back and forth ({:.2f} m)", dozer_far));
            if (n == "haul") {
                const auto t = transporter->machine->translation(), l = loader->machine->translation();
                const double went = std::hypot(t[0] - haul_from[0], t[2] - haul_from[1]);
                float p[7];
                (void)W.physics().read_poses(std::span(&transporter->transporter->trailer, 1), p);
                const double off = std::hypot(l[0] - p[0], l[2] - p[2]);
                const double above = l[1] - W.terrain().height_at(l[0], l[2]);
                std::printf("  haul: transporter went %.1f m; loader %.1f m from the trailer, %.2f m over the ground\n", went, off, above);
                expect(went > 1.5, "haul: the transporter drove");
                expect(off < 9 && above > 0.8, "haul: the loader rides on the deck");
            }
            if (n == "water") {
                const auto& tr = bench.trench_;
                const double ground = W.terrain().height_at(tr[0], tr[2]);
                std::printf("  water: trench floor %.2f m, river surface %.2f m\n", ground, river_level);
                expect(ground < river_level - 0.5, "water: the trench reaches below the river");
            }
            if (cur->pour) {
                std::printf("  %s: %u grains in play at most\n", cur->name, max_grains);
                expect(max_grains >= uint32_t(std::min(cur->pour, 3000)) * 9 / 10, std::string(cur->name) + ": the pour keeps grains in play");
            }
        }
        app::bench::FrameSample f;
        f.wall_ms = ms;
        f.cpu_ms = ms;
        f.world_ms = ms;
        bench.after_frame(f);
        ++frames;
    }
    expect(bench.done(), "the benchmark finished");
    expect(seen == "idle,dig,dozer,haul,water,grains-3k,grains-6k,grains-12k,grains-24k", "in the browser's order: " + seen);
    expect(bench.results() == 9, "a result for each scenario");
    const std::string js = bench.json({{"gpu", "none (headless test)"}}, {{"workingSetMB", 1.0}});
    expect(js.find("\"name\": \"grains-24k\"") != std::string::npos && js.find("\"stepMs\"") != std::string::npos, "the report");
    if (argc > 3) std::ofstream(argv[3], std::ios::binary) << js;  // the report, to look at
    for (const auto& l : bench.lines()) std::printf("  %s\n", l.c_str());
    std::printf("bench: %d frames, %s\n", frames, bad ? "FAILED" : "passed");
    return bad ? 1 : 0;
}
