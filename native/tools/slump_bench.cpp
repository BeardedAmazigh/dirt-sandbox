// Slumping benchmark: the browser's Gauss-Seidel (reference port), the flux version on one thread and
// on every thread, and the flux version on the GPU, on the five test scenes. For each: steps
// (relax(4) calls) to settle, wall time to settle, milliseconds per step. Writes JSON.
//
// Numbers from CI's virtual machines (and WARP) say nothing about real hardware: run it on the PC.
//   dirt_slump_bench [--json out.json] [--warp] [--no-gpu] [--repeat N]
#include "core/jobs.hpp"
#include "gpu/d3d12.hpp"
#include "gpu/slump_gpu.hpp"
#include "slump_scenes.hpp"
#include "terrain/slump_flux.hpp"
#include "terrain/slump_reference.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <format>
#include <fstream>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
constexpr int kIters = 4, kMaxSteps = 600;

struct Result {
    std::string who;
    int steps = 0;
    double ms = 0;  // wall time to settle, best of the repeats
};

using Mark = std::function<void(uint32_t, uint32_t)>;
using Build = std::function<void(terrain::Ground&, const Mark&)>;

// Benchmark only (not a browser reference scene): 256 of the dump scene's columns at once, 30 m apart
// over the whole map, so that hundreds of blocks are active and threads have work to share.
void build_wide(terrain::Ground& g, const Mark& mark) {
    scenes::build(scenes::kScenes[0], g, [](uint32_t, uint32_t) {});  // fresh ground
    std::fill(g.loose.begin(), g.loose.end(), 0.f);
    for (int gz = 0; gz < 16; ++gz)
        for (int gx = 0; gx < 16; ++gx) {
            const int cx = 70 + gx * 120, cz = 70 + gz * 120;
            for (int iz = cz - 4; iz <= cz + 4; ++iz)
                for (int ix = cx - 4; ix <= cx + 4; ++ix) {
                    const double dx = (ix - cx) * 0.25, dz = (iz - cz) * 0.25;
                    if (std::sqrt(dx * dx + dz * dz) <= 1) {
                        g.loose[g.index(uint32_t(ix), uint32_t(iz))] = 4;
                        mark(uint32_t(ix), uint32_t(iz));
                    }
                }
        }
}

template <class Slumper>
Result run_cpu(const char* who, const Build& build, int repeat, auto make) {
    Result r{who};
    r.ms = 1e300;
    std::printf("  running %s\n", who);
    for (int k = 0; k < repeat; ++k) {
        terrain::Ground g;
        Slumper s = make(g);
        build(g, [&](uint32_t x, uint32_t z) { s.mark(x, z); });
        const auto t0 = Clock::now();
        int steps = 0;
        while (s.dirty_blocks() > 0 && steps < kMaxSteps) { s.relax(g, kIters); ++steps; }
        r.ms = std::min(r.ms, std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
        r.steps = steps;
    }
    return r;
}
}  // namespace

int main(int argc, char** argv) {
    std::string json_path;
    bool warp = false, use_gpu = true;
    int repeat = 3;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--json" && i + 1 < argc) json_path = argv[++i];
        else if (a == "--warp") warp = true;
        else if (a == "--no-gpu") use_gpu = false;
        else if (a == "--repeat" && i + 1 < argc) repeat = std::max(1, std::atoi(argv[++i]));
    }
    std::setvbuf(stdout, nullptr, _IONBF, 0);  // a crash must not swallow what was printed before it
    const uint32_t threads = std::max(1u, std::thread::hardware_concurrency());
    core::Jobs jobs(threads);
    std::optional<gpu::Device> dev;
    std::optional<gpu::FrameRing> ring;
    std::optional<gpu::GpuSlump> gs;
    std::string adapter = "none";
    if (use_gpu) {
        if (auto d = gpu::Device::create({warp, false}); d) {
            dev.emplace(std::move(*d));
            adapter = dev->info().name;
            auto rg = gpu::FrameRing::create(dev->raw());
            auto s = gpu::GpuSlump::create(*dev, {});
            if (rg && s) { ring.emplace(std::move(*rg)); gs.emplace(std::move(*s)); }
        }
        if (!gs) std::printf("GPU unavailable: GPU rows left out\n");
    }
    std::printf("CPU threads: %u   GPU: %s\n", threads, adapter.c_str());
    std::string json = std::format("{{\n  \"threads\": {},\n  \"gpu\": \"{}\",\n  \"scenes\": [", threads, adapter);
    bool first_scene = true, gpu_failed = false;
    struct Case { const char* name; const char* what; Build build; };
    std::vector<Case> cases;
    for (const auto& sc : scenes::kScenes)
        cases.push_back({sc.name, sc.what, [&sc](terrain::Ground& g, const Mark& m) { scenes::build(sc, g, m); }});
    cases.push_back({"wide", "256 dump columns at once, 30 m apart over the whole map", build_wide});
    for (const auto& sc : cases) {
        const Build& build = sc.build;
        std::printf("%s ...\n", sc.name);
        std::vector<Result> rows;
        rows.push_back(run_cpu<terrain::ReferenceSlump>("reference (browser)", build, repeat,
                                                        [](terrain::Ground& g) { return terrain::ReferenceSlump(g); }));
        rows.push_back(run_cpu<terrain::FluxSlump>("flux, 1 thread", build, repeat,
                                                   [](terrain::Ground& g) { return terrain::FluxSlump(g); }));
        rows.push_back(run_cpu<terrain::FluxSlump>(std::format("flux, {} threads", threads).c_str(), build, repeat,
                                                   [&](terrain::Ground& g) { return terrain::FluxSlump(g, {}, &jobs); }));
        if (gs) {
            // Same steps as the CPU flux version (they agree to a step or so), recorded in one list,
            // timed from submit to finish: what a frame would pay, without any readback.
            Result r{"flux, GPU"};
            std::printf("  running flux, GPU\n");
            r.steps = rows[1].steps;
            r.ms = 1e300;
            const uint32_t bs = 2048 / terrain::kBlock;
            for (int k = 0; k < repeat; ++k) {
                terrain::Ground g;
                std::vector<uint8_t> blocks(size_t(bs) * bs, 0);
                build(g, [&](uint32_t x, uint32_t z) {
                    blocks[std::min(bs - 1, z / terrain::kBlock) * bs + std::min(bs - 1, x / terrain::kBlock)] = 1;
                });
                // A failure is reported with the device's state, and ends GPU timing for the rest of the run.
                auto fail = [&](const char* step, const gpu::Error& e) {
                    std::printf("  flux, GPU FAILED at %s: %s (device removed reason 0x%08lx)\n", step,
                                gpu::describe(e).c_str(), static_cast<unsigned long>(dev->removed_reason()));
                    gpu_failed = true;
                };
                if (auto u = gs->upload(*dev, *ring, g, blocks); !u) { fail("upload", u.error()); break; }
                auto cl = ring->begin(*dev);
                if (!cl) { fail("begin", cl.error()); break; }
                gs->record(*cl, uint32_t(r.steps * kIters));
                const auto t0 = Clock::now();
                if (auto e = ring->end(*dev); !e) { fail("submit", e.error()); break; }
                // One list holds every step of the case: on the software GPU the wide case can take
                // well over the default 10 s.
                if (auto w = dev->wait_idle(300000); !w) { fail("wait", w.error()); break; }
                r.ms = std::min(r.ms, std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
            }
            if (r.ms < 1e300) rows.push_back(r);
            if (gpu_failed) {
                (void)dev->wait_idle(600000);  // never free GPU objects the GPU may still be using
                gs.reset();
            }
        }
        std::printf("%s: %s\n", sc.name, sc.what);  // results
        json += std::format("{}\n    {{\"name\": \"{}\", \"results\": [", first_scene ? "" : ",", sc.name);
        first_scene = false;
        for (size_t i = 0; i < rows.size(); ++i) {
            const auto& r = rows[i];
            const double per = r.steps ? r.ms / r.steps : 0;
            std::printf("  %-22s %4d steps  %9.2f ms to settle  %7.3f ms/step\n", r.who.c_str(), r.steps, r.ms, per);
            json += std::format("{}\n      {{\"who\": \"{}\", \"steps\": {}, \"ms\": {:.3f}, \"ms_per_step\": {:.4f}}}",
                                i ? "," : "", r.who, r.steps, r.ms, per);
        }
        json += "\n    ]}";
    }
    json += "\n  ]\n}\n";
    if (!json_path.empty()) {
        std::ofstream(json_path, std::ios::binary) << json;
    }
    std::printf("finished%s\n", gpu_failed ? " (GPU rows missing: see FAILED above)" : "");
    return gpu_failed ? 1 : 0;
}
