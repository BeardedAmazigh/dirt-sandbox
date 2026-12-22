// GPU water benchmark: the cost of one 30 Hz water tick (beds when changed, two pipe steps, the
// summary, a band copy) measured with GPU timestamps, plus the wet map and the CPU time to record.
// The default layout works only the 16 x 16-cell tiles that can change (Phase 5.4), so the cost now
// depends on how much of the map is wet; the browser's ping-pong layout, every cell every step, is
// timed alongside (the same results). Writes JSON.
//
// Numbers from CI (WARP, a software GPU) say nothing about real hardware: run it on the PC.
//   dirt_water_bench [--json out.json] [--warp] [--ticks N]
#include "gpu/d3d12.hpp"
#include "gpu/slump_gpu.hpp"
#include "gpu/water_gpu.hpp"
#include "water_scenes.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <format>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

namespace {
template <class T>
T must(gpu::Result<T> r, const char* what) {
    if (!r) {
        std::printf("FATAL %s: %s\n", what, gpu::describe(r.error()).c_str());
        std::exit(2);
    }
    if constexpr (!std::is_void_v<T>) return std::move(*r);
}
#define MUST(e) must(e, #e)

struct Stats {
    double mean = 0, median = 0, p95 = 0;
};
Stats stats(std::vector<double> v) {
    Stats s;
    if (v.empty()) return s;
    std::sort(v.begin(), v.end());
    for (double x : v) s.mean += x;
    s.mean /= double(v.size());
    s.median = v[v.size() / 2];
    s.p95 = v[std::min(v.size() - 1, v.size() * 95 / 100)];
    return s;
}
}  // namespace

int main(int argc, char** argv) {
    using namespace wscenes;
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::string json_path;
    bool warp = false;
    int ticks = 300;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--json" && i + 1 < argc) json_path = argv[++i];
        else if (a == "--warp") warp = true;
        else if (a == "--ticks" && i + 1 < argc) ticks = std::max(10, std::atoi(argv[++i]));
    }
    auto dev = gpu::Device::create({warp, false});
    if (!dev) {
        std::printf("FATAL device: %s\n", gpu::describe(dev.error()).c_str());
        return 2;
    }
    auto ring = MUST(gpu::FrameRing::create(dev->raw()));
    auto timer = MUST(gpu::GpuTimer::create(*dev));
    terrain::Ground g;
    build_ground(g, false);
    auto slump = MUST(gpu::GpuSlump::create(*dev, {}));
    std::vector<uint8_t> no_blocks(size_t(g.blocks()) * g.blocks(), 0);
    MUST(slump.upload(*dev, ring, g, no_blocks));
    auto water = MUST(gpu::GpuWater::create(*dev, ring, slump.ground(), coarse()));
    std::printf("GPU: %s   water grid %u x %u (0.25 m)   video memory %.0f MB\n", dev->info().name.c_str(), water::kFine, water::kFine,
                water.bytes() / 1048576.0);
    auto pp = MUST(gpu::GpuWater::create(*dev, ring, slump.ground(), coarse(), gpu::GpuWater::Layout::ping_pong));
    gpu::GpuWater::Band pband;

    std::vector<double> gpu_tick_pp, gpu_tick, gpu_wet, gpu_bed, cpu_record;
    gpu::GpuWater::Band band;
    int bands = 0;
    const int warm = 10;
    for (int t = 1; t <= warm + ticks + int(gpu::FrameRing::kFrames); ++t) {
        const uint32_t slot = ring.slot();
        auto* cl = MUST(ring.begin(*dev));
        timer.collect(slot);
        if (t > warm + int(gpu::FrameRing::kFrames))
            for (const auto& s : timer.last()) {
                const std::string_view n = s.name;
                (n == "tick" ? gpu_tick : n == "tick_pp" ? gpu_tick_pp : n == "wet" ? gpu_wet : gpu_bed).push_back(s.ms);
            }
        if (water.collect(slot, band)) ++bands;
        (void)pp.collect(slot, pband);
        if (t > warm + ticks) {  // only draining the last results
            MUST(ring.end(*dev));
            continue;
        }
        // A dig every 30 ticks: the beds of a 16 m square are rebuilt (timed on their own).
        if (t % 30 == 0) {
            timer.begin(cl, slot, "bed");
            water.surface_changed(600, 600, 664, 664);
            water.record_bed_now(cl);
            timer.end(cl, slot);
            pp.surface_changed(600, 600, 664, 664);
            pp.record_bed_now(cl);  // outside its timed tick, as the in-place one's
        }
        for (const auto& p : world_pushes(t % 120 + 1)) {
            water.push(p.x, p.z, p.vx, p.vz, p.strength);
            pp.push(p.x, p.z, p.vx, p.vz, p.strength);
        }
        timer.begin(cl, slot, "tick_pp");
        pp.record_tick(cl, slot);
        timer.end(cl, slot);
        const auto c0 = std::chrono::steady_clock::now();
        timer.begin(cl, slot, "tick");
        water.record_tick(cl, slot);
        timer.end(cl, slot);
        if (t % 8 == 0) {  // the browser refreshes the wet map 4 times a second
            timer.begin(cl, slot, "wet");
            water.record_wet(cl);
            timer.end(cl, slot);
        }
        cpu_record.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count());
        timer.resolve(cl, slot);
        MUST(ring.end(*dev));
    }
    MUST(dev->wait_idle());
    const Stats tp = stats(gpu_tick_pp), tk = stats(gpu_tick), wt = stats(gpu_wet), bd = stats(gpu_bed), rc = stats(cpu_record);
    std::printf("water tick (GPU)   mean %.3f ms  median %.3f  p95 %.3f   (%zu ticks; at 30 ticks a second: %.1f%% of the GPU's time)\n",
                tk.mean, tk.median, tk.p95, gpu_tick.size(), tk.mean * 30 / 1000 * 100);
    std::printf("  ping-pong layout mean %.3f ms  median %.3f  p95 %.3f   (Phase 3.2 layout, %.0f MB more video memory)\n", tp.mean,
                tp.median, tp.p95, (pp.bytes() - water.bytes()) / 1048576.0);
    std::printf("tiles worked       %lld of %u\n", static_cast<long long>(water.active_tiles()), gpu::GpuWater::kTiles);
    std::printf("wet map (GPU)      mean %.3f ms\n", wt.mean);
    std::printf("beds, 16 m square  mean %.3f ms\n", bd.mean);
    std::printf("recording (CPU)    mean %.3f ms per tick\n", rc.mean);
    std::printf("bands read back    %d (no waits)\n", bands);
    if (!json_path.empty())
        std::ofstream(json_path, std::ios::binary)
            << std::format("{{\n  \"gpu\": \"{}\",\n  \"ticks\": {},\n  \"tick_ms\": {{\"mean\": {:.4f}, \"median\": {:.4f}, \"p95\": {:.4f}}},\n"
                           "  \"tick_ping_pong_ms\": {{\"mean\": {:.4f}, \"median\": {:.4f}, \"p95\": {:.4f}}},\n  \"layout\": \"tiles\",\n  \"tiles_worked\": {},\n  \"tiles_total\": {},\n  \"wet_ms\": {:.4f},\n  \"bed_ms\": {:.4f},\n  \"record_cpu_ms\": {:.4f},\n  \"bands\": {},\n  \"video_mb\": {:.1f}\n}}\n",
                           dev->info().name, gpu_tick.size(), tk.mean, tk.median, tk.p95, tp.mean, tp.median, tp.p95, water.active_tiles(), gpu::GpuWater::kTiles, wt.mean, bd.mean, rc.mean, bands,
                           water.bytes() / 1048576.0);
    return 0;
}
