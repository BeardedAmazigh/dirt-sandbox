// GPU ground slumping (shaders/slump.hlsl through gpu::GpuSlump) against the CPU flux version
// (terrain::FluxSlump) on the five slumping scenes. The GPU works in single precision, so the two are
// compared by the heap measures, not bit for bit. CI runs it on WARP; `--hardware` uses the first
// hardware adapter.
#include "gpu/d3d12.hpp"
#include "gpu/slump_gpu.hpp"
#include "slump_metrics.hpp"
#include "slump_scenes.hpp"
#include "terrain/slump_flux.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <format>
#include <string_view>
#include <vector>

namespace {
int failures = 0, checks = 0;
#define CHECK(c, ...)                                                                                     \
    do {                                                                                                  \
        ++checks;                                                                                         \
        if (!(c)) {                                                                                       \
            ++failures;                                                                                   \
            std::printf("  FAIL %s:%d: %s %s\n", __FILE__, __LINE__, #c, std::format("" __VA_ARGS__).c_str()); \
        }                                                                                                 \
    } while (0)
template <class T>
T must(gpu::Result<T> r, const char* what) {
    if (!r) {
        std::printf("  FATAL %s: %s\n", what, gpu::describe(r.error()).c_str());
        std::exit(2);
    }
    if constexpr (!std::is_void_v<T>) return std::move(*r);
}
#define MUST(e) must(e, #e)

void print(const char* who, int steps, const scenes::Metrics& m) {
    std::printf("    %-5s %3d steps  volume %8.4f m3  top %.3f m  radius %.2f m  flank %.1f deg  steepest %.1f deg"
                "  centre (%+.3f, %+.3f) m  reach +x %.2f -x %.2f +z %.2f -z %.2f  unstable %u\n",
                who, steps, m.volume, m.top, m.radius, m.flank_deg, m.steepest_deg, m.cx, m.cz, m.reach[0], m.reach[1],
                m.reach[2], m.reach[3], m.unstable);
    if (m.wet_flank_deg > 0) std::printf("    %-5s under water: flank %.1f deg  steepest %.1f deg\n", "", m.wet_flank_deg, m.wet_steepest_deg);
}

void test_scenes(gpu::Device& d, gpu::FrameRing& ring) {
    constexpr int kStepsPerCheck = 10, kMaxSteps = 600, kIters = 4;  // a step = relax(4), as in the game
    auto slump = MUST(gpu::GpuSlump::create(d, {}));
    std::printf("  video memory: %.1f MB\n", slump.bytes() / 1048576.0);
    for (const auto& sc : scenes::kScenes) {
        std::printf("  %s: %s\n", sc.name, sc.what);
        terrain::Ground cpu, gg;
        terrain::FluxSlump flux(cpu);
        const uint32_t bs = gg.n / terrain::kBlock;
        std::vector<uint8_t> blocks(size_t(bs) * bs, 0);
        scenes::build(sc, cpu, [&](uint32_t x, uint32_t z) { flux.mark(x, z); });
        scenes::build(sc, gg, [&](uint32_t x, uint32_t z) {
            blocks[std::min(bs - 1, z / terrain::kBlock) * bs + std::min(bs - 1, x / terrain::kBlock)] = 1;
        });
        const auto start = scenes::measure(sc, cpu);
        int sc_steps = 0;
        while (flux.dirty_blocks() > 0 && sc_steps < kMaxSteps) { flux.relax(cpu, kIters); ++sc_steps; }
        MUST(slump.upload(d, ring, gg, blocks));
        int sg = 0;
        uint32_t changed = 1;
        while (changed > 0 && sg < kMaxSteps) {
            auto* cl = MUST(ring.begin(d));
            slump.record(cl, kIters * kStepsPerCheck);
            MUST(ring.end(d));
            sg += kStepsPerCheck;
            changed = MUST(slump.download(d, ring, gg));
        }
        const auto mc = scenes::measure(sc, cpu), mg = scenes::measure(sc, gg);
        print("cpu", sc_steps, mc);
        print("gpu", sg, mg);  // to the next 10 steps
        CHECK(changed == 0 && mg.unstable == 0, "{}: the GPU version must settle ({} blocks changing, {} unstable)", sc.name,
              changed, mg.unstable);
        CHECK(std::abs(mg.volume - start.volume) < 1e-3 * std::max(1.0, std::abs(start.volume)),
              "{}: volume {} -> {}", sc.name, start.volume, mg.volume);
        CHECK(std::abs(mg.top - mc.top) < 0.05 * std::max(0.5, std::abs(mc.top)), "{}: top {} vs {}", sc.name, mg.top, mc.top);
        CHECK(std::abs(mg.radius - mc.radius) < 0.05 * mc.radius + 0.25, "{}: radius {} vs {}", sc.name, mg.radius, mc.radius);
        CHECK(std::abs(mg.flank_deg - mc.flank_deg) < 1.5, "{}: flank {} vs {}", sc.name, mg.flank_deg, mc.flank_deg);
        CHECK(mg.steepest_deg < 38.5 || std::string_view(sc.name) == "pit", "{}: steepest loose slope {}", sc.name, mg.steepest_deg);
        CHECK(std::abs(sg - sc_steps) <= kStepsPerCheck + sc_steps / 5, "{}: steps to settle {} vs {}", sc.name, sg, sc_steps);
        const std::string rf = scenes::repose_fault(sc, mg);
        CHECK(rf.empty(), "{}: angle of repose: {}", sc.name, rf);
        const std::string_view name = sc.name;
        if (name == "dump" || name == "pit" || name == "ridge") {
            // Symmetric scenes: no directional bias on the GPU either (its blocks run in any order).
            CHECK(std::hypot(mg.cx, mg.cz) < 0.01, "{}: centre moved ({}, {})", sc.name, mg.cx, mg.cz);
            CHECK(std::abs(mg.reach[0] - mg.reach[1]) <= 0.25 && std::abs(mg.reach[2] - mg.reach[3]) <= 0.25, "{}: uneven reach", sc.name);
        }
        if (name == "mud") CHECK(mg.reach[1] > mg.reach[0] + 0.5, "mud must spread further on the wet side");
        if (name == "slope") CHECK(mg.cx < 0, "the heap must move downhill (-x)");
    }
}
}  // namespace

int main(int argc, char** argv) {
    bool warp = true, debug = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--hardware") warp = false;
        else if (a == "--warp") warp = true;
        else if (a == "--debug") debug = true;
    }
    auto dev = gpu::Device::create({warp, debug});
    if (!dev) {
        std::printf("FATAL device: %s\n", gpu::describe(dev.error()).c_str());
        return 2;
    }
    std::printf("adapter: %s\n", dev->info().name.c_str());
    auto ring = MUST(gpu::FrameRing::create(dev->raw()));
    std::printf("[GPU slumping against the CPU flux version]\n");
    test_scenes(*dev, ring);
    const HRESULT removed = dev->removed_reason();
    CHECK(removed == S_OK, "device removed: 0x{:08X}", static_cast<unsigned>(removed));
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
