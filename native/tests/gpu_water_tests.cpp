// The native GPU water (shaders/water.hlsl through gpu::GpuWater) against the browser's own WebGL
// water (data/water_ref.f32) on the five water scenes, with the ground held once on the GPU (in
// GpuSlump's buffers) and the beds built from it there. Also checks the band read back for the CPU.
// CI runs it on WARP; `--hardware` uses the first hardware adapter.
#include "gpu/d3d12.hpp"
#include "gpu/slump_gpu.hpp"
#include "gpu/water_gpu.hpp"
#include "water_scenes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <fstream>
#include <string>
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

std::vector<float> load(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return {};
    std::vector<float> v(size_t(f.tellg()) / 4);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * 4));
    return v;
}
}  // namespace

int main(int argc, char** argv) {
    using namespace wscenes;
    bool warp = true, debug = false;
    std::string data = "tests/data";
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--hardware") warp = false;
        else if (a == "--warp") warp = true;
        else if (a == "--debug") debug = true;
        else data = argv[i];
    }
    const auto ref = load(data + "/water_ref.f32");
    if (ref.size() != kSnaps.size() * kScenes.size() * kPerScene) {
        std::printf("FATAL reference %s/water_ref.f32: %zu floats\n", data.c_str(), ref.size());
        return 2;
    }
    auto dev = gpu::Device::create({warp, debug});
    if (!dev) {
        std::printf("FATAL device: %s\n", gpu::describe(dev.error()).c_str());
        return 2;
    }
    std::printf("adapter: %s\n[GPU water against the browser's WebGL water]\n", dev->info().name.c_str());
    auto ring = MUST(gpu::FrameRing::create(dev->raw()));
    // The ground, once, on the GPU.
    terrain::Ground g;
    build_ground(g, false);
    auto slump = MUST(gpu::GpuSlump::create(*dev, {}));
    std::vector<uint8_t> no_blocks(size_t(g.blocks()) * g.blocks(), 0);
    MUST(slump.upload(*dev, ring, g, no_blocks));
    auto water = MUST(gpu::GpuWater::create(*dev, ring, slump.ground(), coarse()));
    std::printf("  video memory: water %.1f MB (the ground's %.1f MB is shared with slumping)\n", water.bytes() / 1048576.0,
                slump.bytes() / 1048576.0);
    // The Phase 3.2 layout (two state and two flux buffers, as the browser, every cell every step), run
    // alongside: the default layout (one buffer each, only the tiles that can change) must give the same
    // grids, byte for byte, at every snapshot.
    auto pp = MUST(gpu::GpuWater::create(*dev, ring, slump.ground(), coarse(), gpu::GpuWater::Layout::ping_pong));
    std::printf("  ping-pong layout alongside: %.1f MB (in place saves %.1f MB)\n", pp.bytes() / 1048576.0,
                (pp.bytes() - water.bytes()) / 1048576.0);
    CHECK(pp.bytes() - water.bytes() == uint64_t(water::kFine) * water::kFine * 24, "in place saves {} bytes", pp.bytes() - water.bytes());
    gpu::GpuWater::Snapshot ps;
    gpu::GpuWater::Band pband;
    int layout_diffs = 0;

    gpu::GpuWater::Snapshot s;
    gpu::GpuWater::Band band;
    size_t snap = 0;
    int bands = 0;
    double tick_ms = 0;
    for (int t = 1; t <= kSnaps.back(); ++t) {
        if (t == kDigTick + 1) {
            build_ground(g, true);
            MUST(slump.upload(*dev, ring, g, no_blocks));  // in the game, the dig itself would write the GPU ground
            int x0, z0, x1, z1;
            dig_rect(x0, z0, x1, z1);
            water.surface_changed(x0, z0, x1, z1);
            pp.surface_changed(x0, z0, x1, z1);
        }
        for (const auto& p : world_pushes(t)) {
            water.push(p.x, p.z, p.vx, p.vz, p.strength);
            pp.push(p.x, p.z, p.vx, p.vz, p.strength);
        }
        const uint32_t slot = ring.slot();
        auto* cl = MUST(ring.begin(*dev));
        if (water.collect(slot, band)) ++bands;
        (void)pp.collect(slot, pband);
        water.record_tick(cl, slot);
        pp.record_tick(cl, slot);
        const auto t0 = std::chrono::steady_clock::now();
        MUST(ring.end(*dev));
        if (t != kSnaps[snap]) continue;
        MUST(dev->wait_idle());
        tick_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        MUST(water.download(*dev, ring, s));
        MUST(pp.download(*dev, ring, ps));
        {
            const bool same = std::memcmp(s.depth.data(), ps.depth.data(), s.depth.size() * 4) == 0 &&
                              std::memcmp(s.wet.data(), ps.wet.data(), s.wet.size() * 4) == 0 &&
                              std::memcmp(s.flux.data(), ps.flux.data(), s.flux.size() * 16) == 0 &&
                              std::memcmp(s.summary.data(), ps.summary.data(), s.summary.size() * 16) == 0;
            layout_diffs += !same;
            CHECK(same, "tick {}: the tiled in-place and ping-pong layouts differ", t);
        }
        // This tick's band (if it copied one) must be the summary rows it copied.
        if (water.collect(slot, band)) {
            ++bands;
            CHECK(std::memcmp(band.data.data(), s.summary.data() + size_t(band.b0) * water::kCoarse, band.data.size() * 16) == 0,
                  "band at rows {} differs from the summary", band.b0);
        }
        // This tick's tile count came back with it (collect above). The first tick works every tile;
        // later ones only those that can change.
        std::printf("  tick %3d: %lld of %u tiles worked (%.1f%%)\n", t, static_cast<long long>(water.active_tiles()),
                    gpu::GpuWater::kTiles, 100.0 * double(water.active_tiles()) / gpu::GpuWater::kTiles);
        CHECK(t == 1 ? water.active_tiles() == int64_t(gpu::GpuWater::kTiles)
                     : water.active_tiles() > 0 && water.active_tiles() < int64_t(gpu::GpuWater::kTiles),
              "tick {}: {} tiles worked", t, water.active_tiles());
        for (size_t k = 0; k < kScenes.size(); ++k) {
            const auto& sc = kScenes[k];
            const float* r = ref.data() + (snap * kScenes.size() + k) * kPerScene;
            double dd = 0, df = 0, ds = 0, vol = 0, vol_ref = 0;
            for (int z = 0; z < kRegion; ++z)
                for (int x = 0; x < kRegion; ++x) {
                    const size_t i = size_t(sc.z0 + z) * water::kFine + size_t(sc.x0 + x), q = size_t(z) * kRegion + x;
                    dd = std::max(dd, double(std::abs(s.depth[i] - r[q * 2 + 1])));
                    vol += s.depth[i] * 0.0625;
                    vol_ref += r[q * 2 + 1] * 0.0625;
                    const float* f = r + kStateFloats + q * 4;
                    const auto& h = s.flux[i];
                    df = std::max({df, double(std::abs(h.x - f[0])), double(std::abs(h.y - f[1])), double(std::abs(h.z - f[2])),
                                   double(std::abs(h.w - f[3]))});
                }
            for (int z = 0; z < kRegion / 2; ++z)
                for (int x = 0; x < kRegion / 2; ++x) {
                    const auto& h = s.summary[size_t(sc.z0 / 2 + z) * water::kCoarse + size_t(sc.x0 / 2 + x)];
                    const float* f = r + kStateFloats + kFluxFloats + (size_t(z) * (kRegion / 2) + x) * 4;
                    ds = std::max(ds, double(std::abs(h.x - f[0])));
                    if (h.x > 0.05f) ds = std::max({ds, double(std::abs(h.y - f[1])) * 0.1, double(std::abs(h.z - f[2])) * 0.1});
                }
            std::printf("  tick %3d %-8s  depth %.2e m  flux %.2e m3/s  summary %.2e  volume %.4f vs %.4f m3\n", t, sc.name, dd, df, ds,
                        vol, vol_ref);
            // The GPU's pow, division and the beds' float sums round a little differently from WebGL's:
            // measured differences are listed in docs/NATIVE_PHASE3.md; the bound leaves room for hardware.
            const double tol = 1e-4;
            CHECK(dd < tol, "{} tick {}: depth differs by {}", sc.name, t, dd);
            CHECK(df < tol, "{} tick {}: flux differs by {}", sc.name, t, df);
            CHECK(ds < tol, "{} tick {}: summary differs by {}", sc.name, t, ds);
            CHECK(std::abs(vol - vol_ref) < 1e-3 * std::max(1.0, vol_ref), "{} tick {}: volume {} vs {}", sc.name, t, vol, vol_ref);
        }
        ++snap;
    }
    std::printf("  layouts: tiled in place and ping-pong identical at %zu of %zu snapshots (whole grid: depth, wet, flux, summary)\n",
                kSnaps.size() - size_t(layout_diffs), kSnaps.size());
    std::printf("  bands read back: %d; both layouts' ticks (2 steps + summary each) %.2f ms on this adapter\n", bands, tick_ms);
    CHECK(bands >= 100, "bands read back: {}", bands);
    // The wet map: the wettest of each coarse cell's four fine cells, as a byte.
    water.record_wet(MUST(ring.begin(*dev)));
    MUST(ring.end(*dev));
    MUST(water.download(*dev, ring, s));
    int wet_bad = 0;
    for (uint32_t B = 0; B < water::kCoarse; B += 7)
        for (uint32_t A = 0; A < water::kCoarse; A += 3) {
            float w = 0;
            for (int k = 0; k < 4; ++k) w = std::max(w, s.wet[size_t(2 * B + (k >> 1)) * water::kFine + 2 * A + (k & 1)]);
            wet_bad += s.wet_map[size_t(B) * water::kCoarse + A] != uint8_t(std::lround(std::clamp(w, 0.f, 1.f) * 255.f));
        }
    CHECK(wet_bad == 0, "wet map: {} cells differ", wet_bad);
    const HRESULT removed = dev->removed_reason();
    CHECK(removed == S_OK, "device removed: 0x{:08X}", static_cast<unsigned>(removed));
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
