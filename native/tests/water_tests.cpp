// The CPU mirror of the browser's GPU water (water::WaterMirror) against the browser itself
// (data/water_ref.f32, made by tests/reference/make_water_reference.ts in headless Chromium), and the
// physics it must keep: volume, a lake at rest staying at rest, the river reaching its outflow.
//
// The browser runs in WebGL's single precision on a GPU (or its software stand-in), whose compiler may
// reorder and fuse operations: the comparison is to a tolerance (1e-5), not bit for bit.
#include "water/water_mirror.hpp"
#include "water_scenes.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <format>
#include <fstream>
#include <string>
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

std::vector<float> load(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return {};
    std::vector<float> v(size_t(f.tellg()) / 4);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * 4));
    return v;
}

struct Diff {
    double depth = 0, flux = 0, summary = 0, volume_ref = 0, volume = 0;
};

// One scene's snapshot of the mirror against the reference floats at `r`.
Diff compare(const water::WaterMirror& m, const wscenes::Scene& s, const float* r) {
    using namespace wscenes;
    Diff d;
    for (int z = 0; z < kRegion; ++z)
        for (int x = 0; x < kRegion; ++x) {
            const size_t i = m.fi(uint32_t(s.x0 + x), uint32_t(s.z0 + z)), k = size_t(z) * kRegion + x;
            d.depth = std::max(d.depth, double(std::abs(m.depth(i) - r[k * 2 + 1])));
            d.volume += m.depth(i) * 0.0625;
            d.volume_ref += r[k * 2 + 1] * 0.0625;
            const float* f = r + kStateFloats + k * 4;
            const auto& g = m.flux(i);
            d.flux = std::max({d.flux, double(std::abs(g.x - f[0])), double(std::abs(g.y - f[1])), double(std::abs(g.z - f[2])),
                               double(std::abs(g.w - f[3]))});
        }
    for (int z = 0; z < kRegion / 2; ++z)
        for (int x = 0; x < kRegion / 2; ++x) {
            const auto& g = m.summary(size_t(s.z0 / 2 + z) * water::kCoarse + size_t(s.x0 / 2 + x));
            const float* f = r + kStateFloats + kFluxFloats + (size_t(z) * (kRegion / 2) + x) * 4;
            // Flow and falls only where there is water to speak of.
            d.summary = std::max(d.summary, double(std::abs(g.x - f[0])));
            if (g.x > 0.05f) d.summary = std::max({d.summary, double(std::abs(g.y - f[1])) * 0.1, double(std::abs(g.z - f[2])) * 0.1});
        }
    return d;
}
}  // namespace

int main(int argc, char** argv) {
    using namespace wscenes;
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    const auto ref = load(data + "/water_ref.f32");
    CHECK(ref.size() == kSnaps.size() * kScenes.size() * kPerScene, "reference size {}", ref.size());
    if (ref.size() != kSnaps.size() * kScenes.size() * kPerScene) return 1;
    std::printf("[CPU mirror against the browser's WebGL water]\n");
    terrain::Ground g;
    build_ground(g, false);
    water::WaterMirror m(g, coarse());
    size_t snap = 0;
    for (int t = 1; t <= kSnaps.back(); ++t) {
        if (t == kDigTick + 1) {
            build_ground(g, true);
            int x0, z0, x1, z1;
            dig_rect(x0, z0, x1, z1);
            m.surface_changed(g, x0, z0, x1, z1);
        }
        const auto p = pushes(t);
        m.tick(p);
        if (t != kSnaps[snap]) continue;
        for (size_t k = 0; k < kScenes.size(); ++k) {
            const auto& s = kScenes[k];
            const auto d = compare(m, s, ref.data() + (snap * kScenes.size() + k) * kPerScene);
            std::printf("  tick %3d %-8s  depth %.2e m  flux %.2e m3/s  summary %.2e  volume %.4f vs %.4f m3\n", t, s.name, d.depth,
                        d.flux, d.summary, d.volume, d.volume_ref);
            // Measured: identical in three scenes, within 6e-7 in the lake and river (sin, pow and the
            // bed's rounding differ in the last bit). The bound leaves room for other compilers.
            const double tol = 1e-5;
            CHECK(d.depth < tol, "{} tick {}: depth differs by {}", s.name, t, d.depth);
            CHECK(d.flux < tol, "{} tick {}: flux differs by {}", s.name, t, d.flux);
            CHECK(d.summary < tol, "{} tick {}: summary differs by {}", s.name, t, d.summary);
            CHECK(std::abs(d.volume - d.volume_ref) < 1e-3 * std::max(1.0, d.volume_ref), "{} tick {}: volume {} vs {}", s.name, t,
                  d.volume, d.volume_ref);
        }
        // The physics, on the mirror itself.
        auto region = [&](int k, auto&& f) {
            const auto& s = kScenes[size_t(k)];
            for (int z = 0; z < kRegion; ++z)
                for (int x = 0; x < kRegion; ++x) f(x, z, m.fi(uint32_t(s.x0 + x), uint32_t(s.z0 + z)));
        };
        float lake_flux = 0, beyond_wall = 0, river_front = 0;
        region(1, [&](int, int, size_t i) { const auto& f = m.flux(i); lake_flux = std::max({lake_flux, f.x, f.y, f.z, f.w}); });
        region(4, [&](int x, int, size_t i) { if (x > 70) beyond_wall += m.depth(i) * 0.0625f; });
        region(2, [&](int x, int, size_t i) { if (m.depth(i) > 0.01f) river_front = std::max(river_front, float(x)); });
        std::printf("  tick %3d physics: lake flow %.1e m3/s, river front at %.0f m, past the dig wall %.2f m3\n", t, lake_flux,
                    river_front * 0.25f, beyond_wall);
        CHECK(lake_flux == 0, "a lake at rest must not flow ({})", lake_flux);
        CHECK(t <= kDigTick ? beyond_wall == 0 : t < 240 || beyond_wall > 1, "dig: {} m3 past the wall at tick {}", beyond_wall, t);
        if (t == 240) CHECK(river_front * 0.25f >= 12, "the river must run down its channel (front at {} m)", river_front * 0.25f);
        ++snap;
    }
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
