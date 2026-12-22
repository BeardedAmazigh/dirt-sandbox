// The water test scenes, built exactly as tests/reference/make_water_reference.ts builds them for the
// browser's WaterGpu: five walled 128 x 128 fine-cell regions on a 10 m high map, run 240 ticks with
// snapshots of each region. Shared by the CPU mirror test, the GPU test and the benchmark.
#pragma once

#include "terrain/ground.hpp"
#include "water/water_common.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace wscenes {

constexpr int kRegion = 128;
struct Scene {
    const char* name;
    int x0, z0;
    const char* what;
};
inline constexpr std::array<Scene, 5> kScenes{{
    {"dambreak", 200, 200, "1 m of water released into a flat dry basin"},
    {"lake", 500, 200, "a lake 2 m deep over a bumpy bed, at rest"},
    {"river", 800, 200, "a river inflow down a 2% channel to an outflow"},
    {"push", 200, 500, "two machine wheels dragging a 1 m deep lake"},
    {"dig", 500, 500, "1.5 m of water behind a wall; a trench is cut through it at tick 61"},
}};
inline constexpr std::array<int, 5> kSnaps{1, 10, 60, 120, 240};
constexpr int kDigTick = 60;
/// Floats per scene per snapshot in the reference file: state (wet, depth), flux (4), summary (4).
constexpr size_t kStateFloats = size_t(kRegion) * kRegion * 2, kFluxFloats = size_t(kRegion) * kRegion * 4,
                 kSummaryFloats = size_t(kRegion / 2) * (kRegion / 2) * 4;
constexpr size_t kPerScene = kStateFloats + kFluxFloats + kSummaryFloats;

inline double vertex_height(int x, int z, bool dug) {
    for (const auto& s : kScenes) {
        const int u = x - s.x0, w = z - s.z0;
        if (u < 4 || w < 4 || u > kRegion - 4 || w > kRegion - 4) continue;
        const std::string_view n = s.name;
        if (n == "dambreak" || n == "push") return 0;
        if (n == "lake") return 0.6 + 0.5 * std::sin(u * 0.2) * std::cos(w * 0.15);
        if (n == "river") return w >= 44 && w <= 84 ? 3 - 0.005 * u : 10;
        if (n == "dig") return (u >= 60 && u <= 68 && !(dug && w >= 50 && w <= 78)) ? 3 : 0;
    }
    return 10;
}

/// The ground: heights in `rock`, no soil (the water only sees the surface).
inline void build_ground(terrain::Ground& g, bool dug) {
    std::fill(g.soil.begin(), g.soil.end(), 0.f);
    std::fill(g.loose.begin(), g.loose.end(), 0.f);
    for (uint32_t z = 0; z < g.v; ++z)
        for (uint32_t x = 0; x < g.v; ++x) g.rock[g.index(x, z)] = float(vertex_height(int(x), int(z), dug));
}

/// The dig: the vertex rectangle that changes at tick kDigTick + 1.
inline void dig_rect(int& x0, int& z0, int& x1, int& z1) {
    const auto& s = kScenes[4];
    x0 = s.x0 + 60; z0 = s.z0 + 50; x1 = s.x0 + 68; z1 = s.z0 + 78;
}

inline water::Coarse coarse() {
    using namespace water;
    Coarse c;
    for (const auto& s : kScenes) {
        const std::string_view n = s.name;
        for (int B = s.z0 >> 1; B < (s.z0 + kRegion) >> 1; ++B)
            for (int A = s.x0 >> 1; A < (s.x0 + kRegion) >> 1; ++A) {
                const size_t j = size_t(B) * kCoarse + A;
                const int u = 2 * A - s.x0, w = 2 * B - s.z0;
                if (!(u >= 4 && w >= 4 && u + 1 < kRegion - 4 && w + 1 < kRegion - 4)) continue;
                if (n == "dambreak") { if (u + 1 < 64) { c.bed[j] = 0; c.depth[j] = 1; } }
                else if (n == "lake") { c.bed[j] = 0; c.depth[j] = 2; }
                else if (n == "push") { c.bed[j] = 0; c.depth[j] = 1; }
                else if (n == "dig") { if (u + 1 < 60) { c.bed[j] = 0; c.depth[j] = 1.5f; } }
                else if (n == "river" && w >= 44 && w + 1 < 84) {
                    const double bed = 3 - 0.005 * (u + 1);
                    c.rough[j] = 0.0088f;
                    if (u < 8) c.river[j] = float(bed + 0.5);
                    if (u + 1 >= 116) c.out_level[j] = float(bed + 0.05);
                }
            }
    }
    return c;
}

/// A push in world terms (metres, m/s), as the game would give it.
struct WorldPush {
    double x, z;
    float vx, vz, strength;
};
/// This tick's pushes (ticks counted from 1): two wheels crossing the push lake at 2 m/s.
inline std::vector<WorldPush> world_pushes(int tick) {
    std::vector<WorldPush> out;
    if (tick > 120) return out;
    const auto& s = kScenes[3];
    for (int dz : {-6, 6}) {
        const double a = s.x0 + 20 + tick * 0.6, b = s.z0 + 64 + dz;
        out.push_back({(a + 0.5) * 0.25 - water::kHalf, (b + 0.5) * 0.25 - water::kHalf, 2.f, 0.f, 0.5f});
    }
    return out;
}
/// The same as fine-cell pushes (as WaterGpu.push converts them).
inline std::vector<water::Push> pushes(int tick) {
    std::vector<water::Push> out;
    for (const auto& w : world_pushes(tick)) {
        water::Push p{};
        if (!water::push_cell(w.x, w.z, p.a, p.b)) continue;
        p.vx = w.vx;
        p.vz = w.vz;
        p.strength = w.strength;
        out.push_back(p);
    }
    return out;
}

}  // namespace wscenes
