// The trees: where the browser's Forest constructor (src/trees.ts) puts them, line for line and bit for
// bit (doubles in JavaScript's order, noise.ts's rng), on the map as it stands before any play. See
// tests/forest_tests.cpp. Only the placement: the colliders, felling and wood chips come with the
// machines (later Phase 6 steps).
#pragma once

#include "terrain/js_math.hpp"
#include "terrain/mapgen.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace scenery {

/// noise.ts rng: mulberry32.
struct Rng {
    uint32_t a;
    explicit Rng(uint32_t seed) : a(seed) {}
    double operator()() {
        a += 0x6d2b79f5u;
        uint32_t t = a;
        t = (t ^ (t >> 15)) * (t | 1u);
        t ^= t + (t ^ (t >> 7)) * (t | 61u);
        return double(t ^ (t >> 14)) / 4294967296.0;
    }
};

enum Species : uint8_t { Pine = 0, Broad = 1, Birch = 2 };
constexpr int kVariants = 3;
constexpr const char* kSpeciesName[3] = {"pine", "broad", "birch"};
/// The instance tints (trees.ts), three.js linear values of '#ffffff', '#e3efd2', ... (sRGB to linear).
constexpr std::array<uint32_t, 8> kTintHex = {0xffffff, 0xe3efd2, 0xf6f3d8, 0xd3e4cc, 0xfff3d6, 0xe9f5e0, 0xf0e6c8, 0xcfdcc6};

struct Tree {
    double x, z, base, yaw, s;
    uint8_t species, variant, tint;
    bool in_map;  // on the playable map (else scenery beyond the mountains)
};

/// The Forest constructor's trees. `t` is the map's terrain before any play (height_at, rock_at).
template <class T>
std::vector<Tree> place_trees(const T& t) {
    using namespace mapgen;
    constexpr double PI = 3.141592653589793;
    std::vector<Tree> trees;
    Rng r(42);
    auto add = [&](double x, double z, bool in_map) {
        const double surf = in_map ? t.height_at(x, z) : surface_at(x, z);
        const double e = 1.2;
        const double sl = in_map
            ? js::hypot({t.height_at(x + e, z) - t.height_at(x - e, z), t.height_at(x, z + e) - t.height_at(x, z - e)}) / (2 * e)
            : js::hypot({surface_at(x + e, z) - surface_at(x - e, z), surface_at(x, z + e) - surface_at(x, z - e)}) / (2 * e);
        if (!fertile(x, z, surf, sl)) return;
        if (in_map && t.rock_at(x, z) > surf - 0.25) return;  // roots need soil
        const double riv = std::fabs(river_at(x, z).sd);
        const double pPine = js::clamp(0.35 + (surf - 4) * 0.04 + fbm(x * 0.01 + 7, z * 0.01, 2) * 0.5, 0.05, 0.95);
        const double pBirch = riv < 30 ? 0.45 : 0.12;
        const double u = r();
        const double heath = heath_at(x, z), old = old_forest_at(x, z);
        int species;
        if (heath > 0.4) species = 0;
        else if (u < pBirch * (1 - old)) species = 2;
        else species = r() < pPine * (1 - 0.4 * old) ? 0 : 1;
        // JavaScript evaluates left to right: the 0.55 draw, then the 0.3 one.
        const double a = (species == 2 ? 0.8 : 0.75) + r() * 0.55;
        const double s = a + old * (0.25 + r() * 0.3);
        Tree tr;
        tr.x = x;
        tr.z = z;
        tr.base = surf;
        tr.yaw = r() * PI * 2;
        tr.s = s;
        tr.species = uint8_t(species);
        tr.variant = uint8_t(std::floor(r() * kVariants));
        tr.tint = uint8_t(std::floor(r() * double(kTintHex.size())));
        tr.in_map = std::fabs(x) < MAP_HALF + 4 && std::fabs(z) < MAP_HALF + 4;
        trees.push_back(tr);
    };
    for (double gz = -MAP_HALF + 2; gz < MAP_HALF - 2; gz += 3.6) {
        for (double gx = -MAP_HALF + 2; gx < MAP_HALF - 2; gx += 3.6) {
            const double x = gx + (r() - 0.5) * 3.2;
            const double z = gz + (r() - 0.5) * 3.2;
            if (js::hypot({x - 4, z - 6}) < 30) continue;  // keep the start site clear
            const double old = old_forest_at(x, z), heath = heath_at(x, z);
            const double dens = fbm(x * 0.018 + 9, z * 0.018 - 4, 3) + old * 0.8 - heath * 0.6;
            if (dens > 0.1 ? r() < 0.55 + old * 0.3 : r() < 0.015 * (1 - heath * 0.5)) add(x, z, true);
        }
    }
    for (int i = 0; i < 9000; ++i) {
        const double x = (r() * 2 - 1) * 700;
        const double z = (r() * 2 - 1) * 700;
        if (std::fabs(x) < MAP_HALF + 4 && std::fabs(z) < MAP_HALF + 4) continue;
        if (fbm(x * 0.012 + 9, z * 0.012 - 4, 3) < -0.05) continue;
        add(x, z, false);
    }
    return trees;
}

/// The tree tiers of Forest.relod (trees.ts): 0 detailed with shadows (within 48 m of the view), 1
/// detailed (80 m), 2 distant (160 m), 3 the coarsest.
inline int tree_tier(const Tree& t, double vx, double vz, double shadow_reach = 48) {
    const double d = js::hypot({t.x - vx, t.z - vz});
    return d < shadow_reach ? 0 : d < 80 ? 1 : d < 160 ? 2 : 3;
}

}  // namespace scenery
