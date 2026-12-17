// The slumping test scenes, exactly as tests/reference/make_slump_reference.ts builds them in the
// browser's code: a fresh ground (soil 10 m on rock at -10 m), an edit round a centre vertex, the
// changed vertices marked, row-major. Shared by the tests and the benchmark.
#pragma once

#include "terrain/ground.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <cstdlib>
#include <string_view>

namespace scenes {

struct Scene {
    const char* name;
    uint32_t cx, cz;
    const char* what;
};
inline constexpr std::array<Scene, 5> kScenes{{
    {"dump", 1007, 1013, "a column of loose soil, 4 m high, 1 m radius, on flat ground"},
    {"pit", 640, 1400, "a pit 3 m deep, 4 m square, dug into compact soil"},
    {"slope", 1500, 500, "the column on ground sloping 1 in 5 down towards -x"},
    {"mud", 300, 300, "the column half under water (x below the centre)"},
    {"ridge", 1800, 1800, "a loose ridge 2 m high, 1 m wide, 12 m long, diagonal"},
}};
inline constexpr int kEdit = 64;  // half-width of the edited square, vertices

/// Builds scene `s` on `g` (which must be fresh) and calls mark(ix, iz) for every changed vertex.
template <class Mark>
void build(const Scene& s, terrain::Ground& g, Mark&& mark) {
    std::fill(g.rock.begin(), g.rock.end(), -10.f);
    std::fill(g.soil.begin(), g.soil.end(), 10.f);
    std::fill(g.loose.begin(), g.loose.end(), 0.f);
    std::fill(g.disturbed.begin(), g.disturbed.end(), uint8_t(0));
    std::fill(g.fresh.begin(), g.fresh.end(), 0.f);
    g.submerged.clear();
    const std::string_view name = s.name;
    if (name == "mud") {
        g.submerged.assign(g.rock.size(), 0);
        for (uint32_t iz = 0; iz < g.v; ++iz)
            for (uint32_t ix = 0; ix < s.cx; ++ix) g.submerged[g.index(ix, iz)] = 1;
    }
    const int cx = int(s.cx), cz = int(s.cz);
    for (int iz = cz - kEdit; iz <= cz + kEdit; ++iz)
        for (int ix = cx - kEdit; ix <= cx + kEdit; ++ix) {
            const size_t i = g.index(uint32_t(ix), uint32_t(iz));
            const double dx = (ix - cx) * 0.25, dz = (iz - cz) * 0.25;
            bool changed = false;
            if (name == "dump" || name == "mud") {
                if (std::sqrt(dx * dx + dz * dz) <= 1) { g.loose[i] = 4; changed = true; }
            } else if (name == "pit") {
                if (std::abs(ix - cx) <= 8 && std::abs(iz - cz) <= 8) { g.soil[i] = float(double(g.soil[i]) - 3); changed = true; }
            } else if (name == "slope") {
                const double ax = std::abs(dx), f = ax <= 8 ? dx : (dx < 0 ? -1 : 1) * (16 - ax);
                g.soil[i] = float(10 + 0.2 * f);
                if (std::sqrt(dx * dx + dz * dz) <= 1) g.loose[i] = 4;
                changed = true;
            } else if (name == "ridge") {
                const double sqrt2 = 0x1.6a09e667f3bcdp+0;
                const double u = ((ix - cx) + (iz - cz)) * 0.25 / sqrt2, w = ((ix - cx) - (iz - cz)) * 0.25 / sqrt2;
                if (std::abs(u) <= 6 && std::abs(w) <= 0.5) { g.loose[i] = 2; changed = true; }
            }
            if (changed) mark(uint32_t(ix), uint32_t(iz));
        }
}

}  // namespace scenes
