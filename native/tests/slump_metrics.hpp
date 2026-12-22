// Measures of a settled heap, for comparing slumping implementations (tests and benchmark).
#pragma once

#include "slump_scenes.hpp"
#include "terrain/ground.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

namespace scenes {

struct Metrics {
    double volume = 0;          // soil + loose in the scene's edited square, m^3
    double top = 0;             // highest surface (m above the flat ground)
    double radius = 0;          // radius of the area covered by more than 1 cm of loose soil (m)
    double flank_deg = 0;       // mean slope where loose soil is 5 cm or deeper, not at the top (deg)
    double steepest_deg = 0;    // steepest loose slope to a neighbour (deg)
    double cx = 0, cz = 0;      // centre of mass of the loose soil, relative to the scene centre (m)
    double reach[4] = {};       // loose soil's reach along +x, -x, +z, -z from the centre (m)
    uint32_t unstable = 0;      // pairs still over the start angle (or wall failure): 0 when settled
    double wet_flank_deg = 0;   // flank_deg and steepest_deg where the ground is under water (mud's angles)
    double wet_steepest_deg = 0;
};

inline Metrics measure(const Scene& s, const terrain::Ground& g) {
    using namespace terrain;
    Metrics m;
    const int cx = int(s.cx), cz = int(s.cz), E = kEdit + 8;
    double mass = 0, flank = 0, wet_flank = 0;
    uint32_t covered = 0, flank_n = 0, wet_n = 0;
    double top_h = -1e9;
    for (int iz = cz - E; iz <= cz + E; ++iz)
        for (int ix = cx - E; ix <= cx + E; ++ix) {
            const size_t i = g.index(uint32_t(ix), uint32_t(iz));
            top_h = std::max(top_h, g.height(i));
        }
    for (int iz = cz - E; iz <= cz + E; ++iz)
        for (int ix = cx - E; ix <= cx + E; ++ix) {
            const size_t i = g.index(uint32_t(ix), uint32_t(iz));
            const double l = g.loose[i];
            m.volume += (double(g.soil[i]) - 10 + l) * kCell * kCell;
            if (l > 0.01) ++covered;
            mass += l;
            m.cx += l * (ix - cx) * kCell;
            m.cz += l * (iz - cz) * kCell;
            const double h = g.height(i);
            const double gx = (g.height(i + 1) - g.height(i - 1)) / (2 * kCell);
            const double gz = (g.height(i + g.v) - g.height(i - g.v)) / (2 * kCell);
            const bool wet = !g.submerged.empty() && g.submerged[i];
            if (l >= 0.05 && h < top_h - 0.05) {
                const double a = std::atan(std::hypot(gx, gz)) * 180 / 3.14159265358979323846;
                flank += a;
                ++flank_n;
                if (wet) { wet_flank += a; ++wet_n; }
            }
            for (int d = 0; d < 8; ++d) {
                const size_t j = g.index(uint32_t(ix + kNX[d]), uint32_t(iz + kNZ[d]));
                const double dist = kND[d] * kCell, diff = h - g.height(j);
                if (diff <= 0) continue;
                const bool mud = !g.submerged.empty() && g.submerged[i];
                if (l > 0) {
                    m.steepest_deg = std::max(m.steepest_deg, std::atan(diff / dist) * 180 / 3.14159265358979323846);
                    if (mud) m.wet_steepest_deg = std::max(m.wet_steepest_deg, std::atan(diff / dist) * 180 / 3.14159265358979323846);
                    if (diff - (mud ? kTanMud : kTanLoose) * dist > kThreshold) { ++m.unstable; continue; }
                }
                if (diff - kTanCompact * dist > kThreshold && g.soil[i] > 0) ++m.unstable;
            }
        }
    m.top = top_h;
    m.radius = std::sqrt(covered * kCell * kCell / 3.14159265358979323846);
    m.flank_deg = flank_n ? flank / flank_n : 0;
    m.wet_flank_deg = wet_n ? wet_flank / wet_n : 0;
    if (mass > 0) { m.cx /= mass; m.cz /= mass; }
    const int dx[4] = {1, -1, 0, 0}, dz[4] = {0, 0, 1, -1};
    for (int k = 0; k < 4; ++k)
        for (int t = 0; t <= E; ++t)
            if (g.loose[g.index(uint32_t(cx + dx[k] * t), uint32_t(cz + dz[k] * t))] > 0.01) m.reach[k] = t * kCell;
    return m;
}

/// The angles of repose (the correctness suite, docs/NATIVE_PHASE7.md): once settled, dry loose soil rests
/// between its stop and start angles (34 and 38 degrees: the heap's flanks), never steeper than the start
/// angle (plus the 2 mm threshold over a cell); mud (loose soil under water) the same with 11 and 14 degrees.
/// Returns what is wrong, empty when nothing is.
inline std::string repose_fault(const Scene& s, const Metrics& m) {
    const std::string_view name = s.name;
    char buf[160] = {};
    if (name != "pit" && m.steepest_deg > 38.5)
        std::snprintf(buf, sizeof buf, "dry soil steeper than its start angle: %.2f deg", m.steepest_deg);
    else if ((name == "dump" || name == "ridge") && (m.flank_deg < 34 || m.flank_deg > 38.5))
        std::snprintf(buf, sizeof buf, "dry heap's flanks at %.2f deg, not between 34 and 38", m.flank_deg);
    else if (name == "mud" && m.wet_steepest_deg > 14.6)
        std::snprintf(buf, sizeof buf, "mud steeper than its start angle: %.2f deg", m.wet_steepest_deg);
    else if (name == "mud" && (m.wet_flank_deg < 9 || m.wet_flank_deg > 16))
        std::snprintf(buf, sizeof buf, "mud's flanks at %.2f deg, not near 11 to 14", m.wet_flank_deg);
    return buf;
}

}  // namespace scenes
