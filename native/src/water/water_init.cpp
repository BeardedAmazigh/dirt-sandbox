#include "water/water_init.hpp"

#include "terrain/js_math.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace water {
namespace {
constexpr int S = int(kCoarse), N = int(kFine), V = N + 1;
constexpr double WC = 2 * kCellD, HALF = kHalf, G = kG, MANNING = 0.035, RIVER_SPEED = 0.9;
}  // namespace

Coarse initial_water(const std::function<double(size_t)>& height) {
    Coarse c;
    const size_t n = size_t(S) * S;
    std::fill(c.rough.begin(), c.rough.end(), float(G * MANNING * MANNING));
    // Beds: the terrain under each cell, weighted towards its centre (WaterSim.bedOf).
    for (int b = 0; b < S; ++b)
        for (int a = 0; a < S; ++a) {
            const int cx = 2 * a + 1, cz = 2 * b + 1;
            double s = 0;
            for (int dz = -1; dz <= 1; ++dz)
                for (int dx = -1; dx <= 1; ++dx) {
                    const double w = (dx ? 1 : 2) * (dz ? 1 : 2);
                    const int ix = std::min(N, std::max(0, cx + dx)), iz = std::min(N, std::max(0, cz + dz));
                    s += w * height(size_t(iz) * V + size_t(ix));
                }
            c.bed[size_t(b) * S + size_t(a)] = float(s / 16);
        }
    auto centre = [](int k) { return (k + 0.5) * WC - HALF; };

    // The river's channel, at its design level.
    std::vector<float> lvl(n, kNone);
    for (int b = 0; b < S; ++b)
        for (int a = 0; a < S; ++a) {
            const size_t i = size_t(b) * S + size_t(a);
            const auto r = mapgen::river_at(centre(a), centre(b));
            const double d = std::fabs(r.sd);
            if (d < r.half_w + 3.5 && r.level > double(c.bed[i]) + 0.005) lvl[i] = float(r.level);
        }
    // Ground beside the channel lying below the river (hollows of the shore) fills with it.
    std::vector<int> queue;
    for (size_t i = 0; i < n; ++i)
        if (lvl[i] > kNone) queue.push_back(int(i));
    for (size_t q = 0; q < queue.size(); ++q) {
        const int i = queue[q], a = i % S, b = i / S;
        const float lv = lvl[size_t(i)];
        const int js[4] = {a > 0 ? i - 1 : -1, a < S - 1 ? i + 1 : -1, b > 0 ? i - S : -1, b < S - 1 ? i + S : -1};
        for (const int j : js) {
            if (j < 0 || lvl[size_t(j)] > kNone || c.bed[size_t(j)] >= lv) continue;
            const auto r = mapgen::river_at(centre(j % S), centre(j / S));
            if (std::fabs(r.sd) > r.half_w + 8) continue;
            lvl[size_t(j)] = lv;
            queue.push_back(j);
        }
    }
    for (size_t i = 0; i < n; ++i) {
        if (lvl[i] == kNone) continue;
        const int a = int(i % S), b = int(i / S);
        const double d = double(lvl[i]) - double(c.bed[i]);
        c.depth[i] = float(d);
        if (a <= 1) c.river[i] = lvl[i];               // inflow: held at the design level
        else if (a >= S - 2) c.out_level[i] = lvl[i];  // outflow: spills away above the design level
        // Current along the falling design level; roughness so the river runs at RIVER_SPEED.
        const double x = centre(a), z = centre(b);
        const double gx = (mapgen::river_at(x + 2, z).level - mapgen::river_at(x - 2, z).level) / 4;
        const double gz = (mapgen::river_at(x, z + 2).level - mapgen::river_at(x, z - 2).level) / 4;
        const double sl = js::hypot({gx, gz});
        const double m = std::fmin(0.25, std::fmax(0.012, std::pow(std::fmax(d, 0.3), 2.0 / 3) * std::sqrt(sl) / RIVER_SPEED));
        c.rough[i] = float(G * m * m);
        if (d > 0.05) {
            const double sx = mapgen::river_at(x + 1, z).sd - mapgen::river_at(x - 1, z).sd;
            const double sz = mapgen::river_at(x, z + 1).sd - mapgen::river_at(x, z - 1).sd;
            double tx = sz, tz = -sx;
            if (tx < 0) { tx = -tx; tz = -tz; }
            double tl = js::hypot({tx, tz});
            if (tl == 0 || std::isnan(tl)) tl = 1;
            const double v = 0.55 * std::fmin(1, d / 0.6);
            const double vx = tx / tl * v, vz = tz / tl * v, q = d * WC;
            c.fxp[i] = float(std::fmax(0, vx) * q);
            c.fxn[i] = float(std::fmax(0, -vx) * q);
            c.fzp[i] = float(std::fmax(0, vz) * q);
            c.fzn[i] = float(std::fmax(0, -vz) * q);
        }
    }
    // The lake starts full and still; springs in its middle hold it at its level.
    for (int b = 0; b < S; ++b)
        for (int a = 0; a < S; ++a) {
            const size_t i = size_t(b) * S + size_t(a);
            const auto L = mapgen::lake_at(centre(a), centre(b));
            if (L.d > 1.3 || L.level <= double(c.bed[i]) + 0.005 || c.depth[i] > 0) continue;
            c.depth[i] = float(L.level - double(c.bed[i]));
            // The game's lake is fed by a waterfall and never falls, however wide the canal cut out of it: held out to near
            // its shore, where the browser's has only its springs.
            if (L.d < (mapgen::highland() ? 0.8 : 0.25)) c.river[i] = float(L.level);
        }
    return c;
}

}  // namespace water
