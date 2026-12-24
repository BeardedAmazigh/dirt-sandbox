// The lake's level on the game's map: the waterfall feeds it, so a canal cut wide open to the river must not lower it, nor
// must the water rise while nothing is open. The canal follows the mission's suggested route, 5 m wide, its floor a metre
// under the lake and falling a metre in five: it drains harder than any canal to the river can. The water runs in the CPU
// mirror of the GPU's (water::WaterMirror). Options: seconds; --springs: only the browser's springs feed the lake.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "app/mission.hpp"
#include "terrain/mapgen.hpp"
#include "water/water_init.hpp"
#include "water/water_mirror.hpp"

int main(int argc, char** argv) {
    const int seconds = argc > 1 ? std::atoi(argv[1]) : 12;
    const bool springs = argc > 2 && std::string(argv[2]) == "--springs";
    mapgen::use_highland(true);
    mission::Mission m;
    int failures = 0;
    auto check = [&](bool ok, const char* what, double v) {
        if (!ok) ++failures;
        std::printf("  %s  %-70s %.4f\n", ok ? "ok  " : "FAIL", what, v);
    };
    terrain::Ground g;
    for (uint32_t z = 0; z < g.v; ++z)
        for (uint32_t x = 0; x < g.v; ++x) g.rock[g.index(x, z)] = float(mapgen::surface_at(x * 0.25 - 256, z * 0.25 - 256));
    auto start = water::initial_water([&](size_t i) { return g.height(i); });
    const double level = m.lake_level();
    if (springs)
        for (size_t i = 0; i < start.river.size(); ++i) {
            const int a = int(i % water::kCoarse), b = int(i / water::kCoarse);
            if (const auto L = mapgen::lake_at((a + 0.5) * 0.5 - 256, (b + 0.5) * 0.5 - 256); L.d >= 0.25 && L.d < 0.9) start.river[i] = water::kNone;
        }
    // The canal.
    const auto& r = m.route();
    const double from = level - 1.0;
    double along = 0;
    std::pair<double, double> gauge{};  // ten metres down it
    for (size_t k = 0; k + 1 < r.size(); ++k) {
        const auto [x0, z0] = r[k];
        const auto [x1, z1] = r[k + 1];
        const double L = std::max(1e-6, std::hypot(x1 - x0, z1 - z0));
        for (int b = std::max(0, int((std::min(z0, z1) + 252) * 4)); b < std::min(2049, int((std::max(z0, z1) + 260) * 4)); ++b)
            for (int a = std::max(0, int((std::min(x0, x1) + 252) * 4)); a < std::min(2049, int((std::max(x0, x1) + 260) * 4)); ++a) {
                const double px = a * 0.25 - 256 - x0, pz = b * 0.25 - 256 - z0;
                const double t = std::clamp((px * (x1 - x0) + pz * (z1 - z0)) / (L * L), 0.0, 1.0);
                if (std::hypot(px - t * (x1 - x0), pz - t * (z1 - z0)) > 2.5) continue;
                float& h = g.rock[g.index(uint32_t(a), uint32_t(b))];
                h = std::min(h, float(from - (along + t * L) * 0.2));
            }
        if (along < 10) gauge = r[k + 1];
        along += L;
        if (along > 40) break;
    }
    water::WaterMirror w(g, start);
    // How far the lake's surface stands from its level: the mean, and the worst away from the canal's mouth.
    auto measure = [&](double& mean, double& low, double& high) {
        double sum = 0;
        int n = 0;
        low = high = 0;
        for (uint32_t b = 2; b < water::kFine; b += 4)
            for (uint32_t a = 2; a < water::kFine; a += 4) {
                const double x = (a + 0.5) * 0.25 - 256, z = (b + 0.5) * 0.25 - 256;
                if (mapgen::lake_at(x, z).d > 0.98 || std::hypot(x - r.front().first, z - r.front().second) < 25) continue;
                const size_t i = w.fi(a, b);
                if (w.depth(i) < 0.2f) continue;
                const double off = double(w.bed(i)) + double(w.depth(i)) - level;
                sum += off;
                ++n;
                low = std::min(low, off);
                high = std::max(high, off);
            }
        mean = sum / std::max(1, n);
    };
    double mean = 0, low = 0, high = 0, ran = 0;
    for (int t = 0; t < seconds * 30; ++t) {
        w.tick({});
        if (t % 120 == 119) {
            measure(mean, low, high);
            const auto [cx, cz] = gauge;
            double deep = 0;
            for (double u = -4; u <= 4; u += 0.25)
                deep = std::max({deep, double(w.depth(w.fi(uint32_t((cx + u + 256) * 4), uint32_t((cz + 256) * 4)))), double(w.depth(w.fi(uint32_t((cx + 256) * 4), uint32_t((cz + u + 256) * 4))))});
            ran = std::max(ran, deep);
            std::printf("    %3d s: lake %+.4f m (from %+.3f to %+.3f), canal ten metres down %.2f m deep\n", (t + 1) / 30, mean, low, high, deep);
        }
    }
    check(ran > 0.1, "water runs down the open canal (m deep, 10 m from the lake)", ran);
    check(std::fabs(mean) < 0.01, "the lake keeps its level (m, mean)", mean);
    check(low > -0.05 && high < 0.05, "everywhere but at the canal's mouth (m, the lowest)", low);
    std::printf(failures ? "lake level: %d FAILED\n" : "lake level: all passed\n", failures);
    return failures ? 1 : 0;
}
