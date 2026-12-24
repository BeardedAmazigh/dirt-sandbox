// The highland lake (mapgen::use_highland, docs/NATIVE_MISSION.md): the lake stands above the river, its water
// stays in its basin until a canal is cut, and the cheapest canal is real work. Measured on a 1 m grid of the
// final ground (surface_at). Options: --tune lift full end rim rim0 rim1 wall (try a shape), --dump FILE (the 1 m
// heights, float32), --classic (the browser's map, to compare dumps).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <queue>
#include <string>
#include <vector>

#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

namespace {
int checks = 0, failures = 0;
void check(bool ok, const char* what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
}
constexpr int G = 512;  // 1 m cells over the 512 m map
constexpr double X0 = -256 + 0.5;
double cx(int i) { return X0 + i; }
}  // namespace

int main(int argc, char** argv) {
    bool classic = false;
    std::string dump;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--classic") classic = true;
        else if (a == "--dump" && i + 1 < argc) dump = argv[++i];
        else if (a == "--tune" && i + 7 < argc) {
            double v[7];
            for (double& x : v) x = std::atof(argv[++i]);
            mapgen::tune_highland(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
        }
    }
    mapgen::use_highland(!classic);
    mapgen::init();

    std::vector<float> h(size_t(G) * G);
    std::vector<unsigned char> lake(h.size()), river(h.size());
    double level = 0;
    for (int b = 0; b < G; ++b)
        for (int a = 0; a < G; ++a) {
            const size_t i = size_t(b) * G + a;
            const double x = cx(a), z = cx(b);
            h[i] = float(mapgen::surface_at(x, z));
            const auto L = mapgen::lake_at(x, z);
            level = L.level;
            lake[i] = L.d < 0.9;
            const auto r = mapgen::river_at(x, z);
            river[i] = std::fabs(r.sd) < r.half_w;
        }
    if (!dump.empty()) std::ofstream(dump, std::ios::binary).write(reinterpret_cast<const char*>(h.data()), std::streamsize(h.size() * 4));

    double river_top = -1e9, river_low = 1e9;
    for (const auto& p : mapgen::river_path(-250, 250, 2)) { river_top = std::max(river_top, p.level); river_low = std::min(river_low, p.level); }
    std::printf("%s map: lake level %.2f m; river level %.2f to %.2f m\n", classic ? "browser" : "highland", level, river_low, river_top);

    // Lake water at its level: every cell it reaches through ground below the level.
    std::vector<unsigned char> wet(h.size());
    std::queue<int> q;
    for (size_t i = 0; i < h.size(); ++i) if (lake[i] && h[i] < level) { wet[i] = 1; q.push(int(i)); }
    bool reached_river = false, reached_edge = false;
    double far = 0;
    const int dx[4] = {1, -1, 0, 0}, dz[4] = {0, 0, 1, -1};
    while (!q.empty()) {
        const int i = q.front(); q.pop();
        const int a = i % G, b = i / G;
        far = std::max(far, mapgen::lake_at(cx(a), cx(b)).d);
        if (river[i]) reached_river = true;
        if (a == 0 || b == 0 || a == G - 1 || b == G - 1) reached_edge = true;
        for (int k = 0; k < 4; ++k) {
            const int na = a + dx[k], nb = b + dz[k];
            if (na < 0 || nb < 0 || na >= G || nb >= G) continue;
            const int j = nb * G + na;
            if (!wet[j] && h[j] < level) { wet[j] = 1; q.push(j); }
        }
    }
    std::printf("lake water at its level reaches lakeD %.2f; the river: %s; the map edge: %s\n", far, reached_river ? "yes" : "no", reached_edge ? "yes" : "no");

    // The cheapest canal: 3 m wide, its floor 0.5 m below the lake's level, from the lake to the river.
    const double W = 3, floor_ = level - 0.5;
    std::vector<double> cost(h.size(), 1e300);
    std::vector<int> from(h.size(), -1);
    using E = std::pair<double, int>;
    std::priority_queue<E, std::vector<E>, std::greater<E>> pq;
    for (size_t i = 0; i < h.size(); ++i) if (lake[i]) { cost[i] = 0; pq.push({0, int(i)}); }
    int end = -1;
    while (!pq.empty()) {
        const auto [c, i] = pq.top(); pq.pop();
        if (c > cost[i]) continue;
        if (river[i]) { end = i; break; }
        const int a = i % G, b = i / G;
        for (int k = 0; k < 4; ++k) {
            const int na = a + dx[k], nb = b + dz[k];
            if (na < 0 || nb < 0 || na >= G || nb >= G) continue;
            const int j = nb * G + na;
            const double nc = c + W * std::max(0.0, double(h[j]) - floor_) + 1e-3;
            if (nc < cost[j]) { cost[j] = nc; from[j] = i; pq.push({nc, j}); }
        }
    }
    double vol = 0, deepest = 0;
    int len = 0, cut = 0, sa = 0, sb = 0;
    for (int i = end; i >= 0; i = from[i]) {
        const double d = double(h[i]) - floor_;
        if (d > 0) { vol += W * d; ++cut; deepest = std::max(deepest, d); }
        ++len;
        sa = i % G; sb = i / G;
    }
    if (end >= 0)
        std::printf("cheapest canal: %d m long from (%.0f, %.0f) to (%.0f, %.0f), %d m of it cut, deepest %.2f m, %.0f m3 to dig\n", len, cx(sa), cx(sb),
                    cx(end % G), cx(end / G), cut, deepest, vol);

    if (!classic) {
        check(level > river_top + 2.5, "the lake stands at least 2.5 m above the river's highest level");
        check(!reached_river && !reached_edge, "until a canal is cut, the lake's water stays in its basin");
        check(end >= 0 && cut >= 60, "a canal needs at least 60 m of cutting");
        check(vol > 400 && vol < 6000, "the cheapest canal is 400 to 6000 m3 of digging");
        // Hard rock (mapgen build_map): bare on a good part of the steep ground with a ridge across any way a canal can take,
        // buried ever deeper beside it, never dug, only broken.
        terrain::Terrain t{terrain::PlainStore{mapgen::build_map()}};
        using T = terrain::Terrain;
        size_t rock = 0, steep = 0, steep_rock = 0, shallow = 0, level_ground = 0, made = 0, on_pad = 0, uneven = 0;
        int wall = -1;
        for (int iz = 4; iz < T::V - 4; ++iz)
            for (int ix = 4; ix < T::V - 4; ++ix) {
                const size_t i = t.index(ix, iz);
                const bool bare = t.soil(i) < 0.01f;
                const double s = std::hypot(t.height(i + 4) - t.height(i - 4), t.height(i + 4 * T::V) - t.height(i - 4 * T::V)) / 2;
                rock += bare;
                if (s > 0.8) { ++steep; steep_rock += bare; }
                if (s < 0.3) { ++level_ground; shallow += t.soil(i) < 5; }
                if (t.paved(i) && bare) ++made;
                if (bare && s > 1) wall = int(i);
                if (t.paved(i) == mapgen::PAVED_ASPHALT) {
                    ++on_pad;
                    if (std::fabs(t.height(i) - t.height(t.index(int(T::to_grid(56)), int(T::to_grid(24))))) > 0.08) ++uneven;
                }
            }
        std::printf("%.1f%% of the map is bare rock, %.0f%% of its steep ground; %.1f%% of the level ground has rock less than 5 m down; %zu of asphalt, %zu uneven\n",
                    100.0 * double(rock) / double(T::V) / T::V, 100.0 * double(steep_rock) / double(steep), 100.0 * double(shallow) / double(level_ground), on_pad, uneven);
        check(steep_rock > steep * 2 / 5 && steep_rock < steep * 17 / 20, "steep ground is part rock, part earth");
        check(shallow < level_ground / 12, "nearly all of the level ground can be dug deep");
        check(made == 0, "no rock on made ground");
        {
            // The ridge across the canal's way: with every bit of earth dug away, the rock alone still holds the lake.
            int to_break = 0;
            double rock_volume = 0;
            for (int i = end; i >= 0; i = from[i]) {
                const double over = t.rock(t.index(int(T::to_grid(cx(i % G))), int(T::to_grid(cx(i / G))))) - floor_;
                if (over > 0) { ++to_break; rock_volume += W * over; }
            }
            std::printf("%d m of rock across the canal's way, %.0f m3 to break\n", to_break, rock_volume);
            check(to_break >= 4 && to_break <= 22 && rock_volume > 15 && rock_volume < 160, "hard rock lies across the canal's way");
            std::vector<uint8_t> seen(size_t(T::V) * T::V, 0);
            std::vector<int> q;
            const int s0 = int(T::to_grid(-168)), s1 = int(T::to_grid(-150));
            q.push_back(int(t.index(s0, s1)));
            seen[size_t(q[0])] = 1;
            bool out = false;
            double got = 0;
            for (size_t k = 0; k < q.size(); ++k) {
                const int ix = q[k] % T::V, iz = q[k] / T::V;
                const double x = ix * 0.25 - 256, z = iz * 0.25 - 256;
                got = std::max(got, mapgen::lake_at(x, z).d);
                const auto r = mapgen::river_at(x, z);
                if (std::fabs(r.sd) < r.half_w) { out = true; break; }
                for (int d = 0; d < 4; ++d) {
                    const int a = ix + dx[d], b = iz + dz[d];
                    if (a < 0 || b < 0 || a >= T::V || b >= T::V) continue;
                    const size_t j = t.index(a, b);
                    if (seen[j] || t.rock(j) > level + 0.05) continue;
                    seen[j] = 1;
                    q.push_back(int(j));
                }
            }
            std::printf("without any earth the lake would reach lakeD %.2f\n", got);
            check(!out && got < 2.4, "no canal can be dug round it: the ridge has no gap");
        }
        check(wall >= 0 && t.take(wall % T::V, wall / T::V, 0.5) == 0, "no machine digs a rock wall");
        if (wall >= 0) {
            const double before = t.height(size_t(wall));
            check(t.crumble(wall % T::V, wall / T::V, 0.3) > 0 && std::fabs(before - 0.3 - t.height(size_t(wall))) < 1e-4, "the rock breaker breaks it down");
        }
        // The waterfall: its water stands over its bed all the way, and falls into the lake.
        {
            const auto& P = mapgen::waterfall();
            bool wet_bed = true;
            for (size_t k = 0; k + 1 < P.size(); ++k)
                for (double u = 0; u < 1; u += 0.2) {
                    const double y = P[k].y + (P[k + 1].y - P[k].y) * u;
                    const double g = t.height_at(P[k].x + (P[k + 1].x - P[k].x) * u, P[k].z + (P[k + 1].z - P[k].z) * u);
                    if (g > y - 0.05) { wet_bed = false; std::printf("    %zu %.1f: water %.2f, ground %.2f\n", k, u, y, g); }
                }
            check(wet_bed, "the waterfall's water stands over its bed");
            check(t.height_at(P.back().x, P.back().z + 2) < level - 0.5 && t.height_at(P.back().x, P.back().z + 12) < level - 0.2, "and its cove opens on the lake");
        }
        check(on_pad > 100000 && uneven == 0, "the hangar's apron is asphalt and level");
        std::printf("%d checks, %d failed\n", checks, failures);
    }
    return failures ? 1 : 0;
}
