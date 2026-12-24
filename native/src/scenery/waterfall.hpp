// The waterfall that feeds the lake (mapgen::waterfall, the game's map alone): its water as a mesh for the renderer, a sheet
// along its course and rings of foam where it lands, and a thin veil of spray before each drop. The water itself is drawn by
// scene.hlsl's fall_ps; the lake's level is held by its springs (water/water_init.cpp), so nothing here moves any water.
#pragma once

#include "terrain/mapgen.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace scenery {

/// scene.hlsl's FarVertex: place; (across -1..1, metres along, steepness: 0 level .. 1 falling; +2 foam disc, +4 veil);
/// normal; how fast it runs (m/s).
struct FallVertex {
    float p[3], c[3], n[3], speed;
};

/// Triangles, three vertices each.
inline std::vector<FallVertex> waterfall_mesh() {
    const auto& P = mapgen::waterfall();
    struct Row { double x, y, z, w, s, steep; };
    std::vector<Row> rows;
    double s = 0;
    for (size_t k = 0; k + 1 < P.size(); ++k) {
        const auto &a = P[k], &b = P[k + 1];
        const double run = std::hypot(b.x - a.x, b.z - a.z), drop = a.y - b.y, len = std::hypot(run, drop);
        const bool falls = drop > run;
        const int n = std::max(1, int(len / 0.6));
        for (int j = 0; j < n; ++j) {
            const double t = double(j) / n;
            // Level water follows its bed, smoothed round the bends; falling water leaves the edge and drops ever steeper.
            const double y = falls ? a.y - drop * std::pow(t, 1.3) : a.y - drop * t;
            rows.push_back({a.x + (b.x - a.x) * t, y, a.z + (b.z - a.z) * t, a.half_w + (b.half_w - a.half_w) * t, s + len * t, falls ? 1.0 : 0.0});
        }
        s += len;
    }
    rows.push_back({P.back().x, P.back().y - 0.1, P.back().z, P.back().half_w, s, 1});
    for (int pass = 0; pass < 2; ++pass)  // the bends, and the edge between stream and fall
        for (size_t i = 1; i + 1 < rows.size(); ++i) {
            rows[i].x = (rows[i - 1].x + 2 * rows[i].x + rows[i + 1].x) / 4;
            rows[i].z = (rows[i - 1].z + 2 * rows[i].z + rows[i + 1].z) / 4;
            rows[i].w = (rows[i - 1].w + 2 * rows[i].w + rows[i + 1].w) / 4;
            rows[i].steep = (rows[i - 1].steep + 2 * rows[i].steep + rows[i + 1].steep) / 4;
        }
    constexpr int ACROSS = 10;
    std::vector<FallVertex> out;
    auto sheet = [&](double off, double widen, double kind) {
        std::vector<std::array<FallVertex, ACROSS + 1>> g(rows.size());
        for (size_t i = 0; i < rows.size(); ++i) {
            const Row &r = rows[i], &a = rows[i ? i - 1 : 0], &b = rows[std::min(rows.size() - 1, i + 1)];
            const double hx = b.x - a.x, hz = b.z - a.z, hl = std::max(1e-6, std::hypot(hx, hz)), fy = b.y - a.y, l = std::hypot(hl, fy);
            const double sx = -hz / hl, sz = hx / hl;                            // across, level
            const double nx = -fy * hx / hl / l, ny = hl / l, nz = -fy * hz / hl / l;  // off the water, up and outwards
            for (int k = 0; k <= ACROSS; ++k) {
                const double u = 2.0 * k / ACROSS - 1, w = r.w * widen + 0.25;
                // Falling water bulges out in the middle and in strands, off the rock.
                const double strand = 0.5 + 0.5 * std::sin(u * 7 + r.s * 0.3) * std::cos(u * 3 - 1);
                const double o = r.steep * (0.3 + 0.35 * (1 - u * u) + 0.2 * strand) + off * r.steep;
                FallVertex& v = g[i][size_t(k)];
                v.p[0] = float(r.x + sx * u * w + nx * o);
                v.p[1] = float(r.y + ny * o);
                v.p[2] = float(r.z + sz * u * w + nz * o);
                v.c[0] = float(u); v.c[1] = float(r.s); v.c[2] = float(r.steep + kind);
                v.n[0] = float(nx + sx * u * 0.4); v.n[1] = float(ny); v.n[2] = float(nz + sz * u * 0.4);
                v.speed = float(1.2 + r.steep * 6);
            }
        }
        for (size_t i = 0; i + 1 < rows.size(); ++i) {
            if (kind > 0 && (rows[i].steep < 0.6 || rows[i + 1].steep < 0.6)) continue;
            for (size_t k = 0; k < ACROSS; ++k)
                for (const auto& v : {g[i][k], g[i + 1][k], g[i][k + 1], g[i][k + 1], g[i + 1][k], g[i + 1][k + 1]}) out.push_back(v);
        }
    };
    sheet(0, 1, 0);
    sheet(0.55, 1.25, 4);
    // Where it lands: the pool of the upper drop, and the lake. A disc of foam, a hand's breadth over the water.
    for (const auto& [at, R] : {std::pair{P[3], 3.2}, std::pair{P.back(), 7.5}}) {
        const double y = at.y + 0.06;
        constexpr int N = 28, RINGS = 6;
        auto vert = [&](int a, int r) {
            const double t = 6.283185307179586 * a / N, d = R * r / RINGS;
            FallVertex v{};
            v.p[0] = float(at.x + std::cos(t) * d); v.p[1] = float(y); v.p[2] = float(at.z + 0.8 + std::sin(t) * d);
            v.c[0] = float(double(r) / RINGS); v.c[1] = float(d); v.c[2] = 2;
            v.n[1] = 1;
            v.speed = float(R);
            return v;
        };
        for (int a = 0; a < N; ++a)
            for (int r = 0; r < RINGS; ++r)
                for (const auto& v : {vert(a, r), vert(a, r + 1), vert(a + 1, r), vert(a + 1, r), vert(a, r + 1), vert(a + 1, r + 1)}) out.push_back(v);
    }
    return out;
}

}  // namespace scenery
