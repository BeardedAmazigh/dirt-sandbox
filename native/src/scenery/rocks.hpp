// The rocks and the land beyond the map, as the browser builds them (src/scenery.ts), line for line and bit
// for bit (doubles in JavaScript's order, its sin and cos, three.js's Euler, quaternion and matrix maths),
// on the map before any play. See tests/rocks_tests.cpp.
//   - place_boulders: the loose boulders the Boulders constructor seats on the ground (their poses; the
//     bodies that let them roll come with the machines);
//   - place_rocks: the big rocks bedded in the ground (Rocks);
//   - far_terrain: createFarTerrain's mesh, 2400 m square, an 8 m grid, hidden under the detailed map.
#pragma once

#include "core/jobs.hpp"
#include "scenery/forest.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace scenery {

struct Quat {
    double x = 0, y = 0, z = 0, w = 1;
};

/// three.js Quaternion.setFromEuler, order XYZ.
inline Quat quat_from_euler(double ex, double ey, double ez) {
    const double c1 = js::cos(ex / 2), c2 = js::cos(ey / 2), c3 = js::cos(ez / 2);
    const double s1 = js::sin(ex / 2), s2 = js::sin(ey / 2), s3 = js::sin(ez / 2);
    return {s1 * c2 * c3 + c1 * s2 * s3, c1 * s2 * c3 - s1 * c2 * s3, c1 * c2 * s3 + s1 * s2 * c3, c1 * c2 * c3 - s1 * s2 * s3};
}

/// three.js Vector3.applyQuaternion.
inline void apply_quat(const Quat& q, double& vx, double& vy, double& vz) {
    const double tx = 2 * (q.y * vz - q.z * vy), ty = 2 * (q.z * vx - q.x * vz), tz = 2 * (q.x * vy - q.y * vx);
    const double x = vx + q.w * tx + q.y * tz - q.z * ty;
    const double y = vy + q.w * ty + q.z * tx - q.x * tz;
    const double z = vz + q.w * tz + q.x * ty - q.y * tx;
    vx = x;
    vy = y;
    vz = z;
}

/// three.js Matrix4.compose with a uniform scale, column-major, as floats (an InstancedMesh's matrix).
inline std::array<float, 16> compose(double px, double py, double pz, const Quat& q, double s) {
    const double x = q.x, y = q.y, z = q.z, w = q.w;
    const double x2 = x + x, y2 = y + y, z2 = z + z;
    const double xx = x * x2, xy = x * y2, xz = x * z2, yy = y * y2, yz = y * z2, zz = z * z2;
    const double wx = w * x2, wy = w * y2, wz = w * z2;
    return {float((1 - (yy + zz)) * s), float((xy + wz) * s), float((xz - wy) * s), 0.f,
            float((xy - wz) * s), float((1 - (xx + zz)) * s), float((yz + wx) * s), 0.f,
            float((xz + wy) * s), float((yz - wx) * s), float((1 - (xx + yy)) * s), 0.f,
            float(px), float(py), float(pz), 1.f};
}

struct PlacedRock {
    uint32_t variant;
    double size, x, y, z;
    Quat q;
};

/// The Boulders constructor's boulders. `shapes[v]` holds rock v's vertex positions (3 floats each), as the
/// pack gives them.
template <class T>
std::vector<PlacedRock> place_boulders(const T& t, const std::vector<const std::vector<float>*>& shapes, bool browser_seat = false) {
    using namespace mapgen;
    Rng r(5);
    const int NV = int(shapes.size());
    struct Spot {
        double x, z, size;
        int v;
    };
    std::vector<Spot> spots;
    for (int i = 0; i < 26; ++i) {
        const double x = -6 + (r() * 2 - 1) * 14, z = -30 + r() * 5, size = 0.35 + r() * 0.6;
        spots.push_back({x, z, size, i % NV});
    }
    for (int i = 0; i < 6; ++i) {
        const double x = 10 + (r() * 2 - 1) * 20, z = 14 + (r() * 2 - 1) * 14, size = 0.5 + r() * 0.5;
        if (pad_at(x, z, 2)) continue;  // the hangar's (none on the browser's map)
        spots.push_back({x, z, size, (i + 3) % NV});
    }
    for (int k = 0; k < 6000 && spots.size() < 190; ++k) {
        const double x = (r() * 2 - 1) * (MAP_HALF - 12), z = (r() * 2 - 1) * (MAP_HALF - 12);
        if (js::hypot({x - 4, z - 6}) < 26) continue;
        if (developed(x, z, 3)) continue;
        const double y = t.height_at(x, z);
        const double sl = js::hypot({t.height_at(x + 2, z) - t.height_at(x - 2, z), t.height_at(x, z + 2) - t.height_at(x, z - 2)}) / 4;
        if (sl > 0.25 || y > 28) continue;
        const auto ri = river_at(x, z);
        const double rv = std::fabs(ri.sd) - ri.half_w;
        const bool rocky = t.rocky_at(x, z, y, 1.2);
        const double p = rocky ? 0.35 : rv > 0 && rv < 6 ? 0.25 : 0.01;
        if (r() > p) continue;
        const int n = 1 + int(std::floor(r() * 3));
        for (int c = 0; c < n; ++c) {
            const double sx = x + (r() - 0.5) * 3, sz = z + (r() - 0.5) * 3;
            const double a = r();
            const double size = 0.3 + a * r() * 1.1;
            const int v = int(std::floor(r() * NV));
            spots.push_back({sx, sz, size, v});
        }
    }
    std::vector<PlacedRock> out;
    for (const auto& sp : spots) {
        const double ex = r() * 3, ey = r() * 3, ez = r() * 3;
        const Quat q = quat_from_euler(ex, ey, ez);
        const auto& pos = *shapes[size_t(sp.v)];
        // The browser starts the seat at 0 (scenery.ts: `let rise = 0`), so a boulder on ground below 0 (the river's
        // banks and bed, the low meadows) hangs in the air at about 0 until something wakes it. The game seats it on
        // the ground; the parity tests ask for the browser's seat (browser_seat) to compare bit for bit.
        double rise = browser_seat ? 0.0 : -std::numeric_limits<double>::infinity();
        for (size_t i = 0; i + 3 <= pos.size(); i += 3) {
            double px = double(pos[i]) * sp.size, py = double(pos[i + 1]) * sp.size, pz = double(pos[i + 2]) * sp.size;
            apply_quat(q, px, py, pz);
            rise = std::fmax(rise, t.height_at(sp.x + px, sp.z + pz) - py);
        }
        out.push_back({uint32_t(sp.v), sp.size, sp.x, rise - sp.size * 0.08, sp.z, q});
    }
    return out;
}

/// The Rocks constructor's big rocks, bedded in the ground.
template <class T>
std::vector<PlacedRock> place_rocks(const T& t, int variants) {
    using namespace mapgen;
    Rng r(11);
    std::vector<PlacedRock> out;
    for (int k = 0; k < 5000 && out.size() < 85; ++k) {
        const double x = (r() * 2 - 1) * (MAP_HALF - 10), z = (r() * 2 - 1) * (MAP_HALF - 10);
        if (js::hypot({x - 4, z - 6}) < 40) continue;
        if (developed(x, z, 2)) continue;
        if (std::fabs(river_at(x, z).sd) < river_at(x, z).half_w + 4) continue;
        const double y = t.height_at(x, z);
        const double sl = js::hypot({t.height_at(x + 2, z) - t.height_at(x - 2, z), t.height_at(x, z + 2) - t.height_at(x, z - 2)}) / 4;
        if (sl > 0.55) continue;
        const bool rocky = t.rocky_at(x, z, y, 1.0);
        if (r() > (rocky ? 0.5 : 0.03)) continue;
        const double a = r();
        const double size = 1.4 + a * r() * 3.5;
        const int v = int(std::floor(r() * variants));
        const double ex = (r() - 0.5) * 0.5, ey = r() * 6.28, ez = (r() - 0.5) * 0.5;
        out.push_back({uint32_t(v), size, x, y - size * (0.3 + sl * 0.4), z, quat_from_euler(ex, ey, ez)});
    }
    return out;
}

// ---------------------------------------------------------------- the far terrain

struct FarTerrain {
    static constexpr int kSeg = 300;
    static constexpr double kSize = 2400;
    std::vector<float> position, colour, rocky, normal;  // per vertex (301 x 301)
    std::vector<uint32_t> index;                         // PlaneGeometry's triangles
};

namespace far_colour {
// three.js linear values of '#4f7a30', '#7b9a42', '#2f5228', '#f4f6f8', '#5d6650' (from the browser, as
// V8's pow rounds them).
constexpr double A[3] = {0.0781874217970207, 0.19461783043107173, 0.02955683443236377};
constexpr double B[3] = {0.19806931954941637, 0.3231432091022285, 0.054480276435339814};
constexpr double FOREST[3] = {0.028426039499072558, 0.08437621153575764, 0.02121901037134225};
constexpr double SNOW[3] = {0.9046611743890203, 0.9215818562755338, 0.9386857284565036};
constexpr double BED[3] = {0.10946171076915331, 0.13286832154414627, 0.08021982030622662};
}  // namespace far_colour

/// three.js MathUtils.smoothstep.
inline double smoothstep(double x, double lo, double hi) {
    if (x <= lo) return 0;
    if (x >= hi) return 1;
    x = (x - lo) / (hi - lo);
    return x * x * (3 - 2 * x);
}

/// createFarTerrain, the land's half extent `half` (Terrain HALF). Rows on `jobs` when given.
inline FarTerrain far_terrain(double half, core::Jobs* jobs = nullptr) {
    using namespace mapgen;
    using namespace far_colour;
    mapgen::init();
    constexpr int G = FarTerrain::kSeg, G1 = G + 1;
    constexpr double seg = FarTerrain::kSize / G, hh = FarTerrain::kSize / 2;
    FarTerrain f;
    f.position.resize(size_t(G1) * G1 * 3);
    f.colour.resize(size_t(G1) * G1 * 3);
    f.rocky.resize(size_t(G1) * G1);
    auto row = [&](uint32_t iy) {
        for (int ix = 0; ix < G1; ++ix) {
            const size_t i = size_t(iy) * G1 + size_t(ix);
            // PlaneGeometry, then rotateX(-pi / 2): x as laid out, z = iy * seg - half (floats, exact here).
            const double x = float(ix * seg - hh), z = float(iy * seg - hh);
            double y = surface_at(x, z);
            const bool inside = std::fabs(x) < half - 0.01 && std::fabs(z) < half - 0.01;
            if (inside) y -= 6;  // hidden under the detailed map
            else if (std::fabs(x) <= half + 0.01 && std::fabs(z) <= half + 0.01) y -= 0.15;
            f.position[i * 3] = float(x);
            f.position[i * 3 + 1] = float(y);
            f.position[i * 3 + 2] = float(z);
            const double n = fbm(x * 0.02, z * 0.02, 3) * 0.5 + 0.5;
            double c[3];
            auto lerp = [&](const double* to, double a) {
                for (int k = 0; k < 3; ++k) c[k] += (to[k] - c[k]) * a;
            };
            auto copy = [&](const double* from) {
                for (int k = 0; k < 3; ++k) c[k] = from[k];
            };
            copy(A);
            lerp(B, n);
            const double slope = std::fabs(surface_at(x + 3, z) - surface_at(x - 3, z)) + std::fabs(surface_at(x, z + 3) - surface_at(x, z - 3));
            const double woods = smoothstep(fbm(x * 0.012 + 9, z * 0.012 - 4, 3), -0.1, 0.25) * (1 - smoothstep(y, 45, 65));
            lerp(FOREST, woods * 0.75);
            f.rocky[i] = float(smoothstep(slope, 3.2, 5.0));
            if (slope > 4.5) {
                copy(FOREST);
                lerp(A, 0.5);
            }
            if (y > 62 + n * 14) copy(SNOW);
            else if (y > 48 && slope > 3) lerp(SNOW, 0.35);
            if (y < water_at(x, z) - 0.05) copy(BED);
            for (int k = 0; k < 3; ++k) f.colour[i * 3 + size_t(k)] = float(c[k]);
        }
    };
    if (jobs) jobs->parallel_for(G1, row);
    else
        for (uint32_t iy = 0; iy < uint32_t(G1); ++iy) row(iy);
    f.index.reserve(size_t(G) * G * 6);
    for (int iy = 0; iy < G; ++iy)
        for (int ix = 0; ix < G; ++ix) {
            const uint32_t a = uint32_t(ix + G1 * iy), b = uint32_t(ix + G1 * (iy + 1)), c = uint32_t(ix + 1 + G1 * (iy + 1)),
                           d = uint32_t(ix + 1 + G1 * iy);
            f.index.insert(f.index.end(), {a, b, d, b, c, d});
        }
    // computeVertexNormals (indexed): each triangle's cb x ab added to its corners, floats at each step,
    // then normalised.
    auto& nr = f.normal;
    const auto& p = f.position;
    nr.assign(p.size(), 0.f);
    for (size_t t = 0; t < f.index.size(); t += 3) {
        const uint32_t va = f.index[t], vb = f.index[t + 1], vc = f.index[t + 2];
        const double ax = p[va * 3], ay = p[va * 3 + 1], az = p[va * 3 + 2];
        const double bx = p[vb * 3], by = p[vb * 3 + 1], bz = p[vb * 3 + 2];
        const double cx = p[vc * 3], cy = p[vc * 3 + 1], cz = p[vc * 3 + 2];
        const double ux = cx - bx, uy = cy - by, uz = cz - bz, wx = ax - bx, wy = ay - by, wz = az - bz;
        const double nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
        for (uint32_t v : {va, vb, vc}) {
            nr[v * 3] = float(double(nr[v * 3]) + nx);
            nr[v * 3 + 1] = float(double(nr[v * 3 + 1]) + ny);
            nr[v * 3 + 2] = float(double(nr[v * 3 + 2]) + nz);
        }
    }
    for (size_t i = 0; i + 3 <= nr.size(); i += 3) {
        const double x = nr[i], y = nr[i + 1], z = nr[i + 2];
        double len = std::sqrt(x * x + y * y + z * z);
        if (len == 0) len = 1;
        const double s = 1 / len;
        nr[i] = float(x * s);
        nr[i + 1] = float(y * s);
        nr[i + 2] = float(z * s);
    }
    return f;
}

}  // namespace scenery
