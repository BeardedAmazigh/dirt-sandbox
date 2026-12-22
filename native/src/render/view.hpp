// The 3D view's maths (Phase 6.1), with no GPU in it, so it is tested on every platform:
//   - the browser's orbit camera (src/main.ts: yaw, pitch, distance round a target; clamped the same way);
//   - a perspective projection for Direct3D with reversed depth (near 1, far 0) for precision over the
//     browser's 0.1 .. 1600 m range, as one matrix in the row-vector convention (clip = [x y z 1] * M);
//   - the browser's ground chunks: 64 x 64 cells, four levels of detail chosen by distance from the
//     camera's target (Terrain.updateChunks), and the shared index layout with skirts (chunkIndex).
#pragma once

#include "terrain/js_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

namespace render {

struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
};
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline Vec3 normalize(const Vec3& a) {
    const double l = std::sqrt(dot(a, a));
    return l > 0 ? a * (1 / l) : Vec3{0, 1, 0};
}

/// Row-vector convention: clip = [x y z 1] * m (HLSL: `row_major float4x4`, mul(float4(p, 1), m)).
struct Mat4 {
    std::array<float, 16> m{};
    float& at(int r, int c) { return m[size_t(r) * 4 + size_t(c)]; }
    float at(int r, int c) const { return m[size_t(r) * 4 + size_t(c)]; }
    std::array<double, 4> apply(const Vec3& p) const {
        std::array<double, 4> o{};
        for (int c = 0; c < 4; ++c) o[size_t(c)] = p.x * at(0, c) + p.y * at(1, c) + p.z * at(2, c) + at(3, c);
        return o;
    }
};

/// A camera: where it is, its basis (right, up, forward), and its lens.
struct Camera {
    Vec3 eye, right, up, forward;
    double fov_y = 55 * std::numbers::pi / 180, aspect = 16.0 / 9, near_m = 0.1, far_m = 1600;

    static Camera look_at(const Vec3& eye, const Vec3& target, double aspect) {
        Camera c;
        c.eye = eye;
        c.aspect = aspect;
        c.forward = normalize(target - eye);
        c.right = normalize(cross(c.forward, {0, 1, 0}));
        c.up = cross(c.right, c.forward);
        return c;
    }
    double tan_half() const { return std::tan(fov_y / 2); }
    /// World to clip. Depth is reversed: 1 at the near plane, 0 at the far plane.
    Mat4 view_proj() const {
        const double sy = 1 / tan_half(), sx = sy / aspect;
        const double a = near_m / (far_m - near_m), b = near_m * far_m / (far_m - near_m);
        // view space: v = (dot(p - eye, right), dot(p - eye, up), -dot(p - eye, forward)), looking down -z;
        // clip = (sx * v.x, sy * v.y, a * v.z + b, -v.z).
        auto c = [](const Vec3& v, int r) { return r == 0 ? v.x : r == 1 ? v.y : v.z; };
        Mat4 m;
        for (int r = 0; r < 3; ++r) {
            m.at(r, 0) = float(sx * c(right, r));
            m.at(r, 1) = float(sy * c(up, r));
            m.at(r, 2) = float(-a * c(forward, r));
            m.at(r, 3) = float(c(forward, r));
        }
        const double vx0 = -dot(eye, right), vy0 = -dot(eye, up), vz0 = dot(eye, forward);
        m.at(3, 0) = float(sx * vx0);
        m.at(3, 1) = float(sy * vy0);
        m.at(3, 2) = float(a * vz0 + b);
        m.at(3, 3) = float(-vz0);
        return m;
    }
};

/// A directional light's shadow camera (three.js OrthographicCamera, as DirectionalLightShadow uses it): from
/// `eye` towards `target`, a box `half` metres either side, depth 0 at `near_m` to 1 at `far_m` (not reversed).
inline Mat4 light_view_proj(const Vec3& eye, const Vec3& target, double half, double near_m, double far_m) {
    const Camera c = Camera::look_at(eye, target, 1);
    auto k = [](const Vec3& v, int r) { return r == 0 ? v.x : r == 1 ? v.y : v.z; };
    const double s = 1 / half, a = 1 / (far_m - near_m);
    Mat4 m;
    // view: v = (dot(p - eye, right), dot(p - eye, up), dot(p - eye, forward) = distance); clip = (v.x s, v.y s, (d - near) a, 1).
    for (int r = 0; r < 3; ++r) {
        m.at(r, 0) = float(s * k(c.right, r));
        m.at(r, 1) = float(s * k(c.up, r));
        m.at(r, 2) = float(a * k(c.forward, r));
        m.at(r, 3) = 0;
    }
    m.at(3, 0) = float(-s * dot(eye, c.right));
    m.at(3, 1) = float(-s * dot(eye, c.up));
    m.at(3, 2) = float(a * (-dot(eye, c.forward) - near_m));
    m.at(3, 3) = 1;
    return m;
}

/// The six planes of a view_proj matrix (reversed depth), to skip boxes wholly outside the picture.
struct Frustum {
    std::array<std::array<double, 4>, 6> planes{};  // a x + b y + c z + d >= 0 inside
    explicit Frustum(const Mat4& m) {
        auto col = [&](int c) { return std::array<double, 4>{m.at(0, c), m.at(1, c), m.at(2, c), m.at(3, c)}; };
        const auto c0 = col(0), c1 = col(1), c2 = col(2), c3 = col(3);
        for (int k = 0; k < 4; ++k) {
            const size_t i = size_t(k);
            planes[0][i] = c3[i] + c0[i];  // left
            planes[1][i] = c3[i] - c0[i];  // right
            planes[2][i] = c3[i] + c1[i];  // bottom
            planes[3][i] = c3[i] - c1[i];  // top
            planes[4][i] = c3[i] - c2[i];  // near (depth <= 1)
            planes[5][i] = c2[i];          // far (depth >= 0)
        }
    }
    /// False when the box (lo, hi) is wholly outside one plane.
    bool overlaps(const Vec3& lo, const Vec3& hi) const {
        for (const auto& p : planes) {
            const double x = p[0] >= 0 ? hi.x : lo.x, y = p[1] >= 0 ? hi.y : lo.y, z = p[2] >= 0 ? hi.z : lo.z;
            if (p[0] * x + p[1] * y + p[2] * z + p[3] < 0) return false;
        }
        return true;
    }
};

/// The browser's game camera (src/main.ts): it orbits a target that follows the active machine.
struct OrbitCamera {
    double yaw = std::numbers::pi * 0.85 + std::numbers::pi, pitch = 0.42, dist = 15;
    Vec3 target;
    /// Mouse movement (pixels) and wheel (pixels, positive away), with the menu's sensitivity 1, as input.orbit().
    void orbit(double dx, double dy, double wheel) {
        yaw -= dx * 0.005;
        pitch = std::clamp(pitch + dy * 0.004, 0.05, 1.35);
        dist = std::clamp(dist * std::pow(1.0015, wheel), 5.0, 70.0);
    }
    /// The eye, kept 0.8 m above the ground below it (`ground` returns -1e9 off the map).
    template <class Ground>
    Vec3 eye(const Ground& ground) const {
        Vec3 e = target + Vec3{std::sin(yaw) * std::cos(pitch), std::sin(pitch), std::cos(yaw) * std::cos(pitch)} * dist;
        e.y = std::max(e.y, ground(e.x, e.z) + 0.8);
        return e;
    }
};

// ---- The ground's chunks (src/terrain.ts).
inline constexpr int kChunkCells = 64;
inline constexpr std::array<int, 4> kLodSteps = {1, 2, 4, 8};
inline constexpr std::array<double, 3> kLodDist = {24, 60, 140};

/// Level of detail (0..3) of chunk (cx, cz) for a view point, as Terrain.updateChunks.
inline int chunk_lod(int cx, int cz, double view_x, double view_z, double cell, double half) {
    const double span = kChunkCells * cell;
    const double wx = -half + (cx + 0.5) * span, wz = -half + (cz + 0.5) * span;
    const double d = std::max(0.0, js::hypot({view_x - wx, view_z - wz}) - span * 0.71);
    int lod = 0;
    while (lod < int(kLodDist.size()) && d > kLodDist[size_t(lod)]) ++lod;
    return lod;
}

/// The grid vertex of skirt `side`'s t-th vertex (skirtGrid).
inline int skirt_grid(int side, int t, int n) {
    const int row = n + 1;
    if (side == 0) return t;
    if (side == 1) return t * row + n;
    if (side == 2) return n * row + t;
    return t * row;
}

/// The vertices of a chunk with n x n cells: its (n+1)^2 grid, then four skirts of n+1.
inline int chunk_vertices(int n) { return (n + 1) * (n + 1) + 4 * (n + 1); }

/// The browser's shared index buffer for a chunk of n x n cells plus its skirts (chunkIndex).
inline std::vector<uint16_t> chunk_index(int n) {
    const int row = n + 1, gv = row * row;
    std::vector<uint16_t> idx;
    idx.reserve(size_t(n) * n * 6 + size_t(4) * n * 12);
    auto push = [&](std::initializer_list<int> v) { for (int i : v) idx.push_back(uint16_t(i)); };
    for (int j = 0; j < n; ++j)
        for (int k = 0; k < n; ++k) {
            const int a = j * row + k, b = a + 1, c = a + row, d = c + 1;
            push({a, c, b, b, c, d});
        }
    for (int side = 0; side < 4; ++side)
        for (int t = 0; t < n; ++t) {
            const int g0 = skirt_grid(side, t, n), g1 = skirt_grid(side, t + 1, n);
            const int s0 = gv + side * row + t, s1 = s0 + 1;
            push({g0, s0, g1, g1, s0, s1, g0, g1, s0, g1, s1, s0});  // both windings
        }
    return idx;
}

}  // namespace render
