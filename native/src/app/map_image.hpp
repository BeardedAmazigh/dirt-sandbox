// The map view's picture (docs/NATIVE_MISSION.md, M2): the whole 512 m map at 1 m a pixel, north up. The ground
// is drawn in its own colours (ground_colour, as the 3D view colours it), shaded by light from the north-west,
// with a contour line every 2 m; the water from the simulation's read-back depths goes on top. Only the 8 m
// blocks whose ground changed are drawn again. Plain CPU code: the app uploads `rgba` to a texture.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "terrain/ground_colour.hpp"
#include "water/water_common.hpp"

namespace mapview {

constexpr int kPx = 512;           // pixels a side: 1 m each
constexpr double kHalf = 256;      // the map's half-size (m)
constexpr int kBlockPx = 8;        // a terrain relaxation block (32 cells of 0.25 m)
constexpr int kBlocks = kPx / kBlockPx;

/// World (x, z) to map pixel coordinates (fractional), and back.
inline double to_px(double w) { return w + kHalf; }
inline double to_world(double px) { return px - kHalf; }

inline uint32_t pack(double r, double g, double b, double a = 1) {
    auto c = [](double v) { return uint32_t(std::clamp(v, 0.0, 1.0) * 255 + 0.5); };
    return c(r) | c(g) << 8 | c(b) << 16 | c(a) << 24;  // R8G8B8A8_UNORM, little-endian
}
inline double linear_to_srgb(double c) { return c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1 / 2.4) - 0.055; }

class Image {
public:
    Image() : rgba(size_t(kPx) * kPx), base_(size_t(kPx) * kPx), height_(size_t(kPx) * kPx), ver_(size_t(kBlocks) * kBlocks, ~0u) {}

    std::vector<uint32_t>& base() { return base_; }

    /// Draws again every block whose ground changed since the last call (all of them the first time). Returns
    /// the number of blocks drawn.
    template <class T>
    int update_ground(const T& t, terrain::colour::NoiseCache& cache) {
        static_assert(T::RB == 32 && T::N == 2048, "a map pixel is 4 cells, a block 8 pixels");
        int drawn = 0;
        for (int bz = 0; bz < kBlocks; ++bz)
            for (int bx = 0; bx < kBlocks; ++bx) {
                const size_t b = size_t(bz) * kBlocks + size_t(bx);
                const uint32_t v = t.block_version(int(b));
                if (v == ver_[b]) continue;
                ver_[b] = v;
                ++drawn;
                for (int pz = bz * kBlockPx; pz < (bz + 1) * kBlockPx; ++pz)
                    for (int px = bx * kBlockPx; px < (bx + 1) * kBlockPx; ++px) height_[size_t(pz) * kPx + size_t(px)] = float(t.height(vertex(px, pz)));
                // Shading and contours read the neighbours: draw a pixel's ring round the block too.
                for (int pz = std::max(0, bz * kBlockPx - 1); pz < std::min(kPx, (bz + 1) * kBlockPx + 1); ++pz)
                    for (int px = std::max(0, bx * kBlockPx - 1); px < std::min(kPx, (bx + 1) * kBlockPx + 1); ++px) draw(t, cache, px, pz);
            }
        return drawn;
    }

    /// The picture: the ground with the water on top, from the coarse read-back depths (water::kCoarse a side,
    /// 0.5 m cells; empty: no water).
    void compose(const std::vector<float>& depth) {
        const size_t S = water::kCoarse;
        for (int pz = 0; pz < kPx; ++pz)
            for (int px = 0; px < kPx; ++px) {
                const size_t i = size_t(pz) * kPx + size_t(px);
                double d = 0;
                if (depth.size() == S * S) {
                    const size_t a = size_t(px) * 2, b = size_t(pz) * 2;
                    d = 0.25 * (double(depth[b * S + a]) + depth[b * S + a + 1] + depth[(b + 1) * S + a] + depth[(b + 1) * S + a + 1]);
                }
                if (d < 0.02) { rgba[i] = base_[i]; continue; }
                const uint32_t g = base_[i];
                const double k = std::clamp((d - 0.02) / 0.6, 0.0, 1.0), cover = 0.55 + 0.4 * k;
                const double wr = 0.47 + (0.13 - 0.47) * k, wg = 0.74 + (0.38 - 0.74) * k, wb = 0.86 + (0.6 - 0.86) * k;
                auto mix = [&](int sh, double w) { return (double((g >> sh) & 255) / 255) * (1 - cover) + w * cover; };
                rgba[i] = pack(mix(0, wr), mix(8, wg), mix(16, wb));
            }
    }

    std::vector<uint32_t> rgba;  // the picture, R8G8B8A8, row 0 at the north (z = -256)

private:
    static size_t vertex(int px, int pz) { return size_t(std::min(2048, pz * 4 + 2)) * 2049 + size_t(std::min(2048, px * 4 + 2)); }

    template <class T>
    void draw(const T& t, terrain::colour::NoiseCache& cache, int px, int pz) {
        const auto c = terrain::ground_colour(t, cache, std::min(2048, px * 4 + 2), std::min(2048, pz * 4 + 2));
        auto h = [&](int x, int z) { return double(height_[size_t(std::clamp(z, 0, kPx - 1)) * kPx + size_t(std::clamp(x, 0, kPx - 1))]); };
        const double h0 = h(px, pz);
        // Light from the north-west, a little above the horizon: slopes facing it brighter, the others darker.
        const double gx = (h(px + 1, pz) - h(px - 1, pz)) / 2, gz = (h(px, pz + 1) - h(px, pz - 1)) / 2;
        double shade = std::clamp(1.0 - 0.9 * (gx + gz) / std::sqrt(2.0), 0.55, 1.35);
        // A contour every 2 m, darker every 10 m.
        const double f0 = std::floor(h0 / 2);
        if (std::floor(h(px + 1, pz) / 2) != f0 || std::floor(h(px, pz + 1) / 2) != f0)
            shade *= std::fmod(std::fabs(std::max(f0, std::floor(h(px + 1, pz) / 2))), 5.0) == 0 ? 0.62 : 0.8;
        base_[size_t(pz) * kPx + size_t(px)] =
            pack(linear_to_srgb(c.r * shade), linear_to_srgb(c.g * shade), linear_to_srgb(c.b * shade));
    }

    std::vector<uint32_t> base_;
    std::vector<float> height_;
    std::vector<uint32_t> ver_;
};

}  // namespace mapview
