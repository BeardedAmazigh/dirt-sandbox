// The ground's per-vertex colours for the GPU (Phase 6.1): terrain::ground_colour (the browser's colorFor,
// bit for bit) packed into 8 bytes a vertex, for the whole map, rebuilt over the rectangles that change.
//
//   x: red | green << 16             (half floats: the browser's colours are linear, 0..1)
//   y: blue | loose << 16 | bare << 24 | rocky << 31
//      (blue a half float; looseness 0..1 in 8 bits; bare earth 0..1 in 7 bits; rocky 0/1)
//
// The browser keeps the colours as 32-bit floats; halves keep 11 significant bits, well past what an 8-bit
// sRGB screen shows. 4.2 million vertices take 33.6 MB here and on the GPU.
#pragma once

#include "core/jobs.hpp"
#include "terrain/ground_colour.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace terrain {

/// IEEE 754 binary16 from a float, rounding to nearest even (as HLSL's f32tof16 on finite values).
inline uint16_t f32_to_f16(float f) {
    const uint32_t x = std::bit_cast<uint32_t>(f);
    const uint32_t sign = (x >> 16) & 0x8000u;
    const uint32_t abs = x & 0x7fffffffu;
    if (abs >= 0x7f800000u) return uint16_t(sign | 0x7c00u | (abs > 0x7f800000u ? 0x200u : 0u));  // inf, nan
    if (abs >= 0x477ff000u) return uint16_t(sign | 0x7c00u);  // rounds past 65504: infinity
    if (abs < 0x38800000u) {
        // A half subnormal (or zero): the value in units of 2^-24, rounded to nearest even.
        if (abs < 0x33000000u) return uint16_t(sign);  // below half of the smallest subnormal
        const uint32_t e = abs >> 23, m = (abs & 0x7fffffu) | 0x800000u;
        const uint32_t shift = 126 - e;  // m * 2^(e-150) / 2^-24 = m >> (126 - e)
        uint32_t h = m >> shift;
        const uint32_t rest = m & ((1u << shift) - 1), half = 1u << (shift - 1);
        if (rest > half || (rest == half && (h & 1))) ++h;
        return uint16_t(sign | h);
    }
    uint32_t h = ((abs - 0x38000000u) >> 13);  // rebias the exponent, keep 10 mantissa bits
    const uint32_t rest = abs & 0x1fffu;
    if (rest > 0x1000u || (rest == 0x1000u && (h & 1))) ++h;
    return uint16_t(sign | h);
}

/// The float a half holds (for tests and readers on the CPU; HLSL's f16tof32 on the GPU).
inline float f16_to_f32(uint16_t h) {
    const uint32_t sign = uint32_t(h & 0x8000u) << 16, e = (h >> 10) & 0x1fu, m = h & 0x3ffu;
    if (e == 0) {
        const float v = std::ldexp(float(m), -24);
        return sign ? -v : v;
    }
    if (e == 31) return std::bit_cast<float>(sign | 0x7f800000u | (m << 13));
    return std::bit_cast<float>(sign | ((e + 112) << 23) | (m << 13));
}

struct PackedColour {
    uint32_t x = 0, y = 0;
};
static_assert(sizeof(PackedColour) == 8);

inline PackedColour pack(const VertexColour& c) {
    auto unit = [](float v, float scale) { return uint32_t(std::lround(std::clamp(v, 0.f, 1.f) * scale)); };
    return {uint32_t(f32_to_f16(c.r)) | uint32_t(f32_to_f16(c.g)) << 16,
            uint32_t(f32_to_f16(c.b)) | unit(c.loose, 255) << 16 | unit(c.bare, 127) << 24 | (c.rocky > 0.5f ? 1u : 0u) << 31};
}

/// The whole map's packed colours, and the browser's noise-cache state behind them.
template <class T>
class GroundColours {
public:
    static constexpr int V = T::V;
    GroundColours() : cache_(size_t(V) * V), data_(size_t(V) * V) {}

    /// Recolours vertices x0..x1, z0..z1 (inclusive, clamped to the map); rows run on `jobs` when given.
    void build(const T& t, int x0, int z0, int x1, int z1, core::Jobs* jobs) {
        x0 = std::max(x0, 0), z0 = std::max(z0, 0), x1 = std::min(x1, V - 1), z1 = std::min(z1, V - 1);
        if (x0 > x1 || z0 > z1) return;
        auto row = [&](uint32_t r) {
            const int iz = z0 + int(r);
            PackedColour* out = &data_[size_t(iz) * V];
            for (int ix = x0; ix <= x1; ++ix) out[ix] = pack(ground_colour(t, cache_, ix, iz));
        };
        const uint32_t rows = uint32_t(z1 - z0 + 1);
        // Threads pay off past a few thousand vertices; each vertex's cache bits are its own row's.
        if (jobs && size_t(rows) * size_t(x1 - x0 + 1) > 4096) jobs->parallel_for(rows, row);
        else for (uint32_t r = 0; r < rows; ++r) row(r);
    }
    void build_all(const T& t, core::Jobs* jobs) { build(t, 0, 0, V - 1, V - 1, jobs); }

    const PackedColour* data() const { return data_.data(); }
    const PackedColour& at(int ix, int iz) const { return data_[size_t(iz) * V + size_t(ix)]; }
    static constexpr size_t bytes() { return size_t(V) * V * sizeof(PackedColour); }

private:
    colour::NoiseCache cache_;
    std::vector<PackedColour> data_;
};

}  // namespace terrain
