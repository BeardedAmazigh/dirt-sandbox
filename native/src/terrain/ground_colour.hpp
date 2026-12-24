// The ground's per-vertex colours: the browser's Terrain.colorFor (src/terrain.ts) and the attributes
// fillChunk stores beside it (rocky, looseness, bare), ported line for line in doubles as JavaScript
// computes them, so the result matches the browser's Float32Array values bit for bit
// (tests/ground_colour_tests.cpp). The renderer reads them from a GPU buffer, rebuilt where the ground
// changes (a colour reads up to 6 vertices around it).
#pragma once

#include "terrain/js_math.hpp"
#include "terrain/mapgen.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace terrain {

struct Rgb {
    double r = 0, g = 0, b = 0;
    // THREE.Color's arithmetic.
    Rgb& lerp(const Rgb& c, double a) {
        r += (c.r - r) * a;
        g += (c.g - g) * a;
        b += (c.b - b) * a;
        return *this;
    }
    Rgb& scale(double s) {
        r *= s;
        g *= s;
        b *= s;
        return *this;
    }
};

namespace colour {

/// THREE.Color('#rrggbb'): sRGB to three.js's linear working space.
inline double srgb_to_linear(double c) {
    return c < 0.04045 ? c * 0.0773993808 : std::pow(c * 0.9478672986 + 0.0521327014, 2.4);
}
inline Rgb hex(uint32_t h) {
    return {srgb_to_linear(double((h >> 16) & 255) / 255), srgb_to_linear(double((h >> 8) & 255) / 255),
            srgb_to_linear(double(h & 255) / 255)};
}

/// THREE.MathUtils.smoothstep.
inline double smoothstep(double x, double lo, double hi) {
    if (x <= lo) return 0;
    if (x >= hi) return 1;
    x = (x - lo) / (hi - lo);
    return x * x * (3 - 2 * x);
}

/// The browser's colour constants, linear, exactly as three.js converts them (new THREE.Color(hex)). Taken from
/// tests/data/ground_colour_ref.bin: V8's Math.pow and the C library's pow differ in the last bit for some
/// of them, so hex() is kept for reference but the values are written out.
struct Palette {
    Rgb grass_a{0.0781874217970207, 0.19461783043107173, 0.02955683443236377};
    Rgb grass_b{0.19806931954941637, 0.3231432091022285, 0.054480276435339814};
    Rgb grass_dry{0.36625259558833256, 0.33245153633549385, 0.09758734713304495};
    Rgb grass_lush{0.04666508633021928, 0.14412847084818123, 0.023153366173251366};
    Rgb gravel{0.37626212298046485, 0.33245153633549385, 0.24620132669705552};
    Rgb gravel_d{0.23455058215026167, 0.20155625378383743, 0.14412847084818123};
    Rgb yard{0.3231432091022285, 0.2874408377161099, 0.21223075740342195};
    Rgb farmyard{0.35640014413537763, 0.26225065751888765, 0.13843161502267545};
    Rgb furrow{0.15592646369776456, 0.07618538147321911, 0.033104766565152086};
    Rgb furrow_l{0.25818285291079235, 0.13843161502267545, 0.057805430183792694};
    Rgb stubble{0.48514994004665124, 0.3515325994898463, 0.11193242782769693};
    Rgb dirt_a{0.3139887133649649, 0.09084171117479915, 0.031896033067374104};
    Rgb dirt_b{0.20155625378383743, 0.05286064701616472, 0.02028856305209031};
    Rgb cut{0.14412847084818123, 0.04091519690055698, 0.014443843592229466};
    Rgb pile{0.2541520943200296, 0.06847816983662762, 0.025186859622305935};
    Rgb moss{0.158960835050774, 0.21223075740342195, 0.06847816983662762};
    Rgb topsoil{0.3231432091022285, 0.14412847084818123, 0.054480276435339814};
    Rgb wet{0.15292615198613213, 0.10224173307914941, 0.057805430183792694};
    Rgb deep{0.0781874217970207, 0.10224173307914941, 0.07227185067438519};
    Rgb sand{0.55201140150344, 0.3967552307153359, 0.1912016827303171};
    Rgb rock_high{0.5972017883558645, 0.5711248294565854, 0.508881320845802};
    Rgb dune{0.6724431569510133, 0.508881320845802, 0.23839757380151394};
    Rgb dune_d{0.5209955731953768, 0.3515325994898463, 0.16202937562896222};
    Rgb heather{0.21223075740342195, 0.14412847084818123, 0.10224173307914941};
    Rgb asphalt{0.0356, 0.0382, 0.0415};  // the game's own
    Rgb beach{0.7156935005005721, 0.5711248294565854, 0.3005437944049895};
};
inline const Palette& palette() {
    static const Palette p;
    return p;
}

// The browser's per-vertex noise, fbmCache and dryCache (terrain.ts): computed on demand and kept in
// Float32Arrays. A vertex's first lookup returns the unrounded value and stores it; every later lookup returns
// the stored float. NoiseCache keeps only which lookups have happened (two bits a vertex) and recomputes the
// value, so the colours match the browser's in either state. A vertex's bits are touched only while that
// vertex is being coloured: threads colouring different vertices can share one cache.
inline double patch_noise(int ix, int iz) { return mapgen::fbm(ix * 0.02, iz * 0.02, 3) * 0.5 + 0.5; }
inline double dry_noise(int ix, int iz) { return mapgen::fbm(ix * 0.0045 + 13, iz * 0.0045 - 5, 3) * 0.5 + 0.5; }

class NoiseCache {
public:
    explicit NoiseCache(size_t vertices) : seen_(vertices, 0) {}
    double patch(size_t i, int ix, int iz) { return look(i, 1, patch_noise(ix, iz)); }
    double dry(size_t i, int ix, int iz) { return look(i, 2, dry_noise(ix, iz)); }

private:
    double look(size_t i, uint8_t bit, double v) {
        if (seen_[i] & bit) return float(v);
        seen_[i] |= bit;
        return v;
    }
    std::vector<uint8_t> seen_;
};

}  // namespace colour

/// What fillChunk writes for one vertex: colour, then rocky (0/1), looseness (0..1), bare (0..1).
struct VertexColour {
    float r, g, b, rocky, loose, bare;
};

/// Terrain.colorFor for vertex (ix, iz) of terrain `t` (a TerrainT).
template <class T>
VertexColour ground_colour(const T& t, colour::NoiseCache& cache, int ix, int iz) {
    using namespace colour;
    const auto& P = palette();
    constexpr int N = T::N, V = T::V;
    constexpr double CELL = T::CELL;
    const size_t i = size_t(iz) * V + size_t(ix);
    const double n = js::hash2(double(ix * 7), double(iz * 13));
    const double cover = double(t.soil(i)) + double(t.loose(i));
    const double h = t.height(i);
    const float loose_ratio = float(std::fmin(1.0, double(t.loose(i)) / 0.12));
    Rgb out;
    auto done = [&](double rocky, double bare) {
        return VertexColour{float(out.r), float(out.g), float(out.b), float(rocky), loose_ratio, float(bare)};
    };
    if (cover < 0.06) {
        // Exposed rock: the shader draws the stone; the vertex colour is the moss and grit between.
        out = P.moss;
        if (mapgen::highland()) out = Rgb{0.36131 * 0.9, 0.34 * 0.9, 0.29614 * 0.9}.scale(0.85 + n * 0.3);  // the map view has no shader to draw stone
        else out.lerp(P.topsoil, 0.35 + n * 0.3);
        if (h > 30) out.lerp(P.rock_high, smoothstep(h, 30, 60) * 0.4);
        return done(1, 0);
    }
    const double wl = t.water(i);
    if (h < wl - 0.02) {
        // River bed: wet earth, greener and darker with depth.
        out = P.wet;
        out.lerp(P.deep, js::clamp((wl - h) / 1.4, 0, 1)).scale(0.9 + n * 0.15);
        return done(0, 1);
    }
    const size_t last = size_t(V) * V - 1;
    const double hx = t.height(std::min(i + 1, last)), hz = t.height(std::min(i + V, last));
    const double slope = js::hypot({hx - h, hz - h}) / CELL;

    // Dirt colour: cut walls darker, fresh cuts dark, dumped piles warm.
    Rgb dirt = P.dirt_a;
    dirt.lerp(P.dirt_b, n);
    if (double(t.loose(i)) > 0.05) dirt.lerp(P.pile, 0.5);
    else if (t.fresh(i) > 0) dirt.lerp(P.cut, 0.5 * double(t.fresh(i)));
    if (slope > 1.0) dirt.lerp(P.cut, 0.45);

    // Cheap ambient occlusion from local concavity.
    double sum = 0;
    int cnt = 0;
    for (int dz = -6; dz <= 6; dz += 6)
        for (int dx = -6; dx <= 6; dx += 6) {
            const int jx = std::min(N, std::max(0, ix + dx)), jz = std::min(N, std::max(0, iz + dz));
            sum += t.height(size_t(jz) * V + size_t(jx));
            cnt++;
        }
    const double ao = js::clamp(1 + (h - sum / cnt) * 0.55, 0.55, 1.15);

    double d = smoothstep(double(t.disturbed(i)), 40, 230) + (double(t.loose(i)) > 0.03 ? 1 : 0);
    // The game's map: where it is too steep for turf and no rock stands, the ground shows as earth.
    if (mapgen::highland()) d = std::fmax(d, smoothstep(slope, 1.0, 1.4));
    const double bare = std::fmin(1.0, d);
    if (d >= 1) {
        out = dirt;
        out.scale(ao);
        return done(0, bare);
    }

    const uint8_t made = t.paved(i);
    if (made == mapgen::PAVED_ASPHALT) {
        // The hangar's apron (the game's map alone): the shader draws the asphalt and its
        // markings where `rocky` is set, over the dirt showing where the surface is broken.
        out = P.asphalt;
        out.scale(0.85 + n * 0.3).lerp(dirt, d).scale(ao);
        return done(1, bare);
    }
    if (slope > 1.4) {
        out = P.topsoil;
        out.lerp(P.dirt_b, n * 0.5);
    } else if (h < wl + 0.7 && made != 1 && t.sand(i) < 128) {
        out = P.sand;
        out.lerp(P.dirt_a, n * 0.35);
    } else {
        // grassColor: patchy, drier on rises and lusher near water.
        const double p = cache.patch(i, ix, iz);
        out = P.grass_a;
        out.lerp(P.grass_b, js::clamp(p * 0.8 + n * 0.3, 0, 1));
        out.lerp(P.grass_dry, smoothstep(cache.dry(i, ix, iz), 0.5, 0.8) * 0.75);
        if (wl > -1e9) out.lerp(P.grass_lush, (1 - smoothstep(h - wl, 0.7, 4)) * 0.6);
        if (h > 26) out.lerp(P.grass_dry, smoothstep(h, 26, 55) * 0.35);
        const double sd = double(t.sand(i)) / 255;
        if (sd > 0 && !made) {
            Rgb sand_c = P.dune;
            sand_c.lerp(P.dune_d, n * 0.4 + std::fmax(0.0, 1 - ao) * 0.8);
            if (wl > -1e9) sand_c.lerp(P.beach, 0.6);
            else sand_c.lerp(P.heather, smoothstep(cache.patch(i, ix, iz), 0.55, 0.75) * 0.7);
            out.lerp(sand_c, smoothstep(sd, 0.15, 0.6));
        }
    }
    if (made) {
        const uint8_t pk = t.paved_k(i);
        const double k = double(pk) / 255;
        Rgb g = P.grass_a;
        if (made == 1) {
            g = P.gravel;
            g.lerp(P.gravel_d, n * 0.5);
            if (pk > 250 && pk < 255) g.lerp(P.gravel_d, 0.75);  // wheel ruts
            else if (k > 0.98) g.lerp(P.grass_dry, (cache.patch(i, ix, iz) > 0.62 ? 0.25 : 0));
        } else if (made == 2) {
            g = P.yard;
            g.lerp(P.gravel_d, n * 0.4 + (cache.patch(i, ix, iz) > 0.6 ? 0.25 : 0));
        } else if (made == 3) {
            g = P.farmyard;
            g.lerp(P.gravel_d, n * 0.35);
        } else {
            // Furrows run along x every 0.75 m.
            const double row = std::fabs(std::fmod((iz * CELL) / 0.75, 1.0) - 0.5) * 2;
            if (made == 4) {
                g = P.furrow;
                g.lerp(P.furrow_l, row * 0.8 + n * 0.2);
            } else {
                g = P.stubble;
                g.lerp(P.furrow_l, (1 - row) * 0.35 + n * 0.15);
            }
        }
        out.lerp(g, k);
    }
    out.lerp(dirt, d).scale(ao);
    return done(0, bare);
}

}  // namespace terrain
