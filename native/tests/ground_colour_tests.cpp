// The native ground colours (terrain::ground_colour) against the browser's Terrain.colorFor, on the
// real map, in six windows before and after the same script of edits, and over the whole map at a
// stride (data/ground_colour_ref.bin, from tests/reference/make_ground_colour_reference.ts). Bit for bit.
#include "core/jobs.hpp"
#include "terrain/ground_colour.hpp"
#include "terrain/js_math.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {
int fails = 0;
struct Reader {
    std::vector<char> b;
    size_t at = 0;
    template <class T>
    T get() {
        T v;
        std::memcpy(&v, b.data() + at, sizeof v);
        at += sizeof v;
        return v;
    }
};
constexpr const char* kKinds[] = {"road", "yard", "field", "beach", "riverbank", "rock"};

template <class T>
int compare(const T& t, terrain::colour::NoiseCache& cache, Reader& r, int x0, int z0, int w, const char* what) {
    int bad = 0;
    for (int z = 0; z < w; ++z)
        for (int x = 0; x < w; ++x) {
            const auto c = terrain::ground_colour(t, cache, x0 + x, z0 + z);
            const float mine[6] = {c.r, c.g, c.b, c.rocky, c.loose, c.bare};
            for (int k = 0; k < 6; ++k) {
                const float ref = r.get<float>();
                if (std::memcmp(&ref, &mine[k], 4) != 0) {
                    if (bad < 5)
                        std::printf("  %s (%d, %d) value %d: %.9g, browser %.9g\n", what, x0 + x, z0 + z, k, double(mine[k]), double(ref));
                    ++bad;
                }
            }
        }
    return bad;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    Reader r;
    {
        std::ifstream f(data + "/ground_colour_ref.bin", std::ios::binary | std::ios::ate);
        if (!f) {
            std::printf("FATAL cannot read %s/ground_colour_ref.bin\n", data.c_str());
            return 2;
        }
        r.b.resize(size_t(f.tellg()));
        f.seekg(0);
        f.read(r.b.data(), std::streamsize(r.b.size()));
    }
    if (r.get<uint32_t>() != 0x314c4347) {
        std::printf("FATAL bad magic\n");
        return 2;
    }
    // The palette: the native sRGB conversion against three.js's values.
    const auto& P = terrain::colour::palette();
    const terrain::Rgb* table[] = {&P.grass_a, &P.grass_b, &P.grass_dry, &P.grass_lush, &P.gravel, &P.gravel_d, &P.yard,
                                   &P.farmyard, &P.furrow, &P.furrow_l, &P.stubble, &P.dirt_a, &P.dirt_b, &P.cut, &P.pile,
                                   &P.moss, &P.topsoil, &P.wet, &P.deep, &P.sand, &P.rock_high, &P.dune, &P.dune_d,
                                   &P.heather, &P.beach};
    const uint32_t nc = r.get<uint32_t>();
    int pal_bad = 0;
    for (uint32_t k = 0; k < nc; ++k) {
        const uint32_t len = r.get<uint32_t>();
        std::string name(r.b.data() + r.at, len);
        r.at += len;
        const double c[3] = {r.get<double>(), r.get<double>(), r.get<double>()};
        const double m[3] = {table[k]->r, table[k]->g, table[k]->b};
        for (int j = 0; j < 3; ++j)
            if (c[j] != m[j]) {
                std::printf("  palette %s channel %d: %.17g, three.js %.17g\n", name.c_str(), j, m[j], c[j]);
                ++pal_bad;
            }
    }
    std::printf("palette: %u colours, %d channels differ\n", nc, pal_bad);
    fails += pal_bad;

    core::Jobs jobs;
    terrain::CompactTerrain t{terrain::CompactStore(mapgen::build_map(&jobs))};
    // Colour in the reference's order, so each noise lookup is a first or a later one as it was there.
    terrain::colour::NoiseCache cache(size_t(terrain::CompactTerrain::V) * terrain::CompactTerrain::V);
    // The browser's Terrain constructor builds every 64-vertex chunk once, at the level of detail for the
    // starting view (4, 6), and so colours those vertices before anything else does (updateChunks).
    {
        constexpr int CH = 64, CHUNKS = terrain::CompactTerrain::N / CH, STEPS[] = {1, 2, 4, 8};
        constexpr double DIST[] = {24, 60, 140}, span = CH * terrain::CompactTerrain::CELL;
        constexpr double half = terrain::CompactTerrain::HALF;
        int coloured = 0;
        for (int c = 0; c < CHUNKS * CHUNKS; ++c) {
            const int cx = c % CHUNKS, cz = c / CHUNKS;
            const double wx = -half + (cx + 0.5) * span, wz = -half + (cz + 0.5) * span;
            const double d = std::fmax(0.0, js::hypot({4 - wx, 6 - wz}) - span * 0.71);
            int lod = 0;
            while (lod < 3 && d > DIST[lod]) ++lod;
            const int st = STEPS[lod], n = CH / st;
            for (int j = 0; j <= n; ++j)
                for (int k = 0; k <= n; ++k, ++coloured) terrain::ground_colour(t, cache, cx * CH + k * st, cz * CH + j * st);
        }
        std::printf("startup: the browser's first chunk build replayed (%d vertex colourings)\n", coloured);
    }
    const uint32_t wins = r.get<uint32_t>(), W = r.get<uint32_t>();
    constexpr double CELL = terrain::CompactTerrain::CELL, HALF = terrain::CompactTerrain::HALF;
    for (uint32_t w = 0; w < wins; ++w) {
        const int x0 = r.get<int32_t>(), z0 = r.get<int32_t>();
        const uint32_t kind = r.get<uint32_t>();
        const int before = compare(t, cache, r, x0, z0, int(W), "before");
        // The reference's script.
        const double cx = (x0 + W / 2.0) * CELL - HALF, cz = (z0 + W / 2.0) * CELL - HALF;
        auto relax = [&](int n) { for (int k = 0; k < n; ++k) t.relax(4); };
        for (int s = 0; s < 14; ++s) {
            const double x = cx - 4 + s * 0.4, z = cz + 3;
            t.cut(x, z, 0.8, 0.6, 0.45, 0.3, t.height_at(x, z) - 0.6, 0.25);
            relax(1);
        }
        for (int s = 0; s < 6; ++s) t.take(x0 + 20 + s, z0 + 30, 0.3);
        for (int s = 0; s < 6; ++s) t.deposit(cx + 4, cz - 4, 0.5);
        for (int s = 0; s < 8; ++s) t.deposit_at(cx - 3 + s * 0.13, cz - 6, s % 2 ? 0.01 : 0.4);
        relax(3);
        const int after = compare(t, cache, r, x0, z0, int(W), "after");
        std::printf("window %-9s (%d, %d): %d x %d vertices x 6 values; %d differ before the edits, %d after\n", kKinds[kind], x0,
                    z0, W, W, before, after);
        fails += before + after;
    }
    const uint32_t stride = r.get<uint32_t>(), count = r.get<uint32_t>();
    int map_bad = 0;
    constexpr int V = terrain::CompactTerrain::V;
    for (uint32_t k = 0; k < count; ++k) {
        const size_t i = size_t(k) * stride;
        map_bad += compare(t, cache, r, int(i % V), int(i / V), 1, "map");
    }
    std::printf("whole map: %u vertices (every %u-th) x 6 values; %d differ\n", count, stride, map_bad);
    fails += map_bad;
    std::printf(fails ? "ground colours: %d FAILED\n" : "ground colours: all equal to the browser's\n", fails);
    return fails ? 1 : 0;
}
