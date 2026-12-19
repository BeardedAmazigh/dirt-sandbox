// The native starting water (src/water/water_init.cpp) against the browser's own WaterSim constructor
// on the real map (data/water_init_ref.bin, from tests/reference/make_water_init_reference.ts):
// every array bit for bit, by hash, and every wet cell's values.
#include "core/jobs.hpp"
#include "terrain/mapgen.hpp"
#include "water/water_init.hpp"

#include <bit>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {
uint32_t fnv(const std::vector<float>& a) {
    uint32_t h = 0x811c9dc5u;
    const auto* b = reinterpret_cast<const uint8_t*>(a.data());
    for (size_t i = 0; i < a.size() * 4; ++i) h = (h ^ b[i]) * 0x01000193u;
    return h;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    std::ifstream f(data + "/water_init_ref.bin", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FAIL: no %s/water_init_ref.bin\n", data.c_str()); return 1; }
    std::vector<uint32_t> ref(size_t(f.tellg()) / 4);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 4));
    if (ref.size() < 12 || ref[0] != 0x314e4957u || ref[1] != water::kCoarse) { std::printf("FAIL: bad reference\n"); return 1; }

    core::Jobs jobs;
    const terrain::Fields m = mapgen::build_map(&jobs);
    const water::Coarse c = water::initial_water([&](size_t i) {
        return double(m.rock[i]) + double(m.soil[i]) + double(m.loose[i]);
    });

    int failures = 0;
    const char* names[9] = {"bed", "depth", "river", "outLevel", "rough", "fxp", "fxn", "fzp", "fzn"};
    const std::vector<float>* arrays[9] = {&c.bed, &c.depth, &c.river, &c.out_level, &c.rough, &c.fxp, &c.fxn, &c.fzp, &c.fzn};
    for (int k = 0; k < 9; ++k) {
        const uint32_t h = fnv(*arrays[k]);
        const bool ok = h == ref[2 + k];
        failures += !ok;
        std::printf("  %-8s %s (hash %08x, browser %08x)\n", names[k], ok ? "identical" : "DIFFERS", h, ref[2 + k]);
    }
    const uint32_t count = ref[11];
    if (ref.size() != 12 + size_t(count) * 9) { std::printf("FAIL: reference size\n"); return 1; }
    size_t wet = 0;
    for (size_t i = 0; i < c.depth.size(); ++i) wet += c.depth[i] > 0 || c.river[i] > water::kNone || c.out_level[i] > water::kNone;
    int shown = 0;
    size_t diff = 0;
    double volume = 0;
    for (uint32_t r = 0; r < count; ++r) {
        const uint32_t* row = &ref[12 + size_t(r) * 9];
        const size_t i = row[0];
        for (int k = 1; k < 9; ++k) {
            const float want = std::bit_cast<float>(row[k]), got = (*arrays[k])[i];
            if (std::bit_cast<uint32_t>(got) == row[k]) continue;
            ++diff;
            if (shown++ < 10)
                std::printf("    cell %zu (%zu, %zu) %s: %.9g, browser %.9g\n", i, i % water::kCoarse, i / water::kCoarse,
                            names[k], double(got), double(want));
        }
        volume += c.depth[i];
    }
    std::printf("  %zu wet cells (browser %u), %zu values differ; %.1f m3 of water\n", wet, count, diff, volume * 0.25);
    failures += wet != count || diff != 0;
    std::printf("%s\n", failures ? "FAILED" : "passed");
    return failures ? 1 : 0;
}
