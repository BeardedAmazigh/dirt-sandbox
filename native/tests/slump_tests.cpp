// Ground slumping tests. Usage: dirt_slump_tests <data dir>
//   1. The C++ reference port computes exactly what the browser computes (tests/data/slump_ref.f32,
//      recorded from src/terrain.ts by tests/reference/make_slump_reference.ts).
#include "slump_scenes.hpp"
#include "terrain/slump_reference.hpp"

#include <bit>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <format>
#include <fstream>
#include <string>
#include <vector>

namespace {
int failures = 0, checks = 0;
#define CHECK(c, ...)                                                                                     \
    do {                                                                                                  \
        ++checks;                                                                                         \
        if (!(c)) {                                                                                       \
            ++failures;                                                                                   \
            std::printf("  FAIL %s:%d: %s %s\n", __FILE__, __LINE__, #c, std::format("" __VA_ARGS__).c_str()); \
        }                                                                                                 \
    } while (0)
std::string data_dir;

struct Reader {
    std::vector<float> v;
    size_t at = 0;
    explicit Reader(const std::string& name) {
        std::ifstream f(std::filesystem::path(data_dir) / name, std::ios::binary);
        if (!f) { std::printf("  FATAL cannot read %s/%s\n", data_dir.c_str(), name.c_str()); std::exit(2); }
        f.seekg(0, std::ios::end);
        v.resize(size_t(f.tellg()) / 4);
        f.seekg(0);
        f.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * 4));
    }
    float f() { return v.at(at++); }
    uint32_t u() { return uint32_t(f()); }
    bool done() const { return at == v.size(); }
};
bool same(float a, float b) { return std::bit_cast<uint32_t>(a) == std::bit_cast<uint32_t>(b); }

void test_reference_matches_browser() {
    Reader r("slump_ref.f32");
    const uint32_t ns = r.u(), R = r.u(), nsnap = r.u();
    std::vector<uint32_t> snaps(nsnap);
    for (auto& s : snaps) s = r.u();
    CHECK(ns == scenes::kScenes.size(), "{} scenes in the file", ns);
    for (uint32_t s = 0; s < ns && s < scenes::kScenes.size(); ++s) {
        const auto& sc = scenes::kScenes[s];
        const uint32_t cx = r.u(), cz = r.u(), steps = r.u();
        r.f();  // total at the start
        CHECK(cx == sc.cx && cz == sc.cz, "scene {} centre", sc.name);
        terrain::Ground g;
        terrain::ReferenceSlump slump(g);
        scenes::build(sc, g, [&](uint32_t x, uint32_t z) { slump.mark(x, z); });
        size_t diff = 0, values = 0;
        std::string first;
        uint32_t snap = 0;
        for (uint32_t step = 1; step <= steps; ++step) {
            slump.relax(g, 4);
            if (snap < nsnap && step == snaps[snap]) {
                ++snap;
                for (uint32_t iz = cz - R; iz <= cz + R; ++iz)
                    for (uint32_t ix = cx - R; ix <= cx + R; ++ix) {
                        const size_t i = g.index(ix, iz);
                        const float got[4] = {g.soil[i], g.loose[i], float(g.disturbed[i]), g.fresh[i]};
                        for (int k = 0; k < 4; ++k) {
                            const float want = r.f();
                            ++values;
                            if (!same(got[k], want) && !diff++)
                                first = std::format("step {} vertex ({}, {}) field {}: native {} browser {}", step, ix, iz, k, got[k], want);
                        }
                    }
                double soil = 0, loose = 0, dist = 0;
                for (size_t i = 0; i < g.soil.size(); ++i) {
                    soil += double(g.soil[i]) - 10;
                    loose += g.loose[i];
                    dist += g.disturbed[i];
                }
                const float want[4] = {r.f(), r.f(), r.f(), r.f()};
                const float got[4] = {float(soil), float(loose), float(dist), float(slump.dirty_blocks())};
                for (int k = 0; k < 4; ++k) {
                    ++values;
                    if (!same(got[k], want[k]) && !diff++)
                        first = std::format("step {} map total {}: native {} browser {}", step, k, got[k], want[k]);
                }
            }
        }
        std::printf("  %-6s %u steps: %zu of %zu values differ from the browser%s%s\n", sc.name, steps, diff, values,
                    diff ? "; first: " : "", first.c_str());
        CHECK(diff == 0, "{}", sc.name);
    }
    CHECK(r.done());
}
}  // namespace

int main(int argc, char** argv) {
    data_dir = argc > 1 ? argv[1] : "tests/data";
    const std::pair<const char*, void (*)()> tests[] = {
        {"reference port matches browser", test_reference_matches_browser},
    };
    for (auto& [name, f] : tests) {
        const int before = failures;
        std::printf("[%s]\n", name);
        f();
        std::printf("  %s\n", failures == before ? "ok" : "FAILED");
    }
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
