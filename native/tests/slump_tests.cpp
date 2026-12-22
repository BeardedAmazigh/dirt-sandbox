// Ground slumping tests. Usage: dirt_slump_tests <data dir>
//   1. The C++ reference port computes exactly what the browser computes (tests/data/slump_ref.f32,
//      recorded from src/terrain.ts by tests/reference/make_slump_reference.ts).
//   2. The flux version, against the reference: volume kept, settled (no slope left over the start
//      angle), heaps of the same height, radius and flank angle, no directional bias; and the same
//      result on 1 and 4 threads.
#include "core/jobs.hpp"
#include "slump_metrics.hpp"
#include "slump_scenes.hpp"
#include "terrain/slump_flux.hpp"
#include "terrain/slump_reference.hpp"

#include <bit>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <format>
#include <fstream>
#include <string>
#include <string_view>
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
template <class Slumper>
int settle(Slumper& s, terrain::Ground& g, int max_steps = 600) {
    int steps = 0;
    while (s.dirty_blocks() > 0 && steps < max_steps) { s.relax(g, 4); ++steps; }
    return steps;
}

void print(const char* who, int steps, const scenes::Metrics& m) {
    std::printf("    %-9s %3d steps  volume %8.4f m3  top %.3f m  radius %.2f m  flank %.1f deg  steepest %.1f deg"
                "  centre (%+.3f, %+.3f) m  reach +x %.2f -x %.2f +z %.2f -z %.2f  unstable %u\n",
                who, steps, m.volume, m.top, m.radius, m.flank_deg, m.steepest_deg, m.cx, m.cz, m.reach[0], m.reach[1],
                m.reach[2], m.reach[3], m.unstable);
    if (m.wet_flank_deg > 0) std::printf("    %-5s under water: flank %.1f deg  steepest %.1f deg\n", "", m.wet_flank_deg, m.wet_steepest_deg);
}

void test_flux_against_reference() {
    core::Jobs four(4);
    for (const auto& sc : scenes::kScenes) {
        std::printf("  %s: %s\n", sc.name, sc.what);
        terrain::Ground ref, one, many;
        terrain::ReferenceSlump rs(ref);
        terrain::FluxSlump f1(one), f4(many, {}, &four);
        scenes::build(sc, ref, [&](uint32_t x, uint32_t z) { rs.mark(x, z); });
        scenes::build(sc, one, [&](uint32_t x, uint32_t z) { f1.mark(x, z); });
        scenes::build(sc, many, [&](uint32_t x, uint32_t z) { f4.mark(x, z); });
        const auto start = scenes::measure(sc, ref);
        const int sr = settle(rs, ref), s1 = settle(f1, one), s4 = settle(f4, many);
        const auto mr = scenes::measure(sc, ref), m1 = scenes::measure(sc, one);
        print("reference", sr, mr);
        print("flux", s1, m1);
        CHECK(one.loose == many.loose && one.soil == many.soil && one.disturbed == many.disturbed && one.fresh == many.fresh,
              "{}: 1 and 4 threads must agree bit for bit", sc.name);
        CHECK(s1 < 600 && m1.unstable == 0, "{}: the flux version must settle ({} steps, {} unstable)", sc.name, s1, m1.unstable);
        CHECK(std::abs(m1.volume - start.volume) < 1e-4 * std::max(1.0, std::abs(start.volume)) + 1e-4,
              "{}: volume {} -> {}", sc.name, start.volume, m1.volume);
        CHECK(std::abs(m1.top - mr.top) < 0.1 * std::max(0.5, std::abs(mr.top)), "{}: top {} vs {}", sc.name, m1.top, mr.top);
        CHECK(std::abs(m1.radius - mr.radius) < 0.1 * mr.radius + 0.25, "{}: radius {} vs {}", sc.name, m1.radius, mr.radius);
        CHECK(std::abs(m1.flank_deg - mr.flank_deg) < 3, "{}: flank {} vs {}", sc.name, m1.flank_deg, mr.flank_deg);
        CHECK(m1.steepest_deg < 38.5 || std::string_view(sc.name) == "pit", "{}: steepest loose slope {}", sc.name, m1.steepest_deg);
        const std::string rf = scenes::repose_fault(sc, m1);
        CHECK(rf.empty(), "{}: angle of repose: {}", sc.name, rf);
        const std::string_view name = sc.name;
        if (name == "dump" || name == "pit" || name == "ridge") {
            // Symmetric scenes: the heap must stay centred and reach equally far each way.
            CHECK(std::hypot(m1.cx, m1.cz) < 0.01, "{}: centre moved ({}, {})", sc.name, m1.cx, m1.cz);
            CHECK(std::abs(m1.reach[0] - m1.reach[1]) <= 0.25 && std::abs(m1.reach[2] - m1.reach[3]) <= 0.25, "{}: uneven reach", sc.name);
        }
        if (name == "mud") CHECK(m1.reach[1] > m1.reach[0] + 0.5, "mud must spread further on the wet side");
        if (name == "slope") CHECK(m1.cx < 0, "the heap must move downhill (-x)");
    }
}
}  // namespace

int main(int argc, char** argv) {
    data_dir = argc > 1 ? argv[1] : "tests/data";
    const std::pair<const char*, void (*)()> tests[] = {
        {"reference port matches browser", test_reference_matches_browser},
        {"flux version against the reference", test_flux_against_reference},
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
