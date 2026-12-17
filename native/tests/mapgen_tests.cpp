// The native map generation (terrain/mapgen) against the browser's own (data/mapgen_ref.bin, made by
// tests/reference/make_mapgen_reference.ts from src/mapgen.ts, src/noise.ts and the Terrain
// constructor). Every field of the whole 2049 x 2049 map must hash the same, band by band, built on
// one thread and on several; every probe of every mapgen function must match to the bit.
#include "terrain/mapgen.hpp"
#include "terrain/js_trig.hpp"

#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <format>
#include <fstream>
#include <string>
#include <vector>

#include "core/jobs.hpp"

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

struct Reader {
    std::vector<char> d;
    size_t p = 0;
    template <class T>
    T get() {
        T v;
        std::memcpy(&v, d.data() + p, sizeof v);
        p += sizeof v;
        return v;
    }
    template <class T>
    void get(T* out, size_t n) {
        std::memcpy(out, d.data() + p, n * sizeof(T));
        p += n * sizeof(T);
    }
};

const char* kFields[] = {"rock", "bed", "soil", "loose", "fresh", "water", "disturbed", "pressed", "paved", "pavedK", "sand"};

uint32_t fnv(const uint8_t* b, size_t n) {
    uint32_t h = 0x811c9dc5u;
    for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 0x01000193u; }
    return h;
}

// Field k's bytes and element size.
std::pair<const uint8_t*, size_t> field(const terrain::Fields& f, int k) {
    const std::vector<float>* f32[] = {&f.rock, &f.bed, &f.soil, &f.loose, &f.fresh, &f.water};
    const std::vector<uint8_t>* u8[] = {&f.disturbed, &f.pressed, &f.paved, &f.paved_k, &f.sand};
    if (k < 6) return {reinterpret_cast<const uint8_t*>(f32[k]->data()), 4};
    return {u8[k - 6]->data(), 1};
}
double value(const terrain::Fields& f, int k, size_t i) {
    const auto [b, size] = field(f, k);
    if (size == 4) { float v; std::memcpy(&v, b + i * 4, 4); return v; }
    return b[i];
}
bool same(double a, double b) { return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b); }

void compare_map(const char* label, const terrain::Fields& f, uint32_t V, uint32_t bands, uint32_t rows,
                 const std::vector<uint32_t>& hashes, uint32_t stride, const std::vector<double>& sample) {
    int bad_bands = 0;
    for (int k = 0; k < 11; ++k) {
        const auto [b, size] = field(f, k);
        int bad = 0;
        for (uint32_t band = 0; band < bands; ++band) {
            const size_t row = size_t(V) * size, r0 = size_t(band) * rows, r1 = std::min<size_t>(V, r0 + rows);
            if (fnv(b + r0 * row, (r1 - r0) * row) != hashes[size_t(k) * bands + band]) ++bad;
        }
        if (bad) std::printf("  %s: %s differs in %d of %u bands\n", label, kFields[k], bad, bands);
        bad_bands += bad;
    }
    CHECK(bad_bands == 0, "{}: {} field bands differ", label, bad_bands);
    // The sampled values say where and by how much (useful only when a hash differs).
    int bad_values = 0;
    double worst = 0;
    for (size_t s = 0, i = 0; s < sample.size(); s += 11, i += stride)
        for (int k = 0; k < 11; ++k) {
            const double v = value(f, k, i), ref = sample[s + size_t(k)];
            if (!same(v, ref) && !(std::isinf(v) && std::isinf(ref) && v == ref)) {
                if (bad_values < 5) std::printf("  %s: %s at vertex %zu: %.9g vs browser %.9g\n", label, kFields[k], i, v, ref);
                ++bad_values;
                worst = std::max(worst, std::fabs(v - ref));
            }
        }
    CHECK(bad_values == 0, "{}: {} sampled values differ (largest {})", label, bad_values, worst);
}
}  // namespace

int main(int argc, char** argv) {
    using namespace mapgen;
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    Reader r;
    {
        std::ifstream f(data + "/mapgen_ref.bin", std::ios::binary | std::ios::ate);
        if (!f) { std::printf("FATAL %s/mapgen_ref.bin missing\n", data.c_str()); return 2; }
        r.d.resize(size_t(f.tellg()));
        f.seekg(0);
        f.read(r.d.data(), std::streamsize(r.d.size()));
    }
    if (r.get<uint32_t>() != 0x3150414d) { std::printf("FATAL bad magic\n"); return 2; }
    const uint32_t V = r.get<uint32_t>(), bands = r.get<uint32_t>(), rows = r.get<uint32_t>();
    std::vector<uint32_t> hashes(size_t(11) * bands);
    r.get(hashes.data(), hashes.size());
    const uint32_t stride = r.get<uint32_t>();
    std::vector<double> sample(r.get<uint32_t>());
    r.get(sample.data(), sample.size());
    std::vector<double> ref(r.get<uint32_t>());
    r.get(ref.data(), ref.size());
    const uint32_t ntrig = r.get<uint32_t>();
    uint32_t trig_ref[3];
    r.get(trig_ref, 3);
    std::vector<double> trig_first(size_t{r.get<uint32_t>()} * 6);
    r.get(trig_first.data(), trig_first.size());
    CHECK(V == 2049, "V = {}", V);

    // Probes, in the generator's order (same pseudo-random sequence).
    std::vector<double> res;
    auto put = [&](auto... v) { (res.push_back(double(v)), ...); };
    uint32_t a = 20251217u;
    auto rnd = [&] {
        a += 0x6d2b79f5u;
        uint32_t q = a;
        q = (q ^ (q >> 15)) * (q | 1u);
        q ^= q + (q ^ (q >> 7)) * (q | 61u);
        return double(q ^ (q >> 14)) / 4294967296.0;
    };
    auto index_of = [](const auto* p, const auto& v) { return p ? double(p - v.data()) : -1.0; };
    auto probe = [&](double x, double z) {
        const double s = surface_at(x, z), slope = rnd() * 1.2, extra = (rnd() - 0.5) * 4;
        const RiverInfo ri = river_at(x, z);
        put(ri.sd, ri.half_w, ri.level);
        const LakeInfo L = lake_at(x, z);
        put(L.level, L.d);
        const RoadInfo rd = road_at(x, z);
        put(rd.d, rd.d < 1e8 ? rd.y : 0.0);
        put(s, land_at(x, z), water_at(x, z), heath_at(x, z), old_forest_at(x, z), outcrop(x, z), soil_noise(x, z));
        put(index_of(pad_at(x, z, 1.5), pads()), index_of(field_at(x, z, 0.5), fields()), developed(x, z) ? 1 : 0,
            developed(x, z, 4) ? 1 : 0);
        put(fertile(x, z, s, slope) ? 1 : 0, soil_depth_at(x, z, s, slope, outcrop(x, z), soil_noise(x, z)));
        put(finish_surface(x, z, land_at(x, z) + extra), fbm(x * 0.37, z * 0.41, 5), value_noise(x * 3.1, -z * 2.7));
    };
    for (int k = 0; k < 6000; ++k) { const double x = (rnd() - 0.5) * 600; probe(x, (rnd() - 0.5) * 600); }
    for (int k = 0; k < 1500; ++k) { const double x = (rnd() - 0.5) * 1800; probe(x, (rnd() - 0.5) * 1800); }
    const auto& road = road_path();
    for (size_t k = 0; k < road.size(); k += 3) {
        const double x = road[k].x + (rnd() - 0.5) * 12;
        probe(x, road[k].z + (rnd() - 0.5) * 12);
    }
    put(road.size());
    for (const auto& p : road) put(p.x, p.z, p.y, p.dx, p.dz, p.s);
    const auto river = river_path(-320, 320, 3);
    put(river.size());
    for (const auto& p : river) put(p.x, p.z, p.level, p.half_w, p.dx, p.dz);
    for (const auto& p : pads()) put(p.y);

    CHECK(res.size() == ref.size(), "{} probe values, browser {}", res.size(), ref.size());
    size_t differ = 0;
    for (size_t i = 0; i < std::min(res.size(), ref.size()); ++i)
        if (!same(res[i], ref[i]) && !(res[i] != res[i] && ref[i] != ref[i])) {
            if (differ < 5) std::printf("  probe value %zu: %.17g vs browser %.17g\n", i, res[i], ref[i]);
            ++differ;
        }
    std::printf("probes: %zu values, %zu differ\n", ref.size(), differ);
    CHECK(differ == 0, "{} probe values differ", differ);

    // js::sin, js::cos, js::atan2 against V8's Math functions (same inputs as the generator's).
    {
        uint32_t hs[3] = {0x811c9dc5u, 0x811c9dc5u, 0x811c9dc5u};
        auto mix = [&](int j, double v) {
            const uint64_t b = std::bit_cast<uint64_t>(v);
            for (const uint32_t w : {uint32_t(b), uint32_t(b >> 32)}) { hs[j] ^= w; hs[j] *= 0x01000193u; }
        };
        constexpr double PI = 3.141592653589793;
        size_t bad_first = 0;
        for (uint32_t i = 0; i < ntrig; ++i) {
            const double u = rnd();
            const int m = int(i % 8);
            const double x = m == 0 ? PI / 4 + (u - 0.5) * 0.01 : m == 1 ? 3 * PI / 4 + (u - 0.5) * 0.01
                           : m == 2 ? (u - 0.5) * 8 : m == 3 ? (u - 0.5) * 60 : m == 4 ? (u - 0.5) * 2e5
                           : m == 5 ? (u - 0.5) * 1e-6 : m == 6 ? 0.78125 + u * 0.0042 : (u - 0.5) * 2000;
            const double yq = rnd(), xq = rnd();
            const int sel = int(i % 16);
            const double y = sel == 0 ? 0.0 : sel == 1 ? -0.0 : (yq - 0.5) * (sel < 8 ? 600 : 2);
            const double xx = sel == 2 ? 0.0 : sel == 3 ? 1.0 : (xq - 0.5) * (sel % 2 ? 600 : 3);
            const double sn = js::sin(x), cs = js::cos(x), at = js::atan2(y, xx);
            mix(0, sn); mix(1, cs); mix(2, at);
            if (6 * size_t(i) < trig_first.size()) {
                const double* t = &trig_first[6 * size_t(i)];
                if (!same(t[0], x) || !same(t[3], y) || !same(t[4], xx)) { CHECK(false, "trig input {} out of step", i); break; }
                if (!same(t[1], sn) || !same(t[2], cs) || !same(t[5], at)) {
                    if (bad_first < 5)
                        std::printf("  trig %u: sin(%.17g) %.17g vs %.17g, cos %.17g vs %.17g, atan2(%.17g, %.17g) %.17g vs %.17g\n",
                                    i, x, sn, t[1], cs, t[2], y, xx, at, t[5]);
                    ++bad_first;
                }
            }
        }
        std::printf("trig: %u inputs each for sin, cos, atan2: %s\n", ntrig,
                    hs[0] == trig_ref[0] && hs[1] == trig_ref[1] && hs[2] == trig_ref[2] ? "all match V8" : "DIFFER");
        CHECK(hs[0] == trig_ref[0], "sin differs from V8");
        CHECK(hs[1] == trig_ref[1], "cos differs from V8");
        CHECK(hs[2] == trig_ref[2], "atan2 differs from V8");
        CHECK(bad_first == 0, "{} of the first stored trig values differ", bad_first);
    }

    // The whole map, on one thread, then on all of them.
    using Clock = std::chrono::steady_clock;
    auto t0 = Clock::now();
    const terrain::Fields one = build_map();
    const double ms1 = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    compare_map("1 thread", one, V, bands, rows, hashes, stride, sample);
    core::Jobs jobs;
    t0 = Clock::now();
    const terrain::Fields many = build_map(&jobs);
    const double msn = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    compare_map(std::format("{} threads", jobs.threads()).c_str(), many, V, bands, rows, hashes, stride, sample);
    std::printf("map: %u x %u vertices, 11 fields, %u bands each; built in %.0f ms (1 thread), %.0f ms (%u threads)\n",
                V, V, bands, ms1, msn, jobs.threads());

    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
