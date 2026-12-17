// The soil grains (sim::GranularSim with sim::ThreadGrains) against the browser's own GranularSim and
// soil-thread code on the real map (data/grains_ref.f64, made by
// tests/reference/make_grains_reference.ts): a heap dropped on the ground, a bucket that digs, lifts
// and dumps into a tipping body, an open blade, a prefilled bucket turned over, the body tipped, and
// the grain budget cut on the way. Every step's step data, grains, loads, heap and ground must match
// the browser's to the bit; the run is then repeated serially, where it must give the same again.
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
#include "ffi/dirt.hpp"
#include "sim/granular.hpp"
#include "sim/thread_grains.hpp"
#include "terrain/js_trig.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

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

struct Ref {
    std::vector<double> v;
    size_t p = 0;
    double next() { return v.at(p++); }
    int i() { return int(next()); }
};

uint32_t fnv_words(const uint32_t* u, size_t n) {
    uint32_t h = 0x811c9dc5u;
    for (size_t i = 0; i < n; ++i) { h ^= u[i]; h *= 0x01000193u; }
    return h;
}
uint32_t hash_f(const std::vector<float>& a, size_t n) {
    std::vector<uint32_t> u(n);
    std::memcpy(u.data(), a.data(), n * 4);
    return fnv_words(u.data(), n);
}
uint32_t hash_b(const std::vector<uint8_t>& a, size_t n) {
    std::vector<uint32_t> u(a.begin(), a.begin() + ptrdiff_t(n));
    return fnv_words(u.data(), n);
}
uint32_t hash_d(const std::vector<double>& a) {  // as hashNums: rounded to float
    std::vector<float> f(a.begin(), a.end());
    return hash_f(f, f.size());
}
bool same(double a, double b) { return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b) || (std::isnan(a) && std::isnan(b)); }

/// The solver, recording each step's input for comparison.
class Recorder final : public sim::GrainBackend {
public:
    explicit Recorder(std::unique_ptr<sim::ThreadGrains> t) : t_(std::move(t)) {}
    uint32_t max() const override { return t_->max(); }
    bool busy() const override { return t_->busy(); }
    bool lost() const override { return t_->lost(); }
    void set_shapes(std::span<const float> d) override { t_->set_shapes(d); }
    int64_t step(const sim::StepInput& in) override {
        len = uint32_t(in.data.size()); n_ops = in.n_ops;
        std::vector<uint32_t> u(in.data.size());
        std::memcpy(u.data(), in.data.data(), u.size() * 4);
        d_hash = fnv_words(u.data(), u.size());
        const int64_t s = t_->step(in);
        slabs = t_->slabs_used();
        return s;
    }
    std::optional<sim::Snapshot> take_snapshot() override { return t_->take_snapshot(); }
    sim::ThreadGrains& inner() { return *t_; }
    uint32_t len = 0, n_ops = 0, d_hash = 0, slabs = 0;

private:
    std::unique_ptr<sim::ThreadGrains> t_;
};

struct Run {
    size_t steps_diff = 0, first_step = SIZE_MAX;
    std::string first;
    uint32_t max_n = 0, max_slabs = 0, misses = 0, tiles = 0;
    double seconds = 0;
    std::vector<float> x, v;
};

Run run(const Ref& ref0, const terrain::Fields& fields, core::Jobs* jobs) {
    Ref ref = ref0;
    Run out;
    terrain::CompactTerrain t{terrain::CompactStore(fields)};
    using T = terrain::CompactTerrain;
    const int K = ref.i(), STEPS = ref.i();
    sim::ThreadGrains::Ground g{T::N, T::CELL, T::HALF, [&t](size_t i) { return t.height(i); }, [&t] { return t.take_gpu_rect(); }};
    auto tg = sim::ThreadGrains::create(sim::grain::params(), g, uint32_t(K), jobs);
    if (!tg) { std::printf("FATAL %s\n", tg.error().message.c_str()); std::exit(2); }
    auto rec_owned = std::make_unique<Recorder>(std::move(*tg));
    Recorder* rec = rec_owned.get();
    sim::GranularSim<T> sim(t, std::move(rec_owned));
    std::vector<double> clod_log, cut_log;
    sim.on_native_cut = [&](double x, double y, double z, double vol, double spread) { cut_log.insert(cut_log.end(), {x, y, z, vol, spread}); };

    size_t fails_now = 0;
    auto fail = [&](size_t step, std::string what) {
        ++fails_now;
        if (out.first.empty()) { out.first = std::move(what); out.first_step = step; }
    };
    // Shapes.
    const int nshapes = ref.i();
    std::vector<std::vector<double>> tris(static_cast<size_t>(nshapes));
    std::vector<bool> open(static_cast<size_t>(nshapes));
    for (int k = 0; k < nshapes; ++k) {
        open[size_t(k)] = ref.i() != 0;
        const int nv = ref.i();
        for (int j = 0; j < nv * 3; ++j) tris[size_t(k)].push_back(ref.next());
    }
    sim::BedSpec spec{};
    for (double* f : {&spec.half_w, &spec.z_tail, &spec.z_ramp, &spec.z_front, &spec.floor_y, &spec.lip_y, &spec.bottom_y, &spec.wall_top, &spec.front_top, &spec.wall})
        *f = ref.next();
    struct Want { std::vector<double> head; std::vector<double> hull; };
    std::vector<Want> want(static_cast<size_t>(nshapes));
    for (auto& w : want) {
        for (int j = 0; j < 15; ++j) w.head.push_back(ref.next());
        for (int j = 0; j < int(w.head[7]) * 2; ++j) w.hull.push_back(ref.next());
    }
    const int wx0 = ref.i(), wx1 = ref.i(), wz0 = ref.i(), wz1 = ref.i();
    auto read_mat = [&] {
        sim::Mat4 m;
        for (double& e : m.e) e = ref.next();
        return m;
    };
    std::vector<sim::Mat4> at(4);
    for (auto& m : at) m = read_mat();
    for (int k = 0; k < nshapes; ++k) sim.attach_bucket(at[size_t(k)], tris[size_t(k)], open[size_t(k)]);
    sim::Bed& bed = sim.attach_bed(at[3], spec);
    for (int k = 0; k < nshapes; ++k) {
        const auto& S = sim.bucket(size_t(k)).shape;
        const auto& w = want[size_t(k)];
        std::vector<float> cav(S.cavity.begin(), S.cavity.end());
        const double got[] = {S.ok ? 1.0 : 0.0, S.cx, S.half_w, S.gy0, S.gz0, double(S.gw), double(S.gh), double(S.hull.size()), double(S.mouth_edge),
                              S.cavity_volume, S.chord_d, double(hash_f(S.dist, S.dist.size())), double(hash_b(S.cavity, S.cavity.size())),
                              double(hash_b(S.hull_mask, S.hull_mask.size())), sim.bucket(size_t(k)).radius};
        for (int j = 0; j < 15; ++j)
            if (!same(got[j], w.head[size_t(j)])) fail(0, std::format("shape {} field {}: native {} browser {}", k, j, got[j], w.head[size_t(j)]));
        for (size_t j = 0; j < S.hull.size() && j * 2 + 1 < w.hull.size(); ++j)
            if (!same(S.hull[j].x, w.hull[j * 2]) || !same(S.hull[j].y, w.hull[j * 2 + 1])) fail(0, std::format("shape {} hull point {}", k, j));
    }
    auto ground_hash = [&] {
        std::vector<float> a;
        for (int z = wz0; z <= wz1; ++z)
            for (int x = wx0; x <= wx1; ++x) {
                const size_t i = t.index(x, z);
                a.push_back(t.rock(i)); a.push_back(t.soil(i)); a.push_back(t.loose(i));
            }
        return hash_f(a, a.size());
    };
    const auto t0 = std::chrono::steady_clock::now();
    for (int s = 0; s < STEPS; ++s) {
        fails_now = 0;
        sim.limit = uint32_t(ref.i());
        for (int k = 0; k < nshapes; ++k) sim.bucket(size_t(k)).world = read_mat();
        bed.world = read_mat();
        const int nact = ref.i();
        for (int a = 0; a < nact; ++a) {
            const int type = ref.i();
            if (type == 1) {
                double v[6];
                for (double& x : v) x = ref.next();
                const bool ok = sim.spill(v[0], v[1], v[2], v[3], v[4], v[5]);
                if (ok != (ref.next() != 0)) fail(size_t(s), "spill accepted differently");
            } else if (type == 4) {
                const int k = ref.i();
                sim.prefill(sim.bucket(size_t(k)), ref.next());
            } else if (type == 2) {
                const int k = ref.i();
                const bool commit = ref.i() != 0;
                const auto r = sim.excavate(sim.bucket(size_t(k)), commit);
                const double c = ref.next(), p = ref.next(), nv = ref.next();
                if (!same(r.cut, c) || !same(r.pushed, p) || !same(r.native, nv))
                    fail(size_t(s), std::format("excavate bucket {} commit {}: native {} {} {} browser {} {} {}", k, commit, r.cut, r.pushed, r.native, c, p, nv));
            } else if (type == 3) {
                const int k = ref.i();
                double v[5];
                for (double& x : v) x = ref.next();
                const bool hit = sim.bucket_touches(sim.bucket(size_t(k)), v[0], v[1], v[2], v[3], v[4]);
                if (hit != (ref.next() != 0)) fail(size_t(s), "bucket touches differently");
            } else {
                std::printf("FATAL bad action %d\n", type);
                std::exit(2);
            }
        }
        sim.step(1.0 / 60);
        for (const auto& c : sim.clods) clod_log.insert(clod_log.end(), {c.x, c.z, c.scale, double(c.tint)});
        sim.clods.clear();
        const uint32_t n = sim.count();
        out.max_n = std::max(out.max_n, n);
        out.max_slabs = std::max(out.max_slabs, rec->slabs);
        auto expect = [&](const char* what, double got) {
            const double w = ref.next();
            if (!same(got, w)) fail(size_t(s), std::format("{}: native {} browser {}", what, got, w));
        };
        expect("grains", n);
        expect("step data length", rec->len);
        expect("edits", rec->n_ops);
        expect("step data hash", rec->d_hash);
        expect("slabs", rec->slabs);
        expect("x hash", hash_f(sim.positions(), size_t(n) * 3));
        expect("v hash", hash_f(sim.velocities(), size_t(n) * 3));
        expect("still hash", hash_f(sim.still(), n));
        expect("age hash", hash_f(sim.age(), n));
        expect("in-bucket hash", hash_b(sim.in_bucket(), n));
        for (int k = 0; k < nshapes; ++k) {
            const auto& b = sim.bucket(size_t(k));
            expect("load", b.load);
            expect("dragged", b.dragged);
            expect("rest version", b.rest_ver);
        }
        expect("bed heap hash", hash_f(bed.h, bed.h.size()));
        expect("bed pour hash", hash_f(bed.pour, bed.pour.size()));
        expect("poured", bed.poured);
        expect("excavated", sim.excavated);
        expect("carry", sim.carry());
        expect("volume", sim.volume());
        expect("ground hash", ground_hash());
        expect("clods", double(clod_log.size() / 4));
        expect("clod hash", hash_d(clod_log));
        expect("cuts", double(cut_log.size() / 5));
        expect("cut hash", hash_d(cut_log));
        if (fails_now) ++out.steps_diff;
        if (rec->lost()) { fail(size_t(s), "solver lost: " + rec->inner().error()); break; }
    }
    out.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    out.misses = rec->inner().ground_misses();
    out.tiles = rec->inner().tiles_loaded();
    // Final state in full.
    const uint32_t n = uint32_t(ref.i());
    size_t diff = 0;
    auto cmp = [&](const char* what, double got) {
        const double w = ref.next();
        if (!same(got, w) && !diff++) fail(SIZE_MAX, std::format("final {}: native {} browser {}", what, got, w));
    };
    if (n != sim.count()) fail(SIZE_MAX, "final grain count");
    else {
        for (size_t i = 0; i < size_t(n) * 3; ++i) cmp("x", sim.positions()[i]);
        for (size_t i = 0; i < size_t(n) * 3; ++i) cmp("v", sim.velocities()[i]);
        for (size_t i = 0; i < n; ++i) cmp("still", sim.still()[i]);
        for (size_t i = 0; i < n; ++i) cmp("age", sim.age()[i]);
        for (size_t i = 0; i < n; ++i) cmp("in bucket", sim.in_bucket()[i]);
        const size_t hl = size_t(ref.i());
        for (size_t i = 0; i < hl; ++i) cmp("bed heap", bed.h[i]);
        for (size_t i = 0; i < bed.pour.size(); ++i) cmp("bed pour", bed.pour[i]);
        for (int z = wz0; z <= wz1; ++z)
            for (int x = wx0; x <= wx1; ++x) {
                const size_t i = t.index(x, z);
                cmp("rock", t.rock(i)); cmp("soil", t.soil(i)); cmp("loose", t.loose(i));
            }
        const size_t nc = size_t(ref.i());
        if (nc != clod_log.size()) fail(SIZE_MAX, "clod count");
        else for (size_t i = 0; i < nc; ++i) cmp("clod", clod_log[i]);
        const size_t ncut = size_t(ref.i());
        if (ncut != cut_log.size()) fail(SIZE_MAX, "cut count");
        else for (size_t i = 0; i < ncut; ++i) cmp("cut", cut_log[i]);
        // V8's arc cosine on the reference's 2M inputs (three.js's slerp uses it): a hash of every result and
        // the first 2000 values. The generator is the reference's mulberry32, seed 4711.
        {
            const size_t na = size_t(ref.next());
            const uint32_t want = uint32_t(ref.next());
            uint32_t a = 4711, h = 0x811c9dc5u;
            auto rnd = [&a] {
                a += 0x6d2b79f5u;
                uint32_t t = a;
                t = (t ^ (t >> 15)) * (t | 1u);
                t ^= t + (t ^ (t >> 7)) * (t | 61u);
                return double(t ^ (t >> 14)) / 4294967296.0;
            };
            const double special[] = {-1, 1, 0, -0.0, 0.5, -0.5, 0.9995, 1e-20, -1e-20, 0.4999999999999999,
                                      -0.5000000000000001, 1 - 0x1p-52};
            const size_t ns = std::size(special);
            for (size_t k = 0; k < na; ++k) {
                const double x = k < ns ? special[k] : (rnd() * 2 - 1) * (k % 3 ? 1 : k % 2 ? 0.4 : 1e-3);
                const double r = js::acos(x);
                if (k < 2000) cmp("acos", r);
                const uint64_t b = std::bit_cast<uint64_t>(r);
                h = (h ^ uint32_t(b)) * 0x01000193u;
                h = (h ^ uint32_t(b >> 32)) * 0x01000193u;
            }
            if (h != want) fail(SIZE_MAX, "acos hash");
        }
        if (ref.next() != 0x444e45) fail(SIZE_MAX, "reference end marker");
    }
    out.x.assign(sim.positions().begin(), sim.positions().begin() + ptrdiff_t(n) * 3);
    out.v.assign(sim.velocities().begin(), sim.velocities().begin() + ptrdiff_t(n) * 3);
    return out;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    Ref ref;
    {
        std::ifstream f(data + "/grains_ref.f64", std::ios::binary | std::ios::ate);
        if (!f) { std::printf("FATAL %s/grains_ref.f64 missing\n", data.c_str()); return 2; }
        ref.v.resize(size_t(f.tellg()) / 8);
        f.seekg(0);
        f.read(reinterpret_cast<char*>(ref.v.data()), std::streamsize(ref.v.size() * 8));
    }
    if (ref.next() != 0x314e5247) { std::printf("FATAL bad magic\n"); return 2; }
    if (auto r = dirt::check_abi(); !r) { std::printf("FATAL %s\n", r.error().message.c_str()); return 2; }
    std::printf("dirt grains tests\n");
    core::Jobs jobs(4);
    const auto fields = mapgen::build_map(&jobs);

    const Run a = run(ref, fields, &jobs);
    std::printf("  4 slabs on 4 threads: most grains %u, most slabs %u, %.2f s; %zu steps differ%s%s\n", a.max_n, a.max_slabs, a.seconds,
                a.steps_diff, a.first.empty() ? "" : std::format("; first (step {}): ", a.first_step == SIZE_MAX ? -1 : int(a.first_step)).c_str(),
                a.first.c_str());
    std::printf("  ground window: %u tiles held at the end, %u reads missed the tiles\n", a.tiles, a.misses);
    CHECK(a.first.empty(), "{}", a.first);
    CHECK(a.max_slabs == 4, "the heap must spread over 4 slabs: {}", a.max_slabs);
    CHECK(a.misses == 0);

    const Run b = run(ref, fields, nullptr);
    std::printf("  the same, serially: %.2f s; %s\n", b.seconds, b.first.empty() ? "identical to the browser" : b.first.c_str());
    CHECK(b.first.empty(), "{}", b.first);
    CHECK(a.x == b.x && a.v == b.v);

    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
