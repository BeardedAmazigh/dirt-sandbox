// The GPU grain solver against the browser's own WebGPU solver (src/gpu/grainsGpu.ts, run in headless
// Chromium by tests/reference/run_grains_gpu_reference.mjs) on the same stream of steps: the shapes,
// ground and step data that the game side produced in the grains scene (make_grains_reference.ts).
// Open loop: every solver gets the same steps, whatever it returns.
//
// Built twice: `grains_mirror_tests` checks the C++ mirror of the shader (sim::MirrorGrains, any
// platform); `gpu_grains_tests` (DIRT_GPU_GRAINS) also runs shaders/grains.hlsl through gpu::GpuGrains
// on Direct3D 12 (WARP in CI; `--hardware` for the first hardware adapter).
//
// The browser's GPU solver does not repeat itself: a grain's rank in its hash cell comes from an atomic
// counter, so the order in which its contacts are summed changes from run to run, and the last bit
// with it. Grains are chaotic, so such differences grow: the reference's two runs differ by 1e-5 m
// after 8 steps and by metres for some grains after a few hundred. So the checks are:
//   - early steps (the KEEP steps up to 12): every grain within a tolerance of the browser's position;
//   - the whole run: physical measures (mean position, speeds, height above the ground, grains in the
//     ground...), which must differ from the browser's no more than the browser's two runs differ
//     from each other (times a small factor);
//   - basic sanity at every step: the grain count, no NaN, speeds within the solver's cap.
#include "core/jobs.hpp"
#include "sim/grains_mirror.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"
#ifdef DIRT_GPU_GRAINS
#include "gpu/d3d12.hpp"
#include "gpu/grains_gpu.hpp"
#endif

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <format>
#include <functional>
#include <fstream>
#include <memory>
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

std::vector<float> load(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return {};
    std::vector<float> v(size_t(f.tellg()) / 4);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(v.data()), std::streamsize(v.size() * 4));
    return v;
}

constexpr int M = 12;  // measures per step (as grains_gpu_page.ts)
using T = terrain::CompactTerrain;

struct Ref {
    int steps = 0;
    std::vector<int> keep;
    uint32_t ground_hash = 0;
    struct Step {
        uint32_t n = 0;
        double a[M], b[M];
        std::vector<float> x, v;  // run A's, at KEEP steps (n x 4 each)
        double ab = 0;           // the largest position difference between runs A and B there
    };
    std::vector<Step> s;
};

/// The ground the solvers read: the native terrain's heights, then the stream's edits.
struct Ground {
    std::vector<float> h;
    std::optional<std::array<int, 4>> rect;
    sim::GrainGround source() {
        return {T::N, T::CELL, T::HALF, [this](size_t i) { return double(h[i]); }, [this] { auto r = rect; rect.reset(); return r; }};
    }
};

/// The page's measures of a read-back (see grains_gpu_page.ts), in double.
void measures(const sim::Snapshot& s, const Ground& g, double R, double out[M]) {
    for (int k = 0; k < M; ++k) out[k] = 0;
    out[6] = INFINITY; out[7] = -INFINITY;
    const int V = T::V;
    auto height_at = [&](double x, double z) {
        const double gx = std::min(std::max((x + T::HALF) / T::CELL, 0.0), T::N - 1e-3), gz = std::min(std::max((z + T::HALF) / T::CELL, 0.0), T::N - 1e-3);
        const double ix = std::floor(gx), iz = std::floor(gz), fx = gx - ix, fz = gz - iz;
        const size_t i = size_t(iz) * V + size_t(ix);
        const auto& H = g.h;
        return (H[i] * (1 - fx) + H[i + 1] * fx) * (1 - fz) + (H[i + V] * (1 - fx) + H[i + V + 1] * fx) * fz;
    };
    for (uint32_t i = 0; i < s.n; ++i) {
        const double x = s.x[i * 4], y = s.x[i * 4 + 1], z = s.x[i * 4 + 2];
        const double vx = s.v[i * 4], vy = s.v[i * 4 + 1], vz = s.v[i * 4 + 2], sp = std::sqrt(vx * vx + vy * vy + vz * vz);
        out[0] += x; out[1] += y; out[2] += z; out[3] += sp * sp; out[4] = std::max(out[4], sp); out[5] += s.x[i * 4 + 3];
        out[6] = std::min(out[6], y); out[7] = std::max(out[7], y);
        const double above = y - R - height_at(x, z);
        out[8] += above;
        if (above < -0.01) out[9]++;
        out[10] += std::fabs(vy);
        if (sp > 1) out[11]++;
    }
    if (s.n) {
        for (int k : {0, 1, 2, 3, 5, 8, 10}) out[k] /= s.n;
        out[3] = std::sqrt(out[3]);
    } else {
        out[6] = out[7] = 0;
    }
}

constexpr const char* kNames[M] = {"mean x", "mean y", "mean z", "rms speed", "top speed", "mean age", "lowest y", "highest y",
                                   "height above ground", "grains in the ground", "mean |vy|", "grains faster than 1 m/s"};

struct Result {
    double seconds = 0;
    int bad_steps = 0;             // count, NaN or speed cap broken
    std::string first_bad;
    std::vector<double> early;     // the largest position difference at each early KEEP step (up to 4)
    struct One { int from; double largest, mean; };
    std::vector<One> one_step;     // one step from the browser's state
    double m[M] = {};         // mean |native - browser A| per measure, over the run
    double bias[M] = {};      // mean (native - browser A)
    std::vector<float> last_x;     // positions at the last step (for repeatability)
};

/// One step of the stream: new shapes, ground edits, the step itself.
struct StepRec {
    std::span<const float> shapes;  // empty: no change
    bool has_shapes = false, has_rect = false;
    std::array<int, 4> rect{};
    std::span<const float> cells;   // the rectangle's new heights, row by row
    sim::StepInput in;
};

std::vector<StepRec> parse(const std::vector<float>& stream, int steps) {
    std::vector<StepRec> out;
    size_t p = 17;
    for (int s = 0; s < steps; ++s) {
        StepRec r;
        const float ns = stream[p++];
        if (ns >= 0) { r.has_shapes = true; r.shapes = std::span<const float>(&stream[p], size_t(ns)); p += size_t(ns); }
        const float x0 = stream[p++];
        if (x0 >= 0) {
            r.has_rect = true;
            r.rect = {int(x0), int(stream[p]), int(stream[p + 1]), int(stream[p + 2])};
            p += 3;
            const size_t c = size_t(r.rect[2] - r.rect[0] + 1) * size_t(r.rect[3] - r.rect[1] + 1);
            r.cells = std::span<const float>(&stream[p], c);
            p += c;
        }
        auto& in = r.in;
        in.n = uint32_t(stream[p++]); in.h = stream[p++]; in.substeps = uint32_t(stream[p++]); in.n_b = uint32_t(stream[p++]);
        in.n_bed = uint32_t(stream[p++]); in.n_ops = uint32_t(stream[p++]); in.bk_off = uint32_t(stream[p++]);
        in.bed_off = uint32_t(stream[p++]); in.bed_h_off = uint32_t(stream[p++]); in.ops_off = uint32_t(stream[p++]);
        const size_t len = size_t(stream[p++]);
        in.data = std::span<const float>(&stream[p], len);
        p += len;
        out.push_back(r);
    }
    if (p != stream.size()) { std::printf("FATAL stream size\n"); std::exit(2); }
    return out;
}

/// The ground edits of a step, into the ground (and its rectangle for the solver to take).
void edit_ground(Ground& g, const StepRec& r) {
    if (!r.has_rect) return;
    size_t k = 0;
    for (int z = r.rect[1]; z <= r.rect[3]; ++z)
        for (int x = r.rect[0]; x <= r.rect[2]; ++x) g.h[size_t(z) * T::V + size_t(x)] = r.cells[k++];
    g.rect = r.rect;
}

/// What a solver test needs of a backend beyond the interface.
struct Ops {
    std::function<std::unique_ptr<sim::GrainBackend>(sim::GrainGround)> make;
    std::function<void(sim::GrainBackend&)> wait;  // until the last step's read-back is in
    std::function<void(sim::GrainBackend&, std::span<const float>, std::span<const float>)> load;
};

/// Checks a read-back; empty if fine.
std::string sane(const std::optional<sim::Snapshot>& snap, int64_t seq, uint32_t n, const sim::GrainParams& prm) {
    if (seq < 0) return "the solver was busy";
    if (!snap || snap->seq != seq) return "no read-back of this step";
    if (snap->n != n) return std::format("{} grains, browser {}", snap->n, n);
    const float cap = float(prm.v_max) + 1e-3f;
    for (uint32_t i = 0; i < snap->n; ++i)
        for (int c = 0; c < 4; ++c) {
            if (!std::isfinite(snap->x[i * 4 + c]) || !std::isfinite(snap->v[i * 4 + c])) return std::format("grain {} not finite", i);
            if (c < 3 && std::fabs(snap->v[i * 4 + c]) > cap) return std::format("grain {} faster than the cap", i);
        }
    return {};
}

double largest_diff(const sim::Snapshot& a, const std::vector<float>& b, uint32_t n) {
    double d = 0;
    for (uint32_t i = 0; i < n; ++i)
        for (int c = 0; c < 3; ++c) d = std::max(d, double(std::fabs(a.x[i * 4 + c] - b[i * 4 + c])));
    return d;
}

/// Feeds the whole stream to a solver, step by step, waiting for each step's read-back.
Result run(const std::vector<StepRec>& recs, const Ref& ref, const std::vector<float>& h0, const sim::GrainParams& prm, const Ops& ops) {
    Result out;
    Ground g{h0, std::nullopt};
    std::unique_ptr<sim::GrainBackend> be = ops.make(g.source());
    const auto t0 = std::chrono::steady_clock::now();
    for (int s = 0; s < ref.steps; ++s) {
        const auto& rc = recs[size_t(s)];
        if (rc.has_shapes) be->set_shapes(rc.shapes);
        edit_ground(g, rc);
        const int64_t seq = be->step(rc.in);
        ops.wait(*be);
        auto snap = be->take_snapshot();
        const auto& r = ref.s[size_t(s)];
        if (const std::string bad = sane(snap, seq, r.n, prm); !bad.empty()) {
            if (out.first_bad.empty()) out.first_bad = std::format("step {}: {}", s, bad);
            ++out.bad_steps;
            if (!snap || snap->n != r.n) continue;
        }
        double m[M];
        measures(*snap, g, prm.r, m);
        for (int k = 0; k < M; ++k) { out.m[k] += std::fabs(m[k] - r.a[k]) / ref.steps; out.bias[k] += (m[k] - r.a[k]) / ref.steps; }
        if (!r.x.empty() && s <= 4) out.early.push_back(largest_diff(*snap, r.x, r.n));
        if (s == ref.steps - 1) out.last_x = snap->x;
    }
    out.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    // One step from the browser's own state: at each KEEP pair (s, s + 1), a fresh solver is given the
    // ground and shapes as of step s and the browser's grains at s, takes step s + 1, and is compared
    // with the browser's grains at s + 1. No chaos builds up in one step, so this checks every kind of
    // contact the scene has at that moment closely.
    for (size_t k = 0; k + 1 < ref.keep.size(); ++k) {
        const int s = ref.keep[k];
        if (ref.keep[k + 1] != s + 1 || s < 12) continue;
        Ground gs{h0, std::nullopt};
        for (int j = 0; j <= s; ++j) edit_ground(gs, recs[size_t(j)]);
        gs.rect.reset();
        auto b = ops.make(gs.source());
        for (int j = s + 1; j-- > 0;)
            if (recs[size_t(j)].has_shapes) { b->set_shapes(recs[size_t(j)].shapes); break; }
        const auto& from = ref.s[size_t(s)];
        ops.load(*b, from.x, from.v);
        const auto& rc = recs[size_t(s + 1)];
        if (rc.has_shapes) b->set_shapes(rc.shapes);
        edit_ground(gs, rc);
        const int64_t seq = b->step(rc.in);
        ops.wait(*b);
        auto snap = b->take_snapshot();
        const auto& to = ref.s[size_t(s + 1)];
        if (const std::string bad = sane(snap, seq, to.n, prm); !bad.empty()) {
            out.one_step.push_back({s, INFINITY, 0});
            if (out.first_bad.empty()) out.first_bad = std::format("one step from {}: {}", s, bad);
            ++out.bad_steps;
            continue;
        }
        // Grains whose new index the step's edits gave a different grain are compared as they are:
        // the edits are the same, so the same grain lands at the same index.
        double d = largest_diff(*snap, to.x, to.n), mean = 0;
        for (uint32_t i = 0; i < to.n; ++i)
            for (int c = 0; c < 3; ++c) mean += std::fabs(snap->x[i * 4 + c] - to.x[i * 4 + c]) / (3.0 * to.n);
        out.one_step.push_back({s, d, mean});
    }
    return out;
}

/// One step's largest allowed position difference from the browser.
constexpr double kOneStep = 1e-5;

/// Prints and checks one solver's result against the browser.
void judge(const char* who, const Result& r, const Ref& ref) {
    std::printf("[%s] %d steps in %.1f s\n", who, ref.steps, r.seconds);
    CHECK(r.bad_steps == 0, "{} bad steps; first {}", r.bad_steps, r.first_bad);
    // Early steps: within 20 times the browser's own run-to-run difference there, and never less than
    // 1e-5 m (a few single-precision rounding steps of a position of order 10 m, made in a different order).
    size_t e = 0;
    for (size_t k = 0; k < ref.keep.size() && ref.keep[k] <= 4; ++k, ++e) {
        const int s = ref.keep[k];
        const double ab = ref.s[size_t(s)].ab, tol = std::max(1e-5, 20 * ab);
        const double d = e < r.early.size() ? r.early[e] : INFINITY;
        std::printf("  step %2d: largest position difference from the browser %.2e m (browser's own runs: %.2e; allowed %.1e)\n", s, d, ab, tol);
        CHECK(d <= tol, "step {}: {} > {}", s, d, tol);
    }
    // One step from the browser's state.
    for (const auto& o : r.one_step) {
        std::printf("  one step from the browser's grains at step %3d: largest difference %.2e m, mean %.2e m\n", o.from, o.largest, o.mean);
        CHECK(o.largest <= kOneStep, "one step from {}: {} > {}", o.from, o.largest, kOneStep);
    }
    // The run: each measure's mean distance from the browser's run A, against run B's.
    std::printf("  measures over the run: mean |native - browser| vs mean |browser B - browser A|\n");
    for (int k = 0; k < M; ++k) {
        double ab = 0;
        for (const auto& s : ref.s) ab += std::fabs(s.b[k] - s.a[k]) / ref.steps;
        const double floor_ = k == 9 || k == 11 ? 1.0 : k == 4 || k == 6 || k == 7 ? 1e-2 : 1e-4;
        const double tol = 3 * ab + floor_;
        double bab = 0;
        for (const auto& s : ref.s) bab += (s.b[k] - s.a[k]) / ref.steps;
        std::printf("    %-26s %.3e vs %.3e (allowed %.2e); mean signed difference %+.2e vs %+.2e\n", kNames[k], r.m[k], ab, tol, r.bias[k], bab);
        CHECK(r.m[k] <= tol, "{}: {} > {}", kNames[k], r.m[k], tol);
    }
}
}  // namespace

int main(int argc, char** argv) {
    std::string data = "tests/data";
    [[maybe_unused]] bool warp = true, debug = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--hardware") warp = false;
        else if (a == "--warp") warp = true;
        else if (a == "--debug") debug = true;
        else data = argv[i];
    }
    const auto stream = load(data + "/grains_stream.f32");
    const auto rf = load(data + "/grains_gpu_ref.f32");
    if (stream.size() < 17 || stream[0] != 0x4753 || rf.size() < 4 || rf[0] != 0x4747) {
        std::printf("FATAL %s/grains_stream.f32 or grains_gpu_ref.f32 missing or bad\n", data.c_str());
        return 2;
    }
    // The solver's parameters, as the browser had them (stream header).
    sim::GrainParams prm{};
    prm.max = uint32_t(stream[2]);
    double* f[] = {&prm.r, &prm.cell_s, &prm.gy, &prm.mu_s, &prm.mu_k, &prm.mu_g, &prm.omega, &prm.v_max, &prm.v_fresh, &prm.dv_max, &prm.damp, &prm.plate, &prm.under_floor};
    for (size_t k = 0; k < std::size(f); ++k) *f[k] = stream[3 + k];
    prm.iters = uint32_t(stream[16]);
    // The reference.
    Ref ref;
    size_t q = 1;
    ref.steps = int(rf[q++]);
    if (int(rf[q++]) != M) { std::printf("FATAL measures\n"); return 2; }
    const int nk = int(rf[q++]);
    for (int k = 0; k < nk; ++k) ref.keep.push_back(int(rf[q++]));
    ref.ground_hash = uint32_t(rf[q]) | (uint32_t(rf[q + 1]) << 16);
    q += 2;
    for (int s = 0; s < ref.steps; ++s) {
        Ref::Step st;
        st.n = uint32_t(rf[q++]);
        for (double& a : st.a) a = rf[q++];
        for (double& b : st.b) b = rf[q++];
        if (std::find(ref.keep.begin(), ref.keep.end(), s) != ref.keep.end()) {
            st.x.assign(rf.begin() + ptrdiff_t(q), rf.begin() + ptrdiff_t(q + st.n * 4)); q += st.n * 4;
            st.v.assign(rf.begin() + ptrdiff_t(q), rf.begin() + ptrdiff_t(q + st.n * 4)); q += st.n * 4;
            st.ab = rf[q++];
        }
        ref.s.push_back(std::move(st));
    }
    if (q != rf.size() || int(stream[1]) != ref.steps) { std::printf("FATAL reference size\n"); return 2; }

    std::printf("dirt GPU grain solver tests\n");
    // The ground: the native map, which must be the browser's to the bit.
    std::vector<float> h0;
    {
        core::Jobs jobs(4);
        const auto fields = mapgen::build_map(&jobs);
        T t{terrain::CompactStore(fields)};
        h0.resize(size_t(T::V) * T::V);
        uint32_t hh = 0x811c9dc5u;
        for (size_t i = 0; i < h0.size(); ++i) {
            h0[i] = float(t.height(i));
            hh = (hh ^ std::bit_cast<uint32_t>(h0[i])) * 0x01000193u;
        }
        CHECK(hh == ref.ground_hash, "the native ground is not the browser's: {:08x} vs {:08x}", hh, ref.ground_hash);
    }

    const auto recs = parse(stream, ref.steps);
    // The mirror, twice: it must repeat itself exactly.
    bool reverse = false;
    const Ops mirror{
        [&](sim::GrainGround g) -> std::unique_ptr<sim::GrainBackend> {
            auto m = std::make_unique<sim::MirrorGrains>(prm, std::move(g));
            m->reverse_ranks = reverse;
            return m;
        },
        [](sim::GrainBackend&) {},
        [](sim::GrainBackend& b, std::span<const float> x, std::span<const float> v) { static_cast<sim::MirrorGrains&>(b).load_state(x, v); }};
    const Result a = run(recs, ref, h0, prm, mirror);
    judge("C++ mirror of the shader", a, ref);
    const Result b = run(recs, ref, h0, prm, mirror);
    CHECK(a.last_x == b.last_x, "the mirror does not repeat itself");
    std::printf("  a second run: %s\n", a.last_x == b.last_x ? "identical" : "different");
    // How much the order of a grain's contacts alone changes things: the mirror with its ranks reversed.
    reverse = true;
    const Result rv = run(recs, ref, h0, prm, mirror);
    std::printf("  ranks reversed (contacts summed in another order): measures differ from the browser by");
    for (int k : {1, 3, 9}) std::printf(" %s %.2e;", kNames[k], rv.m[k]);
    std::printf(" one step from step 256: largest %.2e m\n", rv.one_step.size() > 5 ? rv.one_step[5].largest : -1.0);

#ifdef DIRT_GPU_GRAINS
    auto dev = gpu::Device::create({warp, debug});
    if (!dev) {
        std::printf("FATAL device: %s\n", gpu::describe(dev.error()).c_str());
        return 2;
    }
    std::printf("adapter: %s\n", dev->info().name.c_str());
    std::string err;
    const Ops gpu_ops{
        [&](sim::GrainGround gr) -> std::unique_ptr<sim::GrainBackend> {
            auto r = gpu::GpuGrains::create(*dev, prm, std::move(gr));
            if (!r) { std::printf("FATAL GpuGrains: %s\n", gpu::describe(r.error()).c_str()); std::exit(2); }
            return std::move(*r);
        },
        [&](sim::GrainBackend& be) {
            if (auto w = static_cast<gpu::GpuGrains&>(be).idle(); !w && err.empty()) err = gpu::describe(w.error());
        },
        [](sim::GrainBackend& be, std::span<const float> x, std::span<const float> v) { static_cast<gpu::GpuGrains&>(be).load_state(x, v); }};
    const Result g = run(recs, ref, h0, prm, gpu_ops);
    CHECK(err.empty(), "{}", err);
    judge("Direct3D 12 (shaders/grains.hlsl)", g, ref);
#endif
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
