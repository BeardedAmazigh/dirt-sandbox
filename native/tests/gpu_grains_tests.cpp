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
//   - early steps (the KEEP steps up to 12): every grain within a tolerance of the browser's position
//     (on a graphics card, a grain beyond it must be one that the card's allowed rounding moves as far: Rounding);
//   - the whole run: physical measures (mean position, speeds, height above the ground, grains in the
//     ground...), which must differ from the browser's no more than the browser's two runs differ
//     from each other (times a small factor);
//   - basic sanity at every step: the grain count, no NaN, speeds within the solver's cap.
#include "core/jobs.hpp"
#include "sim/granular.hpp"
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
#include <future>
#include <fstream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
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
    std::vector<std::vector<float>> early;  // each grain's position difference at each early KEEP step (up to 4)
    struct One { int from; std::vector<float> d; double mean; };  // d: each grain's difference (empty: a bad step)
    std::vector<One> one_step;     // one step from the browser's state
    double m[M] = {};         // mean |native - browser A| per measure, over the run
    double bias[M] = {};      // mean (native - browser A)
    std::vector<float> last_x;     // positions at the last step (for repeatability)
    // Each step's lowest grain: step, its y, the browser's lowest y (runs A and B), its x and z, the ground
    // under it, its index, grains in play. For explaining a "lowest y" difference (--gpu-repeat).
    std::vector<std::array<double, 9>> low;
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

/// Each grain's largest coordinate difference.
std::vector<float> diffs(const sim::Snapshot& a, const std::vector<float>& b, uint32_t n) {
    std::vector<float> d(n);
    for (uint32_t i = 0; i < n; ++i)
        for (int c = 0; c < 3; ++c) d[i] = std::max(d[i], std::fabs(a.x[i * 4 + c] - b[i * 4 + c]));
    return d;
}

/// Feeds the whole stream to a solver, step by step, waiting for each step's read-back.
/// `early_only`: no further than the early steps (and the single steps), without the measures over the run.
Result run(const std::vector<StepRec>& recs, const Ref& ref, const std::vector<float>& h0, const sim::GrainParams& prm, const Ops& ops, bool early_only = false) {
    Result out;
    Ground g{h0, std::nullopt};
    std::unique_ptr<sim::GrainBackend> be = ops.make(g.source());
    const auto t0 = std::chrono::steady_clock::now();
    for (int s = 0; s < (early_only ? std::min(5, ref.steps) : ref.steps); ++s) {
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
        {
            uint32_t lo = 0;
            for (uint32_t i = 1; i < snap->n; ++i)
                if (snap->x[i * 4 + 1] < snap->x[lo * 4 + 1]) lo = i;
            if (snap->n) {
                const double lx = snap->x[lo * 4], lz = snap->x[lo * 4 + 2];
                const double gx = std::clamp((lx + T::HALF) / T::CELL, 0.0, T::N - 1e-3), gz = std::clamp((lz + T::HALF) / T::CELL, 0.0, T::N - 1e-3);
                const size_t gi = size_t(std::floor(gz)) * T::V + size_t(std::floor(gx));
                out.low.push_back({double(s), m[6], r.a[6], r.b[6], lx, lz, double(g.h[gi]), double(lo), double(snap->n)});
            }
        }
        for (int k = 0; k < M; ++k) { out.m[k] += std::fabs(m[k] - r.a[k]) / ref.steps; out.bias[k] += (m[k] - r.a[k]) / ref.steps; }
        if (!r.x.empty() && s <= 4) out.early.push_back(diffs(*snap, r.x, r.n));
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
            out.one_step.push_back({s, {}, 0});
            if (out.first_bad.empty()) out.first_bad = std::format("one step from {}: {}", s, bad);
            ++out.bad_steps;
            continue;
        }
        // Grains whose new index the step's edits gave a different grain are compared as they are:
        // the edits are the same, so the same grain lands at the same index.
        double mean = 0;
        for (uint32_t i = 0; i < to.n; ++i)
            for (int c = 0; c < 3; ++c) mean += std::fabs(snap->x[i * 4 + c] - to.x[i * 4 + c]) / (3.0 * to.n);
        out.one_step.push_back({s, diffs(*snap, to.x, to.n), mean});
    }
    return out;
}

/// One step's largest allowed position difference from the browser.
constexpr double kOneStep = 1e-5;

/// The allowance for measure k (as judge() sets it).
double tol_of(const Ref& ref, int k) {
    double ab = 0;
    for (const auto& st : ref.s) ab += std::fabs(st.b[k] - st.a[k]) / ref.steps;
    const double floor_ = k == 9 || k == 11 ? 1.0 : k == 4 || k == 6 || k == 7 ? 1e-2 : 1e-4;
    return 3 * ab + floor_;
}
/// Where a run's lowest grain parted from the browser's: every 50th step, then the 8 steps furthest apart.
void print_low(const Result& r) {
    std::printf("      step  lowest_y   browser_A  browser_B   at_x      at_z     ground   grain   n\n");
    auto row = [](const std::array<double, 9>& l) {
        std::printf("      %4.0f  %+.4f   %+.4f    %+.4f    %+8.3f  %+8.3f  %+.4f  %5.0f  %4.0f\n", l[0], l[1], l[2], l[3], l[4], l[5], l[6], l[7], l[8]);
    };
    for (size_t i = 0; i < r.low.size(); i += 50) row(r.low[i]);
    std::vector<size_t> idx(r.low.size());
    for (size_t i = 0; i < idx.size(); ++i) idx[i] = i;
    std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return std::fabs(r.low[a][1] - r.low[a][2]) > std::fabs(r.low[b][1] - r.low[b][2]); });
    std::printf("      furthest from the browser:\n");
    for (size_t i = 0; i < std::min<size_t>(8, idx.size()); ++i) row(r.low[idx[i]]);
}
/// How far a graphics card's own rounding may move each grain: Direct3D allows a division or a square root to be 1 ULP
/// off, and a grain at the edge of a contact (just touching or not, sticking or sliding) can turn that into far more than
/// kOneStep. Per grain, the largest difference among mirrors with such rounding, so every other grain keeps the plain limit.
struct Rounding { std::vector<std::vector<float>> early, one_step; };
void widen(std::vector<float>& a, const std::vector<float>& b) {
    a.resize(std::max(a.size(), b.size()));
    for (size_t i = 0; i < b.size(); ++i) a[i] = std::max(a[i], b[i]);
}
/// One solver's differences against the limit, and against what rounding explains for the grains beyond it.
struct Verdict { double largest = 0; uint32_t grain = 0, beyond = 0, unexplained = 0; };
Verdict weigh(const std::vector<float>& d, double tol, const std::vector<float>* rounding) {
    Verdict v;
    if (d.empty()) { v.largest = INFINITY; v.unexplained = 1; }
    for (uint32_t i = 0; i < d.size(); ++i) {
        if (d[i] > v.largest) { v.largest = d[i]; v.grain = i; }
        if (d[i] <= tol) continue;
        ++v.beyond;
        const float may = rounding && i < rounding->size() ? (*rounding)[i] : 0.f;
        if (rounding) std::printf("    grain %u: %.2e m; a card's rounding alone moves it up to %.2e m\n", i, d[i], may);
        if (!rounding || !(d[i] <= may + tol)) ++v.unexplained;  // (the seeds only sample the rounding: the plain limit on top)
    }
    return v;
}
/// Prints and checks one solver's result against the browser. `rounding`: for a graphics card (none: exact rounding).
void judge(const char* who, const Result& r, const Ref& ref, const Rounding* rounding = nullptr) {
    std::printf("[%s] %d steps in %.1f s\n", who, ref.steps, r.seconds);
    CHECK(r.bad_steps == 0, "{} bad steps; first {}", r.bad_steps, r.first_bad);
    // Early steps: within 20 times the browser's own run-to-run difference there, and never less than
    // 1e-5 m (a few single-precision rounding steps of a position of order 10 m, made in a different order).
    size_t e = 0;
    for (size_t k = 0; k < ref.keep.size() && ref.keep[k] <= 4; ++k, ++e) {
        const int s = ref.keep[k];
        const double ab = ref.s[size_t(s)].ab, tol = std::max(1e-5, 20 * ab);
        const Verdict v = weigh(e < r.early.size() ? r.early[e] : std::vector<float>{}, tol, rounding ? &rounding->early.at(e) : nullptr);
        std::printf("  step %2d: largest position difference from the browser %.2e m, grain %u (browser's own runs: %.2e; allowed %.1e)\n", s, v.largest, v.grain, ab, tol);
        CHECK(v.unexplained == 0, "step {}: {} grains beyond {}, {} not explained by rounding; largest {}", s, v.beyond, tol, v.unexplained, v.largest);
    }
    // One step from the browser's state.
    for (size_t k = 0; k < r.one_step.size(); ++k) {
        const auto& o = r.one_step[k];
        const Verdict v = weigh(o.d, kOneStep, rounding ? &rounding->one_step.at(k) : nullptr);
        std::printf("  one step from the browser's grains at step %3d: largest difference %.2e m, mean %.2e m\n", o.from, v.largest, o.mean);
        CHECK(v.unexplained == 0, "one step from {}: {} grains beyond {}, {} not explained by rounding; largest {}", o.from, v.beyond, kOneStep, v.unexplained, v.largest);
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
        if (k == 6 && r.m[k] > tol) print_low(r);
    }
}
/// Watches a backend for the closed-loop test: how late read-backs arrive, how many steps were refused.
class Watch final : public sim::GrainBackend {
public:
    explicit Watch(std::unique_ptr<sim::GrainBackend> b) : b_(std::move(b)) {}
    uint32_t max() const override { return b_->max(); }
    bool busy() const override {
        const bool b = b_->busy();
        held += b;
        return b;
    }
    bool lost() const override { return b_->lost(); }
    void set_shapes(std::span<const float> d) override { b_->set_shapes(d); }
    int64_t step(const sim::StepInput& in) override {
        const int64_t s = b_->step(in);
        if (s < 0) ++refused; else last = s;
        return s;
    }
    std::optional<sim::Snapshot> take_snapshot() override {
        auto s = b_->take_snapshot();
        if (s) { max_lag = std::max<int64_t>(max_lag, last - s->seq); ++taken; }
        return s;
    }
    sim::GrainBackend& inner() { return *b_; }
    int64_t last = 0, max_lag = 0, refused = 0, taken = 0;
    mutable int64_t held = 0;  // steps the game held because the solver was busy

private:
    std::unique_ptr<sim::GrainBackend> b_;
};

/// The game side (sim::GranularSim) on a solver, closed loop and without waiting: a heap of grains is
/// spilled and left to settle into the ground. Every grain's volume must end up in the ground or still
/// be a grain. Paced like the game, one step per 1/60 s frame (without pacing, 600 steps of the game
/// side take a tenth of a second, and a GPU that is still on its first steps holds them all).
struct Loop {
    uint32_t spilled = 0, left = 0;
    double error = 0, peak = 0;   // volume not accounted for (m3); the heap's height (m)
    int64_t max_lag = 0, refused = 0, taken = 0, held = 0;
    bool lost = false;
    double seconds = 0;
};
Loop closed_loop(const terrain::Fields& fields, std::function<std::unique_ptr<sim::GrainBackend>(sim::GrainGround)> make,
                 std::function<void(sim::GrainBackend&)> wait) {
    Loop out;
    T t{terrain::CompactStore(fields)};
    const double cx = 40.5, cz = -27.25;  // meadow
    const int i0 = int((cx + T::HALF) / T::CELL), k0 = int((cz + T::HALF) / T::CELL), w = 48;
    auto ground_volume = [&] {
        double v = 0;
        for (int z = k0 - w; z <= k0 + w; ++z)
            for (int x = i0 - w; x <= i0 + w; ++x) { const size_t i = t.index(x, z); v += (double(t.soil(i)) + t.loose(i)) * T::CELL * T::CELL; }
        return v;
    };
    auto peak = [&] {
        double p = 0;
        for (int z = k0 - w; z <= k0 + w; ++z)
            for (int x = i0 - w; x <= i0 + w; ++x) p = std::max(p, double(t.loose(t.index(x, z))));
        return p;
    };
    const double v0 = ground_volume(), p0 = peak();
    sim::GrainGround g{T::N, T::CELL, T::HALF, [&t](size_t i) { return t.height(i); }, [&t] { return t.take_gpu_rect(); }};
    auto owned = std::make_unique<Watch>(make(std::move(g)));
    Watch* watch = owned.get();
    sim::GranularSim<T> sim(t, std::move(owned));
    uint32_t a = 12345;
    auto rnd = [&a] { a = a * 1664525u + 1013904223u; return double(a >> 8) / 16777216.0; };
    const double h0 = t.height_at(cx, cz);
    const auto t0 = std::chrono::steady_clock::now();
    for (int s = 0; s < 600; ++s) {
        if (s < 30)
            for (int k = 0; k < 50; ++k)
                if (sim.spill(cx + (rnd() - 0.5) * 1.2, h0 + 0.5 + s * 0.06 + rnd() * 0.2, cz + (rnd() - 0.5) * 1.2, (rnd() - 0.5) * 0.4, -1, (rnd() - 0.5) * 0.4))
                    ++out.spilled;
        sim.step(1.0 / 60);
        if (watch->lost()) { out.lost = true; break; }
        std::this_thread::sleep_until(t0 + std::chrono::microseconds(int64_t(s + 1) * 1000000 / 60));
    }
    wait(watch->inner());
    out.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    out.left = sim.count();
    out.error = (ground_volume() - v0) + out.left * sim::grain::VOL - out.spilled * sim::grain::VOL;
    out.peak = peak() - p0;
    out.max_lag = watch->max_lag;
    out.refused = watch->refused;
    out.taken = watch->taken;
    out.held = watch->held;
    return out;
}

void judge_loop(const char* who, const Loop& l) {
    std::printf("[%s, closed loop] %u grains spilled, %u still grains after 600 steps (%.1f s); heap %.3f m high; "
                "volume unaccounted for %.2e m3; read-backs %lld, at most %lld steps late; %lld steps held (solver busy), %lld refused\n",
                who, l.spilled, l.left, l.seconds, l.peak, l.error, (long long)l.taken, (long long)l.max_lag, (long long)l.held, (long long)l.refused);
    CHECK(!l.lost, "the solver was lost");
    CHECK(l.spilled == 1500, "{}", l.spilled);
    // Float storage of the ground (about 1e-7 relative per cell) is the only loss.
    CHECK(std::fabs(l.error) < 1e-4, "volume: {}", l.error);
    CHECK(l.left < l.spilled / 10, "most grains should have settled into the ground: {} left", l.left);
    CHECK(l.peak > 0.15 && l.peak < 1.5, "heap height {}", l.peak);
}
}  // namespace

int main(int argc, char** argv) {
    std::string data = "tests/data";
    [[maybe_unused]] bool warp = true, debug = false;
    [[maybe_unused]] int gpu_repeat = 0;  // --gpu-repeat N: the GPU run N more times, each run's lowest-y measure (an experiment)
    int sweep = 0;  // --rank-sweep N: the mirror with N shuffled rank orders, each run's measures (an experiment)
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--rank-sweep" && i + 1 < argc) sweep = std::atoi(argv[++i]);
        else if (a == "--gpu-repeat" && i + 1 < argc) gpu_repeat = std::atoi(argv[++i]);
        else if (a == "--hardware") warp = false;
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
    core::Jobs jobs(4);
    const auto fields = mapgen::build_map(&jobs);
    {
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
    if (sweep > 0) {
        // The spread of outcomes the rank order alone produces, against the test's allowances.
        uint64_t seed = 0;
        auto shuffled = mirror;
        shuffled.make = [&](sim::GrainGround g) -> std::unique_ptr<sim::GrainBackend> {
            auto m = std::make_unique<sim::MirrorGrains>(prm, std::move(g));
            m->rank_seed = seed;
            return m;
        };
        double tol[M];
        for (int k = 0; k < M; ++k) tol[k] = tol_of(ref, k);
        std::printf("seed  over  lowest_y(bias)  mean_y  height  in_ground  top_speed  first_bad\n");
        for (int k = 1; k <= sweep; ++k) {
            seed = uint64_t(k);
            const Result r = run(recs, ref, h0, prm, shuffled);
            std::string over;
            for (int j = 0; j < M; ++j)
                if (r.m[j] > tol[j]) over += std::string(over.empty() ? "" : ",") + kNames[j];
            std::printf("%4d  %-12s %.3e(%+.2e)  %.2e  %.2e  %.2e  %.2e  %s\n", k, over.empty() ? "-" : over.c_str(), r.m[6], r.bias[6], r.m[1],
                        r.m[8], r.m[9], r.m[4], r.first_bad.c_str());
            std::fflush(stdout);
        }
        return 0;
    }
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
    std::printf(" one step from step 256: largest %.2e m\n", rv.one_step.size() > 5 ? weigh(rv.one_step[5].d, INFINITY, nullptr).largest : -1.0);
    reverse = false;
    const Loop lm = closed_loop(fields, mirror.make, mirror.wait);
    judge_loop("C++ mirror", lm);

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
    if (gpu_repeat > 0) {
        // The spread of the GPU's own outcomes, and for any run over the allowance, where its lowest grain was.
        const double t6 = tol_of(ref, 6);
        int over = 0;
        std::printf("GPU repeat: %d runs; lowest-y allowance %.3e\n", gpu_repeat, t6);
        for (int k = 1; k <= gpu_repeat; ++k) {
            const Result r = run(recs, ref, h0, prm, gpu_ops);
            std::printf("  run %2d: lowest y %.3e (bias %+.2e), mean y %.2e, height %.2e, in ground %.2e%s\n", k, r.m[6], r.bias[6], r.m[1], r.m[8],
                        r.m[9], r.m[6] > t6 ? "  OVER" : "");
            if (r.m[6] > t6 && over++ < 3) print_low(r);
            std::fflush(stdout);
        }
        std::printf("GPU repeat: %d of %d runs over the lowest-y allowance\n", over, gpu_repeat);
        return 0;
    }
    const Result g = run(recs, ref, h0, prm, gpu_ops);
    CHECK(err.empty(), "{}", err);
    Rounding card;
    if (!warp) {  // (WARP rounds as the browser's reference did: the plain limits)
        constexpr int kSeeds = 100;
        std::vector<std::future<Result>> runs;
        for (int k = 1; k <= kSeeds; ++k) {
            if (k > 10) runs[size_t(k - 11)].wait();  // about ten at a time
            runs.push_back(std::async(std::launch::async, [&, k] {
                auto rounded = mirror;
                rounded.make = [&, k](sim::GrainGround gr) -> std::unique_ptr<sim::GrainBackend> {
                    auto m = std::make_unique<sim::MirrorGrains>(prm, std::move(gr));
                    m->round_seed = uint64_t(k);
                    return m;
                };
                return run(recs, ref, h0, prm, rounded, true);
            }));
        }
        size_t loose = 0, all = 0;
        for (auto& one : runs) {
            const Result r = one.get();
            card.early.resize(r.early.size());
            card.one_step.resize(r.one_step.size());
            for (size_t e = 0; e < r.early.size(); ++e) widen(card.early[e], r.early[e]);
            for (size_t o = 0; o < r.one_step.size(); ++o) widen(card.one_step[o], r.one_step[o].d);
        }
        for (const auto* part : {&card.early, &card.one_step})
            for (const auto& d : *part) { all += d.size(); loose += size_t(std::count_if(d.begin(), d.end(), [](float x) { return x > kOneStep; })); }
        std::printf("a card's rounding, %d mirrors with it: %zu of %zu grain steps can go beyond %.0e m\n", kSeeds, loose, all, kOneStep);
    }
    judge("Direct3D 12 (shaders/grains.hlsl)", g, ref, warp ? nullptr : &card);
    // Closed loop, without waiting: read-backs arrive late and steps are refused when four are queued,
    // as in the game. The heap must come out like the mirror's.
    const Loop lg = closed_loop(fields, gpu_ops.make, gpu_ops.wait);
    judge_loop("Direct3D 12", lg);
    CHECK(err.empty(), "{}", err);
    CHECK(std::fabs(lg.peak - lm.peak) < 0.25 * lm.peak, "heap height {} vs the mirror's {}", lg.peak, lm.peak);
#endif
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
