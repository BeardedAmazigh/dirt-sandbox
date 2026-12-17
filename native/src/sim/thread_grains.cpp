// See thread_grains.hpp.
#include "sim/thread_grains.hpp"

#include <algorithm>
#include <atomic>
#include <format>
#include <mutex>

namespace sim {
namespace {
/// Neighbours are gathered out to this much beyond touching (the threads' PAIR_MARGIN).
constexpr double PAIR_MARGIN = 0.03;

/// One slab's part of the coordinator's plan.
struct SlabPlan {
    uint32_t m = 0, g = 0;
    std::vector<std::pair<uint32_t, uint32_t>> recv;          // (from, count), in ghost order
    std::vector<std::pair<uint32_t, std::vector<int32_t>>> send;  // (to, own indices)
};
std::vector<SlabPlan> parse_plan(std::span<const int32_t> p) {
    size_t q = 0;
    const uint32_t T = uint32_t(p[q++]);
    std::vector<SlabPlan> out(T);
    for (auto& s : out) {
        s.m = uint32_t(p[q++]); s.g = uint32_t(p[q++]);
        const uint32_t nr = uint32_t(p[q++]);
        for (uint32_t k = 0; k < nr; ++k) { s.recv.emplace_back(uint32_t(p[q]), uint32_t(p[q + 1])); q += 2; }
        const uint32_t ns = uint32_t(p[q++]);
        for (uint32_t k = 0; k < ns; ++k) {
            const uint32_t to = uint32_t(p[q]), cnt = uint32_t(p[q + 1]);
            q += 2;
            s.send.emplace_back(to, std::vector<int32_t>(p.begin() + ptrdiff_t(q), p.begin() + ptrdiff_t(q + cnt)));
            q += cnt;
        }
    }
    return out;
}
}  // namespace

dirt::Result<std::unique_ptr<ThreadGrains>> ThreadGrains::create(const GrainParams& p, Ground g, uint32_t slabs, core::Jobs* jobs) {
    auto c = dirt::Coordinator::create(p.r, p.v_max, p.dv_max);
    if (!c) return std::unexpected(c.error());
    std::unique_ptr<ThreadGrains> t(new ThreadGrains(p, std::move(g), std::max(1u, slabs), jobs, std::move(*c)));
    const DirtSlabParams sp{p.r, p.cell_s, p.gy, p.mu_s, p.mu_k, p.mu_g, p.v_max, p.v_fresh, p.dv_max, p.damp, p.plate, p.under_floor,
                            double(t->g_.n_cells), uint32_t(t->g_.n_cells + 1), t->g_.cell, t->g_.half};
    for (uint32_t k = 0; k < t->k_; ++k) {
        auto s = dirt::Slab::create(sp);
        if (!s) return std::unexpected(s.error());
        t->slabs_.push_back(std::move(*s));
    }
    t->g_.take_rect();  // the slabs start from the ground as it is now
    return t;
}

ThreadGrains::ThreadGrains(const GrainParams& p, Ground g, uint32_t slabs, core::Jobs* jobs, dirt::Coordinator c)
    : prm_(p), g_(std::move(g)), k_(slabs), jobs_(jobs), coord_(std::move(c)), tiles_(g_.n_cells, g_.cell, g_.half, g_.height) {}

void ThreadGrains::set_shapes(std::span<const float> data) {
    for (auto& s : slabs_) {
        if (auto r = s.resize(DIRT_SLAB_F, data.size()); !r) { error_ = r.error().message; return; }
        auto v = s.view(DIRT_SLAB_F);
        if (!v) { error_ = v.error().message; return; }
        std::copy(data.begin(), data.end(), v->begin());
    }
}

uint32_t ThreadGrains::ground_misses() {
    uint32_t m = 0;
    for (auto& s : slabs_)
        if (auto st = s.ground_stats()) m += (*st)[0];
    return m;
}

dirt::Result<> ThreadGrains::ground(const StepInput& o) {
    const auto rect = g_.take_rect();
    TileTracker& tr = tiles_;
    if (!last_x_.empty()) tr.mark_grains(last_x_.data(), std::min(last_n_, o.n));
    const auto& D = o.data;
    for (uint32_t k = 0; k < o.n_ops; ++k) {
        const size_t q = o.ops_off + size_t(k) * OP;
        if (D[q] == OP_ADD) tr.mark(D[q + 4], D[q + 6]);
    }
    const uint32_t recs = o.substeps * (o.n_b + o.n_bed);
    for (uint32_t k = 0; k < recs; ++k) {
        const size_t q = o.bk_off + size_t(k) * REC;
        tr.mark(D[q + 48], D[q + 50], D[q + 51]);
    }
    const auto u = tr.update(rect);
    // Every slab holds the same window (as every browser thread does).
    for (auto& s : slabs_) {
        for (const int d : u.drop)
            if (auto r = s.drop_tile(uint32_t(d)); !r) return r;
        for (const auto& [k, d] : u.tiles) {
            auto t = s.tile(uint32_t(k));
            if (!t) return std::unexpected(t.error());
            std::copy(d.begin(), d.end(), t->begin());
        }
        if (u.coarse) {
            auto c = s.view(DIRT_SLAB_COARSE);
            if (!c) return std::unexpected(c.error());
            if (u.coarse_all) std::copy(u.coarse_vals.begin(), u.coarse_vals.end(), c->begin());
            else
                for (size_t j = 0; j < u.coarse_idx.size(); ++j) (*c)[size_t(u.coarse_idx[j])] = u.coarse_vals[j];
        }
    }
    return {};
}

int64_t ThreadGrains::step(const StepInput& in) {
    if (lost()) return -1;
    const int64_t seq = ++seq_;
    if (auto r = solve(in, seq); !r) {
        error_ = r.error().message;
        snap_.reset();
    }
    return seq;
}

dirt::Result<> ThreadGrains::solve(const StepInput& o, int64_t seq) {
    if (auto r = ground(o); !r) return r;
    if (auto r = coord_.resize_d(o.data.size()); !r) return r;
    {
        auto d = coord_.view_f(DIRT_COORD_D);
        if (!d) return std::unexpected(d.error());
        std::copy(o.data.begin(), o.data.end(), d->begin());
    }
    const DirtStep st{o.n, o.h, o.substeps, o.n_b, o.n_bed, o.bk_off, o.n_ops, o.ops_off};
    auto T = coord_.plan(st, k_);
    if (!T) return std::unexpected(T.error());
    used_ = *T;
    if (*T == 0) {
        snap_ = Snapshot{seq, 0, {}, {}};
        return {};
    }
    auto pv = coord_.plan_view();
    if (!pv) return std::unexpected(pv.error());
    const auto plan = parse_plan(*pv);
    const DirtSlabCounts counts_base{0, 0, o.n_b, o.n_bed, o.bk_off, o.bed_off, o.bed_h_off};
    for (uint32_t k = 0; k < *T; ++k) {
        auto& s = slabs_[k];
        if (auto r = coord_.load_slab(s, k, plan[k].m, plan[k].g); !r) return r;
        if (auto r = s.resize(DIRT_SLAB_D, o.data.size()); !r) return r;
        auto d = s.view(DIRT_SLAB_D);
        if (!d) return std::unexpected(d.error());
        std::copy(o.data.begin(), o.data.end(), d->begin());
        DirtSlabCounts c = counts_base;
        c.m = plan[k].m; c.g = plan[k].g;
        if (auto r = s.set_counts(c); !r) return r;
    }
    // Each slab on the pool; the first failure is kept.
    std::mutex fail_m;
    std::optional<dirt::Error> fail;
    auto each = [&](auto&& f) {
        auto body = [&](uint32_t k) {
            if (auto r = f(k); !r) {
                std::lock_guard l(fail_m);
                if (!fail) fail = r.error();
            }
        };
        if (jobs_ && *T > 1) jobs_->parallel_for(*T, body);
        else
            for (uint32_t k = 0; k < *T; ++k) body(k);
        return !fail;
    };
    const bool halos = std::any_of(plan.begin(), plan.end(), [](const SlabPlan& p) { return !p.recv.empty() || !p.send.empty(); });
    // Where each receiver's ghost block from each sender starts, and the sender's indices for it.
    struct Ghost { uint32_t from, at; const std::vector<int32_t>* idx; };
    std::vector<std::vector<Ghost>> ghosts(*T);
    for (uint32_t k = 0; k < *T; ++k) {
        uint32_t at = plan[k].m;
        for (const auto& [from, count] : plan[k].recv) {
            const std::vector<int32_t>* idx = nullptr;
            for (const auto& [to, ix] : plan[from].send)
                if (to == k) idx = &ix;
            if (!idx || idx->size() != count) return std::unexpected(dirt::Error{DIRT_ERR_INVALID, "plan: ghost block without its sender"});
            ghosts[k].push_back({from, at, idx});
            at += count;
        }
    }
    for (uint32_t sub = 0; sub < o.substeps; ++sub) {
        if (!each([&](uint32_t k) -> dirt::Result<> {
                auto& s = slabs_[k];
                if (auto r = s.predict(o.h); !r) return r;
                if (auto r = s.build_hash(); !r) return r;
                if (auto r = s.gather(PAIR_MARGIN); !r) return std::unexpected(r.error());
                return {};
            }))
            return std::unexpected(*fail);
        for (uint32_t it = 0; it < prm_.iters; ++it) {
            if (!each([&](uint32_t k) -> dirt::Result<> {
                    auto& s = slabs_[k];
                    if (auto r = s.contacts(); !r) return r;
                    return s.boundary(sub);
                }))
                return std::unexpected(*fail);
            if (!halos) continue;
            // Every slab's ghosts, straight from their owners' own grains (which nothing writes now).
            if (!each([&](uint32_t k) -> dirt::Result<> {
                    auto X = slabs_[k].view(DIRT_SLAB_X), P = slabs_[k].view(DIRT_SLAB_P);
                    if (!X || !P) return std::unexpected(dirt::Error{DIRT_ERR_INVALID, "slab view"});
                    for (const Ghost& gh : ghosts[k]) {
                        auto SX = slabs_[gh.from].view(DIRT_SLAB_X), SP = slabs_[gh.from].view(DIRT_SLAB_P);
                        if (!SX || !SP) return std::unexpected(dirt::Error{DIRT_ERR_INVALID, "slab view"});
                        for (size_t j = 0; j < gh.idx->size(); ++j) {
                            const size_t src = size_t((*gh.idx)[j]) * 4, dst = (size_t(gh.at) + j) * 4;
                            for (size_t c = 0; c < 3; ++c) { (*X)[dst + c] = (*SX)[src + c]; (*P)[dst + c] = (*SP)[src + c]; }
                        }
                    }
                    return {};
                }))
                return std::unexpected(*fail);
        }
        if (!each([&](uint32_t k) { return slabs_[k].finish(o.h); })) return std::unexpected(*fail);
    }
    for (uint32_t k = 0; k < *T; ++k)
        if (auto r = coord_.take_slab(slabs_[k], k); !r) return r;
    auto mx = coord_.view_f(DIRT_COORD_MX), mv = coord_.view_f(DIRT_COORD_MV);
    if (!mx || !mv) return std::unexpected(dirt::Error{DIRT_ERR_INVALID, "coordinator view"});
    Snapshot s{seq, o.n, std::vector<float>(mx->begin(), mx->begin() + ptrdiff_t(o.n) * 4),
               std::vector<float>(mv->begin(), mv->begin() + ptrdiff_t(o.n) * 4)};
    last_x_ = s.x;
    last_n_ = o.n;
    snap_ = std::move(s);
    return {};
}

std::optional<Snapshot> ThreadGrains::take_snapshot() {
    auto s = std::move(snap_);
    snap_.reset();
    return s;
}

}  // namespace sim
