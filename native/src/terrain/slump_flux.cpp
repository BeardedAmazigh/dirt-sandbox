#include "terrain/slump_flux.hpp"

#include <algorithm>

namespace terrain {

namespace {
constexpr int32_t kSide = int32_t(kBlock) + 1;  // a block's vertices per side (the last block owns vertex n)
constexpr int kOpposite[8] = {1, 0, 3, 2, 7, 6, 5, 4};  // the direction back, in the browser's neighbour order
}  // namespace

// A block's scratch for one iteration: what each of its vertices in the scan sends each way, and how
// much of that comes from compact soil.
struct FluxSlump::Slot {
    Rect scan{};
    float out[kSide * kSide][8];
    float soil_out[kSide * kSide];
};

FluxSlump::FluxSlump(const Ground& g, FluxParams p, core::Jobs* jobs)
    : p_(p), jobs_(jobs), n_(g.n), bs_(g.blocks()), dirty_(size_t(bs_) * bs_, Rect{-1, -1, -1, -1}),
      scan_(size_t(bs_) * bs_, Rect{-1, -1, -1, -1}), apply_(size_t(bs_) * bs_, Rect{-1, -1, -1, -1}),
      slot_of_(size_t(bs_) * bs_, -1) {}

FluxSlump::~FluxSlump() = default;

void FluxSlump::mark(uint32_t ix, uint32_t iz) {
    const uint32_t b = std::min(bs_ - 1, iz / kBlock) * bs_ + std::min(bs_ - 1, ix / kBlock);
    Rect& r = dirty_[b];
    const int32_t x = int32_t(ix), z = int32_t(iz);
    if (r[0] < 0) {
        list_.push_back(b);
        r = {x, z, x, z};
    } else {
        r = {std::min(r[0], x), std::min(r[1], z), std::max(r[2], x), std::max(r[3], z)};
    }
}

// Each rectangle of `from` grown by `grow`, clipped to [lo, hi], split among the blocks owning its
// vertices; `out` receives per block the union of its shares, `list` the blocks (sorted).
void FluxSlump::split(const std::vector<uint32_t>& from, const std::vector<Rect>& rects, int32_t grow, int32_t lo,
                      int32_t hi, std::vector<uint32_t>& list, std::vector<Rect>& out) const {
    for (uint32_t b : list) out[b] = {-1, -1, -1, -1};
    list.clear();
    const int32_t n = int32_t(n_), bs = int32_t(bs_), rb = int32_t(kBlock);
    for (uint32_t b : from) {
        const Rect& r = rects[b];
        const int32_t x0 = std::max(lo, r[0] - grow), z0 = std::max(lo, r[1] - grow);
        const int32_t x1 = std::min(hi, r[2] + grow), z1 = std::min(hi, r[3] + grow);
        if (x0 > x1 || z0 > z1) continue;
        for (int32_t bz = std::min(bs - 1, z0 / rb); bz <= std::min(bs - 1, z1 / rb); ++bz)
            for (int32_t bx = std::min(bs - 1, x0 / rb); bx <= std::min(bs - 1, x1 / rb); ++bx) {
                const int32_t cx0 = std::max(x0, bx * rb), cx1 = std::min(x1, bx == bs - 1 ? n : bx * rb + rb - 1);
                const int32_t cz0 = std::max(z0, bz * rb), cz1 = std::min(z1, bz == bs - 1 ? n : bz * rb + rb - 1);
                if (cx0 > cx1 || cz0 > cz1) continue;
                const uint32_t c = uint32_t(bz * bs + bx);
                Rect& q = out[c];
                if (q[0] < 0) {
                    list.push_back(c);
                    q = {cx0, cz0, cx1, cz1};
                } else {
                    q = {std::min(q[0], cx0), std::min(q[1], cz0), std::max(q[2], cx1), std::max(q[3], cz1)};
                }
            }
    }
    std::sort(list.begin(), list.end());
}

int FluxSlump::relax(Ground& g, int iterations, Changes* changes) {
    if (list_.empty()) return 0;
    const int32_t n = int32_t(n_), v = int32_t(g.v), rb = int32_t(kBlock), bs = int32_t(bs_);
    const float* rock = g.rock.data();
    float* soil = g.soil.data();
    float* loose = g.loose.data();
    const bool any_water = !g.submerged.empty();
    const double kl = p_.loose_rate, kc = p_.compact_rate;
    auto run = [&](uint32_t count, auto&& f) {
        if (jobs_) jobs_->parallel_for(count, f);
        else for (uint32_t i = 0; i < count; ++i) f(i);
    };
    int it = 0;
    for (; it < iterations && !list_.empty(); ++it) {
        // This iteration's rectangles: pass 1 scans the changed vertices and their neighbours (as the
        // browser does); pass 2 also reaches the neighbours they may send to.
        split(list_, dirty_, 1, 1, n - 1, scan_list_, scan_);
        for (uint32_t b : list_) dirty_[b] = {-1, -1, -1, -1};
        list_.clear();
        split(scan_list_, scan_, 1, 0, n, apply_list_, apply_);
        while (slots_.size() < scan_list_.size()) slots_.push_back(std::make_unique<Slot>());
        for (size_t k = 0; k < scan_list_.size(); ++k) {
            slot_of_[scan_list_[k]] = int32_t(k);
            slots_[k]->scan = scan_[scan_list_[k]];
        }

        // Pass 1: sends, from the heights as they stand (nothing is written to the ground).
        run(uint32_t(scan_list_.size()), [&](uint32_t k) {
            Slot& s = *slots_[k];
            const uint32_t b = scan_list_[k];
            const int32_t ox = int32_t(b % bs_) * rb, oz = int32_t(b / bs_) * rb;
            for (int32_t iz = s.scan[1]; iz <= s.scan[3]; ++iz)
                for (int32_t ix = s.scan[0]; ix <= s.scan[2]; ++ix) {
                    const size_t i = size_t(iz) * v + ix;
                    const int32_t l = (iz - oz) * kSide + (ix - ox);
                    const double hi = double(rock[i]) + double(soil[i]) + double(loose[i]);
                    const double li = loose[i], si = soil[i];
                    double want_l[8], want_c[8], total_l = 0, total_c = 0;
                    int mud = -1;
                    for (int d = 0; d < 8; ++d) {
                        want_l[d] = want_c[d] = 0;
                        const int32_t jx = ix + kNX[d], jz = iz + kNZ[d];
                        const size_t j = size_t(jz) * v + jx;  // in range: i is never on the map's edge
                        const double dist = kND[d] * kCell;
                        const double diff = hi - (double(rock[j]) + double(soil[j]) + double(loose[j]));
                        if (diff <= 0) continue;
                        if (li > 0 && diff - kTanMud * dist > kThreshold) {
                            if (mud < 0) mud = any_water && g.submerged[i] ? 1 : 0;
                            if (diff - (mud ? kTanMud : kTanLoose) * dist > kThreshold) {
                                want_l[d] = (diff - (mud ? kTanMudStop : kTanLooseStop) * dist) * kl;
                                total_l += want_l[d];
                                continue;
                            }
                        }
                        const double excess = diff - kTanCompact * dist;
                        if (excess > kThreshold && si > 0) {
                            want_c[d] = excess * kc;
                            total_c += want_c[d];
                        }
                    }
                    // Never more than the vertex has (li or si may be a rounding speck: then nothing goes).
                    const double sl = total_l > li ? (li > 0 ? li / total_l : 0.0) : 1.0;
                    const double sc = total_c > si ? (si > 0 ? si / total_c : 0.0) : 1.0;
                    double from_soil = 0;
                    for (int d = 0; d < 8; ++d) {
                        const float c = float(want_c[d] * sc);
                        s.out[l][d] = float(want_l[d] * sl) + c;
                        from_soil += c;
                    }
                    s.soil_out[l] = float(from_soil);
                }
        });

        // Pass 2: each vertex in reach applies its own sends and its neighbours' (its block only).
        moved_.assign(apply_list_.size(), 0);
        run(uint32_t(apply_list_.size()), [&](uint32_t k) {
            const uint32_t b = apply_list_[k];
            const Rect a = apply_[b];
            Rect changed{-1, -1, -1, -1};
            // This block's own slot, if it was scanned: most lookups land in it.
            const int32_t own_slot = slot_of_[b];
            const Slot* own = own_slot >= 0 ? slots_[size_t(own_slot)].get() : nullptr;
            const int32_t ox = int32_t(b % bs_) * rb, oz = int32_t(b / bs_) * rb;
            auto send = [&](int32_t x, int32_t z, int d, float* soil_part) -> float {
                // What vertex (x, z) sends in direction d this iteration (0 if it was not scanned).
                if (own && x >= own->scan[0] && x <= own->scan[2] && z >= own->scan[1] && z <= own->scan[3]) {
                    const int32_t l = (z - oz) * kSide + (x - ox);
                    if (soil_part) *soil_part = own->soil_out[l];
                    return own->out[l][d];
                }
                if (x < 1 || z < 1 || x > n - 1 || z > n - 1) return 0;
                const uint32_t ob = uint32_t(std::min(bs - 1, z / rb) * bs + std::min(bs - 1, x / rb));
                const int32_t si = slot_of_[ob];
                if (si < 0) return 0;
                const Slot& s = *slots_[size_t(si)];
                if (x < s.scan[0] || x > s.scan[2] || z < s.scan[1] || z > s.scan[3]) return 0;
                const int32_t l = (z - int32_t(ob / bs_) * rb) * kSide + (x - int32_t(ob % bs_) * rb);
                if (soil_part) *soil_part = s.soil_out[l];
                return s.out[l][d];
            };
            for (int32_t iz = a[1]; iz <= a[3]; ++iz)
                for (int32_t ix = a[0]; ix <= a[2]; ++ix) {
                    const size_t i = size_t(iz) * v + ix;
                    double out = 0, in = 0;
                    float from_soil = 0;
                    for (int d = 0; d < 8; ++d) out += send(ix, iz, d, d == 0 ? &from_soil : nullptr);
                    for (int d = 0; d < 8; ++d) in += send(ix + kNX[d], iz + kNZ[d], kOpposite[d], nullptr);
                    if (out == 0 && in == 0) continue;
                    // A layer that gives everything away can round to a speck below zero: hold it at 0
                    // (at most a few 1e-8 m, far below the 2 mm threshold).
                    const double lost_loose = out - double(from_soil);
                    loose[i] = float(std::max(0.0, double(loose[i]) - lost_loose + in));
                    if (from_soil > 0) {
                        soil[i] = float(std::max(0.0, double(soil[i]) - double(from_soil)));
                        g.fresh[i] = 1;
                        g.disturbed[i] = 255;
                    }
                    if (in > 0 && g.disturbed[i] < 255) g.disturbed[i] = 255;
                    changed = changed[0] < 0 ? Rect{ix, iz, ix, iz}
                                             : Rect{std::min(changed[0], ix), std::min(changed[1], iz),
                                                    std::max(changed[2], ix), std::max(changed[3], iz)};
                }
            if (changed[0] >= 0) {
                dirty_[b] = changed;  // this block's own vertices only: no other thread writes it
                moved_[k] = 1;
                if (changes) {
                    changes->block[b] = 1;
                    changes->version[b]++;
                }
            }
        });
        for (uint32_t b : scan_list_) slot_of_[b] = -1;
        for (size_t k = 0; k < apply_list_.size(); ++k)
            if (moved_[k]) list_.push_back(apply_list_[k]);
    }
    return it;
}

}  // namespace terrain
