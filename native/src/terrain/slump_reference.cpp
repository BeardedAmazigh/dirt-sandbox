#include "terrain/slump_reference.hpp"

#include <algorithm>

namespace terrain {

ReferenceSlump::ReferenceSlump(const Ground& g)
    : n_(g.n), bs_(g.blocks()), rect_(size_t(bs_) * bs_ * 4, -1), scan_(size_t(bs_) * bs_ * 4, -1) {}

void ReferenceSlump::mark(uint32_t ix, uint32_t iz) { mark_dirty(ix, iz, nullptr); }

void ReferenceSlump::mark_dirty(uint32_t ix, uint32_t iz, Changes* changes) {
    const uint32_t b = std::min(bs_ - 1, iz / kBlock) * bs_ + std::min(bs_ - 1, ix / kBlock);
    int32_t* r = &rect_[size_t(b) * 4];
    const int32_t x = int32_t(ix), z = int32_t(iz);
    if (changes) {
        changes->block[b] = 1;
        changes->version[b]++;
    }
    if (r[0] < 0) {
        list_.push_back(b);
        r[0] = x; r[1] = z; r[2] = x; r[3] = z;
    } else {
        if (x < r[0]) r[0] = x;
        if (z < r[1]) r[1] = z;
        if (x > r[2]) r[2] = x;
        if (z > r[3]) r[3] = z;
    }
}

// Terrain.takeRelaxScan: each dirty rectangle grown by a vertex, split along block edges.
void ReferenceSlump::take_scan() {
    scan_list_.clear();
    const int32_t n = int32_t(n_), bs = int32_t(bs_), rb = int32_t(kBlock);
    for (uint32_t b : list_) {
        int32_t* r = &rect_[size_t(b) * 4];
        const int32_t x0 = std::max(1, r[0] - 1), z0 = std::max(1, r[1] - 1);
        const int32_t x1 = std::min(n - 1, r[2] + 1), z1 = std::min(n - 1, r[3] + 1);
        r[0] = -1;
        if (x0 > x1 || z0 > z1) continue;
        const int32_t bx0 = std::min(bs - 1, x0 / rb), bx1 = std::min(bs - 1, x1 / rb);
        const int32_t bz0 = std::min(bs - 1, z0 / rb), bz1 = std::min(bs - 1, z1 / rb);
        for (int32_t bz = bz0; bz <= bz1; ++bz)
            for (int32_t bx = bx0; bx <= bx1; ++bx) {
                const int32_t cx0 = std::max(x0, bx * rb), cx1 = std::min(x1, bx == bs - 1 ? n : bx * rb + rb - 1);
                const int32_t cz0 = std::max(z0, bz * rb), cz1 = std::min(z1, bz == bs - 1 ? n : bz * rb + rb - 1);
                if (cx0 > cx1 || cz0 > cz1) continue;
                const uint32_t c = uint32_t(bz * bs + bx);
                int32_t* q = &scan_[size_t(c) * 4];
                if (q[0] < 0) {
                    scan_list_.push_back(c);
                    q[0] = cx0; q[1] = cz0; q[2] = cx1; q[3] = cz1;
                } else {
                    if (cx0 < q[0]) q[0] = cx0;
                    if (cz0 < q[1]) q[1] = cz0;
                    if (cx1 > q[2]) q[2] = cx1;
                    if (cz1 > q[3]) q[3] = cz1;
                }
            }
    }
    list_.clear();
    std::sort(scan_list_.begin(), scan_list_.end());
}

void ReferenceSlump::relax(Ground& g, int iterations, Changes* changes) {
    if (list_.empty()) return;
    float* rock = g.rock.data();
    float* soil = g.soil.data();
    float* loose = g.loose.data();
    const bool any_water = !g.submerged.empty();
    const int32_t n = int32_t(n_), v = int32_t(g.v);
    for (int it = 0; it < iterations; ++it) {
        take_scan();
        bool moved = false;
        for (uint32_t c : scan_list_) {
            int32_t* q = &scan_[size_t(c) * 4];
            const int32_t x0 = q[0], z0 = q[1], x1 = q[2], z1 = q[3];
            q[0] = -1;
            for (int32_t iz = z0; iz <= z1; ++iz)
                for (int32_t ix = x0; ix <= x1; ++ix) {
                    const size_t i = size_t(iz) * v + ix;
                    double hi = double(rock[i]) + double(soil[i]) + double(loose[i]);
                    int mud = -1;
                    for (int k = 0; k < 8; ++k) {
                        const int32_t jx = ix + kNX[k], jz = iz + kNZ[k];
                        if (jx < 0 || jz < 0 || jx > n || jz > n) continue;
                        const size_t j = size_t(jz) * v + jx;
                        const double dist = kND[k] * kCell;
                        const double diff = hi - (double(rock[j]) + double(soil[j]) + double(loose[j]));
                        if (diff <= 0) continue;
                        if (loose[i] > 0 && diff - kTanMud * dist > kThreshold) {
                            if (mud < 0) mud = any_water && g.submerged[i] ? 1 : 0;
                            if (diff - (mud ? kTanMud : kTanLoose) * dist > kThreshold) {
                                const double m = std::min(double(loose[i]), (diff - (mud ? kTanMudStop : kTanLooseStop) * dist) * 0.2);
                                loose[i] = float(double(loose[i]) - m);
                                loose[j] = float(double(loose[j]) + m);
                                hi = double(rock[i]) + double(soil[i]) + double(loose[i]);
                                if (g.disturbed[j] < 255) g.disturbed[j] = 255;
                                mark_dirty(uint32_t(ix), uint32_t(iz), changes);
                                mark_dirty(uint32_t(jx), uint32_t(jz), changes);
                                moved = true;
                                continue;
                            }
                        }
                        const double excess = diff - kTanCompact * dist;
                        if (excess > kThreshold && soil[i] > 0) {
                            // Wall failure: native soil collapses into loose material.
                            const double m = std::min(double(soil[i]), excess * 0.4);
                            soil[i] = float(double(soil[i]) - m);
                            loose[j] = float(double(loose[j]) + m);
                            hi = double(rock[i]) + double(soil[i]) + double(loose[i]);
                            g.fresh[i] = 1;
                            g.disturbed[i] = 255;
                            g.disturbed[j] = 255;
                            mark_dirty(uint32_t(ix), uint32_t(iz), changes);
                            mark_dirty(uint32_t(jx), uint32_t(jz), changes);
                            moved = true;
                        }
                    }
                }
        }
        if (!moved) break;
    }
}

}  // namespace terrain
