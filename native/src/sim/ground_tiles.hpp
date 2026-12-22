// The soil slabs' ground window (the browser's src/sim/groundTiles.ts, ported line for line): instead
// of a copy of the whole map's heights per slab, each slab holds 64 x 64-cell tiles round where the
// grains and solids are, and a coarse grid (every 8th vertex) for any read outside them. Each step
// decides which tiles are needed, sends new ones and ones the ground changed in, and drops ones
// nothing has been near for KEEP steps.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace sim {

class TileTracker {
public:
    static constexpr int TILE = 64, TV = TILE + 1, COARSE = 8;
    static constexpr double MARGIN = 6;
    static constexpr int KEEP = 600;

    struct Update {
        std::vector<std::pair<int, std::vector<float>>> tiles;  // index, 65 x 65 vertices
        std::vector<int> drop;
        bool coarse = false;                 // any coarse values this step
        bool coarse_all = false;             // idx empty: the whole grid
        std::vector<int> coarse_idx;
        std::vector<float> coarse_vals;
    };

    TileTracker(int n_cells, double cell, double half, std::function<double(size_t)> height)
        : n_(n_cells), cell_(cell), half_(half), height_(std::move(height)) {
        tn_ = (n_cells + TILE - 1) / TILE;
        cv_ = n_cells / COARSE + 1;
        used_.assign(size_t(tn_) * size_t(tn_), -1);
        need_.assign(size_t(tn_) * size_t(tn_), 0);
    }
    int tiles_a_side() const { return tn_; }
    int coarse_a_side() const { return cv_; }
    int loaded() const { return int(std::count_if(used_.begin(), used_.end(), [](int u) { return u >= 0; })); }

    void mark(double x, double z, double r = 0) {
        if (!std::isfinite(x) || !std::isfinite(z)) return;
        const double m = MARGIN + r, s = cell_ * TILE;
        const int lim = tn_ - 1;
        auto cl = [&](double v) { return std::max(0, std::min(lim, int(std::floor(v)))); };
        const int tx0 = cl((x - m + half_) / s), tx1 = cl((x + m + half_) / s);
        const int tz0 = cl((z - m + half_) / s), tz1 = cl((z + m + half_) / s);
        for (int tz = tz0; tz <= tz1; ++tz)
            for (int tx = tx0; tx <= tx1; ++tx) need_[size_t(tz * tn_ + tx)] = 1;
    }
    /// Mark round every grain of a positions array (x, y, z, w each).
    void mark_grains(const float* X, size_t n) {
        const double s = cell_ * TILE, mt = MARGIN / s;
        double last_key = -1;
        for (size_t i = 0; i < n; ++i) {
            const double x = X[i * 4], z = X[i * 4 + 2];
            const double fx = (x + half_) / s, fz = (z + half_) / s;
            const double key = std::floor(fx) * 4096 + std::floor(fz);
            const double inner = fx - std::floor(fx), innz = fz - std::floor(fz);
            if (key == last_key && inner > mt && inner < 1 - mt && innz > mt && innz < 1 - mt) continue;
            last_key = key;
            mark(x, z);
        }
    }

    /// This step's update, after mark() / mark_grains(); `rect` is the ground's changed vertices (x0, z0, x1, z1).
    Update update(const std::optional<std::array<int, 4>>& rect) {
        ++step_;
        Update out;
        for (int k = 0; k < tn_ * tn_; ++k) {
            const int tx = k % tn_, tz = k / tn_;
            auto& used = used_[size_t(k)];
            if (need_[size_t(k)]) {
                need_[size_t(k)] = 0;
                const bool fresh = used < 0;
                used = step_;
                if (fresh) { out.tiles.emplace_back(k, tile(k)); continue; }
            } else if (used >= 0 && step_ - used > KEEP) {
                used = -1;
                out.drop.push_back(k);
                continue;
            }
            if (rect && used >= 0) {
                const auto& r = *rect;
                const int x0 = tx * TILE, z0 = tz * TILE;
                if (r[0] <= x0 + TILE && r[2] >= x0 && r[1] <= z0 + TILE && r[3] >= z0) out.tiles.emplace_back(k, tile(k));
            }
        }
        const size_t V = size_t(n_) + 1;
        if (!sent_coarse_) {
            sent_coarse_ = true;
            out.coarse = out.coarse_all = true;
            out.coarse_vals.resize(size_t(cv_) * size_t(cv_));
            for (int z = 0; z < cv_; ++z)
                for (int x = 0; x < cv_; ++x) out.coarse_vals[size_t(z * cv_ + x)] = float(height_(size_t(z) * COARSE * V + size_t(x) * COARSE));
        } else if (rect) {
            const auto& r = *rect;
            for (int z = int(std::ceil(r[1] / double(COARSE))); z * COARSE <= r[3] && z < cv_; ++z)
                for (int x = int(std::ceil(r[0] / double(COARSE))); x * COARSE <= r[2] && x < cv_; ++x) {
                    out.coarse_idx.push_back(z * cv_ + x);
                    out.coarse_vals.push_back(float(height_(size_t(z) * COARSE * V + size_t(x) * COARSE)));
                }
            out.coarse = !out.coarse_idx.empty();
        }
        return out;
    }

private:
    std::vector<float> tile(int k) const {
        const int tx = k % tn_, tz = k / tn_;
        const size_t V = size_t(n_) + 1;
        std::vector<float> d(size_t(TV) * TV);
        for (int z = 0; z < TV; ++z) {
            const int gz = std::min(n_, tz * TILE + z);
            for (int x = 0; x < TV; ++x) d[size_t(z * TV + x)] = float(height_(size_t(gz) * V + size_t(std::min(n_, tx * TILE + x))));
        }
        return d;
    }

    int n_;
    double cell_, half_;
    std::function<double(size_t)> height_;
    int tn_ = 0, cv_ = 0, step_ = 0;
    bool sent_coarse_ = false;
    std::vector<int> used_;
    std::vector<uint8_t> need_;
};

}  // namespace sim
