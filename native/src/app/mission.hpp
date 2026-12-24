// The first mission (docs/NATIVE_MISSION.md, M3): dig a canal that brings the lake's water down to the river.
//
// Plain CPU code over the water depths the game reads back (World::depths(), 0.5 m cells), so it is tested on
// every platform. Twice a second it floods from the lake through every wet cell (deeper than kWet): the lake's
// water is that region. It has reached the river when the region touches a river cell, and the mission is won
// when it stays connected for kHold seconds (the lake's springs keep it full, so a connection is a flow).
// Progress is how much nearer the river the lake's water has got than the lake's own shore was. The suggested
// route is the cheapest canal on the starting ground (the same search as tests/highland_tests.cpp).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "terrain/mapgen.hpp"
#include "water/water_init.hpp"

namespace mission {

constexpr int kG = 512;              // the mission's own grid: 1 m cells
constexpr int kC = int(water::kCoarse);  // the water's coarse grid: 0.5 m cells
constexpr float kWet = 0.05f;        // a cell holds water from this depth (m)
constexpr double kHold = 10;         // seconds the lake must stay joined to the river
constexpr double kEvery = 0.5;       // seconds between floods

inline double cx(int a) { return a + 0.5 - 256; }  // 1 m cell centre

struct Event {
    enum Kind { canal, milestone, reached, lost, won } kind;
    int value = 0;  // milestone: 25, 50, 75
    std::string text;
};

class Mission {
public:
    /// Reads the map (mapgen): the lake, the river, the distance to it and the suggested route. A few hundred ms.
    Mission() {
        mapgen::init();
        lake_d_.resize(size_t(kG) * kG);
        river_.resize(lake_d_.size());
        std::vector<float> h(lake_d_.size());
        for (int b = 0; b < kG; ++b)
            for (int a = 0; a < kG; ++a) {
                const size_t i = size_t(b) * kG + size_t(a);
                const auto L = mapgen::lake_at(cx(a), cx(b));
                level_ = L.level;
                lake_d_[i] = float(L.d);
                const auto r = mapgen::river_at(cx(a), cx(b));
                river_[i] = std::fabs(r.sd) < r.half_w;
                h[i] = float(mapgen::surface_at(cx(a), cx(b)));
            }
        river_top_ = -1e9;
        for (const auto& p : mapgen::river_path(-250, 250, 2)) river_top_ = std::max(river_top_, p.level);
        distances();
        double shore = 1e9;
        for (size_t i = 0; i < lake_d_.size(); ++i) if (lake_d_[i] < 1.0f) shore = std::min(shore, double(dist_[i]));
        shore_ = std::max(1.0, shore);
        route(h);
        wet_.assign(size_t(kC) * kC, 0);
    }

    /// One frame: floods again every kEvery seconds from the depths; returns what happened since the last call.
    std::vector<Event> update(double dt, const std::vector<float>& depth) {
        std::vector<Event> ev;
        if (won_) return ev;
        clock_ += dt;
        elapsed_ += dt;
        if (clock_ < kEvery) return ev;
        const double step = clock_;
        clock_ = 0;
        flood(depth);
        if (!canal_ && in_canal_) {
            canal_ = true;
            ev.push_back({Event::canal, 0, "Lake water has entered the canal!"});
        }
        for (int m : {25, 50, 75})
            if (progress_ * 100 >= m && best_ * 100 < m) ev.push_back({Event::milestone, m, std::to_string(m) + " % of the way to the river"});
        best_ = std::max(best_, progress_);
        if (joined_) {
            if (held_ == 0) ev.push_back({Event::reached, 0, "Lake water has reached the river! Keep it flowing..."});
            held_ += step;
            if (held_ >= kHold) {
                won_ = true;
                ev.push_back({Event::won, 0, "Mission complete: the lake now flows into the river"});
            }
        } else if (held_ > 0) {
            held_ = 0;
            ev.push_back({Event::lost, 0, "The flow to the river was cut: clear the canal"});
        }
        return ev;
    }

    /// What the players share in multiplayer: the host's mission, sent to the guests (docs/NATIVE_MULTIPLAYER.md).
    struct State {
        float progress = 0, best = 0, held = 0, elapsed = 0, front_x = 0, front_z = 0;
        bool canal = false, joined = false, won = false;
    };
    State state() const {
        return {float(progress_), float(best_), float(held_), float(elapsed_), float(front_.first), float(front_.second), canal_, joined_, won_};
    }
    /// A guest takes the host's state in place of its own floods (its water is its own, and may differ a little).
    void adopt(const State& s) {
        progress_ = s.progress; best_ = s.best; held_ = s.held; elapsed_ = s.elapsed;
        front_ = {s.front_x, s.front_z};
        canal_ = s.canal; joined_ = s.joined; won_ = s.won;
    }

    double progress() const { return progress_; }       // 0 (the lake's shore) .. 1 (the river)
    double best() const { return best_; }
    bool canal() const { return canal_; }
    bool joined() const { return joined_; }
    double held() const { return held_; }                // seconds joined so far
    bool won() const { return won_; }
    double elapsed() const { return elapsed_; }
    double lake_level() const { return level_; }
    double river_top() const { return river_top_; }
    /// The front of the lake's water: its wet cell nearest the river (world x, z).
    std::pair<double, double> front() const { return front_; }
    /// The suggested route, lake to river, a point every few metres (world x, z).
    const std::vector<std::pair<double, double>>& route() const { return route_; }
    std::pair<double, double> lake_centre() const { return {-168, -150}; }
    /// The river point the route ends at.
    std::pair<double, double> target() const { return route_.empty() ? std::pair{-58.0, 78.0} : route_.back(); }
    /// Distance (m) from (x, z) to the river.
    double river_distance(double x, double z) const {
        const int a = std::clamp(int(std::floor(x + 256)), 0, kG - 1), b = std::clamp(int(std::floor(z + 256)), 0, kG - 1);
        return dist_[size_t(b) * kG + size_t(a)];
    }
    /// Is the coarse cell (a, b) part of the lake's water (last flood)?
    bool lake_water(int a, int b) const { return wet_[size_t(b) * kC + size_t(a)] != 0; }
    size_t lake_cells() const { return cells_; }

private:
    size_t m(int a, int b) const { return size_t(b / 2) * kG + size_t(a / 2); }  // coarse cell -> 1 m cell

    void flood(const std::vector<float>& depth) {
        std::fill(wet_.begin(), wet_.end(), uint8_t(0));
        std::vector<int> q;
        q.reserve(65536);
        for (int b = 0; b < kC; ++b)
            for (int a = 0; a < kC; ++a) {
                const size_t c = size_t(b) * kC + size_t(a);
                if (lake_d_[m(a, b)] < 0.9f && depth[c] > kWet) { wet_[c] = 1; q.push_back(int(c)); }
            }
        double nearest = 1e9;
        bool canal = false, joined = false;
        for (size_t k = 0; k < q.size(); ++k) {
            const int c = q[k], a = c % kC, b = c / kC;
            const size_t mi = m(a, b);
            if (double(dist_[mi]) < nearest) { nearest = dist_[mi]; front_ = {(a + 0.5) * 0.5 - 256, (b + 0.5) * 0.5 - 256}; }
            // Not the pool under the waterfall: it reaches a little past the lake's own outline.
            if (lake_d_[mi] > 1.2f && !(a < 2 * (256 - 165) && b < 2 * (256 - 182))) canal = true;
            if (river_[mi]) { joined = true; break; }  // the river's own water is not the lake's: stop here
            const int na[4] = {a + 1, a - 1, a, a}, nb[4] = {b, b, b + 1, b - 1};
            for (int j = 0; j < 4; ++j) {
                if (na[j] < 0 || nb[j] < 0 || na[j] >= kC || nb[j] >= kC) continue;
                const size_t n = size_t(nb[j]) * kC + size_t(na[j]);
                if (!wet_[n] && depth[n] > kWet) { wet_[n] = 1; q.push_back(int(n)); }
            }
        }
        cells_ = q.size();
        in_canal_ = canal;
        joined_ = joined;
        progress_ = joined ? 1.0 : std::clamp(1.0 - nearest / shore_, 0.0, 1.0);
    }

    // Distance to the river on the 1 m grid (a two-pass chamfer transform, steps 1 and sqrt 2).
    void distances() {
        dist_.assign(lake_d_.size(), 1e9f);
        for (size_t i = 0; i < dist_.size(); ++i) if (river_[i]) dist_[i] = 0;
        const float D = 1.f, E = 1.41421356f;
        auto at = [&](int a, int b) -> float& { return dist_[size_t(b) * kG + size_t(a)]; };
        for (int b = 0; b < kG; ++b)
            for (int a = 0; a < kG; ++a) {
                float& d = at(a, b);
                if (a > 0) d = std::min(d, at(a - 1, b) + D);
                if (b > 0) d = std::min(d, at(a, b - 1) + D);
                if (a > 0 && b > 0) d = std::min(d, at(a - 1, b - 1) + E);
                if (a < kG - 1 && b > 0) d = std::min(d, at(a + 1, b - 1) + E);
            }
        for (int b = kG - 1; b >= 0; --b)
            for (int a = kG - 1; a >= 0; --a) {
                float& d = at(a, b);
                if (a < kG - 1) d = std::min(d, at(a + 1, b) + D);
                if (b < kG - 1) d = std::min(d, at(a, b + 1) + D);
                if (a < kG - 1 && b < kG - 1) d = std::min(d, at(a + 1, b + 1) + E);
                if (a > 0 && b < kG - 1) d = std::min(d, at(a - 1, b + 1) + E);
            }
    }

    // The cheapest canal (3 m wide, its floor 0.5 m below the lake's level) on the starting ground.
    void route(const std::vector<float>& h) {
        const double W = 3, floor_ = level_ - 0.5;
        std::vector<double> cost(h.size(), 1e300);
        std::vector<int> from(h.size(), -1);
        using E = std::pair<double, int>;
        std::priority_queue<E, std::vector<E>, std::greater<E>> pq;
        for (size_t i = 0; i < h.size(); ++i) if (lake_d_[i] < 0.9f) { cost[i] = 0; pq.push({0, int(i)}); }
        int end = -1;
        while (!pq.empty()) {
            const auto [c, i] = pq.top();
            pq.pop();
            if (c > cost[size_t(i)]) continue;
            if (river_[size_t(i)]) { end = i; break; }
            const int a = i % kG, b = i / kG;
            const int na[4] = {a + 1, a - 1, a, a}, nb[4] = {b, b, b + 1, b - 1};
            for (int k = 0; k < 4; ++k) {
                if (na[k] < 0 || nb[k] < 0 || na[k] >= kG || nb[k] >= kG) continue;
                const int j = nb[k] * kG + na[k];
                const double nc = c + W * std::max(0.0, double(h[size_t(j)]) - floor_) + 1e-3;
                if (nc < cost[size_t(j)]) { cost[size_t(j)] = nc; from[size_t(j)] = i; pq.push({nc, j}); }
            }
        }
        std::vector<std::pair<double, double>> path;
        for (int i = end; i >= 0; i = from[size_t(i)]) path.push_back({cx(i % kG), cx(i / kG)});
        std::reverse(path.begin(), path.end());  // lake first
        // Keep a point every 6 m along it, and the last.
        double run = 1e9;
        for (size_t k = 0; k < path.size(); ++k) {
            if (k > 0) run += std::hypot(path[k].first - path[k - 1].first, path[k].second - path[k - 1].second);
            if (run >= 6 || k + 1 == path.size()) { route_.push_back(path[k]); run = 0; }
        }
    }

    std::vector<float> lake_d_, dist_;
    std::vector<uint8_t> river_, wet_;
    std::vector<std::pair<double, double>> route_;
    std::pair<double, double> front_{-168, -150};
    double level_ = 0, river_top_ = 0, shore_ = 1;
    double clock_ = kEvery, elapsed_ = 0, progress_ = 0, best_ = 0, held_ = 0;
    size_t cells_ = 0;
    bool canal_ = false, in_canal_ = false, joined_ = false, won_ = false;
};

}  // namespace mission
