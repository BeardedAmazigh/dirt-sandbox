// Breaking rock (the native game's own; the browser has none): what the rock breaker's blows do. A blow lands at the chisel's
// point; what stands under it gives way:
//   - bare rock in the ground (TerrainT's rock layer, which no machine digs): each blow crushes a bowl a few centimetres
//     deeper, overhanging rock beside it comes down, and what is broken out lies there as pieces of rock of all sizes;
//   - a loose boulder, or a piece of rock: after a few blows, more the bigger it is, it splits into smaller ones;
//   - a big bedded rock: it takes many blows, then falls apart into boulders.
// The pieces are Boulders' (boulders.hpp): bodies with a hull of their own that every machine's tools push and carry, and
// that ride in the trucks' beds.
#pragma once

#include "scenery/boulders.hpp"
#include "sim/three_math.hpp"
#include "terrain/js_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <unordered_map>
#include <vector>

namespace scenery {

class Breaking {
public:
    /// Smallest and biggest piece broken out of the ground (radius, m), and the smallest that still splits.
    static constexpr double PIECE_MIN = 0.13, PIECE_MAX = 0.62, SPLITS = 0.2;
    /// A rock's volume over the cube of its size: about, over the pack's shapes.
    static constexpr double VOLUME = 2.0;
    static constexpr double REACH = 0.62, DEEP = 0.17, MOST = 0.075;  // a blow's bowl: its radius, how much deeper at its middle (m); the most it breaks (m³)

    /// Rock broken out of the ground so far (m³), pieces made, boulders and bedded rocks broken up.
    double broken = 0;
    int pieces = 0, split = 0, shattered = 0;
    /// Told of each blow that strikes rock: where, and how much gave way (m³): dust and chips.
    std::function<void(const three::Vec3& at, double volume)> on_break;

    Breaking(dirt::Physics& phys, Boulders& boulders, Rocks* rocks) : phys_(phys), boulders_(boulders), rocks_(rocks) {}

    /// A blow of the chisel, its point at `p`, driven along `way`. Whether it struck rock.
    template <class T>
    bool strike(T& t, const three::Vec3& p, const three::Vec3& way) {
        if (!T::in_bounds(p.x, p.z, 3)) return false;
        if (strike_boulder(t, p)) return true;
        if (strike_bedded(t, p)) return true;
        return strike_ground(t, p, way);
    }

private:
    template <class T>
    bool strike_boulder(T& t, const three::Vec3& p) {
        const auto& at = boulders_.read_poses();
        size_t hit = SIZE_MAX;
        double best = 0.12;
        for (size_t i = 0; i < boulders_.items.size(); ++i) {
            const double s = boulders_.items[i].size;
            const double d = std::hypot(p.x - at[i * 7], p.y - at[i * 7 + 1], p.z - at[i * 7 + 2]) - s * 0.85;
            if (d < best) { best = d; hit = i; }
        }
        if (hit == SIZE_MAX) return false;
        const auto it = boulders_.items[hit];
        const three::Vec3 c{at[hit * 7], at[hit * 7 + 1], at[hit * 7 + 2]};
        if (on_break) on_break(p, 0.01);
        if (it.size < SPLITS) return true;  // as small as they get: only knocked about
        if (++hurt_[it.body] < 2 + int(it.size * 7)) return true;
        hurt_.erase(it.body);
        boulders_.remove(hit);
        ++split;
        scatter(t, c, it.size, std::clamp(int(2.5 + it.size * 4 + r_() * 1.5), 3, 8));
        if (on_break) on_break(c, it.size * it.size * it.size);
        return true;
    }

    template <class T>
    bool strike_bedded(T& t, const three::Vec3& p) {
        if (!rocks_) return false;
        for (size_t k = 0; k < rocks_->placed.size(); ++k) {
            const auto& q = rocks_->placed[k];
            if (rocks_->gone[k] || std::hypot(p.x - q.x, p.y - q.y, p.z - q.z) > q.size * 0.9 + 0.12) continue;
            if (on_break) on_break(p, 0.02);
            if (++bedded_[k] < 6 + int(q.size * 6)) {
                // Chips fly off it meanwhile.
                if (bedded_[k] % 5 == 0) piece(t, p.x + (r_() - 0.5), p.z + (r_() - 0.5), PIECE_MIN + 0.12 * r_(), p);
                return true;
            }
            if (!rocks_->remove(phys_, k)) return true;
            ++shattered;
            scatter(t, {q.x, three::jmax(q.y, t.height_at(q.x, q.z) + q.size * 0.3), q.z}, q.size * 0.8, std::clamp(int(5 + q.size * 3), 6, 16));
            if (on_break) on_break({q.x, q.y, q.z}, q.size * q.size);
            return true;
        }
        return false;
    }

    /// What was one rock of `size` at `c` lies there as `n` smaller ones, about as much rock in all.
    template <class T>
    void scatter(T& t, const three::Vec3& c, double size, int n) {
        std::vector<double> share;
        double sum = 0;
        for (int k = 0; k < n; ++k) {
            const double u = r_();
            share.push_back(0.12 + u * u);
            sum += share.back();
        }
        for (int k = 0; k < n; ++k) {
            const double s = std::max(0.1, size * std::cbrt(0.85 * share[size_t(k)] / sum));
            const double a = (k + r_() * 0.7) * 2.399963, out = size * (0.25 + 0.65 * std::sqrt((k + 0.5) / n));
            const double x = c.x + std::cos(a) * out, z = c.z + std::sin(a) * out;
            const double y = std::max(c.y + (r_() - 0.3) * size * 0.5, t.height_at(x, z) + s * 0.9);
            if (boulders_.chip(x, y, z, s, std::cos(a) * 0.7, 0.3 + r_() * 0.5, std::sin(a) * 0.7)) ++pieces;
        }
    }

    template <class T>
    void piece(T& t, double x, double z, double s, const three::Vec3& from) {
        const double dx = x - from.x, dz = z - from.z, l = std::max(0.2, std::hypot(dx, dz)), v = 0.6 + r_() * 0.9;
        if (boulders_.chip(x, t.height_at(x, z) + s * 0.95, z, s, dx / l * v, 0.8 + r_(), dz / l * v)) ++pieces;
    }

    template <class T>
    bool strike_ground(T& t, const three::Vec3& p, const three::Vec3& way) {
        constexpr double CELL = T::CELL;
        const int cx = int(js::round(T::to_grid(p.x))), cz = int(js::round(T::to_grid(p.z)));
        const size_t ci = t.index(cx, cz);
        const double top = t.rock(ci), cover = double(t.soil(ci)) + double(t.loose(ci));
        if (p.y > top + 0.15 || cover > 1.6) return false;  // on earth, or in the air
        double out = 0;
        // The bowl: a little ahead of the point, deeper in some places than others.
        const double mx = p.x + way.x * 0.15, mz = p.z + way.z * 0.15;
        const int n = int(std::ceil(REACH * 1.9 / CELL));
        for (int dz = -n; dz <= n; ++dz)
            for (int dx = -n; dx <= n; ++dx) {
                const int ix = cx + dx, iz = cz + dz;
                if (ix < 2 || iz < 2 || ix > T::N - 2 || iz > T::N - 2) continue;
                const size_t i = t.index(ix, iz);
                const double d = std::hypot(ix * CELL - T::HALF - mx, iz * CELL - T::HALF - mz);
                const double rock = t.rock(i);
                double down = 0;
                if (d < REACH && double(t.soil(i)) + double(t.loose(i)) < 1.6 && rock > p.y - 0.45)
                    down = DEEP * (1 - d * d / (REACH * REACH)) * (0.35 + 1.3 * r_());
                // Rock left standing over the hole breaks off.
                const double most = p.y + 0.25 + 1.5 * std::max(0.0, d - 0.3);
                if (d < REACH * 1.9 && rock > most) down = std::max(down, std::min(0.3, (rock - most) * 0.5));
                if (down > 0) { cut_.push_back({ix, iz, down}); out += down * CELL * CELL; }
            }
        // No blow brings down more than so much.
        const double part = out > MOST ? MOST / out : 1;
        out = 0;
        for (const auto& c : cut_) out += t.crumble(c.ix, c.iz, c.down * part);
        cut_.clear();
        broken += out;
        owed_ += out;
        while (owed_ > VOLUME * next_ * next_ * next_) {
            owed_ -= VOLUME * next_ * next_ * next_;
            const double a = r_() * 6.2832, out_by = REACH * (0.7 + 0.8 * r_()) + next_;
            piece(t, p.x + std::cos(a) * out_by, p.z + std::sin(a) * out_by, next_, p);
            const double u = r_();
            next_ = PIECE_MIN + (PIECE_MAX - PIECE_MIN) * u * u;  // many small, some big
        }
        if (on_break) on_break(p, out);
        return true;
    }

    dirt::Physics& phys_;
    Boulders& boulders_;
    Rocks* rocks_ = nullptr;
    std::unordered_map<DirtBody, int> hurt_;  // blows taken
    std::unordered_map<size_t, int> bedded_;
    struct Cut { int ix, iz; double down; };
    std::vector<Cut> cut_;
    double owed_ = 0, next_ = 0.3;
    Rng r_{4141};
};

}  // namespace scenery
