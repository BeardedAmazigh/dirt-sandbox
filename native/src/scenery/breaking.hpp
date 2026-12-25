// Breaking rock (the native game's own; the browser has none): what the rock breaker's blows do. A blow breaks rock only where
// the chisel's point touches it, and nothing is lost: the pieces' volumes add up to what broke.
//   - a loose boulder, a piece of rock, a big bedded rock: solids (polyhedron.hpp). A few blows on one spot break a chunk out
//     round the point, which falls apart into pieces of CHUNK at the most; the rock keeps the notch, and what no longer holds
//     to it comes away, in such pieces too. A small one splits across, through the point. A bedded rock's rest stays in the ground;
//   - bare rock in the ground (TerrainT's rock layer, which no machine digs): each blow crushes a small bowl a few centimetres
//     deeper round the point, and what is broken out lies there as pieces of rock.
// The pieces are Boulders' (boulders.hpp): bodies with a hull of their own that every machine's tools push and carry, and
// that ride in the trucks' beds.
#pragma once

#include "scenery/boulders.hpp"
#include "scenery/polyhedron.hpp"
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
    /// Smallest and biggest piece broken out of the ground (its size, m), and the volume of a rock too small to split (m³).
    static constexpr double PIECE_MIN = 0.13, PIECE_MAX = 0.32, SPLITS = 0.012;
    /// A rock's volume over the cube of its size: about, over the pack's shapes.
    static constexpr double VOLUME = 2.8;
    static constexpr double REACH = 0.42, DEEP = 0.2, MOST = 0.045;  // a blow's bowl in the ground: its radius, how much deeper at its middle (m); the most it breaks (m³)
    static constexpr double TOUCH = 0.1;   // the chisel's point is on a rock this near it (m)
    static constexpr double SPOT = 0.3;    // blows this near each other work on one spot (m)
    static constexpr double CHUNK = 0.1;   // the biggest piece that comes off a rock (m³)
    static constexpr double CRUMB = 6e-4;  // too little for a piece of its own (m³)
    static constexpr size_t CELLS = 26, CELLS_GROUND = 90;  // a loose rock, and one in the ground, cut into more cells than this sheds its smallest
    static constexpr double FALLS = 1.2;   // a part this big (m³) that nothing holds any more falls to pieces; a bigger one stays a rock of its own

    /// Rock broken out of the ground so far (m³), pieces made, chunks broken off or rocks split.
    double broken = 0;
    int pieces = 0, split = 0;
    /// Of that, what lies there as pieces (m³), and what is still too little for one.
    double made = 0;
    double owed() const { return owed_; }
    /// Told of each blow that strikes rock: where, and how much gave way (m³): dust and chips.
    std::function<void(const three::Vec3& at, double volume)> on_break;

    Breaking(dirt::Physics& phys, Boulders& boulders, Rocks* rocks) : phys_(phys), boulders_(boulders), rocks_(rocks) {}

    /// A blow of the chisel, its point at `p`, driven along `way`. Whether it struck rock.
    template <class T>
    bool strike(T& t, const three::Vec3& p, const three::Vec3& way) {
        if (!T::in_bounds(p.x, p.z, 3)) return false;
        if (strike_rock(p, way)) return true;
        return strike_ground(t, p, way);
    }

    /// After each physics step: the rock under the chisel is held by its point, not rolled away from under it.
    void hold(double dt) {
        if (held_for_ <= 0) return;
        held_for_ -= dt;
        for (const auto& it : boulders_.items) {
            if (it.id != held_ || it.fixed) continue;
            float v[6];
            if (!phys_.read_velocities(std::span(&it.body, 1), v)) return;
            for (int c : {0, 2, 3, 4, 5}) v[c] *= 0.35f;
            if (v[1] > 0) v[1] *= 0.35f;
            (void)phys_.set_velocities(std::span(&it.body, 1), v, true);
            return;
        }
    }

private:
    using V = three::Vec3;
    struct Hurt { V at; int blows; };

    /// The loose or bedded rock the point touches, if any.
    bool strike_rock(const V& p, const V& way) {
        const auto& at = boulders_.read_poses();
        size_t hit = SIZE_MAX, bedded = SIZE_MAX;
        double best = TOUCH;
        V local, normal;
        RockSolid shape;
        three::Quat turn;
        auto consider = [&](double x, double y, double z, const three::Quat& q, double reach, auto&& solid_of) {
            const V d{p.x - x, p.y - y, p.z - z};
            if (solid::len(d) > reach + best) return false;
            V l = d, n;
            l.apply_quaternion(three::Quat{-q.x, -q.y, -q.z, q.w});
            RockSolid s = solid_of();
            const double out = s.outside(l, &n);
            if (out >= best) return false;
            best = out;
            local = l;
            normal = n;
            shape = std::move(s);
            turn = q;
            return true;
        };
        // Pieces too small to split are knocked out of the way, and the blow goes through to what they lie on.
        bool knocked = false;
        for (size_t i = 0; i < boulders_.items.size(); ++i) {
            const auto& it = boulders_.items[i];
            const float* a = &at[i * 7];
            if (it.fixed || boulders_.volume(it) >= SPLITS) continue;
            double dx = a[0] - p.x, dz = a[2] - p.z;
            if (std::hypot(dx, a[1] - p.y, dz) > (it.solid ? it.solid->reach : it.size * 1.4) + 0.05) continue;
            const double l = std::hypot(dx, dz), turned = r_() * 6.2832;
            if (l > 0.01) { dx /= l; dz /= l; } else { dx = std::cos(turned); dz = std::sin(turned); }
            const float v[6] = {float(dx * 1.8), 1.5f, float(dz * 1.8), 0, 0, 0};
            (void)phys_.set_velocities(std::span(&it.body, 1), v, true);
            knocked = true;
        }
        if (knocked) best = TOUCH + 0.15;
        for (size_t i = 0; i < boulders_.items.size(); ++i) {
            const auto& it = boulders_.items[i];
            const float* a = &at[i * 7];
            if (!it.fixed && boulders_.volume(it) < SPLITS) continue;
            if (consider(a[0], a[1], a[2], {a[3], a[4], a[5], a[6]}, it.solid ? it.solid->reach : it.size * 1.8,
                         [&] { return it.solid ? *it.solid : boulders_.whole(it.variant, it.size); })) hit = i;
        }
        if (rocks_)
            for (size_t k = 0; k < rocks_->placed.size(); ++k) {
                const auto& q = rocks_->placed[k];
                if (rocks_->gone[k]) continue;
                if (consider(q.x, q.y, q.z, {q.q.x, q.q.y, q.q.z, q.q.w}, q.size * 1.8, [&] { return boulders_.whole(q.variant, q.size); })) { bedded = k; hit = SIZE_MAX; }
            }
        if (hit == SIZE_MAX && bedded == SIZE_MAX) {
            if (knocked && on_break) on_break(p, 0.004);
            return knocked;
        }
        const bool ground = bedded != SIZE_MAX || boulders_.items[hit].fixed;
        if (!ground) { held_ = boulders_.items[hit].id; held_for_ = 0.35; }
        // Blows add up where they land close together.
        auto& hurts = hurt_[bedded != SIZE_MAX ? ~uint64_t(bedded) : uint64_t(boulders_.items[hit].id)];
        Hurt* spot = nullptr;
        for (auto& h : hurts) if (solid::len(solid::sub(h.at, local)) < SPOT) { spot = &h; break; }
        if (!spot) { hurts.push_back({local, 0}); spot = &hurts.back(); }
        if (on_break) on_break(p, 0.01);
        if (++spot->blows < (shape.volume < 0.08 ? 2 : ground ? 5 : 4)) return true;
        hurt_.erase(bedded != SIZE_MAX ? ~uint64_t(bedded) : uint64_t(boulders_.items[hit].id));

        // The rock goes, its parts come in its place, just where they were.
        float pose[7], vel[6] = {0, 0, 0, 0, 0, 0};
        uint32_t variant;
        std::array<float, 3> colour{1, 1, 1};
        if (bedded != SIZE_MAX) {
            const auto& q = rocks_->placed[bedded];
            const double f[7] = {q.x, q.y, q.z, q.q.x, q.q.y, q.q.z, q.q.w};
            for (int c = 0; c < 7; ++c) pose[c] = float(f[c]);
            variant = q.variant;
            if (!rocks_->remove(phys_, bedded)) return true;
        } else {
            const auto it = boulders_.items[hit];
            std::copy_n(&at[hit * 7], 7, pose);
            (void)phys_.read_velocities(std::span(&it.body, 1), vel);
            variant = it.variant;
            colour = it.colour;
            boulders_.remove(hit);
        }
        ++split;
        V down = way;
        down.apply_quaternion(three::Quat{-turn.x, -turn.y, -turn.z, turn.w});
        std::vector<RockSolid> off;
        RockSolid rest = break_at(std::move(shape), local, normal, solid::unit(down), ground ? CELLS_GROUND : CELLS, off);
        // What is left: the biggest part stays (in the ground, if it was); others come away.
        auto parts = rest.pieces();
        std::vector<RockSolid> left;
        for (auto& c : parts) { RockSolid r; r.cells = std::move(c); r.measure(); left.push_back(std::move(r)); }
        std::sort(left.begin(), left.end(), [](const auto& a, const auto& b) { return a.volume > b.volume; });
        // (Crumbs go with a piece of the chunk: nothing is lost, and there is no dust of bodies.)
        while (left.size() > 1 && left.back().volume < CRUMB && !off.empty()) {
            for (auto& c : left.back().cells) off[0].cells.push_back(std::move(c));
            off[0].measure();
            left.pop_back();
        }
        // Nothing big comes away whole.
        for (size_t k = left.size(); k-- > 0;)
            if (left[k].volume > CHUNK && left[k].volume < FALLS && (k > 0 || (ground && left[k].volume <= 0.15))) {
                off.push_back(std::move(left[k]));
                left.erase(left.begin() + long(k));
            }
        for (size_t k = 0; k < left.size(); ++k) {
            const bool stays = ground && left[k].volume > 0.15;
            place(std::move(left[k]), pose, turn, vel, variant, colour, stays, {0, 0, 0});
        }
        V out = normal;
        out.apply_quaternion(turn);
        double chunk = 0;
        for (auto& k : off) {
            chunk += k.volume;
            // Out of the notch and to its side.
            const double a = r_() * 6.2832, v = 0.9 + 0.8 * r_();
            const V push{out.x * 0.8 + std::cos(a) * v, three::jmax(out.y, 0) * 0.9 + 1 + r_() * 0.8, out.z * 0.8 + std::sin(a) * v};
            std::vector<RockSolid> apart;
            for (auto& c : k.pieces()) { RockSolid r; r.cells = std::move(c); r.measure(); apart.push_back(std::move(r)); }
            std::sort(apart.begin(), apart.end(), [](const auto& a, const auto& b) { return a.volume > b.volume; });
            while (apart.size() > 1 && apart.back().volume < CRUMB) {
                for (auto& c : apart.back().cells) apart[0].cells.push_back(std::move(c));
                apart.pop_back();
            }
            for (auto& r : apart) {
                std::vector<RockSolid> bits;
                shatter(std::move(r), bits);
                for (auto& b : bits) place(std::move(b), pose, turn, vel, variant, colour, false, push);
            }
        }
        if (on_break) on_break(p, chunk);
        return true;
    }

    /// Cut in two by a plane through `at`, nearer the middle if that leaves too little on one side.
    static std::pair<RockSolid, RockSolid> in_two(const RockSolid& r, V at, const V& n, double least) {
        using namespace solid;
        const V mid = r.centre();
        std::pair<RockSolid, RockSolid> best;
        for (int k = 0; k < 6; ++k) {
            best = {};
            for (const auto& c : r.cells) {
                auto [a, b] = cut(c, {n, dot(n, at)});
                if (!a.empty()) best.first.cells.push_back(std::move(a));
                if (!b.empty()) best.second.cells.push_back(std::move(b));
            }
            best.first.measure();
            best.second.measure();
            if (std::min(best.first.volume, best.second.volume) > least * r.volume) break;
            at = add(at, sub(mid, at), 0.35);
        }
        if (std::min(best.first.volume, best.second.volume) < std::max(0.03 * r.volume, CRUMB)) best = {};
        return best;
    }
    /// Into pieces of CHUNK at the most, across their length, some smaller than others.
    void shatter(RockSolid r, std::vector<RockSolid>& out) {
        using namespace solid;
        std::vector<RockSolid> todo;
        todo.push_back(std::move(r));
        for (int guard = 0; !todo.empty() && guard < 400; ++guard) {
            RockSolid k = std::move(todo.back());
            todo.pop_back();
            if (k.volume <= CHUNK) { out.push_back(std::move(k)); continue; }
            const V mid = k.centre();
            V longest{1, 0, 0};
            double most = 0;
            for (const auto& c : k.cells) for (const auto& v : c.v) if (const double l = len(sub(v, mid)); l > most) { most = l; longest = sub(v, mid); }
            const V n = unit(add(unit(longest), V{r_() - 0.5, r_() - 0.5, r_() - 0.5}, 0.6));
            auto [a, b] = in_two(k, add(mid, n, (r_() - 0.5) * 0.5 * most), n, 0.2);
            if (a.cells.empty() || b.cells.empty()) { todo.push_back(std::move(k)); continue; }  // another way, then
            todo.push_back(std::move(a));
            todo.push_back(std::move(b));
        }
        for (auto& k : todo) out.push_back(std::move(k));
    }

    /// Breaks `s` at its point `p` (its surface's normal there, the way the chisel goes): the chunk's parts into `off`, the rest given back.
    RockSolid break_at(RockSolid s, const V& p, const V& normal, const V& way, size_t most_cells, std::vector<RockSolid>& off) {
        using namespace solid;
        const double whole = s.volume;
        auto turned = [&](const V& n, double by) { return unit(V{n.x + (r_() - 0.5) * by, n.y + (r_() - 0.5) * by, n.z + (r_() - 0.5) * by}); };
        // Any vector square to `n`, turned by `a` round it.
        auto across = [](const V& n, double a) {
            const V u = unit(cross(std::fabs(n.x) < 0.7 ? V{1, 0, 0} : V{0, 1, 0}, n)), w = cross(n, u);
            return add(mul(u, std::cos(a)), w, std::sin(a));
        };
        if (whole < CHUNK) {
            // Split across its length, so that its parts are blocks, not splinters; near the point.
            const V mid = s.centre();
            V longest = across(way, r_() * 6.2832);
            double most = 0;
            for (const auto& c : s.cells) for (const auto& v : c.v) if (const double l = len(sub(v, mid)); l > most) { most = l; longest = sub(v, mid); }
            auto [a, b] = in_two(s, p, turned(unit(longest), 0.35), 0.2);
            if (a.cells.empty() || b.cells.empty()) return s;
            if (a.volume < b.volume) std::swap(a, b);
            off.push_back(std::move(b));
            return a;
        }
        // A chunk round the point: what lies in an open cone of a few sides, its tip under the point, and not too far away.
        const double deep = std::clamp(0.5 * std::cbrt(whole), 0.25, 0.65) * (0.85 + 0.3 * r_());
        const V tip = add(p, normal, -deep);
        std::vector<Plane> sides;
        const int n = 4 + int(r_() * 2);
        const double a0 = r_() * 6.2832;
        for (int k = 0; k < n; ++k) {
            const double open = 0.75 + 0.3 * r_();  // from the normal (rad)
            const V nk = turned(add(mul(normal, -std::sin(open)), across(normal, a0 + (k + 0.5 * r_()) * 6.2832 / n), std::cos(open)), 0.1);
            sides.push_back({nk, dot(nk, tip)});
        }
        for (int k = 0; k < 3; ++k) {
            const V nk = across(normal, a0 + k * 2.0944);
            sides.push_back({nk, dot(nk, p) + deep * 1.7});
        }
        sides.push_back({normal, dot(normal, p) + deep * 1.2});
        RockSolid chunk, rest;
        for (const auto& c : s.cells) {
            Poly in = c;
            std::vector<Poly> outs;
            for (const auto& side : sides) {
                auto [under, over] = cut(in, side);
                if (!over.empty()) outs.push_back(std::move(over));
                in = std::move(under);
                if (in.empty()) break;
            }
            if (in.empty() || in.volume() < 1e-6) { rest.cells.push_back(c); continue; }  // not touched
            chunk.cells.push_back(std::move(in));
            for (auto& o : outs) (o.volume() < 4e-4 ? chunk : rest).cells.push_back(std::move(o));  // (slivers go with the chunk)
        }
        chunk.measure();
        rest.measure();
        if (chunk.cells.empty()) return s;
        // A rock full of cracks sheds its smallest parts, those that are left touching each other in one.
        if (rest.cells.size() > most_cells) {
            std::stable_sort(rest.cells.begin(), rest.cells.end(), [](const Poly& a, const Poly& b) { return a.volume() > b.volume(); });
            RockSolid shed;
            shed.cells.assign(std::make_move_iterator(rest.cells.begin() + long(most_cells)), std::make_move_iterator(rest.cells.end()));
            rest.cells.resize(most_cells);
            shed.measure();
            rest.measure();
            off.push_back(std::move(shed));
        }
        const size_t shed = off.size();
        // The chunk falls apart, small and big.
        off.push_back(std::move(chunk));
        for (int k = 0; k < 2; ++k) {
            size_t big = shed;
            for (size_t i = shed; i < off.size(); ++i) if (off[i].volume > off[big].volume) big = i;
            if (off[big].volume < 0.03 || (k > 0 && r_() < 0.4)) break;
            const V mid = off[big].centre();
            const V at = add(mid, V{r_() - 0.5, r_() - 0.5, r_() - 0.5}, deep * 0.5);
            auto [a, b] = in_two(off[big], at, turned(across(normal, r_() * 6.2832), 0.8), 0.12);
            if (a.cells.empty() || b.cells.empty()) break;
            off[big] = std::move(a);
            off.push_back(std::move(b));
        }
        return rest;
    }

    void place(RockSolid r, const float (&was)[7], const three::Quat& q, const float (&vel)[6], uint32_t variant, const std::array<float, 3>& colour, bool fixed, const V& push) {
        if (r.cells.empty() || r.volume < 1e-7) return;
        const V mid = r.centre();
        r.move(solid::mul(mid, -1));
        r.measure();
        V at = mid;
        at.apply_quaternion(q);
        const float pose[7] = {float(was[0] + at.x), float(was[1] + at.y), float(was[2] + at.z), was[3], was[4], was[5], was[6]};
        float v[6];
        std::copy_n(vel, 6, v);
        v[0] += float(push.x);
        v[1] += float(push.y);
        v[2] += float(push.z);
        if (boulders_.add_cut(std::make_shared<RockSolid>(std::move(r)), variant, colour, fixed, pose, fixed ? nullptr : v)) ++pieces;
    }

    /// A piece of rock of volume `v` (m³) lies there.
    template <class T>
    void piece(T& t, double x, double z, double v, const V& from) {
        const double s = std::cbrt(v / VOLUME);
        const double dx = x - from.x, dz = z - from.z, l = std::max(0.2, std::hypot(dx, dz)), go = 0.4 + r_() * 0.6;
        if (boulders_.chip(x, t.height_at(x, z) + s * 1.05, z, s, dx / l * go, 0.6 + r_(), dz / l * go, v)) { ++pieces; made += v; }
    }

    /// What was broken out and does not lie there yet, laid there: the chisel has moved on.
    template <class T>
    void settle_up(T& t) {
        if (owed_ > 2.2e-3) { piece(t, last_.x + (r_() - 0.5) * 0.6, last_.z + (r_() - 0.5) * 0.6, owed_, last_); owed_ = 0; }
    }

    template <class T>
    bool strike_ground(T& t, const three::Vec3& p, const three::Vec3& way) {
        constexpr double CELL = T::CELL;
        const int cx = int(js::round(T::to_grid(p.x))), cz = int(js::round(T::to_grid(p.z)));
        const size_t ci = t.index(cx, cz);
        const double top = t.rock(ci), cover = double(t.soil(ci)) + double(t.loose(ci));
        if (p.y > top + 0.15 || cover > 1.6) return false;  // on earth, or in the air
        double out = 0;
        if (std::hypot(p.x - last_.x, p.z - last_.z) > 1) settle_up(t);
        last_ = p;
        // The bowl: a little ahead of the point, deeper in some places than others.
        const double mx = p.x + way.x * 0.08, mz = p.z + way.z * 0.08;
        const int n = int(std::ceil(REACH * 1.9 / CELL));
        for (int dz = -n; dz <= n; ++dz)
            for (int dx = -n; dx <= n; ++dx) {
                const int ix = cx + dx, iz = cz + dz;
                if (ix < 2 || iz < 2 || ix > T::N - 2 || iz > T::N - 2) continue;
                const size_t i = t.index(ix, iz);
                const double d = std::hypot(ix * CELL - T::HALF - mx, iz * CELL - T::HALF - mz);
                const double rock = t.rock(i);
                double down = 0;
                if (d < REACH && double(t.soil(i)) + double(t.loose(i)) < 1.6 && rock > p.y - 0.4)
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
        for (double v; owed_ > (v = VOLUME * next_ * next_ * next_);) {
            owed_ -= v;
            const double a = r_() * 6.2832, out_by = REACH * (1.1 + 0.8 * r_()) + next_;
            piece(t, p.x + std::cos(a) * out_by, p.z + std::sin(a) * out_by, v, p);
            const double u = r_();
            next_ = PIECE_MIN + (PIECE_MAX - PIECE_MIN) * u * u;  // many small, some big
        }
        if (on_break) on_break(p, out);
        return true;
    }

    dirt::Physics& phys_;
    Boulders& boulders_;
    Rocks* rocks_ = nullptr;
    std::unordered_map<uint64_t, std::vector<Hurt>> hurt_;  // blows taken, by rock (Item::id; a bedded one ~its number)
    uint32_t held_ = 0;
    double held_for_ = 0;
    V last_{1e9, 0, 0};                                     // the last blow on rock in the ground
    struct Cut { int ix, iz; double down; };
    std::vector<Cut> cut_;
    double owed_ = 0, next_ = 0.3;
    Rng r_{4141};
};

}  // namespace scenery
