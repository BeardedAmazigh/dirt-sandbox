// The loose boulders and the big bedded rocks as physics bodies (src/scenery.ts Boulders and Rocks), ported
// step for step on top of scenery/rocks.hpp's placement:
//   - Boulders: every placed boulder a dynamic body with a convex hull of its rock (scaledHull: the shape's
//     distinct corners, scaled), density 2600, friction 0.6, damped, in the prop group, seated on the ground
//     and put to sleep; spawn() turns up a dug rock (Stones), reusing the oldest dug one past DUG_MAX; surface()
//     (after each physics step) lets loose earth flow round a moving boulder (plough) and lifts a buried one
//     back to the surface;
//   - Rocks: the big rocks as hull colliders on one fixed body (friction 0.9, prop group).
// The hulls are built as the browser builds them: scaledHull reads the rock's position attribute's `.array`,
// which in the pack (an interleaved glTF buffer: position, colour per vertex) holds the colours too, so every
// colour triple counts as one more corner point. hull_source rebuilds that buffer from the pack's positions and
// colours (the same floats).
// Doubles in JavaScript's order, the same random draws, the same Rapier calls in the same order: see
// tests/boulders_tests.cpp (against tests/reference/make_boulders_reference.ts).
#pragma once

#include "ffi/dirt.hpp"
#include "scenery/forest.hpp"
#include "scenery/polyhedron.hpp"
#include "scenery/rocks.hpp"
#include "terrain/js_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_set>
#include <vector>

namespace scenery {

/// groups.ts GROUPS_EXTRA.prop: member of PROP (8), meets every group.
constexpr uint32_t PROP_GROUPS = (8u << 16) | 0xffffu;

/// The rock's position attribute's `.array` as the browser's scaledHull reads it: the pack's interleaved buffer
/// (position, colour per vertex), or the positions alone when it has no colours.
inline std::vector<float> hull_source(const std::vector<float>& position, const std::vector<float>& colour) {
    if (colour.size() != position.size()) return position;
    std::vector<float> out;
    out.reserve(position.size() * 2);
    for (size_t i = 0; i + 3 <= position.size(); i += 3) {
        out.insert(out.end(), position.begin() + std::ptrdiff_t(i), position.begin() + std::ptrdiff_t(i + 3));
        out.insert(out.end(), colour.begin() + std::ptrdiff_t(i), colour.begin() + std::ptrdiff_t(i + 3));
    }
    return out;
}

/// A rock of the pack: its vertex positions (for seating it), and the buffer its hull is made from (hull_source).
struct RockShape {
    const std::vector<float>* position = nullptr;
    std::vector<float> hull;
};

/// scaledHull's dedup: the indices of a shape's distinct corner points, as `toFixed(3)` keys tell them apart
/// (first of each kept, in order). `pos` holds 3 floats per vertex.
inline std::vector<uint32_t> hull_corners(const std::vector<float>& pos) {
    auto fixed3 = [](float f, std::string& out) {
        double v = double(f);
        if (v == 0) v = 0;  // (-0).toFixed(3) is "0.000"
        char b[64];
        std::snprintf(b, sizeof b, "%.3f", v);  // correctly rounded, as toFixed (no exact ties for floats at 3 decimals)
        out += b;
    };
    std::unordered_set<std::string> seen;
    std::vector<uint32_t> keep;
    std::string key;
    for (size_t i = 0; i + 3 <= pos.size(); i += 3) {
        key.clear();
        fixed3(pos[i], key);
        key += ',';
        fixed3(pos[i + 1], key);
        key += ',';
        fixed3(pos[i + 2], key);
        if (!seen.insert(key).second) continue;
        keep.push_back(uint32_t(i / 3));
    }
    return keep;
}

/// scaledHull: those corners scaled by s, as a Float32Array.
inline std::vector<float> scaled_hull(const std::vector<float>& pos, const std::vector<uint32_t>& corners, double s) {
    std::vector<float> out;
    out.reserve(corners.size() * 3);
    for (const uint32_t k : corners)
        for (int c = 0; c < 3; ++c) out.push_back(float(double(pos[k * 3 + c]) * s));
    return out;
}

class Boulders {
public:
    static constexpr int GAME_MAX = 880;  // the game's, whose rock breaker makes many
    static constexpr double ONE_HULL = 0.3;  // m³
    static constexpr int CUT_MAX = 700;   // pieces and what is left of the rocks they came off
    static constexpr int DUG_MAX = 160;
    struct Item {
        DirtBody body = DIRT_NONE;
        DirtCollider collider = DIRT_NONE;
        uint32_t variant = 0, slot = 0;
        double size = 0;
        bool dug = false;
        int placed = -1;  // which of the map's own it is (-1: dug up or broken off)
        std::array<float, 3> colour{1, 1, 1};  // ROCK_PLAIN, or one of ROCK_DUG (linear)
        // The game's (the browser's has none of these):
        uint32_t id = 0;     // its own for as long as the game lasts: the map's are numbered first, the same in every player's game
        std::shared_ptr<const RockSolid> solid;  // its shape, where the rock breaker cut it; else the pack's `variant` at `size`
        bool fixed = false;  // what is left of a bedded rock: still held by the ground
    };
    /// Every boulder, in the browser's order (placed ones first, dug ones as they come; a reused one leaves its place).
    std::vector<Item> items;
    /// Instances per variant (placed ones plus room for the dug ones): the slot range an item draws into.
    std::vector<uint32_t> capacity;
    /// Rocks dug out of the ground so far.
    int unearthed = 0;
    /// The dug rocks' collision groups: the browser's (props), or the native game's DUG_DEBRIS (the dozers drive
    /// over them instead of being thrown about by them; every other machine still meets them).
    uint32_t dug_groups = PROP_GROUPS;
    static constexpr uint32_t DUG_DEBRIS = (32u << 16) | 0xffffu;

    /// The Boulders constructor, with the pack's rocks.
    template <class T>
    /// browser_seat: seat the boulders as the browser does (place_boulders), for the parity tests.
    Boulders(dirt::Physics& phys, const T& terrain, std::vector<RockShape> shapes, bool browser_seat = false, int dug_max = DUG_MAX)
        : phys_(phys), shapes_(std::move(shapes)) {
        const size_t NV = shapes_.size();
        std::vector<const std::vector<float>*> pos;
        for (const auto& s : shapes_) {
            corners_.push_back(hull_corners(s.hull));
            pos.push_back(s.position);
        }
        std::vector<uint32_t> per_var(NV, 0);
        for (const auto& b : place_boulders(terrain, pos, browser_seat)) {
            Item it;
            it.variant = b.variant;
            it.size = b.size;
            make_body(it, b.x, b.y, b.z, b.q);
            must(phys_.sleep(std::span(&it.body, 1)));
            it.slot = per_var[b.variant]++;
            it.placed = int(items.size());
            it.id = next_id_++;
            items.push_back(it);
        }
        const uint32_t pool = uint32_t(std::ceil(double(dug_max) / double(NV)));
        for (size_t v = 0; v < NV; ++v) {
            capacity.push_back(per_var[v] + pool);
            std::vector<uint32_t> f;
            for (uint32_t k = 0; k < pool; ++k) f.push_back(per_var[v] + pool - 1 - k);
            free_.push_back(std::move(f));
        }
    }

    /// Whether a collider is one of the boulders'.
    bool owns(DirtCollider c) const {
        for (const auto& it : items)
            if (it.collider == c) return true;
        return false;
    }
    /// The pack's shape `v` as a solid at size 1 (its hull, which is what the physics has).
    const solid::Poly& shape(uint32_t v) {
        if (polys_.empty()) polys_.resize(shapes_.size());
        if (!polys_[v]) polys_[v] = solid::hull(shapes_[v].hull);
        return *polys_[v];
    }
    size_t variants() const { return shapes_.size(); }
    double unit_volume(uint32_t v) {
        if (volumes_.empty()) for (uint32_t k = 0; k < shapes_.size(); ++k) volumes_.push_back(shape(k).volume());
        return volumes_[v];
    }
    /// A rock's volume (m³).
    double volume(const Item& it) { return it.solid ? it.solid->volume : unit_volume(it.variant) * it.size * it.size * it.size; }
    /// The pack's shape at a size, to be cut.
    RockSolid whole(uint32_t v, double size) {
        RockSolid s;
        s.cells.push_back(shape(v));
        for (auto& p : s.cells[0].v) p = solid::mul(p, size);
        s.measure();
        return s;
    }

    /// Boulders.spawn: a rock turned up out of the ground, about `size` m radius at (x, y, z) moving with
    /// (vx, vy, vz). Past DUG_MAX, the oldest dug one of the drawn variant is taken away; none of it: nullptr.
    /// With `volume` (m³, the game's), of just that much rock, whatever its shape.
    const Item* spawn(double x, double y, double z, double size, double vx = 0, double vy = 0, double vz = 0, double volume = 0) {
        const uint32_t v = uint32_t(std::floor(r_() * double(shapes_.size())));
        if (volume > 0) size = std::cbrt(volume / unit_volume(v));
        uint32_t slot;
        if (!free_[v].empty()) {
            slot = free_[v].back();
            free_[v].pop_back();
        } else {
            size_t k = 0;
            while (k < dug_.size() && item_of(dug_[k]).variant != v) ++k;
            if (k == dug_.size()) return nullptr;
            const DirtBody old = dug_[k];
            dug_.erase(dug_.begin() + std::ptrdiff_t(k));
            must(phys_.remove_body(old));
            size_t i = 0;
            while (items[i].body != old) ++i;
            slot = items[i].slot;
            items.erase(items.begin() + std::ptrdiff_t(i));
        }
        const double ex = r_() * 6.28, ey = r_() * 6.28, ez = r_() * 6.28;
        const Quat q = quat_from_euler(ex, ey, ez);
        Item it;
        it.variant = v;
        it.slot = slot;
        it.size = size;
        it.dug = true;
        make_body(it, x, y, z, q);
        const double ax = (r_() - 0.5) * 2, ay = (r_() - 0.5) * 2, az = (r_() - 0.5) * 2;
        const float vel[6] = {float(vx), float(vy), float(vz), float(ax), float(ay), float(az)};
        must(phys_.set_velocities(std::span(&it.body, 1), vel, true));
        it.colour = DUG[size_t(std::floor(r_() * 4))];
        it.id = next_id_++;
        items.push_back(it);
        dug_.push_back(it.body);
        ++unearthed;
        return &items.back();
    }

    /// The rock breaker's: a piece of rock of its own size, turned as it comes and in rock's grey (spawn: past the
    /// most there can be, the oldest dug one goes).
    const Item* chip(double x, double y, double z, double size, double vx, double vy, double vz, double volume = 0) {
        const Item* it = spawn(x, y, z, size, vx, vy, vz, volume);
        if (!it) return nullptr;
        items.back().colour = ROCK[size_t(std::floor(r_() * 4))];
        return &items.back();
    }
    /// Takes a boulder away (broken up): one of the map's own is remembered in `gone`.
    void remove(size_t i) {
        const Item it = items[i];
        must(phys_.remove_body(it.body));
        if (it.placed >= 0) gone.push_back(it.placed);
        else if (!it.solid) {
            free_[it.variant].push_back(it.slot);
            dug_.erase(std::find(dug_.begin(), dug_.end(), it.body));
        }
        items.erase(items.begin() + std::ptrdiff_t(i));
    }
    /// A rock cut to a shape of its own (its body's frame about the shape's middle), at this pose, with this velocity (or
    /// none: to be posed by the caller). Past CUT_MAX the oldest small piece goes.
    const Item* add_cut(std::shared_ptr<const RockSolid> s, uint32_t variant, const std::array<float, 3>& colour, bool fixed, const float (&pose)[7],
                        const float* velocity = nullptr, uint32_t id = 0) {
        int cut = 0;
        size_t oldest = SIZE_MAX;
        for (size_t i = 0; i < items.size(); ++i) {
            if (!items[i].solid) continue;
            ++cut;
            if (oldest == SIZE_MAX && !items[i].fixed && items[i].solid->volume < 0.05) oldest = i;
        }
        if (cut >= CUT_MAX && oldest != SIZE_MAX) remove(oldest);
        Item it;
        it.id = id ? id : next_id_;
        next_id_ = std::max(next_id_, it.id + 1);
        it.variant = variant;
        it.size = std::cbrt(s->volume / unit_volume(variant));
        it.solid = std::move(s);
        it.colour = colour;
        it.fixed = fixed;
        DirtBodyDesc d{fixed ? DIRT_BODY_FIXED : DIRT_BODY_DYNAMIC, {pose[0], pose[1], pose[2]}, {pose[3], pose[4], pose[5], pose[6]}, {0, 0, 0}, {0, 0, 0}, 0.1f, 0.25f, 0, 1};
        it.body = must(phys_.add_body(d));
        auto collide = [&](const std::vector<float>& v, double mass) {
            DirtColliderDesc k{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 2600, fixed ? 0.9f : 0.6f, 0, DIRT_MASS_GIVEN, float(mass), 1,
                               fixed || it.size > 0.65 ? PROP_GROUPS : dug_groups, v.data(), uint32_t(v.size() / 3), 0};
            const auto made = phys_.add_collider(it.body, k);
            if (made && it.collider == DIRT_NONE) it.collider = *made;
        };
        // (A small piece is near enough one hull of all its cells, and a heap of them is many times cheaper to step so.)
        const bool one = !fixed && it.solid->volume < ONE_HULL;
        std::vector<float> v;
        for (const auto& c : it.solid->cells) {
            for (const auto& p : c.v) for (const double x : {p.x, p.y, p.z}) v.push_back(float(x));
            if (one) continue;
            collide(v, 2600 * c.volume());
            v.clear();
        }
        if (one) collide(v, 2600 * it.solid->volume);
        if (it.collider == DIRT_NONE) {  // nothing but slivers
            must(phys_.remove_body(it.body));
            return nullptr;
        }
        if (velocity) must(phys_.set_velocities(std::span(&it.body, 1), std::span(velocity, 6), true));
        items.push_back(std::move(it));
        return &items.back();
    }
    /// The map's own boulders that were broken up, by their first places in `items`.
    std::vector<int> gone;
    /// A saved game's: the map's own boulder `placed` taken away again.
    bool restore_gone(int placed) {
        for (size_t i = 0; i < items.size(); ++i)
            if (items[i].placed == placed && placed >= 0) { remove(i); return true; }
        return false;
    }

    /// Boulders.surface: after each physics step, a moving boulder ploughs through loose earth, and one the ground
    /// has risen over is lifted back to its surface.
    template <class T>
    void surface(T& terrain, double dt = 1.0 / 60) {
        const size_t n = items.size();
        if (!n) return;
        bodies_.resize(n);
        for (size_t i = 0; i < n; ++i) bodies_[i] = items[i].body;
        sleeping_.resize(n);
        poses_.resize(n * 7);
        vels_.resize(n * 6);
        must(phys_.read_sleeping(bodies_, sleeping_));
        must(phys_.read_poses(bodies_, poses_));
        must(phys_.read_velocities(bodies_, vels_));
        for (size_t i = 0; i < n; ++i) {
            if (sleeping_[i]) continue;
            const Item& b = items[i];
            if (b.fixed) continue;
            const double tx = poses_[i * 7], ty = poses_[i * 7 + 1], tz = poses_[i * 7 + 2];
            if (!T::in_bounds(tx, tz, 1)) continue;
            const double vx = vels_[i * 6], vy = vels_[i * 6 + 1], vz = vels_[i * 6 + 2];
            plough(terrain, b.size, tx, ty, tz, vx, vz, dt);
            const double h = terrain.height_at(tx, tz);
            if (ty > h - b.size * 0.25) continue;
            const float t[3] = {float(tx), float(h + b.size * 0.45), float(tz)};
            must(phys_.set_translations(std::span(&b.body, 1), t, true));
            if (vy < 0) {
                const float v[6] = {float(vx), 0, float(vz), vels_[i * 6 + 3], vels_[i * 6 + 4], vels_[i * 6 + 5]};
                must(phys_.set_velocities(std::span(&b.body, 1), v, true));
            }
        }
    }

    /// A saved game's: a dug rock made again, in the order they were (its pose is the caller's to set). False when there is
    /// no room for it or no such rock.
    bool restore_dug(uint32_t variant, double size, const std::array<float, 3>& colour, uint32_t id = 0) {
        if (variant >= shapes_.size() || free_[variant].empty() || !(size > 0.01 && size < 10)) return false;
        Item it;
        it.variant = variant;
        it.slot = free_[variant].back();
        free_[variant].pop_back();
        it.size = size;
        it.dug = true;
        it.colour = colour;
        it.id = id ? id : next_id_;
        next_id_ = std::max(next_id_, it.id + 1);
        make_body(it, 0, 0, 0, Quat{0, 0, 0, 1});
        items.push_back(it);
        dug_.push_back(it.body);
        return true;
    }

    /// Every boulder's pose (7 floats each: position, rotation x, y, z, w), in `items`' order.
    const std::vector<float>& read_poses() {
        bodies_.resize(items.size());
        for (size_t i = 0; i < items.size(); ++i) bodies_[i] = items[i].body;
        poses_.resize(items.size() * 7);
        must(phys_.read_poses(bodies_, poses_));
        return poses_;
    }

private:
    // ROCK_DUG: '#e7b78d', '#d9a77e', '#cfc0ae', '#e3c09a' as three.js Colors (sRGB to linear).
    static constexpr std::array<std::array<float, 3>, 4> DUG = {{{0.7991f, 0.4735f, 0.2623f},
                                                                 {0.6939f, 0.3916f, 0.2051f},
                                                                 {0.6239f, 0.5271f, 0.4233f},
                                                                 {0.7681f, 0.5271f, 0.3231f}}};

    /// Fresh rock's greys, over the stone's own colour.
    static constexpr std::array<std::array<float, 3>, 4> ROCK = {{{1.f, 1.f, 1.f}, {0.86f, 0.85f, 0.84f}, {1.08f, 1.03f, 0.95f}, {0.74f, 0.76f, 0.8f}}};

    template <class R>
    static R must(dirt::Result<R> r) {
        if (!r) throw std::runtime_error("boulders: " + r.error().message);
        if constexpr (!std::is_void_v<R>) return std::move(*r);
    }

    const Item& item_of(DirtBody b) const {
        for (const auto& it : items)
            if (it.body == b) return it;
        throw std::runtime_error("boulders: no such body");
    }

    /// makeBody: dynamic, damped, the rock's hull at its size.
    void make_body(Item& it, double x, double y, double z, const Quat& q) {
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)},
                       {0, 0, 0}, {0, 0, 0}, 0.1f, 0.25f, 0, 1};
        it.body = must(phys_.add_body(d));
        const auto hull = scaled_hull(shapes_[it.variant].hull, corners_[it.variant], it.size);
        DirtColliderDesc c{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 2600, 0.6f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, it.dug ? dug_groups : PROP_GROUPS,
                           hull.data(), uint32_t(hull.size() / 3), 0};
        it.collider = must(phys_.add_collider(it.body, c));
    }

    /// plough: loose soil standing in a moving boulder's way above its lower third is pushed aside round it.
    template <class T>
    void plough(T& t, double r, double px0, double py0, double pz0, double vx, double vz, double dt) {
        const double sp = js::hypot({vx, vz});
        if (sp < 0.08) return;
        const double dx = vx / sp, dz = vz / sp, px = -dz, pz = dx;
        const double floor_y = py0 - r * 0.35;
        const double reach = r * 0.6 + sp * dt * 2;
        const double cell = T::CELL;
        const int n = std::max(1, int(std::ceil(r / cell)));
        const long long VV = (long long)(T::V) * T::V;
        for (int a = -n; a <= n; ++a) {
            const double off = (double(a) / n) * r * 0.85;
            for (int f = 0; f <= 2; ++f) {
                const double fx = px0 + dx * (r * 0.5 + (double(f) / 2) * reach) + px * off;
                const double fz = pz0 + dz * (r * 0.5 + (double(f) / 2) * reach) + pz * off;
                const int ix = int(js::round(T::to_grid(fx))), iz = int(js::round(T::to_grid(fz)));
                const long long i = (long long)(iz) * T::V + ix;
                const double lo = i >= 0 && i < VV ? double(t.loose(size_t(i))) : 0;  // T.loose[i] ?? 0
                if (lo <= 0.005) continue;
                const double h = double(t.rock(size_t(i))) + double(t.soil(size_t(i))) + lo, over = std::fmin(lo, h - floor_y);
                if (over <= 0.01) continue;
                const double vol = t.take(ix, iz, over);
                const double side = off >= 0 ? 1 : -1, out = r * 1.25 + r_() * 0.3;
                t.deposit_at(px0 + px * side * out + dx * r * 0.4, pz0 + pz * side * out + dz * r * 0.4, vol);
            }
        }
    }

    dirt::Physics& phys_;
    std::vector<RockShape> shapes_;
    std::vector<std::vector<uint32_t>> corners_;
    std::vector<std::vector<uint32_t>> free_;
    std::vector<DirtBody> dug_;
    std::vector<std::optional<solid::Poly>> polys_;
    std::vector<double> volumes_;
    uint32_t next_id_ = 0;
    Rng r_{77};
    std::vector<DirtBody> bodies_;
    std::vector<uint8_t> sleeping_;
    std::vector<float> poses_, vels_;
};

/// The Rocks constructor's colliders: the big rocks as hulls on one fixed body (friction 0.9, prop group).
class Rocks {
public:
    DirtBody body = DIRT_NONE;
    std::vector<DirtCollider> colliders;
    std::vector<PlacedRock> placed;  // in the colliders' order
    std::vector<uint8_t> gone;       // broken up
    /// Takes a rock away (the rock breaker's).
    bool remove(dirt::Physics& phys, size_t k) {
        if (k >= colliders.size() || gone[k]) return false;
        if (!phys.remove_collider(colliders[k], false)) return false;
        gone[k] = 1;
        return true;
    }

    template <class T>
    Rocks(dirt::Physics& phys, const T& terrain, const std::vector<RockShape>& shapes) {
        DirtBodyDesc d{DIRT_BODY_FIXED, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        auto b = phys.add_body(d);
        if (!b) throw std::runtime_error("rocks: " + b.error().message);
        body = *b;
        std::vector<std::vector<uint32_t>> corners;
        for (const auto& s : shapes) corners.push_back(hull_corners(s.hull));
        for (const auto& k : place_rocks(terrain, int(shapes.size()))) {
            const auto hull = scaled_hull(shapes[k.variant].hull, corners[k.variant], k.size);
            DirtColliderDesc c{DIRT_SHAPE_CONVEX_HULL, {}, {float(k.x), float(k.y), float(k.z)}, {float(k.q.x), float(k.q.y), float(k.q.z), float(k.q.w)},
                               1, 0.9f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, PROP_GROUPS, hull.data(), uint32_t(hull.size() / 3), 0};
            auto h = phys.add_collider(body, c);
            if (!h) throw std::runtime_error("rocks: " + h.error().message);
            colliders.push_back(*h);
            placed.push_back(k);
            gone.push_back(0);
        }
    }
};

}  // namespace scenery
