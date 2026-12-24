// The trees as bodies: the browser's Forest physics (src/trees.ts), step for step. Every tree on the map
// has a trunk collider (a cylinder up into the crown) on one fixed body. A machine driven into a trunk
// with more than the work it takes to snap it goes through (the contact filter in dirt_ffi gives the
// pair no impulse and records it, and the tree goes over in `step`); one leaning on it, or a bucket
// swung into it, strains it until it gives; a boulder or a log crashing into it fells it; ground dug from
// under it, or heaped over it, brings it down roots and all. A felled tree is a body of its own (the log,
// and the crown on the top piece) and a stump; logs on the ground snap under a machine's wheels or a
// blow, each half a log of its own. Wood chips fly off each break (`Chips`, woodcut.ts). The chips draw
// on Math.random, and so do the three.js objects the browser makes for each piece (their ids): both are
// drawn here in the browser's order, so the random sequence the machines share stays the browser's.
//
// Drawing (the instanced trees, the clipped pieces, the end grain) is the renderer's.
#pragma once

#include "ffi/dirt.hpp"
#include "machines/machine.hpp"
#include "render/model_pack.hpp"
#include "scenery/forest.hpp"
#include "sim/three_math.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace scenery {

/// groups.ts GROUPS_EXTRA.prop and .foliage.
constexpr uint32_t TREE_PROP_GROUPS = (8u << 16) | 0xffffu;
constexpr uint32_t FOLIAGE_GROUPS = (8u << 16) | (1u | 8u);

/// What knocks trees down (main.ts treeHitters): a machine's tool (its bucket's steel and where it is), or a
/// machine with none (its hull only: touches nothing, at its body's translation).
struct TreeHitter {
    DirtBody body = DIRT_NONE;
    std::function<bool(double x, double z, double r, double y0, double y1)> touches;
    std::function<three::Vec3()> pos;
    std::function<double()> swing_speed;
};

/// woodcut.ts trunkProfile: the trunk's radius up a model, in 0.25 m steps (at scale 1): the widest bark near
/// the axis at each height.
class TrunkProfile {
public:
    TrunkProfile() = default;
    TrunkProfile(const std::vector<float>& position, double trunk_r, double trunk_h) : r_(trunk_r), h_(trunk_h) {
        n_ = int(std::ceil(trunk_h / 0.25)) + 1;
        prof_.assign(size_t(n_), 0.0);
        for (size_t i = 0; i + 2 < position.size(); i += 3) {
            const double y = position[i + 1], r = js::hypot({double(position[i]), double(position[i + 2])});
            if (y < 0 || y > trunk_h || r > trunk_r * 1.25) continue;
            const int b = int(js::round(y / 0.25));
            prof_[size_t(b)] = three::jmax(prof_[size_t(b)], r);
        }
    }
    double operator()(double y) const {
        const int b = int(three::clamp(js::round(y / 0.25), 0, n_ - 1));
        double r = 0;
        for (int k = std::max(0, b - 1); k <= std::min(n_ - 1, b + 1); ++k) r = three::jmax(r, prof_[size_t(k)]);
        const double taper = r_ * (1 - 0.35 * three::jmin(1, y / h_));
        return r > 0 ? three::clamp(r, taper * 0.6, r_ * 1.1) : taper;
    }

private:
    double r_ = 0, h_ = 1;
    int n_ = 1;
    std::vector<double> prof_;
};

/// woodcut.ts Chips: wood chips and bark flying off a break, a few short-lived flakes.
class Chips {
public:
    struct Part {
        three::Vec3 p, v, r, w;  // r: Euler angles (XYZ)
        double life, s;
    };
    static constexpr size_t MAX = 160;
    std::vector<Part> parts;

    void burst(const three::Vec3& at, int n, double power, const std::function<double()>& random) {
        for (int i = 0; i < n && parts.size() < MAX; ++i) {
            const double a = random() * 3.141592653589793 * 2, up = 1.5 + random() * 3 * power;
            Part c;
            c.p = at;
            const double vx = js::cos(a) * (1 + random() * 2.5) * power;
            const double vz = js::sin(a) * (1 + random() * 2.5) * power;
            c.v = {vx, up, vz};
            const double rx = random() * 6, ry = random() * 6, rz = random() * 6;
            c.r = {rx, ry, rz};
            const double wx = (random() - 0.5) * 20, wy = (random() - 0.5) * 20, wz = (random() - 0.5) * 20;
            c.w = {wx, wy, wz};
            c.life = 2.5 + random() * 2;
            c.s = 0.05 + random() * 0.09;
            parts.push_back(c);
        }
    }
    /// Their flight, landing and lives; `ground` the height under a point.
    template <class G>
    void update(double dt, const G& ground) {
        for (size_t k = parts.size(); k-- > 0;) {
            Part& c = parts[k];
            c.life -= dt;
            if (c.life <= 0) {
                parts.erase(parts.begin() + std::ptrdiff_t(k));
                continue;
            }
            const double gy = ground(c.p.x, c.p.z);
            if (c.p.y > gy + 0.02 || c.v.y > 0) {
                c.v.y -= 9.8 * dt;
                c.v.multiply_scalar(1 - 0.6 * dt);
                c.p.add_scaled(c.v, dt);
                c.r.x += c.w.x * dt;
                c.r.y += c.w.y * dt;
                c.r.z += c.w.z * dt;
                if (c.p.y < gy + 0.02) {
                    c.p.y = gy + 0.02;
                    c.v = {c.v.x * 0.3, 0, c.v.z * 0.3};
                    c.w.multiply_scalar(0.2);
                    c.r.x = 0;
                    c.r.z = 0;
                }
            }
        }
    }
};

class Forest {
public:
    /// One piece of a fallen tree: the part of its model between heights y0 and y1 (at scale 1), a body of its
    /// own with a log (and the crown, on the top piece), or the stump, which has none.
    struct Piece {
        int tree = -1;
        double y0 = 0, y1 = 0;
        DirtBody body = DIRT_NONE;
        DirtCollider log = DIRT_NONE;
        double strain = 0;  // smoothed load on the log (N)
        int quiet = 30;     // steps before it can break
        int age = 0;        // steps since it came down
        bool cap_low = false, cap_high = false;  // torn end grain at its foot, at its head
        three::Vec3 pos;    // where it was made (the stump stays there)
        three::Quat rot;
    };
    /// A tree's state in play (the placement is `trees`).
    struct State {
        DirtCollider collider = DIRT_NONE;
        bool fallen = false;
        double strain = 0;
        double down = 0;  // seconds since it fell (counted while `linger` is set)
    };
    /// The game's fallen trees do not stay in the way: `linger` seconds after a tree has fallen it fades out over FADE seconds,
    /// then it is gone, its pieces, its stump and their bodies. 0 (the browser's): they stay.
    double linger = 0;
    static constexpr double FADE = 2.5;
    /// How much of a fallen tree is left to see: 1 whole, 0 gone.
    double seen(int ti) const {
        return linger > 0 ? three::clamp(1 - (state[size_t(ti)].down - linger) / FADE, 0, 1) : 1;
    }

    std::vector<Tree> trees;
    std::vector<State> state;
    std::vector<Piece> pieces;
    Chips chips;
    int knocked = 0, broken = 0;

    /// The Forest constructor's physics: `trees` as place_trees left them on `terrain`, the pack's measured sizes
    /// and models (for the trunks' profiles), and the shared random (Math.random) the chips draw on.
    template <class T>
    Forest(dirt::Physics& phys, const T& /*terrain*/, std::vector<Tree> placed, const render::ModelPack& pack, std::function<double()> random)
        : trees(std::move(placed)), random_(std::move(random)), phys_(phys) {
        for (int sp = 0; sp < 3; ++sp) {
            const auto it = pack.dims.find(kSpeciesName[sp]);
            if (it == pack.dims.end()) throw std::runtime_error(std::string("forest: the pack has no sizes for ") + kSpeciesName[sp]);
            dim_[size_t(sp)] = it->second;
            for (int v = 0; v < kVariants; ++v) {
                const auto g = pack.geo.find(std::string(kSpeciesName[sp]) + std::to_string(v));
                if (g == pack.geo.end()) throw std::runtime_error("forest: the pack has no model for a tree");
                profile_[size_t(sp * kVariants + v)] = TrunkProfile(g->second.position, dim_[size_t(sp)].trunkR, dim_[size_t(sp)].trunkH);
            }
        }
        machines::prop_loads().clear();
        DirtBodyDesc fixed{DIRT_BODY_FIXED, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        fixed_ = must(phys_.add_body(fixed));
        state.resize(trees.size());
        std::vector<DirtCollider> trunks;
        std::vector<double> work;
        const double HALF = T::HALF;
        for (size_t ti = 0; ti < trees.size(); ++ti) {
            const Tree& t = trees[ti];
            if (!(std::fabs(t.x) < HALF - 1 && std::fabs(t.z) < HALF - 1)) continue;
            const render::TreeDims& d = dim_[t.species];
            const double hh = three::jmin(d.trunkH, 6) * t.s * 0.5;
            DirtColliderDesc c{DIRT_SHAPE_CYLINDER, {float(hh), float(d.trunkR * t.s), 0}, {float(t.x), float(t.base + hh), float(t.z)},
                               {0, 0, 0, 1}, 1, 0.8f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, TREE_PROP_GROUPS, nullptr, 0, 0};
            const DirtCollider col = must(phys_.add_collider(fixed_, c));
            must(phys_.set_active_hooks(col, DIRT_HOOK_FILTER_CONTACT_PAIRS));
            state[ti].collider = col;
            by_collider_[col] = int(ti);
            trunks.push_back(col);
            work.push_back(break_work(t));
            grid_[cell_key(t.x, t.z)].push_back(int(ti));
        }
        must(phys_.tree_trunks(trunks, work));
    }

    /// Forest.beforeStep: each machine's motion as the physics step starts, for the contact filter.
    void before_step(const std::vector<TreeHitter>& hitters) {
        motion_.clear();
        std::vector<DirtBody> bodies;
        std::vector<double> data;
        for (const auto& h : hitters) {
            const Motion m = motion_of(h.body);
            set_motion(h.body, m);
            bodies.push_back(h.body);
            data.insert(data.end(), {m.vx, m.vz, m.mass});
        }
        must(phys_.tree_motion(bodies, data));
    }

    /// Forest.step: after the physics step, trees driven through go over (and the machine pays the work), the
    /// machines' pushes and swings, crashes, and the logs' loads.
    void step(double dt, const std::vector<TreeHitter>& hitters) {
        must(phys_.tree_take_smashed(smashed_));
        for (size_t k = 0; k + 1 < smashed_.size(); k += 2) {
            const auto tc = by_collider_.find(smashed_[k]);
            if (tc == by_collider_.end()) continue;
            const int ti = tc->second;
            const DirtBody handle = smashed_[k + 1];
            const TreeHitter* h = nullptr;
            for (const auto& x : hitters)
                if (x.body == handle) { h = &x; break; }
            const Motion* m = find_motion(handle);
            if (!h || !m || state[size_t(ti)].fallen) continue;
            const Motion mm = *m;
            fell(ti, mm.vx, mm.vz, Crash{js::hypot({mm.vx, mm.vz}), handle});
            float vel[6];
            must(phys_.read_velocities(std::span(&h->body, 1), vel));
            const double vx = vel[0], vy = vel[1], vz = vel[2];
            const double v2 = vx * vx + vz * vz;
            if (v2 > 1e-6) {
                const double kk = std::sqrt(three::jmax(0, v2 - (2 * break_work(trees[size_t(ti)])) / mm.mass) / v2);
                const float nv[6] = {float(vx * kk), float(vy), float(vz * kk), vel[3], vel[4], vel[5]};
                must(phys_.set_velocities(std::span(&h->body, 1), nv, true));
            }
        }
        ++step_no_;
        for (auto it = passing_.begin(); it != passing_.end();) {
            if (it->second.until < step_no_) {
                must(phys_.tree_passing(it->first, DIRT_NONE));
                it = passing_.erase(it);
            } else ++it;
        }
        prev_bucket_.resize(hitters.size());
        for (size_t k = 0; k < hitters.size(); ++k) step_one(dt, hitters[k], k);
        break_logs(dt);
        if (linger > 0) clear_fallen(dt);
    }

    /// Tree `ti` goes over towards (dx, dz), as if pushed.
    void topple(int ti, double dx, double dz, bool uproot = false) { fell(ti, dx, dz, std::nullopt, uproot); }
    /// The trees felled so far, in their order, and which way each went (the multiplayer tells the guests).
    struct Felled { int tree; double dx, dz; bool uproot; };
    std::vector<Felled> felled;

    /// A saved game's: tree `ti` is no longer standing (its pieces follow, restore_piece).
    bool restore_fallen(int ti) {
        if (ti < 0 || size_t(ti) >= state.size() || state[size_t(ti)].fallen) return false;
        drop_trunk(state[size_t(ti)]);
        return true;
    }
    /// ... and a piece of it where it lay, as `saved` describes it (its tree, ends and pose; bodies are made anew).
    bool restore_piece(const Piece& saved, bool stump) {
        if (saved.tree < 0 || size_t(saved.tree) >= trees.size() || !state[size_t(saved.tree)].fallen || !(saved.y1 > saved.y0)) return false;
        add_piece(saved.tree, saved.y0, saved.y1, saved.pos, saved.rot, DIRT_NONE, saved.cap_low, saved.cap_high, stump);
        return true;
    }

    /// Forest.onSurfaceChanged: trees whose ground was dug out from under them (or heaped over them) fall.
    /// The rectangle is in vertices, as Terrain.onSurfaceChanged hands it out.
    template <class T>
    void on_surface_changed(const T& terrain, int x0, int z0, int x1, int z1) {
        const double C = T::CELL, H = T::HALF;
        const double wx0 = x0 * C - H, wx1 = x1 * C - H, wz0 = z0 * C - H, wz1 = z1 * C - H;
        for (int cz = int(std::floor((wz0 + 1000) / CELLW)); cz <= int(std::floor((wz1 + 1000) / CELLW)); ++cz) {
            for (int cx = int(std::floor((wx0 + 1000) / CELLW)); cx <= int(std::floor((wx1 + 1000) / CELLW)); ++cx) {
                const auto list = grid_.find((cx << 12) | cz);
                if (list == grid_.end()) continue;
                for (const int idx : list->second) {
                    const Tree& t = trees[size_t(idx)];
                    if (state[size_t(idx)].fallen || t.x < wx0 || t.x > wx1 || t.z < wz0 || t.z > wz1) continue;
                    const double h = terrain.height_at(t.x, t.z);
                    if (t.base - h > 0.5) {
                        const double e = 1;
                        fell(idx, terrain.height_at(t.x - e, t.z) - terrain.height_at(t.x + e, t.z),
                             terrain.height_at(t.x, t.z - e) - terrain.height_at(t.x, t.z + e), std::nullopt, true);
                    }
                }
            }
        }
    }

    /// Forest.update's simulation part: the chips' lives (per frame).
    template <class G>
    void update(double dt, const G& ground) { chips.update(dt, ground); }

    const render::TreeDims& dims(int species) const { return dim_[size_t(species)]; }
    const TrunkProfile& profile(const Tree& t) const { return profile_[size_t(t.species * kVariants + t.variant)]; }
    /// Each piece's pose now (7 floats: translation, rotation), the stumps where they were made.
    std::vector<float> read_piece_poses() {
        std::vector<DirtBody> bodies;
        for (const auto& pc : pieces)
            if (pc.body != DIRT_NONE) bodies.push_back(pc.body);
        std::vector<float> p(bodies.size() * 7);
        must(phys_.read_poses(bodies, p));
        std::vector<float> out;
        out.reserve(pieces.size() * 7);
        size_t k = 0;
        for (const auto& pc : pieces) {
            if (pc.body != DIRT_NONE) {
                out.insert(out.end(), p.begin() + std::ptrdiff_t(k * 7), p.begin() + std::ptrdiff_t(k * 7 + 7));
                ++k;
            } else {
                out.insert(out.end(), {float(pc.pos.x), float(pc.pos.y), float(pc.pos.z), float(pc.rot.x), float(pc.rot.y), float(pc.rot.z), float(pc.rot.w)});
            }
        }
        return out;
    }

private:
    static constexpr double CELLW = 16;
    struct Motion { double vx, vz, mass; };
    struct Crash { double speed; DirtBody body; };
    struct Pass { DirtBody body; int until; };

    std::function<double()> random_;
    dirt::Physics& phys_;
    std::array<render::TreeDims, 3> dim_{};
    std::array<TrunkProfile, 3 * kVariants> profile_{};
    DirtBody fixed_ = DIRT_NONE;
    std::unordered_map<DirtCollider, int> by_collider_;
    std::unordered_map<DirtCollider, int> piece_by_collider_;  // log collider -> piece (looked up by scan)
    std::unordered_map<int, std::vector<int>> grid_;
    std::vector<std::pair<DirtBody, Motion>> motion_;
    std::vector<uint64_t> smashed_;
    std::vector<int> ticked_;
    std::map<DirtCollider, Pass> passing_;
    int step_no_ = 0;
    bool end_grain_made_ = false;  // woodcut.ts capMat, made at the first torn end
    std::vector<std::optional<three::Vec3>> prev_bucket_;
    three::Vec3 bucket_vel_;
    std::vector<DirtCollider> colls_, others_;
    std::vector<DirtPairContact> pair_;

    template <class R>
    static R must(dirt::Result<R> r) {
        if (!r) throw std::runtime_error("forest: " + r.error().message);
        if constexpr (!std::is_void_v<R>) return std::move(*r);
    }

    static int cell_key(double x, double z) { return (int(std::floor((x + 1000) / CELLW)) << 12) | int(std::floor((z + 1000) / CELLW)); }

    /// Work to snap a standing trunk (J), growing with its section: ~70 kJ for a 30 cm trunk.
    double break_work(const Tree& t) const {
        const double r = dim_[t.species].trunkR * t.s;
        return 2.6e6 * r * r * r;
    }
    /// Steady push a standing trunk holds (N) before its roots give.
    double hold_force(const Tree& t) const {
        const double r = dim_[t.species].trunkR * t.s;
        return 1.2e6 * r * r * r;
    }

    Motion motion_of(DirtBody b) {
        float v[6];
        must(phys_.read_velocities(std::span(&b, 1), v));
        const auto mp = must(phys_.read_mass_props(b));
        return {double(v[0]), double(v[2]), double(mp[0])};
    }
    void set_motion(DirtBody b, const Motion& m) {
        for (auto& e : motion_)
            if (e.first == b) { e.second = m; return; }
        motion_.emplace_back(b, m);
    }
    const Motion* find_motion(DirtBody b) const {
        for (const auto& e : motion_)
            if (e.first == b) return &e.second;
        return nullptr;
    }

    struct BodyInfo { DirtBody body; uint8_t kind; };
    std::optional<BodyInfo> parent_of(DirtCollider c) {
        DirtColliderInfo info{};
        must(phys_.collider_info(std::span(&c, 1), std::span(&info, 1)));
        if (info.body == DIRT_NONE) return std::nullopt;
        uint8_t kind = 0;
        must(phys_.read_body_kinds(std::span(&info.body, 1), std::span(&kind, 1)));
        return BodyInfo{info.body, kind};
    }

    void step_one(double dt, const TreeHitter& h, size_t hk) {
        using three::Vec3;
        const Vec3 bp = h.pos();
        if (!prev_bucket_[hk]) prev_bucket_[hk] = bp;
        Vec3& prev = *prev_bucket_[hk];
        bucket_vel_ = bp;
        bucket_vel_.sub(prev).divide_scalar(three::jmax(dt, 1e-4));
        prev = bp;
        float pose[7], vel[6];
        must(phys_.read_poses(std::span(&h.body, 1), pose));
        must(phys_.read_velocities(std::span(&h.body, 1), vel));
        const Vec3 mp{pose[0], pose[1], pose[2]}, mv{vel[0], vel[1], vel[2]};
        const bool machine_moving = js::hypot({mv.x, mv.z}) > 0.2 || std::fabs(h.swing_speed()) > 0.12;
        const int cx = int(std::floor((mp.x + 1000) / CELLW)), cz = int(std::floor((mp.z + 1000) / CELLW));
        bool colls_read = false;
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dx = -1; dx <= 1; ++dx) {
                const auto list = grid_.find(((cx + dx) << 12) | (cz + dz));
                if (list == grid_.end()) continue;
                for (const int idx : list->second) {
                    const Tree& t = trees[size_t(idx)];
                    State& st = state[size_t(idx)];
                    if (st.fallen || st.collider == DIRT_NONE) continue;
                    if (js::hypot({t.x - mp.x, t.z - mp.z}) > 14) continue;
                    const render::TreeDims& d = dim_[t.species];
                    const Vec3& bv = bucket_vel_;
                    if (js::hypot({bv.x, bv.z}) > 0.15 && js::hypot({t.x - bp.x, t.z - bp.z}) < 3.5 &&
                        h.touches(t.x, t.z, d.trunkR * t.s + 0.05, t.base, t.base + d.top * t.s)) {
                        st.strain += hold_force(t) * dt * three::jmin(6, js::hypot({bv.x, bv.z}) / 1.5);
                        if (st.strain > hold_force(t) * 0.35) {
                            fell(idx, bv.x, bv.z);
                            continue;
                        }
                    }
                    double imp = 0;
                    if (!colls_read) {
                        must(phys_.body_colliders(h.body, colls_));
                        colls_read = true;
                    }
                    for (const DirtCollider c : colls_) {
                        must(phys_.contact_pair(st.collider, c, pair_));
                        for (const auto& k : pair_)
                            if (k.is_contact) imp += double(k.impulse);
                    }
                    const double hold = hold_force(t);
                    if (imp > 0 && machine_moving) st.strain = three::jmax(0, st.strain + imp - hold * dt);
                    else st.strain *= 0.97;
                    if (st.strain > hold * 0.35) {
                        fell(idx, t.x - mp.x + mv.x, t.z - mp.z + mv.z);
                        continue;
                    }
                    double cvx = 0, cvz = 0;
                    bool crash = false;
                    must(phys_.pairs_with(st.collider, others_));
                    for (const DirtCollider o : others_) {
                        const auto b = parent_of(o);
                        if (!b || b->kind != 0 || b->body == h.body) continue;
                        float ov[6];
                        must(phys_.read_velocities(std::span(&b->body, 1), ov));
                        if (js::hypot({double(ov[0]), double(ov[1]), double(ov[2])}) > 1.5) {
                            crash = true;
                            cvx = ov[0];
                            cvz = ov[2];
                        }
                    }
                    if (crash) fell(idx, cvx, cvz);
                }
            }
        }
    }

    /// A standing tree's trunk leaves the physics.
    void drop_trunk(State& st) {
        st.fallen = true;
        if (st.collider == DIRT_NONE) return;
        by_collider_.erase(st.collider);
        const double none = 0;
        must(phys_.tree_trunks(std::span(&st.collider, 1), std::span(&none, 1)));
        must(phys_.remove_collider(st.collider, false));
        st.collider = DIRT_NONE;
    }

    /// Forest.fell: topple a standing tree towards (dx, dz). Snapped by a push, it leaves a stump; undermined
    /// (`uproot`), it goes over roots and all.
    void fell(int ti, double dx, double dz, std::optional<Crash> crash = std::nullopt, bool uproot = false) {
        State& st = state[size_t(ti)];
        if (st.fallen || st.collider == DIRT_NONE) return;
        const Tree& t = trees[size_t(ti)];
        ++knocked;
        felled.push_back({ti, dx, dz, uproot});
        drop_trunk(st);
        double l = js::hypot({dx, dz});
        if (l < 1e-3) {
            const double a = js::hash2(t.x * 10, t.z * 10) * 3.141592653589793 * 2;
            dx = js::cos(a);
            dz = js::sin(a);
            l = 1;
        }
        dx /= l;
        dz /= l;
        const render::TreeDims& d = dim_[t.species];
        const double s = t.s;
        three::Quat rot;
        rot.set_from_axis_angle(three::Vec3{0, 1, 0}, t.yaw);
        const three::Vec3 origin{t.x, t.base - 0.12, t.z};
        const double stump = uproot ? 0 : three::jmin(0.45, d.trunkH * 0.15 * s) / s;
        if (stump > 0) {
            add_piece(ti, 0, stump, origin, rot, DIRT_NONE, false, true, true);
            chips.burst(three::Vec3{t.x, t.base + stump * s, t.z}, 14, 1, random_);
        }
        const size_t pi = add_piece(ti, stump, d.top * 1.2, origin, rot, DIRT_NONE, stump > 0, false, false);
        const DirtBody body = pieces[pi].body;
        const double th = d.trunkH * s * 0.5;
        const double kick = crash ? crash->speed : 0;
        const double tip = 0.55 + kick / three::jmax(1, th);
        const float vel[6] = {float(dx * (0.4 + 0.6 * kick)), 0, float(dz * (0.4 + 0.6 * kick)), float(dz * tip), 0, float(-dx * tip)};
        must(phys_.set_velocities(std::span(&body, 1), vel, true));
        if (crash && pieces[pi].log != DIRT_NONE) {
            passing_[pieces[pi].log] = Pass{crash->body, step_no_ + 60};
            must(phys_.tree_passing(pieces[pi].log, crash->body));
        }
    }

    /// Forest.addPiece: the piece of tree `ti` between heights y0 and y1, posed in the tree's frame; a body of
    /// its own (moving as `from` did) with a log and, on the top piece, the crown, unless it is the stump.
    size_t add_piece(int ti, double y0, double y1, const three::Vec3& pos, const three::Quat& rot, DirtBody from, bool cap_low,
                     bool cap_high, bool is_stump) {
        const Tree& t = trees[size_t(ti)];
        const render::TreeDims& d = dim_[t.species];
        const double s = t.s;
        // The browser's three.js objects for the piece draw on Math.random for their ids (MathUtils.generateUUID,
        // four draws each): its geometry and mesh, each torn end's geometry and mesh, and, the first time, the end
        // grain's material, texture and image source. The simulation's random sequence goes on after them.
        const int caps = int(cap_low) + int(cap_high);
        int draws = 4 * (2 + 2 * caps);
        if (caps && !end_grain_made_) {
            draws += 4 * 3;
            end_grain_made_ = true;
        }
        for (int k = 0; k < draws; ++k) (void)random_();
        Piece pc;
        pc.tree = ti;
        pc.y0 = y0;
        pc.y1 = y1;
        pc.age = from != DIRT_NONE ? 150 : 0;
        pc.cap_low = cap_low;
        pc.cap_high = cap_high;
        pc.pos = pos;
        pc.rot = rot;
        pieces.push_back(pc);
        const size_t pi = pieces.size() - 1;
        if (is_stump) return pi;
        const bool moving = from != DIRT_NONE;
        DirtBodyDesc bd{DIRT_BODY_DYNAMIC, {float(pos.x), float(pos.y), float(pos.z)}, {float(rot.x), float(rot.y), float(rot.z), float(rot.w)},
                        {0, 0, 0}, {0, 0, 0}, moving ? 0.5f : 0.15f, moving ? 3.0f : 0.6f, 0, 1};
        const DirtBody body = must(phys_.add_body(bd));
        if (moving) {
            float v[6];
            must(phys_.read_velocities(std::span(&from, 1), v));
            must(phys_.set_velocities(std::span(&body, 1), v, true));
        }
        const double ya = y0, yb = three::jmin(y1, d.trunkH);
        if (yb - ya > 0.1) {
            const double hh = (yb - ya) * s * 0.5, r = profile(t)((ya + yb) / 2) * s * 0.9;
            DirtColliderDesc c{DIRT_SHAPE_CYLINDER, {float(hh), float(three::jmax(0.06, r)), 0}, {0, float((ya + yb) * 0.5 * s), 0}, {0, 0, 0, 1},
                               650, 0.9f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, TREE_PROP_GROUPS, nullptr, 0, 0};
            const DirtCollider log = must(phys_.add_collider(body, c));
            must(phys_.set_active_hooks(log, DIRT_HOOK_FILTER_CONTACT_PAIRS));
            pieces[pi].log = log;
            piece_by_collider_[log] = 1;
        }
        if (y1 >= d.top) {
            DirtColliderDesc c{};
            if (t.species == 0) {
                c.shape = DIRT_SHAPE_CONE;
                c.half[0] = float(d.crownH * s * 0.5);
                c.half[1] = float(d.crownR * s * 0.8);
            } else {
                c.shape = DIRT_SHAPE_BALL;
                c.half[0] = float(d.crownR * s * 0.75);
            }
            c.position[1] = float(d.crownY * s);
            c.rotation[3] = 1;
            c.density = 45;
            c.friction = 0.7f;
            c.mass_mode = DIRT_MASS_FROM_DENSITY;
            c.has_groups = 1;
            c.groups = FOLIAGE_GROUPS;
            (void)must(phys_.add_collider(body, c));
        }
        pieces[pi].body = body;
        return pi;
    }

    /// Forest.breakLogs: logs on the ground snap under a heavy load or a hard blow; each half is a log of its own.
    void break_logs(double dt) {
        using three::Vec3;
        constexpr double MIN = 1.1;
        const auto pressed = machines::prop_loads().take();
        for (const auto& [h, l] : pressed) {
            const Piece* pc = nullptr;
            for (const auto& p : pieces)
                if (p.log == h) { pc = &p; break; }
            if (!pc || pc->body == DIRT_NONE) continue;
            const float imp[6] = {float(-l.fx * dt), float(-l.fy * dt), float(-l.fz * dt), float(l.px / l.n), float(l.py / l.n), float(l.pz / l.n)};
            must(phys_.apply_impulses(std::span(&pc->body, 1), imp, true));
        }
        for (size_t i = pieces.size(); i-- > 0;) {
            Piece& pc = pieces[i];
            if (pc.body == DIRT_NONE || pc.log == DIRT_NONE) continue;
            const machines::PropLoad* load = nullptr;
            for (const auto& e : pressed)
                if (e.first == pc.log) { load = &e.second; break; }
            uint8_t asleep = 0;
            must(phys_.read_sleeping(std::span(&pc.body, 1), std::span(&asleep, 1)));
            if (asleep && !load) {
                pc.strain = 0;
                continue;
            }
            if (++pc.age == 150) must(phys_.set_damping(pc.body, 0.5f, 3.0f));
            if (pc.quiet > 0) {
                pc.quiet--;
                continue;
            }
            const Tree& t = trees[size_t(pc.tree)];
            const render::TreeDims& d = dim_[t.species];
            const double s = t.s;
            const double lo = pc.y0 + MIN / s, hi = three::jmin(pc.y1, d.trunkH * 0.92) - MIN / s;
            if (hi <= lo) continue;
            float pose[7];
            must(phys_.read_poses(std::span(&pc.body, 1), pose));
            const Vec3 sc{pose[0], pose[1], pose[2]};
            three::Quat q{pose[3], pose[4], pose[5], pose[6]};
            q.invert();
            double imp = 0, ysum = 0;
            auto bear = [&](double j, double x, double y, double z) {
                Vec3 v{x, y, z};
                const double ly = v.sub(sc).apply_quaternion(q).y / s;
                if (ly < lo - 0.3 / s || ly > hi + 0.3 / s) return;
                imp += j;
                ysum += j * ly;
            };
            must(phys_.pairs_with(pc.log, others_));
            const std::vector<DirtCollider> others = others_;
            for (const DirtCollider o : others) {
                const auto b = parent_of(o);
                if (!b || b->kind == 1 || b->body == pc.body || piece_by_collider_.count(o)) continue;
                double cap = std::numeric_limits<double>::infinity();
                if (b->kind == 0) {
                    const auto mp = must(phys_.read_mass_props(b->body));
                    cap = double(mp[0]) * 9.81 * 0.8 * dt;
                }
                must(phys_.contact_pair(pc.log, o, pair_));
                for (const auto& k : pair_) {
                    if (!k.is_solver) continue;
                    const double j = three::jmin(double(k.impulse), cap);
                    if (j > 0) {
                        bear(j, k.point[0], k.point[1], k.point[2]);
                        cap -= j;
                    }
                }
            }
            if (load) bear(js::hypot({load->fx, load->fy, load->fz}) * dt, load->px / load->n, load->py / load->n, load->pz / load->n);
            const double r = profile(t)((lo + hi) / 2) * s;
            const double strength = 0.25e6 * r * r * r;
            pc.strain = pc.strain * 0.95 + imp / dt;
            if (pc.strain * 0.05 < strength || imp <= 0) continue;
            const double yb = three::clamp(ysum / imp, lo, hi);
            split_piece(i, yb);
        }
    }

    void split_piece(size_t i, double yb) {
        const Piece pc = pieces[i];
        const DirtBody body = pc.body;
        float pose[7];
        must(phys_.read_poses(std::span(&body, 1), pose));
        const three::Vec3 pos{pose[0], pose[1], pose[2]};
        const three::Quat rot{pose[3], pose[4], pose[5], pose[6]};
        remove_piece(i);
        add_piece(pc.tree, pc.y0, yb, pos, rot, body, pc.cap_low, true, false);
        add_piece(pc.tree, yb, pc.y1, pos, rot, body, true, pc.cap_high, false);
        must(phys_.remove_body(body));
        three::Vec3 at{0, yb * trees[size_t(pc.tree)].s, 0};
        at.apply_quaternion(rot).add(pos);
        chips.burst(at, 18, 1.3, random_);
        ++broken;
    }

    /// The fallen trees' time runs; those faded out are taken away.
    void clear_fallen(double dt) {
        int last = -1;  // a tree's pieces may stand apart in the list: each tree's clock once a step
        ticked_.clear();
        for (const auto& pc : pieces)
            if (pc.tree != last && std::find(ticked_.begin(), ticked_.end(), pc.tree) == ticked_.end()) ticked_.push_back(last = pc.tree);
        for (int ti : ticked_) state[size_t(ti)].down += dt;
        for (size_t i = pieces.size(); i-- > 0;) {
            if (state[size_t(pieces[i].tree)].down < linger + FADE) continue;
            const DirtBody body = pieces[i].body;
            remove_piece(i);
            if (body != DIRT_NONE) must(phys_.remove_body(body));
        }
    }

    void remove_piece(size_t i) {
        const Piece pc = pieces[i];
        pieces.erase(pieces.begin() + std::ptrdiff_t(i));
        if (pc.log != DIRT_NONE) {
            piece_by_collider_.erase(pc.log);
            if (passing_.erase(pc.log)) must(phys_.tree_passing(pc.log, DIRT_NONE));
        }
    }
};

}  // namespace scenery
