// The rock handler's grip (the native game's own): two jaws that close on what lies between them until each meets it, and
// hold it. The grapple is one body moved with the arm, as a bucket is; its jaws' solids turn on it. What both jaws press on,
// or lies in the closed grapple, is held as it lies: fixed to the grapple at three points till the jaws open. The rock grapple
// takes large things one or a few at a time; the sorting grapple rubble by the handful, what is smaller than the gaps between
// its tines falling through. A load weighs on the arm: past what it lifts at that reach the arm only sets it down.
#pragma once

#include "machines/machine.hpp"
#include "machines/excavator_rig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <span>
#include <vector>

namespace machines {

/// What sets one grapple apart from the other.
struct GrappleKind {
    double mass;       // kg, its own
    double least;      // kg: smaller things slip through
    double most;       // kg: what it holds
    size_t pieces;
};
inline constexpr GrappleKind GRAPPLES[2] = {{3600, 110, 22000, 5}, {2900, 7, 6000, 40}};

class Grip {
public:
    struct Held {
        DirtBody body;
        std::array<DirtJoint, 3> joints;
        double mass;
        std::vector<DirtCollider> colliders;
    };
    std::vector<Held> held;
    bool holding = false;   // the jaws are shut on something (a saved game's is taken hold of again)
    double turn_vel = 0;
    int grips = 0;          // how often it has taken hold
    double carried = 0;     // m³ of rock's weight carried elsewhere

    static constexpr double CLOSE = 0.7, OPEN = 1.0, TURN = 1.05, TURN_ACCEL = 2.4;  // rad/s, rad/s²

    Grip(dirt::Physics& phys, ExcavatorRig& rig, DirtBody machine, DirtBody tool) : phys_(phys), rig_(rig), machine_(machine), tool_(tool) {
        for (int k = 0; k < 2; ++k) {
            const auto& t = rig.grapple->tools[size_t(k)];
            for (const auto& s : t.housing) solids_[size_t(k)].housing.push_back(add_plate(phys, tool, s, 0));
            for (size_t j = 0; j < 2; ++j)
                for (const auto& s : t.solids[j]) solids_[size_t(k)].jaw[j].push_back(add_plate(phys, tool, s, 0, 0.8f));
        }
        put_on(rig.grapple->on);
    }

    const GrappleKind& kind() const { return GRAPPLES[size_t(g().on)]; }
    double load() const {
        double m = 0;
        for (const auto& h : held) m += h.mass;
        return m;
    }
    bool holds(DirtCollider c) const {
        for (const auto& h : held)
            if (std::find(h.colliders.begin(), h.colliders.end(), c) != h.colliders.end()) return true;
        return false;
    }
    /// The solids that things meet now: the grapple's, and the held things'.
    void solids(std::vector<DirtCollider>& out) const {
        const Solids& s = solids_[size_t(g().on)];
        out.assign(s.housing.begin(), s.housing.end());
        for (const auto& j : s.jaw) out.insert(out.end(), j.begin(), j.end());
        for (const auto& h : held) out.insert(out.end(), h.colliders.begin(), h.colliders.end());
    }
    /// Where the load's weight bears.
    Vec3 load_at() const {
        Vec3 at;
        double m = 0;
        for (const auto& h : held) {
            float c[3];
            if (!phys_.read_world_com(std::span(&h.body, 1), c)) continue;
            at.add_scaled(Vec3{c[0], c[1], c[2]}, h.mass);
            m += h.mass;
        }
        return m > 0 ? at.divide_scalar(m) : at;
    }

    /// The other grapple, once this one is empty.
    bool swap() {
        if (!held.empty()) return false;
        put_on(1 - g().on);
        holding = false;
        return true;
    }
    /// The one a saved game had on.
    void put_on(int k) {
        g().on = k;
        for (int o = 0; o < 2; ++o) {
            const uint32_t grp = o == k ? groups::tool : 0;
            for (DirtCollider c : solids_[size_t(o)].housing) (void)phys_.set_collider_groups(c, grp);
            for (const auto& j : solids_[size_t(o)].jaw)
                for (DirtCollider c : j) (void)phys_.set_collider_groups(c, grp);
        }
        for (double& a : g().open) a = std::min(a, g().tool().open);
        place_jaws();
    }
    void release() {
        if (!held.empty()) {
            const Vec3 now = load_at();
            if (now.distance_to(from_) > 3) carried += load() / 2600;
        }
        for (auto& h : held) {
            for (DirtJoint j : h.joints) (void)phys_.remove_joint(j, true);
            Dropped d{h.body, std::move(h.colliders), {}, 0};
            std::vector<DirtColliderInfo> info(d.colliders.size());
            if (d.colliders.empty() || !phys_.collider_info(d.colliders, info)) continue;
            for (size_t k = 0; k < info.size(); ++k) {
                d.groups.push_back(info[k].groups);
                (void)phys_.set_collider_groups(d.colliders[k], 0);  // (for a step: see fall_clear)
            }
            dropped_.push_back(std::move(d));
        }
        held.clear();
        holding = false;
    }

    /// The jaws and the rotator, one step (the arm is where it will be). close: above 0 closes, below 0 opens.
    void step(double dt, double close, double turn) {
        std::erase_if(held, [&](const Held& h) { return !phys_.read_mass_props(h.body); });  // (gone: broken up, cleared away)
        fall_clear(dt);
        auto& r = g();
        const auto& t = r.tool();
        turn_vel += std::clamp(std::clamp(turn, -1.0, 1.0) * TURN - turn_vel, -TURN_ACCEL * dt, TURN_ACCEL * dt);
        r.turn += turn_vel * dt;
        rig_.pose_grapple();
        rig_.rig.update_world_from(t.root, &rig_.rig.at(rig_.bucket).world);
        if (close < -0.3) {
            if (holding || !held.empty()) release();
            for (double& a : r.open) a = std::min(t.open, a + OPEN * dt);
            squeeze_ = 0;
        } else if (holding && held.empty()) {  // a saved game's, or it lost what it held
            for (const auto& d : dropped_) meet_again(d);
            dropped_.clear();
            touches(0, r.open[0] - 0.03);
            touches(1, r.open[1] - 0.03);
            take();
            if (held.empty()) holding = false;
        } else if (close > 0.3 && !holding) {
            // Each jaw goes till it meets something; one that has met it first pushes it over towards the other.
            double deep[2], to[2];
            for (size_t j = 0; j < 2; ++j) {
                to[j] = std::max(0.0, r.open[j] - CLOSE * dt);
                deep[j] = touches(j, to[j]);
            }
            const bool met[2] = {deep[0] > 0.02, deep[1] > 0.02};
            for (size_t j = 0; j < 2; ++j)
                if (!met[j]) r.open[j] = to[j];
                else if (!met[1 - j] && r.open[1 - j] > 0 && deep[j] < 0.07) r.open[j] = std::max(0.0, r.open[j] - 0.5 * CLOSE * dt);
            for (const auto& m : met_)
                for (DirtBody b : m) steady(b);
            const bool shut = r.open[0] <= 0 && r.open[1] <= 0;
            squeeze_ = shut || (met[0] && met[1]) || (met[0] && r.open[1] <= 0) || (met[1] && r.open[0] <= 0) ? squeeze_ + dt : 0;
            if (squeeze_ > 0.08) {
                squeeze_ = 0;
                take();
            }
        } else if (close <= 0.3) squeeze_ = 0;
        place_jaws();
        if (!held.empty()) {
            std::vector<DirtBody> b;
            for (const auto& h : held) b.push_back(h.body);
            (void)phys_.wake_up(b, true);
        }
    }
    /// The lowest points of the grapple (world): each jaw's points and its outer side.
    /// The lowest points of what it holds, or presses on with its jaws.
    void soles(std::vector<Vec3>& out) const {
        out.clear();
        static thread_local std::vector<DirtCollider> all, one;
        all.clear();
        for (const auto& h : held) all.insert(all.end(), h.colliders.begin(), h.colliders.end());
        if (held.empty())
            for (const auto& m : met_)
                for (DirtBody b : m)
                    if (phys_.body_colliders(b, one)) all.insert(all.end(), one.begin(), one.end());
        std::vector<float> p(all.size() * 3);
        if (all.empty() || !phys_.lowest_points(all, p)) return;
        for (size_t k = 0; k < all.size(); ++k) out.push_back(Vec3{p[k * 3], p[k * 3 + 1], p[k * 3 + 2]});
    }
    void feet(std::vector<Vec3>& out) const {
        out.clear();
        const auto& t = g().tool();
        for (size_t j = 0; j < 2; ++j) {
            const double f = j ? -1 : 1;
            for (double x : {-0.8, 0.0, 0.8})
                for (const Vec3& p : {t.tip, Vec3{0, t.tip.y * 0.88, 0.45}}) {
                    Vec3 v{x * t.half_w, p.y, f * p.z};
                    out.push_back(v.apply_matrix4(rig_.rig.at(t.jaw[j]).world));
                }
        }
    }

private:
    struct Solids { std::vector<DirtCollider> housing; std::array<std::vector<DirtCollider>, 2> jaw; };
    /// What it has just let go of. Held, a rock may sit a little inside the steel or the ground; the physics would throw it
    /// out hard, all the harder for the force with which the arm pressed it on the ground, kept from step to step. So for a
    /// step it meets nothing, which forgets that force; then it passes the grapple alone, till it is clear of it, and does
    /// not jump up meanwhile.
    struct Dropped { DirtBody body; std::vector<DirtCollider> colliders; std::vector<uint32_t> groups; double t; };
    std::vector<Dropped> dropped_;
    std::array<double, 2> opened_{};
    /// The teeth bite: what a closing jaw touches does not roll out from between them.
    void steady(DirtBody b) {
        float v[6];
        if (!phys_.read_velocities(std::span(&b, 1), v)) return;
        const float n = std::hypot(v[0], v[2]), w = std::hypot(v[3], v[4], v[5]);
        if (n <= 0.6f && w <= 0.5f) return;
        const float k = n > 0.6f ? 0.6f / n : 1, kw = w > 0.5f ? 0.5f / w : 1;
        v[0] *= k; v[2] *= k;
        for (int i = 3; i < 6; ++i) v[i] *= kw;
        (void)phys_.set_velocities(std::span(&b, 1), v, true);
    }
    void meet_again(const Dropped& d) {
        for (size_t k = 0; k < d.colliders.size(); ++k) (void)phys_.set_collider_groups(d.colliders[k], d.groups[k]);
    }
    void fall_clear(double dt) {
        if (dropped_.empty()) return;
        std::erase_if(dropped_, [&](const Dropped& d) { return !phys_.read_mass_props(d.body); });
        const bool opening = g().open != opened_;  // (the jaws would scoop it up)
        opened_ = g().open;
        std::vector<DirtBody> in;
        const DirtBody mine[2] = {machine_, tool_};
        const auto& t = g().tool();
        const Mat4& w = rig_.rig.at(t.rotor).world;
        auto look = [&](const std::vector<DirtCollider>& cs, const Vec3& at, const Quat& q) {
            for (DirtCollider c : cs) {
                const DirtQueryShape s{DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, c, {float(at.x), float(at.y), float(at.z)}, {float(q.x), float(q.y), float(q.z), float(q.w)}};
                if (const auto hits = phys_.shape_contacts(s, groups::g(0xffffu & ~groups::TOOL, groups::PROP | groups::DEBRIS), mine))
                    for (const DirtShapeHit& h : *hits)
                        if (h.distance < 0) in.push_back(h.body);
            }
        };
        const Solids& s = solids_[size_t(g().on)];
        look(s.housing, Vec3{}.apply_matrix4(w), world_quat(w));
        for (size_t k = 0; k < 2; ++k) {
            Vec3 at = t.hinge[k];
            Quat q = world_quat(w);
            look(s.jaw[k], at.apply_matrix4(w), q.multiply(jaw_turn(k, g().open[k])));
        }
        std::erase_if(dropped_, [&](Dropped& d) {
            if (d.t > 0 && d.t < 1.5 * dt)
                for (size_t k = 0; k < d.colliders.size(); ++k) (void)phys_.set_collider_groups(d.colliders[k], d.groups[k] & ~groups::TOOL);
            d.t += dt;
            float v[6];
            if (phys_.read_velocities(std::span(&d.body, 1), v)) {
                const float n = std::hypot(v[0], v[1], v[2]), w = std::hypot(v[3], v[4], v[5]);
                if (v[1] > 0.4f || n > 8 || w > 2.5f) {
                    const float k = n > 8 ? 8 / n : 1, kw = w > 2.5f ? 2.5f / w : 1;
                    for (int i = 0; i < 3; ++i) { v[i] *= k; v[i + 3] *= kw; }
                    v[1] = std::min(v[1], 0.4f);
                    (void)phys_.set_velocities(std::span(&d.body, 1), v, true);
                }
            }
            if (d.t < 4 && (d.t < 0.05 || opening || std::find(in.begin(), in.end(), d.body) != in.end())) return false;
            meet_again(d);
            return true;
        });
    }
    ExcavatorRig::Grapple& g() const { return *rig_.grapple; }
    static Quat jaw_turn(size_t j, double open) { return Quat{}.set_from_axis_angle(Vec3{1, 0, 0}, j ? open : -open); }

    void place_jaws() {
        const auto& t = g().tool();
        for (size_t j = 0; j < 2; ++j) {
            const Quat q = jaw_turn(j, g().open[j]);
            const float p[3] = {float(t.hinge[j].x), float(t.hinge[j].y), float(t.hinge[j].z)}, r[4] = {float(q.x), float(q.y), float(q.z), float(q.w)};
            for (DirtCollider c : solids_[size_t(g().on)].jaw[j]) (void)phys_.set_collider_local(c, p, r);
        }
    }
    /// How deep jaw j, open so far, is in the things it could take (m); they go to met_[j].
    double touches(size_t j, double open) {
        met_[j].clear();
        const auto& t = g().tool();
        const Mat4& w = rig_.rig.at(t.rotor).world;
        Vec3 at = t.hinge[j];
        at.apply_matrix4(w);
        Quat q = world_quat(w);
        q.multiply(jaw_turn(j, open));
        const DirtBody own[2] = {machine_, tool_};
        double deepest = 0;
        for (DirtCollider c : solids_[size_t(g().on)].jaw[j]) {
            DirtQueryShape s{DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, c, {float(at.x), float(at.y), float(at.z)}, {float(q.x), float(q.y), float(q.z), float(q.w)}};
            const auto hits = phys_.shape_contacts(s, groups::g(groups::TOOL, groups::PROP | groups::DEBRIS), own);
            if (!hits) continue;
            for (const DirtShapeHit& h : *hits) {
                if (h.distance > 0.005 || h.mass < kind().least) continue;
                deepest = std::max(deepest, -double(h.distance));
                if (std::find(met_[j].begin(), met_[j].end(), h.body) == met_[j].end()) met_[j].push_back(h.body);
            }
        }
        return deepest;
    }
    /// Takes hold of what both jaws press on and what lies between them.
    void take() {
        const auto& t = g().tool();
        float tp[7];
        if (!phys_.read_poses(std::span(&tool_, 1), tp)) return;
        const Vec3 tool_at{tp[0], tp[1], tp[2]};
        const Quat tool_q{tp[3], tp[4], tp[5], tp[6]};
        const Mat4 back = Mat4{}.compose(tool_at, tool_q, Vec3{1, 1, 1}).inverse();
        const double floor = t.hinge[0].y + t.tip.y - 0.1;
        std::vector<DirtBody> found;
        auto between = [&](Vec3 p, double wide) {
            p.apply_matrix4(back);
            if (std::fabs(p.x) > wide || p.y < floor || p.y > t.hinge[0].y + 0.25) return false;
            for (size_t j = 0; j < 2; ++j) {  // on the inner side of each jaw
                Vec3 q = p;
                q.sub(t.hinge[j]).apply_quaternion(jaw_turn(j, g().open[j]).invert());
                if ((j ? -q.z : q.z) > 0.72) return false;
            }
            return true;
        };
        auto com = [&](DirtBody b) {
            float c[3] = {0, -1e6f, 0};
            (void)phys_.read_world_com(std::span(&b, 1), c);
            return Vec3{c[0], c[1], c[2]};
        };
        for (DirtBody b : met_[0])
            if (std::find(met_[1].begin(), met_[1].end(), b) != met_[1].end() && between(com(b), 3)) found.push_back(b);
        Vec3 mid{0, (t.hinge[0].y + floor) / 2, 0};
        mid.apply_quaternion(tool_q).add(tool_at);
        const float c[3] = {float(mid.x), float(mid.y), float(mid.z)};
        const DirtBody own[2] = {machine_, tool_};
        if (const auto hits = phys_.ball_bodies(c, 1.5f, own))
            for (const DirtBallHit& h : *hits) {
                DirtColliderInfo info{};
                if (!phys_.collider_info(std::span(&h.collider, 1), std::span(&info, 1)) || !((info.groups >> 16) & (groups::PROP | groups::DEBRIS))) continue;
                if (std::find(found.begin(), found.end(), h.body) == found.end() && between(Vec3{h.world_com[0], h.world_com[1], h.world_com[2]}, t.half_w + 0.1))
                    found.push_back(h.body);
            }
        double all = 0;
        for (DirtBody b : found) {
            const auto m = phys_.read_mass_props(b);
            if (!m || (*m)[0] < kind().least || held.size() >= kind().pieces) continue;
            if (all + (*m)[0] > kind().most * (held.empty() ? 1e9 : 1)) continue;  // (one too heavy is held, not lifted: the arm says so)
            all += (*m)[0];
            hold(b, (*m)[0], tool_at, tool_q, com(b));
        }
        if (held.empty()) return;
        holding = true;
        ++grips;
        from_ = load_at();
    }
    void hold(DirtBody b, double mass, const Vec3& tool_at, const Quat& tool_q, const Vec3& mid) {
        std::erase_if(dropped_, [&](const Dropped& d) { return d.body == b && (meet_again(d), true); });
        float p[7];
        if (!phys_.read_poses(std::span(&b, 1), p)) return;
        Held h{b, {}, mass, {}};
        const double r = std::clamp(0.6 * std::cbrt(mass / 2600), 0.1, 1.0);
        for (size_t k = 0; k < 3; ++k) {
            Vec3 w = mid;
            w.add(k == 0 ? Vec3{r, 0, 0} : k == 1 ? Vec3{-r / 2, 0, r} : Vec3{-r / 2, 0, -r});
            Vec3 a = w, o = w;
            a.sub(tool_at).apply_quaternion(Quat{tool_q}.invert());
            o.sub(Vec3{p[0], p[1], p[2]}).apply_quaternion(Quat{p[3], p[4], p[5], p[6]}.invert());
            const DirtJointDesc d{1, {float(a.x), float(a.y), float(a.z)}, {float(o.x), float(o.y), float(o.z)}, {0, 0, 0}, 0, 0, 0};
            const auto j = phys_.add_joint(d, tool_, b, true);
            if (!j) {
                for (size_t i = 0; i < k; ++i) (void)phys_.remove_joint(h.joints[i], true);
                return;
            }
            h.joints[k] = *j;
        }
        (void)phys_.body_colliders(b, h.colliders);
        held.push_back(std::move(h));
    }

    dirt::Physics& phys_;
    ExcavatorRig& rig_;
    DirtBody machine_, tool_;
    std::array<Solids, 2> solids_;
    std::array<std::vector<DirtBody>, 2> met_;
    double squeeze_ = 0;
    Vec3 from_;
};

}  // namespace machines
