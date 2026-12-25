// What every driven machine is to the app and the world loop (Phase 6.5): a body, a step with the driver's
// controls (before the grains and the world step), a visual update after the physics, a rig drawn at
// `root`. Also the controls, the collision groups (src/groups.ts) and the register of machines pushed by
// another's tool (machineContact.ts), which all machines share.
#pragma once

#include "ffi/dirt.hpp"
#include "machines/rig.hpp"
#include "machines/traces.hpp"
#include "sim/granular.hpp"
#include "sim/three_math.hpp"

#include <algorithm>
#include <cmath>
#include <array>
#include <optional>
#include <span>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace sim { class Bucket; }

namespace machines {

using three::Mat4;
using three::Quat;
using three::Vec3;

/// The driver's controls (ExcavatorInput): throttle W/S, steer A/D (+ right), boom I/K (a truck's tipping).
struct Input {
    double throttle = 0, steer = 0, swing = 0, boom = 0, stick = 0, bucket = 0, aux1 = 0, aux2 = 0, aux3 = 0;
};

/// Rapier collision groups (src/groups.ts): memberships << 16 | filter.
/// DEBRIS in the machines' filters is the native game's: the stones it digs up (Boulders::dug_groups) are debris that
/// meets machines, except the dozers, which press them into the ground. The browser's debris (props' small pieces)
/// does not meet machines whatever they filter, so nothing changes for it.
namespace groups {
constexpr uint32_t TERRAIN = 1, VEHICLE = 2, PARTICLE = 4, PROP = 8, TOOL = 16, DEBRIS = 32, DECK = 64;
constexpr uint32_t g(uint32_t member, uint32_t filter) { return (member << 16) | filter; }
constexpr uint32_t vehicle = g(VEHICLE, TERRAIN | PARTICLE | PROP | VEHICLE | DECK | DEBRIS);
constexpr uint32_t vehicle_no_ground = g(VEHICLE, PROP | VEHICLE | DECK | DEBRIS);
constexpr uint32_t tyre = g(VEHICLE, PROP | VEHICLE | DEBRIS);
constexpr uint32_t ground_query = g(VEHICLE, TERRAIN | PROP | DECK | DEBRIS);
/// Ray queries for what stands on the ground (boulders, logs, decks), the ground itself read from the height grid.
constexpr uint32_t prop_query = g(VEHICLE, PROP | DECK);
/// A transporter's deck and ramps (GROUPS_EXTRA.deck): machines stand on it through their wheel and track rays.
constexpr uint32_t deck = g(DECK, VEHICLE | PROP | PARTICLE | DEBRIS);
constexpr uint32_t tool = g(TOOL, PARTICLE | PROP | DEBRIS);
constexpr uint32_t machine_query = g(VEHICLE, VEHICLE);
/// A crawler dozer's hull and track frames: they crush through dirt clods rather than riding on them.
constexpr uint32_t crawler = g(VEHICLE, TERRAIN | PROP | VEHICLE | DECK);
/// The game's dozers (Crawler::game_ride): their solids meet machines, props and decks; the tracks alone feel the ground.
constexpr uint32_t crawler_no_ground = g(VEHICLE, PROP | VEHICLE | DECK);
}  // namespace groups

/// The solver contacts of a tool collider's contact pairs (world.contactPairsWith, world.contactPair), as the
/// machines' propReaction reads them; empty for no collider. The buffer is reused by the next call.
inline const std::vector<DirtContactPoint>& tool_contacts(dirt::Physics& phys, DirtCollider c) {
    static thread_local std::vector<DirtContactPoint> buf;
    buf.clear();
    if (c == DIRT_NONE) return buf;
    if (auto r = phys.contacts_with(c, buf); !r) throw std::runtime_error("tool contacts: " + r.error().message);
    return buf;
}

/// What props push back on a tool with (propReaction, Tool.react): minus the sum of its contact impulses along
/// their normals (from the tool to the prop), and the last contact point that took an impulse.
struct PropPush {
    three::Vec3 imp, at;
};
struct Carried;
inline bool is_carried(const Carried* carried, DirtCollider c);
inline PropPush prop_push(dirt::Physics& phys, DirtCollider c, const Carried* carried = nullptr) {
    PropPush r;
    for (const auto& k : tool_contacts(phys, c)) {
        if (is_carried(carried, k.other)) continue;
        const double sgn = k.flipped ? -1 : 1, j = k.impulse;
        if (j <= 0) continue;
        r.imp.x -= double(k.normal[0]) * j * sgn;
        r.imp.y -= double(k.normal[1]) * j * sgn;
        r.imp.z -= double(k.normal[2]) * j * sgn;
        r.at = three::Vec3{k.point[0], k.point[1], k.point[2]};
    }
    return r;
}

/// A convex solid through `pts` (3 floats a point) on a body, without weight.
inline DirtCollider add_plate(dirt::Physics& phys, DirtBody body, const std::vector<float>& pts, uint32_t grp, float friction = 0.55f) {
    DirtColliderDesc d{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, friction, 0, DIRT_MASS_FROM_DENSITY, 0, 1, grp, pts.data(), uint32_t(pts.size() / 3), 0};
    auto c = phys.add_collider(body, d);
    if (!c) throw std::runtime_error("plate: " + c.error().message);
    return *c;
}
/// The game's buckets are hollow to boulders and pieces of rock: a plate along each side of the shell but its mouth, and the
/// two side plates, in place of the browser's one solid hull, off which a rock rolls instead of lying in the bucket.
/// `solid`, the hull, is made again to meet nothing by itself (the arm's queries against other machines still use it).
inline std::vector<DirtCollider> hollow_bucket(dirt::Physics& phys, DirtBody body, const sim::Bucket& bucket, DirtCollider& solid) {
    const auto& S = bucket.shape;
    const auto hull = bucket.hull_points();
    if (hull.empty()) return {};
    if (auto r = phys.remove_collider(solid, false); !r) throw std::runtime_error("bucket: " + r.error().message);
    solid = add_plate(phys, body, hull, groups::g(groups::TOOL, 0));
    // The outline from one lip round to the other, in steps of a hand's length at least.
    const size_t n = S.hull.size();
    std::vector<three::Vec2> line;
    for (size_t k = 0; k < n; ++k) {
        const three::Vec2& p = S.hull[(size_t(S.mouth_edge) + 1 + k) % n];
        if (line.empty() || k + 1 == n || line.back().distance_to(p) > 0.22) line.push_back(p);
    }
    three::Vec2 mid{0, 0};
    for (const auto& p : line) mid.add(p);
    mid.divide_scalar(double(line.size()));
    const double w = S.half_w + sim::grain::PLATE;
    std::vector<DirtCollider> out;
    for (size_t k = 0; k + 1 < line.size(); ++k) {
        const three::Vec2 a = line[k], b = line[k + 1];
        three::Vec2 in{-(b.y - a.y), b.x - a.x};
        in.normalize();
        if (in.x * (mid.x - a.x) + in.y * (mid.y - a.y) < 0) in.multiply_scalar(-1);
        std::vector<float> pts;
        for (double x : {S.cx - w, S.cx + w})
            for (const auto& p : {a, b})
                for (double t : {-0.02, 0.07}) pts.insert(pts.end(), {float(x), float(p.x + in.x * t), float(p.y + in.y * t)});
        out.push_back(add_plate(phys, body, pts, groups::tool));
    }
    for (double s : {-1.0, 1.0}) {
        std::vector<float> pts;
        for (double x : {S.cx + s * w, S.cx + s * (w - 0.07)})
            for (const auto& p : line) pts.insert(pts.end(), {float(x), float(p.x), float(p.y)});
        out.push_back(add_plate(phys, body, pts, groups::tool));
    }
    return out;
}
/// Whether a point (the middle of a rock) lies in a bucket: within its sides, inside its shell or heaped over its mouth.
inline bool lies_in(const sim::Bucket& bucket, three::Vec3 p) {
    const auto& S = bucket.shape;
    const size_t n = S.hull.size();
    if (!S.ok || n < 3) return false;
    p.apply_matrix4(bucket.world.inverse());
    if (std::fabs(p.x - S.cx) > S.half_w + 0.05) return false;
    three::Vec2 mid{0, 0};
    for (const auto& q : S.hull) mid.add(q);
    mid.divide_scalar(double(n));
    for (size_t k = 0; k < n; ++k) {
        const three::Vec2 a = S.hull[k], b = S.hull[(k + 1) % n];
        three::Vec2 in{-(b.y - a.y), b.x - a.x};
        in.normalize();
        if (in.x * (mid.x - a.x) + in.y * (mid.y - a.y) < 0) in.multiply_scalar(-1);
        const double depth = in.x * (p.y - a.x) + in.y * (p.z - a.y);
        if (depth < (int(k) == S.mouth_edge ? -0.7 * (S.half_w + 0.3) : -0.05)) return false;
    }
    return true;
}
/// Rocks lying in a bucket weigh on the machine (N, and where): they turn, rise and tip with the bucket, however hard its
/// plates carry them along, so they never hold up the arm. `skip` gets their colliders.
struct Carried {
    double weight = 0;
    three::Vec3 at;
    std::vector<DirtCollider> skip;
    bool has(DirtCollider c) const { return std::find(skip.begin(), skip.end(), c) != skip.end(); }
};
inline bool is_carried(const Carried* carried, DirtCollider c) { return carried && carried->has(c); }
inline Carried carried_in(dirt::Physics& phys, const sim::Bucket& bucket, const std::vector<DirtCollider>& plates) {
    Carried r;
    std::vector<DirtCollider> seen;
    for (DirtCollider c : plates)
        for (const auto& k : tool_contacts(phys, c))
            if (std::find(seen.begin(), seen.end(), k.other) == seen.end()) seen.push_back(k.other);
    std::vector<DirtBody> bodies;
    for (DirtCollider c : seen) {
        DirtColliderInfo info{};
        if (!phys.collider_info(std::span(&c, 1), std::span(&info, 1)) || info.body == DIRT_NONE || !info.dynamic) continue;
        float com[3];
        if (!phys.read_world_com(std::span(&info.body, 1), com)) continue;
        const three::Vec3 p{com[0], com[1], com[2]};
        if (!lies_in(bucket, p)) continue;
        r.skip.push_back(c);
        if (std::find(bodies.begin(), bodies.end(), info.body) != bodies.end()) continue;
        bodies.push_back(info.body);
        const auto m = phys.read_mass_props(info.body);
        if (!m) continue;
        r.at.add_scaled(p, (*m)[0]);
        r.weight += (*m)[0];
    }
    if (r.weight > 0) r.at.multiply_scalar(1 / r.weight);
    r.weight *= 9.81;
    return r;
}
inline PropPush prop_push(dirt::Physics& phys, const std::vector<DirtCollider>& cs, const Carried* carried = nullptr) {
    PropPush r;
    for (DirtCollider c : cs) {
        const PropPush p = prop_push(phys, c, carried);
        if (p.imp.length_sq() == 0) continue;
        r.imp.add(p.imp);
        r.at = p.at;
    }
    return r;
}

/// propLoad.ts onDeck: whether a wheel or track ray's hit is a transporter's deck or ramp (no ruts, prints or
/// digging there). DIRT_NONE: nothing hit.
inline bool on_deck(dirt::Physics& phys, DirtCollider c) {
    if (c == DIRT_NONE) return false;
    DirtColliderInfo info{};
    if (!phys.collider_info(std::span(&c, 1), std::span(&info, 1))) return false;
    return ((info.groups >> 16) & groups::DECK) != 0;
}
/// propLoad.ts PropLoad: what machines put on one loose prop this step through their wheel and track rays
/// (force as applied to the machine, N, and the points it bore at, summed, with their count).
struct PropLoad { double fx = 0, fy = 0, fz = 0, px = 0, py = 0, pz = 0, n = 0; };
/// propLoad.ts `loads`: this step's loads by collider, in the order first pressed (a JavaScript Map). The
/// browser keeps it as module state; so does this, one for the process (the forest takes and clears it each
/// step, and clears it when it is built).
class PropLoads {
public:
    void press(DirtCollider c, const Vec3& f, const Vec3& p) {
        PropLoad* l = nullptr;
        for (auto& e : list_) if (e.first == c) { l = &e.second; break; }
        if (!l) { list_.emplace_back(c, PropLoad{}); l = &list_.back().second; }
        l->fx += f.x; l->fy += f.y; l->fz += f.z;
        l->px += p.x; l->py += p.y; l->pz += p.z; l->n++;
    }
    /// takePropLoads: this step's loads, cleared for the next.
    std::vector<std::pair<DirtCollider, PropLoad>> take() { return std::exchange(list_, {}); }
    void clear() { list_.clear(); }

private:
    std::vector<std::pair<DirtCollider, PropLoad>> list_;
};
inline PropLoads& prop_loads() {
    static PropLoads loads;
    return loads;
}
/// propLoad.ts pressProp: a machine bears on collider c with force f (N, as applied to the machine) at point p;
/// only a dynamic body's collider takes it.
inline void press_prop(dirt::Physics& phys, DirtCollider c, const Vec3& f, const Vec3& p) {
    if (c == DIRT_NONE) return;
    DirtColliderInfo info{};
    if (!phys.collider_info(std::span(&c, 1), std::span(&info, 1)) || info.body == DIRT_NONE || !info.dynamic) return;
    prop_loads().press(c, f, p);
}
/// propLoad.ts surfaceVel: the velocity of what a wheel or track stands on at point p: zero on the ground, a
/// moving body's own there (a transporter's deck), so a machine parked on a moving deck rides along with it.
inline three::Vec3 surface_vel(dirt::Physics& phys, DirtCollider c, const three::Vec3& p) {
    if (c == DIRT_NONE) return {0, 0, 0};
    DirtColliderInfo info{};
    if (!phys.collider_info(std::span(&c, 1), std::span(&info, 1)) || !info.dynamic) return {0, 0, 0};
    const float in[3] = {float(p.x), float(p.y), float(p.z)};
    float out[3] = {0, 0, 0};
    if (!phys.velocity_at_points(info.body, in, out)) return {0, 0, 0};
    return {out[0], out[1], out[2]};
}

/// Machines being pushed by another's tool just now (body -> steps left): a parked truck lets its brakes
/// off while it is pushed (machineContact.ts `pushed`, shared by every machine in the world).
class PushedRegistry {
public:
    /// beingPushed: whether a body is being pushed (counts down once per step it is asked).
    bool being_pushed(DirtBody b) {
        auto it = left_.find(b);
        if (it == left_.end() || it->second == 0) return false;
        if (it->second <= 1) left_.erase(it);
        else --it->second;
        return true;
    }
    void set(DirtBody b, int steps) { left_[b] = steps; }
    void clear() { left_.clear(); }

private:
    std::unordered_map<DirtBody, int> left_;
};

/// The triangles of a node's subtree in the node's own frame, as GranularSim's BucketShape gathers them from
/// the world matrices as they stand (meshes drawn instanced left out): 9 values a triangle.
inline std::vector<double> subtree_tris(Rig& rig, int node) {
    Mat4 inv = rig.at(node).world;
    inv.invert();
    std::vector<double> tris;
    std::vector<int> stack{node};
    while (!stack.empty()) {
        const int i = stack.back();
        stack.pop_back();
        const Node& n = rig.at(i);
        if (n.mesh >= 0 && rig.meshes[size_t(n.mesh)].instances.empty()) {
            Mat4 m;
            m.multiply_matrices(inv, n.world);
            const auto& pos = rig.meshes[size_t(n.mesh)].geo.position;
            for (size_t k = 0; k + 3 <= pos.size(); k += 3) {
                Vec3 v{pos[k], pos[k + 1], pos[k + 2]};
                v.apply_matrix4(m);
                tris.insert(tris.end(), {v.x, v.y, v.z});
            }
        }
        for (size_t c = n.children.size(); c-- > 0;) stack.push_back(n.children[c]);
    }
    return tris;
}

/// A world matrix's translation (getWorldPosition).
inline Vec3 world_pos(const Mat4& m) { return {m.e[12], m.e[13], m.e[14]}; }
/// A world matrix's rotation (getWorldQuaternion).
inline Quat world_quat(const Mat4& m) {
    Vec3 p, s;
    Quat q;
    m.decompose(p, q, s);
    return q;
}

/// A machine's own state as numbers, for the saved games (save/save_game.hpp): one walk over the same fields writes them
/// or reads them back. `ok` goes false when the saved numbers do not fit the walk.
class StateIo {
public:
    std::vector<double> v;
    bool loading = false, ok = true;
    void operator()(double& x) {
        if (loading) x = take(x);
        else v.push_back(x);
    }
    void operator()(float& x) { double d = x; (*this)(d); x = float(d); }
    void operator()(int& x) { double d = x; (*this)(d); x = int(d); }
    void operator()(bool& x) { double d = x; (*this)(d); x = d != 0; }
    template <class T, size_t N>
    void operator()(std::array<T, N>& a) { for (auto& x : a) (*this)(x); }
    void operator()(std::vector<float>& a) { for (auto& x : a) (*this)(x); }
    template <class A, class B, class... More>
    void operator()(A& a, B& b, More&... more) { (*this)(a); (*this)(b, more...); }
    bool done() const { return ok && at_ == v.size(); }
    /// What a machine has done or carries (earth moved, metres driven, a truck's load): kept when a machine is put back as
    /// it began (`fresh`), saved and loaded as the rest.
    bool fresh = false;
    template <class T>
    void tally(T& x) {
        if (!loading || !fresh) return (*this)(x);
        T was = x;
        (*this)(x);
        x = was;
    }
    template <class A, class B, class... More>
    void tally(A& a, B& b, More&... more) { tally(a); tally(b, more...); }

private:
    double take(double was) {
        if (at_ >= v.size()) { ok = false; return was; }
        return v[at_++];
    }
    size_t at_ = 0;
};

/// A tool's kinematic body put where its part is drawn, at once: moved there by a step it would sweep through the world.
inline void place_tool(dirt::Physics& phys, DirtBody b, const Mat4& m) {
    Vec3 p, s;
    Quat q;
    m.decompose(p, q, s);
    const float d[7] = {float(p.x), float(p.y), float(p.z), float(q.x), float(q.y), float(q.z), float(q.w)};
    if (auto r = phys.set_poses(std::span(&b, 1), d, true); !r) throw std::runtime_error("machine: " + r.error().message);
}

/// What bears a machine this step, summed over its wheels or shoes.
struct Bearing {
    double load = 0, grip = 0;  // N; the load times each one's friction
    Vec3 under{0, 0, 0};        // what it stands on moves so (times the load)
    void add(dirt::Physics& phys, double normal, double mu, DirtCollider on, const Vec3& at) {
        if (normal <= 0) return;
        load += normal;
        grip += normal * mu;
        if (on != DIRT_NONE) under.add_scaled(surface_vel(phys, on, at), normal);
    }
};

struct Stance {
    Vec3 up, fwd, right;
    Vec3 axle;             // the middle of the axle that does not steer (or of the tracks), in the world
    double mass = 0;       // kg
    double curve = 0;      // wheels: how much it turns over a metre driven (rad/m, left positive)
    bool tracks = false;
    double turn = 0;       // tracks: the turning the belts give (rad/s)
    double turn_accel = 6; // how fast it takes up a turn (rad/s²)
    bool parked = false;
    double settle = 6;     // how fast its rocking dies away (1/s)
    bool walks = false;    // legs: it goes at `pace` (m/s) and stands level, whichever feet are down
    double pace = 0;
};
struct Standing {
    Bearing bearing;
    Stance stance;
};

class Machine {
public:
    virtual ~Machine() = default;
    Machine() = default;
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;
    /// One fixed step with the driver's controls (before the grains and the world step).
    virtual void step(double dt, const Input& in) = 0;
    /// After the physics: the root and the rig's pose (and any drawn-only motion).
    virtual void update_visual() = 0;
    /// The machine's rig (drawn at `root`).
    virtual Rig& model() = 0;
    /// The body's translation as Rapier has it (f32).
    virtual std::array<double, 3> translation() const = 0;
    /// Ground speed (m/s), from the velocities read at the last step.
    virtual double speed() const = 0;
    /// How fast the machine swings or steers (the browser's `swingSpeed`): the trees and props count a
    /// machine as moving while it does.
    virtual double swing_speed() const { return 0; }
    /// Its digging tools (the browser's `tools`), in order; none for a machine without.
    virtual std::vector<sim::Bucket*> tools() { return {}; }

    /// Saved games: its joints, tools and counters; its dynamic bodies (this one, a trailer, hook blocks); and, once both
    /// are back on a machine just made, what follows from them (what each tool remembers of the step before).
    virtual void state(StateIo&) {}
    virtual std::vector<DirtBody> moving_bodies() const { return {body}; }
    virtual void restored() { update_visual(); }
    /// Lets go of what hangs from its hooks, and forgets the ground it stood on: before it is put elsewhere.
    virtual void let_go() {}

    DirtBody body = DIRT_NONE;
    Mat4 root;  // the machine's frame in the world (the browser's root group), from the body's pose
    /// The world's register of machines pushed by tools (machineContact.ts beingPushed); null: none.
    PushedRegistry* pushed = nullptr;
    /// The game's: it holds the ground as its weight should have it (planted.hpp). Off: the browser's ride.
    /// It stands so this step (set by its wheels or tracks); held at the step's end, when its arm and tools have pushed too.
    bool planted = false;
    std::optional<Standing> stands;
    /// The world's tyre and track prints (traces.ts `traces`); null: none printed.
    Traces* traces = nullptr;
};

}  // namespace machines
