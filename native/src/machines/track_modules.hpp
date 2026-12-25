// The Walker Mk II's running gear: four track modules, each sprung on its own (docs/WALKER_MK2.md).
//
// There are no bodies and no joints for them. The machine is one rigid body; a module is two numbers in its frame, how far it
// is pushed up (`h`) and how it is pitched (`p`), found each step from the ground under it: the tight line over the ground at
// its rollers and round the fronts of its end wheels, held within the suspension's travel. What the spring, the damper and the
// stops then bear goes into the body at the module's pin. A chain of joined bodies of 7 and 100 t under motors would need a
// far smaller time step than the game's to stay together; this cannot come apart, and it gives back no more than it took:
//  - a module meets a step in the ground at CLIMB m/s at most, however sudden the step;
//  - a force never pulls, is never more than MOST, and coming back out of the stops it is a fraction of what went in;
//  - with no ground within its reach a module hangs, bears nothing and drives nothing.
#pragma once

#include "machines/machine.hpp"
#include "machines/walker2_rig.hpp"
#include "sim/world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>
#include <stdexcept>
#include <vector>

namespace machines {

class TrackModules {
public:
    using Terrain = sim::World::Terrain;
    /// Under the rollers and the end wheels, then up the round of each end wheel: z from the module's middle, and how high the
    /// belt is there over the line it lies on.
    static constexpr int BOTTOM = 7, STATIONS = 11;
    static constexpr double AT[STATIONS][2] = {{-1.75, 0}, {-1.10, 0}, {-0.55, 0}, {0, 0}, {0.55, 0}, {1.10, 0}, {1.75, 0},
                                               {-2.15, 0.127}, {2.15, 0.127}, {-2.36, 0.35}, {2.36, 0.35}};
    static constexpr double SEG = 0.55;         // m of belt a bottom station stands for
    static constexpr double SAG = 0.15;         // m the springs give under the machine at rest
    static constexpr double STOP = 0.13;        // m up from there the stops begin to bear
    static constexpr double CLIMB = 1.1, DROP = 1.6;  // m/s a module follows the ground's shape up and down
    static constexpr double STEP_UP = 0.6;      // m: a higher step does not lift a module, it stops the machine
    struct Station { Vec3 point; bool on = false; };
    struct Module {
        int side = 1, end = 1;
        double h = 0, p = 0;
        double load = 0;       // N along the module's own up
        double wall = 0;       // N, back from what it runs up against
        double belt = 0, held = 0, travel = 0, jl = 0, jt = 0;  // its belt (m/s, its motor's hold, m run) and the soil's shear under it
        Vec3 pin;              // the trunnion, in the world
        Vec3 up, along;        // its own, in the world
        DirtCollider prop = DIRT_NONE;  // what it stands on, where not the ground
        std::array<Station, STATIONS> st;
        int touching = 0;      // bottom stations on the ground
        bool fresh = true;
        DirtCollider solid = DIRT_NONE;
    };
    std::array<Module, 4> modules;

    /// `sprung`: kg on the four springs; `each`: kg a module weighs, its solid's.
    TrackModules(dirt::Physics& phys, Terrain& terrain, DirtBody body, WalkerRig& rig, double sprung, double each)
        : phys_(phys), terrain_(terrain), body_(body), rig_(rig), rest_(sprung * 9.81 / 4) {
        using namespace walker2;
        // As the module's outline, less where the belt meets the ground: that the springs bear, not the solids.
        std::vector<float> pts;
        for (const auto& q : {std::array{-2.2, 0.55}, {2.2, 0.55}, {-2.42, 0.85}, {2.42, 0.85}, {-2.2, 1.3}, {2.2, 1.3}, {-0.85, 1.84}, {0.85, 1.84}, {-1.5, 0.42}, {1.5, 0.42}})
            for (double w : {-SHOE_W / 2, SHOE_W / 2}) pts.insert(pts.end(), {float(w), float(q[1] - TRUNNION), float(q[0])});
        for (size_t k = 0; k < 4; ++k) {
            Module& m = modules[k];
            m.side = rig.modules[k].side;
            m.end = rig.modules[k].end;
            DirtColliderDesc c{DIRT_SHAPE_CONVEX_HULL, {}, {float(m.side * GAUGE), float(TRUNNION - GROUND), float(m.end * BASE)}, {0, 0, 0, 1}, 1, 0.3f, 0,
                               DIRT_MASS_GIVEN, float(each), 1, groups::vehicle_no_ground, pts.data(), uint32_t(pts.size() / 3), 0};
            m.solid = must(phys_.add_collider(body, c));
        }
    }

    /// Where the modules are and what they bear now. `v` and `w`: the body's speeds (its origin's, and turning).
    void feel(double dt, const Vec3& pos, const Quat& rot, const Vec3& v, const Vec3& w) {
        using namespace walker2;
        Vec3 up{0, 1, 0}, fwd{0, 0, 1};
        up.apply_quaternion(rot);
        fwd.apply_quaternion(rot);
        constexpr double OVER = 1.7;  // how far over the module's line a ray starts
        std::array<float, 4 * STATIONS * 7> rays;
        std::array<float, 4 * STATIONS> toi;
        std::array<DirtCollider, 4 * STATIONS> on;
        size_t n = 0;
        for (const Module& m : modules)
            for (const auto& a : AT) {
                Vec3 o{m.side * GAUGE, OVER - GROUND, m.end * reach(std::clamp(m.h, -TRAVEL, TRAVEL)) + a[0]};
                o.apply_quaternion(rot).add(pos);
                for (double x : {o.x, o.y, o.z, -up.x, -up.y, -up.z, OVER + 0.6}) rays[n++] = float(x);
            }
        // (What lies loose and is light is rolled over.)
        must(phys_.cast_rays_heavy(rays, true, groups::g(groups::VEHICLE, groups::PROP | groups::DECK | groups::DEBRIS), body_, 400, toi, on));
        for (size_t k = 0; k < 4; ++k) {
            Module& m = modules[k];
            const double z = m.end * reach(std::clamp(m.h, -TRAVEL, TRAVEL)), x = m.side * GAUGE;
            Vec3 pin{x, TRUNNION - GROUND, z};
            pin.apply_quaternion(rot).add(pos);
            Vec3 arm = pin, vp;
            arm.sub(pos);
            vp.cross_vectors(w, arm).add(v);
            // The ground under each station, over the line the belt lies on at rest (along the machine's up).
            std::array<double, STATIONS> need;
            m.prop = DIRT_NONE;
            double highest = -1e9;
            for (size_t i = 0; i < STATIONS; ++i) {
                double g = 0;
                for (double wide : {-0.4, 0.4}) g += ground_over(Vec3{x + wide, -GROUND, z + AT[i][0]}, pos, rot, up) / 2;
                const float t = toi[k * STATIONS + i];
                if (t >= 0 && OVER - t > g) {
                    g = OVER - t;
                    if (i < size_t(BOTTOM) && g > highest) highest = g, m.prop = on[k * STATIONS + i];
                } else if (i < size_t(BOTTOM) && g > highest) highest = g, m.prop = DIRT_NONE;
                need[i] = std::min(g - AT[i][1], std::max(m.h, -TRAVEL) + STEP_UP);
            }
            // The tight line over them, where it passes under the pin: the module lies on the two it touches there. Balanced on
            // one alone it could lean either way: it takes the ground's own slope, as far as that one lets it (earth gives a
            // little, EASE).
            constexpr double EASE = 0.012;
            double line = -1e9;
            for (size_t i = 0; i < STATIONS; ++i)
                for (size_t j = 0; j < STATIONS; ++j) {
                    const double a = AT[i][0], b = AT[j][0];
                    if (a <= 0 && b >= 0) line = std::max(line, a == b ? need[i] : need[i] - a * (need[j] - need[i]) / (b - a));
                }
            double least = -1e9, last = 1e9, sum = 0, square = 0;
            for (size_t i = 0; i < STATIONS; ++i) {
                const double z0 = AT[i][0];
                if (z0 > 0) least = std::max(least, (need[i] - line - EASE) / z0);
                if (z0 < 0) last = std::min(last, (need[i] - line - EASE) / z0);
                if (i < size_t(BOTTOM)) sum += need[i] * z0, square += z0 * z0;
            }
            const double slope = std::clamp(sum / square, least, std::max(least, last));
            const double free = m.fresh ? 1e9 : dt;
            // As far as the pitch may go at this height (both together stay within an ellipse, as the arm and the damper do).
            const double t = std::clamp(m.h / TRAVEL, -1.0, 1.0), most = PITCH * std::sqrt(std::max(0.0, 1 - t * t));
            const double want = std::clamp(std::atan(slope), -most, most);
            m.p += std::clamp((want - m.p) * (1 - std::exp(-free / 0.09)), -1.2 * free, 1.2 * free);
            m.p = std::clamp(m.p, -most, most);
            double rests = -1e9;
            const double tilt = std::tan(m.p);
            for (size_t i = 0; i < STATIONS; ++i) rests = std::max(rests, need[i] - AT[i][0] * tilt);
            // The body coming down pushes a module on the ground up at once; the ground's shape only as fast as CLIMB and DROP.
            const double sinks = -vp.dot(up), move = m.fresh ? 0 : sinks * dt;
            const double follows = std::clamp(rests - m.h, std::min(0.0, move) - DROP * free, std::max(0.0, move) + CLIMB * free);
            const bool down = rests > -TRAVEL && m.h + follows >= rests - 0.02;
            m.h = std::max(m.h + follows, -TRAVEL);
            if (m.fresh) m.h = std::min(m.h, TRAVEL);
            const double rate = sinks + std::clamp(m.fresh ? 0 : (follows - move) / dt, -0.4, 0.4);
            m.fresh = false;
            m.load = 0;
            m.up = up;
            m.up.multiply_scalar(std::cos(m.p)).add_scaled(fwd, -std::sin(m.p));
            m.along = fwd;
            m.along.multiply_scalar(std::cos(m.p)).add_scaled(up, std::sin(m.p));
            m.pin = pin;
            if (down) {
                const double spring = rest_ / SAG * std::clamp(m.h + SAG, 0.0, STOP + SAG);  // (beyond, the stops)
                const double stop = STOP_K * rest_ * std::max(0.0, m.h - STOP) * std::clamp(1 + rate / 0.25, 0.0, 1.0);  // they give nothing back
                const double damp = DAMP * rest_ * rate * (rate < 0 ? 1.4 : 1) * std::clamp((m.h + SAG) / 0.05, 0.0, 1.0);
                m.load = std::clamp(spring + stop + damp, 0.0, MOST * rest_);
            }
            m.touching = 0;
            for (size_t i = 0; i < STATIONS; ++i) {
                Station& s = m.st[i];
                const double base = m.h + AT[i][0] * tilt;
                s.on = m.load > 0 && base - need[i] < 0.06;
                if (s.on && i < size_t(BOTTOM)) ++m.touching;
                s.point = Vec3{x, -GROUND + std::min(base, m.h + 0.5), z + AT[i][0]};
                s.point.apply_quaternion(rot).add(pos);
            }
            wall(m, x, z, pos, rot, up, vp.dot(fwd));
        }
    }

    /// The modules' solids moved to where they are.
    void move_solids() {
        using namespace walker2;
        for (Module& m : modules) {
            const double h = std::clamp(m.h, -TRAVEL, TRAVEL);
            Quat q;
            q.set_from_axis_angle(Vec3{1, 0, 0}, -m.p);
            const float t[3] = {float(m.side * GAUGE), float(TRUNNION - GROUND + h), float(m.end * reach(h))}, r[4] = {float(q.x), float(q.y), float(q.z), float(q.w)};
            must(phys_.set_collider_local(m.solid, t, r));
        }
    }
    void pose() {
        for (size_t k = 0; k < 4; ++k) rig_.pose(k, std::clamp(modules[k].h, -walker2::TRAVEL, walker2::TRAVEL), modules[k].p, modules[k].travel);
    }
    /// Put down elsewhere: each takes up the ground under it afresh.
    void reset() {
        for (Module& m : modules) {
            m.fresh = true;
            m.h = m.p = m.load = m.wall = m.belt = m.held = m.jl = m.jt = 0;
        }
    }
    double rest() const { return rest_; }

private:
    static constexpr double STOP_K = 24;   // 1/m, of the weight at rest: what the stops add
    static constexpr double DAMP = 1.15;   // s/m, of the weight at rest
    static constexpr double MOST = 6;      // of the weight at rest
    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("track modules: " + r.error().message);
        if constexpr (!std::is_void_v<T>) return std::move(*r);
    }
    /// How far the ground is over a point of the machine's frame, along the machine's up.
    double ground_over(Vec3 p, const Vec3& pos, const Quat& rot, const Vec3& up) const {
        p.apply_quaternion(rot).add(pos);
        double t = 0;
        for (int k = 0; k < 2; ++k) {
            const double x = p.x + up.x * t, z = p.z + up.z * t;
            t += (terrain_.height_at(x, z) - (p.y + up.y * t)) * std::max(0.3, up.y);
        }
        return t;
    }
    /// Ground standing higher than the end wheels' axles right before a module stops the machine there.
    void wall(Module& m, double x, double z, const Vec3& pos, const Quat& rot, const Vec3& up, double u) {
        m.wall = 0;
        if (up.y < 0.6) return;
        for (double e : {-1.0, 1.0}) {
            double deep = 0;
            for (double d : {0.72, 0.6, 0.48, 0.36}) {
                const double over = ground_over(Vec3{x, -walker2::GROUND, z + e * (walker2::WHEEL_Z + d)}, pos, rot, up) - (m.h + e * std::tan(m.p) * 2.3);
                if (over > 0.8) deep = 0.72 - d + 0.12 * std::min(1.0, (over - 0.8) / 0.2);
                else break;
            }
            if (deep <= 0) continue;
            const double push = std::min(rest_ * (1.6 * deep / 0.36 + 1.5 * std::max(0.0, u * e)), 1.3 * rest_);
            m.wall -= e * push * (u * e < -0.05 ? 0 : 1);
        }
    }

    dirt::Physics& phys_;
    Terrain& terrain_;
    DirtBody body_;
    WalkerRig& rig_;
    double rest_;  // N a module bears at rest
};

}  // namespace machines
