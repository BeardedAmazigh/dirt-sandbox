// Machine against machine for the tools (src/machineContact.ts), ported line for line: a bucket, a blade or
// an excavator's arm meeting another machine. The tools are kinematic in Rapier (infinite mass), so the
// contact is worked out here: a stiff spring on how far the steel overlaps the other machine, damped on how
// fast they close, with friction along the face. The force pushes the other machine at the contact point;
// its reaction goes back through the arm onto the pushing machine, up to what the rams give, and past that
// the arm stalls and the machine's frame takes the rest.
//
// The shapes are tested against the world through dirt_physics_shape_contacts (world.intersectionsWithShape
// and collider.contactShape in the browser), in the same order, with the same f32 poses.
#pragma once

#include "ffi/dirt.hpp"
#include "machines/chassis.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_pow.hpp"
#include "terrain/js_trig.hpp"

#include <cmath>
#include <limits>
#include <span>
#include <stdexcept>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace machines {


/// A tool's shape this step: a ball, a capsule (along its y) or a collider's own shape, posed in the world.
struct PushShape {
    std::string key;
    DirtQueryShape shape{};
    Vec3 pos;
    Quat rot;
};

struct PushResult {
    Vec3 force, at, structural;
    double pen = 0;
    bool stall = false;
};

/// capsulePose: a capsule from `a` to `b` (an arm member), as a pose for its shape.
inline void capsule_pose(const Vec3& a, const Vec3& b, Vec3& pos, Quat& rot) {
    Vec3 d = b;
    d.sub(a);
    pos = a;
    pos.add(b).multiply_scalar(0.5);
    rot.set_from_unit_vectors(Vec3{0, 1, 0}, d.normalize());
}

/// A body's mass properties as contactMass reads them: the centre of mass in the world, the inverse mass and
/// the world inverse inertia (m11, m12, m13, m22, m23, m33), all f32 from Rapier.
struct BodyInertia {
    Vec3 com;
    double inv_mass = 0, m11 = 0, m12 = 0, m13 = 0, m22 = 0, m23 = 0, m33 = 0;
    static BodyInertia read(dirt::Physics& phys, DirtBody body) {
        float c[3], i[7];
        if (!phys.read_world_com(std::span(&body, 1), c) || !phys.read_inv_inertia(std::span(&body, 1), i))
            throw std::runtime_error("inertia: no body");
        return {{c[0], c[1], c[2]}, i[0], i[1], i[2], i[3], i[4], i[5], i[6]};
    }
};

/// machineContact.ts contactMass: the mass a body presents at world point `p` along direction `d`.
inline double contact_mass(const BodyInertia& b, const Vec3& p, const Vec3& d) {
    const Vec3& c = b.com;
    const double rx = p.x - c.x, ry = p.y - c.y, rz = p.z - c.z;
    const double ax = ry * d.z - rz * d.y, ay = rz * d.x - rx * d.z, az = rx * d.y - ry * d.x;
    const double ix = b.m11 * ax + b.m12 * ay + b.m13 * az;
    const double iy = b.m12 * ax + b.m22 * ay + b.m23 * az;
    const double iz = b.m13 * ax + b.m23 * ay + b.m33 * az;
    const double inv = b.inv_mass + ax * ix + ay * iy + az * iz;
    return inv > 1e-12 ? 1 / inv : std::numeric_limits<double>::infinity();
}

class ToolPush {
public:
    struct Stats { double impulse = 0; int stalls = 0, steps = 0; };
    Stats stats;

    /// maxForce: what the rams push with (N); own: the machine's own bodies (never pushed), the first its main one.
    ToolPush(dirt::Physics& phys, PushedRegistry* pushed, double max_force, std::vector<DirtBody> own)
        : phys_(phys), pushed_(pushed), max_force_(max_force), own_(std::move(own)) {}

    PushResult step(std::vector<PushShape>& shapes, double dt) {
        constexpr double FULL_AT = 0.05, MU = 0.45, STALL_PEN = 0.07;
        PushResult res;
        struct Contact {
            DirtBody body;
            double mass;
            Vec3 p, n;
            double depth;
            Vec3 v_rel;
        };
        std::vector<Contact> contacts;
        for (auto& s : shapes) {
            std::optional<Prev> last;
            if (auto it = prev_.find(s.key); it != prev_.end()) last = it->second;
            prev_[s.key] = Prev{s.pos, s.rot};
            DirtQueryShape q = s.shape;
            q.position[0] = float(s.pos.x); q.position[1] = float(s.pos.y); q.position[2] = float(s.pos.z);
            q.rotation[0] = float(s.rot.x); q.rotation[1] = float(s.rot.y); q.rotation[2] = float(s.rot.z); q.rotation[3] = float(s.rot.w);
            auto hits = phys_.shape_contacts(q, groups::machine_query, own_);
            if (!hits) throw std::runtime_error("tool push: " + hits.error().message);
            for (const DirtShapeHit& h : *hits) {
                if (h.distance >= 0) continue;
                const double depth = -double(h.distance);
                Vec3 n{double(h.normal[0]), double(h.normal[1]), double(h.normal[2])};
                n.multiply_scalar(-1);
                const Vec3 p{double(h.point[0]), double(h.point[1]), double(h.point[2])};
                Vec3 v_tool;
                if (last) {
                    v_tool = s.pos;
                    v_tool.sub(last->pos).divide_scalar(dt);
                    Quat inv = last->rot;
                    inv.invert();
                    Quat dq = s.rot;
                    dq.multiply(inv);
                    const double ang = 2 * js::acos(three::clamp(std::fabs(dq.w), 0, 1));
                    if (ang > 1e-6) {
                        Vec3 axis{dq.x, dq.y, dq.z};
                        axis.normalize().multiply_scalar((three::sign(dq.w) * ang) / dt);
                        Vec3 r = p;
                        r.sub(s.pos);
                        v_tool.add(axis.cross(r));
                    }
                }
                Vec3 w{double(h.angvel[0]), double(h.angvel[1]), double(h.angvel[2])};
                Vec3 v_body{double(h.linvel[0]), double(h.linvel[1]), double(h.linvel[2])};
                v_body.add(w.cross(Vec3{p.x - double(h.com[0]), p.y - double(h.com[1]), p.z - double(h.com[2])}));
                v_tool.sub(v_body);
                contacts.push_back(Contact{h.body, double(h.mass), p, n, depth, v_tool});
            }
        }
        if (contacts.empty()) {
            prev_pen_ = 0;
            return res;
        }
        const double k = max_force_ / FULL_AT;
        double total = 0;
        std::vector<Vec3> forces;
        for (const auto& c : contacts) {
            const double m = c.mass, k_max = m * js::pow(0.2 / dt, 2);
            const double kk = three::jmin(k, k_max);
            const double over = three::jmax(0, c.depth - FULL_AT);
            const double closing = c.v_rel.dot(c.n);
            const double fn = three::jmax(0, kk * three::jmin(c.depth, FULL_AT) + k_max * over + 1.4 * std::sqrt(kk * m) * closing);
            Vec3 vt = c.v_rel;
            vt.add_scaled(c.n, -closing);
            Vec3 ft = vt;
            ft.multiply_scalar(std::sqrt(kk * m));
            if (ft.length() > MU * fn) ft.normalize().multiply_scalar(MU * fn);
            Vec3 f = c.n;
            f.multiply_scalar(fn).add(ft);
            total += f.length();
            forces.push_back(f);
        }
        const double ram_share = total > max_force_ ? max_force_ / total : 1;
        double level = 0;
        for (const auto& f : forces) level = level + js::hypot({f.x, f.z});
        level *= 1 - ram_share;
        const double frame_share = level > max_force_ ? max_force_ / level : 1;
        double wsum = 0;
        const DirtBody own = own_[0];
        std::vector<DirtBody> ib;
        std::vector<float> imp;
        auto push_imp = [&](DirtBody b, const Vec3& j, const Vec3& at) {
            ib.push_back(b);
            for (double v : {j.x, j.y, j.z, at.x, at.y, at.z}) imp.push_back(float(v));
        };
        for (size_t i = 0; i < contacts.size(); ++i) {
            const Contact& c = contacts[i];
            const Vec3& f = forces[i];
            Vec3 arm = f;
            arm.multiply_scalar(ram_share);
            Vec3 frame{f.x, 0, f.z};
            frame.multiply_scalar((1 - ram_share) * frame_share);
            Vec3 given = arm;
            given.add(frame);
            Vec3 gj = given;
            push_imp(c.body, gj.multiply_scalar(dt), c.p);
            if (given.length() > 2000 && pushed_) pushed_->set(c.body, 30);
            res.force.sub(arm);
            if (frame.length_sq() > 0) {
                Vec3 fj = frame;
                push_imp(own, fj.multiply_scalar(-dt), c.p);
                res.structural.sub(frame);
            }
            const double w = f.length();
            res.at.add_scaled(c.p, w);
            wsum += w;
            res.pen = three::jmax(res.pen, c.depth);
        }
        if (auto r = phys_.apply_impulses(ib, imp, true); !r) throw std::runtime_error("tool push: " + r.error().message);
        if (wsum > 1e-6) res.at.divide_scalar(wsum);
        else res.at = contacts[0].p;
        res.stall = res.pen > STALL_PEN && res.pen > prev_pen_ + 1e-4;
        stats.impulse += res.force.length() * dt;
        stats.steps++;
        if (res.stall) stats.stalls++;
        prev_pen_ = res.pen;
        return res;
    }

private:
    struct Prev { Vec3 pos; Quat rot; };
    dirt::Physics& phys_;
    PushedRegistry* pushed_;  // the world's register (null: none)
    double max_force_;
    std::vector<DirtBody> own_;
    std::map<std::string, Prev> prev_;
    double prev_pen_ = 0;
};

}  // namespace machines
