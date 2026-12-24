// The walking excavator's four hydraulic legs (src/legs.ts), ported step for step. A planted foot stays where it
// was put down; its leg is an actuator holding its hip at the height that keeps the body level over the feet
// (within the leg's reach) and pushing the body along against the foot as far as its grip allows. The legs step
// one at a time in a crawl (back left, front left, back right, front right) while the body sways over the three
// feet that stay down; each lifting foot swings in an arc to where the body will be over it halfway through its
// next stroke. The same doubles in the same order as the browser's JavaScript, the same f32 values into Rapier,
// and the impulses in the same order (tests/walker_tests.cpp).
#pragma once

#include "machines/machine.hpp"
#include "machines/walker_rig.hpp"
#include "sim/world.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>

namespace machines {

namespace legs_detail {
constexpr double K = WalkerRig::SCALE, PI = 3.141592653589793;
constexpr double STAND = 2.75 * K;
struct Walk { double speed, turn, accel, turn_accel; };
constexpr Walk WALK{0.384 * K, 0.18, 0.3 * K, 0.24};
constexpr double STROKE = 1.0 * K, STEP_HIGH = 0.45 * K, SWING_SHARE = 0.14;
constexpr double SWAY_KEYS[9][3] = {{0.11, -1, 1}, {0.25, -1, 1}, {0.36, -1, -1}, {0.5, -1, -1}, {0.61, 1, 1},
                                    {0.75, 1, 1},  {0.86, 1, -1}, {1.0, 1, -1},   {1.11, -1, 1}};
constexpr double LEG_K = 2.2e6, LEG_C = 2.4e5, LEG_MAX = 320000, LEG_PER = 30000;
constexpr double GRIP = 0.75, HOLD_W2 = 25, HOLD_D = 7;
constexpr double SWAY_SIDE = 0.17 * K, SWAY_FORE = 0.11 * K, RECENTRE = 0.45 * K;
/// SWING_AT: when in the cycle each foot is in the air.
inline std::array<double, 2> swing_at(const std::string& name) {
    if (name == "BL") return {0.11, 0.25};
    if (name == "FL") return {0.36, 0.5};
    if (name == "BR") return {0.61, 0.75};
    return {0.86, 1.0};
}
inline double smoothstep(double x, double lo, double hi) {
    if (x <= lo) return 0;
    if (x >= hi) return 1;
    x = (x - lo) / (hi - lo);
    return x * x * (3 - 2 * x);
}
/// Vector3.setLength.
inline three::Vec3& set_length(three::Vec3& v, double l) { return v.normalize().multiply_scalar(l); }
}  // namespace legs_detail

class Legs {
    friend struct WalkerProbe;  // tests/walker_tests.cpp

public:
    using Terrain = sim::World::Terrain;
    struct State {
        const WalkerRig::Leg* rig;
        three::Vec3 home, foot, want, from;
        bool planted = true;
        double swing = 0, load = 0;
        double yaw0 = 0, thigh_ang0 = 0, shin_ang0 = 0, L1 = 0, L2 = 0;
        std::array<double, 2> reach{0, 0};
    };

    double speed = 0;
    bool steady = false;  // the game's: the body goes on evenly over its feet, hardly swaying from one to the next (planted.hpp)
    double forward_scale = 1, back_scale = 1;  // its walking speed over the browser's
    int footfalls = 0;
    double tip_base = 0;
    three::Vec3 dbg_sway;
    double dbg_phase = 0;

    Legs(dirt::Physics& phys, Terrain& terrain, DirtBody body, const WalkerRig& rig, double mass)
        : phys_(phys), terrain_(terrain), body_(body), mass_(mass) {
        using namespace legs_detail;
        using three::Vec3;
        const double m = mass / LEG_PER;
        leg_k_ = LEG_K * m;
        leg_c_ = LEG_C * m;
        leg_max_ = LEG_MAX * m;
        for (const auto& r : rig.legs) {
            Vec3 out{r.A.x - r.H.x, 0, r.A.z - r.H.z};
            auto u = [&](const Vec3& p) {
                Vec3 o = out;
                return Vec3{p.x - r.H.x, 0, p.z - r.H.z}.dot(o.normalize());
            };
            const double Ku = u(r.K), Kv = r.K.y - r.H.y, Au = u(r.A), Av = r.A.y - r.H.y;
            const double L1 = js::hypot({Ku, Kv}), L2 = js::hypot({Au - Ku, Av - Kv});
            State s;
            s.rig = &r;
            s.home = Vec3{r.A.x, 0, r.A.z};
            s.want = s.home;
            s.yaw0 = js::atan2(r.A.x - r.Y.x, r.A.z - r.Y.z);
            s.thigh_ang0 = js::atan2(Kv, Ku);
            s.shin_ang0 = js::atan2(Av - Kv, Au - Ku);
            s.L1 = L1;
            s.L2 = L2;
            s.reach = {three::jmax(std::fabs(L1 - L2) + 0.15, 0.55 * (L1 + L2)), 0.985 * (L1 + L2)};
            legs_.push_back(s);
        }
        Vec3 c{0, 0, 0};
        for (const auto& l : legs_) c.add(l.home);
        centre_ = c.multiply_scalar(1.0 / double(legs_.size()));
        double r = std::numeric_limits<double>::infinity();
        for (const auto& l : legs_) r = three::jmin(r, three::jmin(std::fabs(l.home.x), std::fabs(l.home.z)));
        tip_base = r;
        reset();
    }

    static constexpr double stand_height() { return legs_detail::STAND; }
    static constexpr double top_speed() { return legs_detail::WALK.speed; }
    const std::vector<State>& feet() const { return legs_; }
    double phase() const { return phase_; }
    /// The speed it walks at now (m/s) and turns at (rad/s).
    double pace() const { return cmd_v_; }
    double turning() const { return cmd_w_; }

    /// Every foot down where it belongs under the body (after a teleport or reset).
    void reset() {
        const Pose p = pose();
        for (auto& l : legs_) {
            l.foot = l.home;
            l.foot.apply_quaternion(p.q).add(p.p);
            l.foot.y = ground_y(l.foot.x, l.foot.z, p.p.y);
            l.planted = true;
            l.swing = 0;
            l.want = l.home;
        }
        phase_ = 0;
        cmd_v_ = 0;
        cmd_w_ = 0;
    }

    void step(double dt, double throttle, double steer, const three::Vec3& machine_com) {
        using namespace legs_detail;
        using three::Quat;
        using three::Vec3;
        const Pose ps = pose();
        const Vec3 pos = ps.p;
        const Quat rot = ps.q;
        Quat q_inv = rot;
        q_inv.invert();
        Vec3 fwd{0, 0, 1};
        fwd.apply_quaternion(rot);
        fwd.y = 0;
        fwd.normalize();
        const double heading = js::atan2(fwd.x, fwd.z);
        Quat yaw_q;
        yaw_q.set_from_axis_angle(Vec3{0, 1, 0}, heading);

        const double vT = three::clamp(throttle, -1, 1) * WALK.speed * (throttle < 0 ? back_scale : forward_scale);
        const double wT = -three::clamp(steer, -1, 1) * WALK.turn;
        cmd_v_ += three::clamp(vT - cmd_v_, -WALK.accel * dt, WALK.accel * dt);
        cmd_w_ += three::clamp(wT - cmd_w_, -WALK.turn_accel * dt, WALK.turn_accel * dt);
        const double cv = cmd_v_, cw = cmd_w_;

        const double foot_speed = std::fabs(cv) + std::fabs(cw) * 2.2 * K;
        double rate = foot_speed / (STROKE / (1 - SWING_SHARE));
        bool in_air = false, off = false;
        for (const auto& l : legs_) in_air = in_air || !l.planted;
        for (const auto& l : legs_) {
            if (!l.planted) continue;
            Vec3 f = foot_local(l, pos, q_inv);
            if (steady) {  // as seen from above: leaning with a slope does not have it step on the spot for ever
                Quat yi = yaw_q;
                f = l.foot;
                f.sub(pos).apply_quaternion(yi.invert());
            }
            f.y = 0;
            if (f.distance_to(l.home) > RECENTRE) { off = true; break; }
        }
        if (foot_speed < 0.02 && (in_air || off)) rate = three::jmax(rate, 0.3);
        const double cycle_t = rate > 1e-4 ? 1 / rate : std::numeric_limits<double>::infinity();
        phase_ = std::fmod(phase_ + rate * dt, 1.0);
        sway_on_ += three::clamp((rate > 1e-4 ? 1 : 0) - sway_on_, -dt, dt);
        Vec3 shift{machine_com.x - centre_.x, 0, machine_com.z - centre_.z};
        if (shift.length() > 0.7 * K) set_length(shift, 0.7 * K);
        Vec3 sway = sway_at(phase_);
        const double sways = steady ? 0.25 : 1;
        sway.multiply_scalar(sways).sub(shift).multiply_scalar(sway_on_);
        Vec3 sway_vel = sway_at(std::fmod(phase_ + rate * dt, 1.0));
        sway_vel.sub(sway_at(phase_)).multiply_scalar(sways * sway_on_ / dt).apply_quaternion(yaw_q);
        dbg_sway = sway;
        dbg_phase = phase_;

        for (auto& l : legs_) {
            const auto [s0, s1] = swing_at(l.rig->name);
            const double ph = std::fmod(phase_ - s0 + 1, 1.0);
            const bool should_swing = rate > 1e-4 && ph < s1 - s0;
            int n_planted = 0;
            for (const auto& o : legs_) n_planted += o.planted ? 1 : 0;
            if (should_swing && l.planted && n_planted >= 4) {
                l.planted = false;
                l.swing = 0;
                l.from = l.foot;
            }
            if (!l.planted) {
                l.swing = should_swing ? three::jmin(1, ph / (s1 - s0)) : 1;
                const double left = (1 - l.swing) * SWING_SHARE * cycle_t;
                const double ahead_t = std::isfinite(cycle_t) ? ((1 - SWING_SHARE) * cycle_t) / 2 + left : 0;
                const Vec3 target = ahead(l.home, cv, cw, ahead_t, pos, yaw_q, heading);
                const double s = l.swing * l.swing * (3 - 2 * l.swing);
                l.foot = l.from;
                l.foot.lerp(target, s);
                const double gy = ground_y(l.foot.x, l.foot.z, pos.y);
                const double lift = STEP_HIGH * js::sin(PI * three::jmin(1, l.swing * 1.15));
                l.foot.y = three::jmax(l.from.y + (target.y - l.from.y) * s, gy) + lift;
                if (l.swing >= 1) {
                    l.foot.y = gy;
                    l.planted = true;
                    l.want = foot_local(l, pos, q_inv);
                    l.want.y = 0;
                    terrain_.trample(l.foot.x, l.foot.z);
                    footfalls++;
                }
            }
        }

        // Forces of the planted legs on the body.
        float v6[6], c3[3];
        must(phys_.read_velocities(std::span(&body_, 1), v6));
        must(phys_.read_world_com(std::span(&body_, 1), c3));
        const Vec3 lv{v6[0], v6[1], v6[2]}, av{v6[3], v6[4], v6[5]}, com{c3[0], c3[1], c3[2]};
        auto vel = [&](const Vec3& pt) {
            Vec3 a = av;
            Vec3 r{pt.x - com.x, pt.y - com.y, pt.z - com.z};
            a.cross(r);
            Vec3 out = lv;
            return out.add(a);
        };
        double ground_sum = 0;
        int n = 0;
        for (const auto& l : legs_)
            if (l.planted) { ground_sum += l.foot.y; ++n; }
        const double ground_mean = ground_sum / three::jmax(1, n);
        const double share = mass_ / three::jmax(1, n);
        constexpr double g = 9.81;
        for (auto& l : legs_) {
            l.load = 0;
            if (!l.planted) continue;
            const WalkerRig::Leg& r = *l.rig;
            Vec3 d_want{0, 0, cv};
            d_want.add(Vec3{cw * l.want.z, 0, -cw * l.want.x});
            l.want.add_scaled(d_want, -dt);

            Vec3 hip = r.H;
            hip.apply_quaternion(rot).add(pos);
            const double level_y = ground_mean + STAND + r.H.y;
            const double span = hip.y - (l.foot.y + r.sole_below_ankle);
            const double dx = js::hypot({hip.x - l.foot.x, hip.z - l.foot.z});
            const double max_up = std::sqrt(three::jmax(0, js::pow(l.reach[1], 2) - dx * dx));
            const double min_up = std::sqrt(three::jmax(0, js::pow(l.reach[0], 2) - dx * dx));
            const double y_want = three::clamp(level_y, l.foot.y + r.sole_below_ankle + min_up, l.foot.y + r.sole_below_ankle + max_up);
            const Vec3 vh = vel(hip);
            double f_up = share * g + leg_k_ * (y_want - hip.y) - leg_c_ * vh.y;
            if (span > max_up) f_up = three::jmin(f_up, share * g * three::jmax(0, 1 - (span - max_up) / (0.05 * K)));
            if (span < min_up) f_up += leg_k_ * 4 * (min_up - span);
            f_up = three::clamp(f_up, 0, leg_max_);
            l.load = f_up;

            const Vec3 act = foot_local(l, pos, q_inv);
            Vec3 err{act.x - l.want.x + sway.x, 0, act.z - l.want.z + sway.z};
            err.apply_quaternion(yaw_q);
            if (err.length() > 0.35 * K) {
                set_length(err, 0.35 * K);
                Quat yi = yaw_q;
                yi.invert();
                Vec3 e = err;
                e.apply_quaternion(yi);
                l.want.set(act.x - e.x + sway.x, 0, act.z - e.z + sway.z);
            }
            Vec3 v_des{0, 0, cv};
            v_des.apply_quaternion(yaw_q).add(sway_vel);
            Vec3 spin{0, cw, 0};
            spin.cross(Vec3{hip.x - pos.x, 0, hip.z - pos.z});
            v_des.add(spin);
            Vec3 v_err = v_des;
            v_err.sub(Vec3{vh.x, 0, vh.z});
            Vec3 fH = err;
            fH.multiply_scalar(share * HOLD_W2).add(v_err.multiply_scalar(share * HOLD_D));
            const double grip = GRIP * f_up;
            if (fH.length() > grip) {
                set_length(fH, grip);
                Vec3 slip{vh.x, 0, vh.z};
                slip.multiply_scalar(dt * 0.5);
                l.foot.add(slip);
            }
            const float imp[6] = {float(fH.x * dt), float(f_up * dt), float(fH.z * dt), float(l.foot.x), float(hip.y), float(l.foot.z)};
            must(phys_.apply_impulses(std::span(&body_, 1), imp, true));
            Vec3 tq{0, l.foot.y - hip.y, 0};
            tq.cross(fH).multiply_scalar(dt);
            const float t3[3] = {float(tq.x), float(tq.y), float(tq.z)};
            must(phys_.apply_torque_impulses(std::span(&body_, 1), t3, true));
        }
        must(phys_.read_velocities(std::span(&body_, 1), v6));
        speed = js::hypot({double(v6[0]), double(v6[2])});
    }

    /// updateVisual: pose the legs to reach their feet (two-bone IK in each leg's plane; the feet stay level).
    /// Sets the leg nodes' rotations; their world matrices follow at the rig's next update_world.
    void update_visual(Rig& g, const three::Mat4& root) {
        using three::Quat;
        using three::Vec3;
        g.update_world(&root);
        const three::Mat4 inv = root.inverse();
        for (const auto& l : legs_) {
            const WalkerRig::Leg& r = *l.rig;
            Vec3 ankle = l.foot;
            ankle.apply_matrix4(inv);
            ankle.y += r.sole_below_ankle;
            const double yaw = js::atan2(ankle.x - r.Y.x, ankle.z - r.Y.z) - l.yaw0;
            g.set_rotation(r.yaw, 0, yaw, 0);
            Quat qa;
            qa.set_from_axis_angle(Vec3{0, 1, 0}, -yaw);
            Vec3 local = ankle;
            local.sub(r.Y).apply_quaternion(qa).add(r.Y);
            Vec3 out{r.A.x - r.H.x, 0, r.A.z - r.H.z};
            out.normalize();
            const double tu = Vec3{local.x - r.H.x, 0, local.z - r.H.z}.dot(out), tv = local.y - r.H.y;
            double d = js::hypot({tu, tv});
            d = three::clamp(d, std::fabs(l.L1 - l.L2) + 1e-3, l.L1 + l.L2 - 1e-3);
            const double base = js::atan2(tv, tu);
            const double cosA = (l.L1 * l.L1 + d * d - l.L2 * l.L2) / (2 * l.L1 * d);
            const double a1 = base + js::acos(three::clamp(cosA, -1, 1));
            const double kx = l.L1 * js::cos(a1), ky = l.L1 * js::sin(a1);
            const double a2 = js::atan2(tv - ky, tu - kx);
            const double d_thigh = a1 - l.thigh_ang0, d_shin = (a2 - a1) - (l.shin_ang0 - l.thigh_ang0);
            g.at(r.thigh).quaternion.set_from_axis_angle(r.axis, d_thigh);
            g.at(r.shin).quaternion.set_from_axis_angle(r.axis, d_shin);
            g.at(r.foot).quaternion.set_from_axis_angle(r.axis, -(d_thigh + d_shin));
        }
    }

private:
    struct Pose { three::Vec3 p; three::Quat q; };

    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("legs: " + r.error().message);
        if constexpr (!std::is_void_v<T>) return std::move(*r);
    }

    Pose pose() {
        float p[7];
        must(phys_.read_poses(std::span(&body_, 1), p));
        return {three::Vec3{p[0], p[1], p[2]}, three::Quat{p[3], p[4], p[5], p[6]}};
    }

    /// groundY: the top of what a foot would stand on under a point (the ground, or a prop or deck on it).
    double ground_y(double x, double z, double from_y) {
        const double top = three::jmax(from_y, terrain_.height_at(x, z)) + 1.5 * legs_detail::K;
        const float ray[7] = {float(x), float(top), float(z), 0, -1, 0, 12};
        float toi = -1;
        must(phys_.cast_rays_filtered(ray, true, groups::ground_query, body_, std::span(&toi, 1)));
        return toi >= 0 ? top - double(toi) : terrain_.height_at(x, z);
    }

    three::Vec3 sway_at(double ph) const {
        using namespace legs_detail;
        if (ph < SWAY_KEYS[0][0]) ph += 1;
        int i = 0;
        while (i < 9 - 2 && ph > SWAY_KEYS[i + 1][0]) i++;
        const double p0 = SWAY_KEYS[i][0], x0 = SWAY_KEYS[i][1], z0 = SWAY_KEYS[i][2];
        const double p1 = SWAY_KEYS[i + 1][0], x1 = SWAY_KEYS[i + 1][1], z1 = SWAY_KEYS[i + 1][2];
        const double f = smoothstep(ph, p0, p1);
        return {(x0 + (x1 - x0) * f) * SWAY_SIDE, 0, (z0 + (z1 - z0) * f) * SWAY_FORE};
    }

    /// Where a body-frame point will be in the world after `t` seconds of walking at the command.
    three::Vec3 ahead(const three::Vec3& home, double v, double w, double t, const three::Vec3& pos, const three::Quat& yaw_q,
                      double heading) {
        using three::Vec3;
        const double turn = w * t;
        double dx = 0, dz = v * t;
        if (std::fabs(w) > 1e-4) {
            const double R = v / w;
            dx = R * (1 - js::cos(turn));
            dz = R * js::sin(turn);
        }
        three::Quat q2;
        q2.set_from_axis_angle(Vec3{0, 1, 0}, heading + turn);
        Vec3 p2{dx, 0, dz};
        p2.apply_quaternion(yaw_q).add(pos);
        Vec3 out{home.x, 0, home.z};
        out.apply_quaternion(q2).add(p2);
        out.y = ground_y(out.x, out.z, pos.y);
        return out;
    }

    static three::Vec3 foot_local(const State& l, const three::Vec3& pos, const three::Quat& q_inv) {
        three::Vec3 f = l.foot;
        return f.sub(pos).apply_quaternion(q_inv);
    }

    dirt::Physics& phys_;
    Terrain& terrain_;
    DirtBody body_;
    double mass_;
    double leg_k_ = 0, leg_c_ = 0, leg_max_ = 0;
    std::vector<State> legs_;
    double phase_ = 0, cmd_v_ = 0, cmd_w_ = 0, sway_on_ = 0;
    three::Vec3 centre_;
};

}  // namespace machines
