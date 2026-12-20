// The motor grader's rig (src/graderModel.ts), ported step for step: frame, steered front wheels on their
// knuckles, drawbar on its ball joint with the circle and moldboard under it, telescoping lift cylinders,
// and the push blade and ripper on parallel linkages.
//
// Machine frame: +Z forward, +X to the left, Y up; origin between the tandem axles at axle height.
#pragma once

#include "machines/wheeled_rigs.hpp"

namespace machines {

struct GraderPose {
    double steer_l = 0, steer_r = 0, lift = 0, bank = 0, circle = 0, shift = 0, push = 0, ripper = 0;
};

struct GraderRig {
    Rig rig;
    std::vector<WheelNode> wheels;
    int drawbar = -1, circle = -1, moldboard = -1, push_arms = -1, push_blade = -1, ripper_arms = -1, ripper_beam = -1;
    struct Lift {
        Vec3 top, bottom_local;
        int barrel = -1, rod = -1;
    };
    std::vector<Lift> lifts;
    Vec3 push_pin, push_arm, rip_pin, rip_arm, mold_tip, push_tip;
    std::vector<Vec3> ripper_tips;
    double kingpin_x = 0;

    static constexpr double K = 0.34, AXLE_Y = 1.8, Z0 = 2.1;
    static Vec3 M(double x, double y, double z) { return {-x * K, (y - AXLE_Y) * K, -(z - Z0) * K}; }
    static Vec3 Mp(const double* p, double side = 1) { return M(p[0] * side, p[1], p[2]); }

    static Vec3 rot_x(const Vec3& v, double a) {
        const double c = js::cos(a), s = js::sin(a);
        return {v.x, v.y * c - v.z * s, v.y * s + v.z * c};
    }
    void aim(int o, const Vec3& from, const Vec3& to) {
        Node& n = rig.at(o);
        n.position = from;
        Vec3 d = to;
        d.sub(from).normalize();
        n.quaternion.set_from_unit_vectors(Vec3{0, 0, 1}, d);
    }
    void pose(const GraderPose& p) {
        for (const auto& w : wheels)
            if (w.steer >= 0) rig.set_rotation_y(w.steer, w.left ? p.steer_l : p.steer_r);
        rig.set_rotation(drawbar, p.lift, 0, p.bank);
        rig.set_rotation_y(circle, p.circle);
        rig.at(moldboard).position.x = p.shift;
        rig.update_matrix(drawbar);
        for (const auto& l : lifts) {
            Vec3 bottom = l.bottom_local;
            bottom.apply_matrix4(rig.at(drawbar).matrix);
            aim(l.barrel, l.top, bottom);
            aim(l.rod, bottom, l.top);
        }
        rig.set_rotation_x(push_arms, p.push);
        rig.at(push_blade).position = push_pin;
        rig.at(push_blade).position.add(rot_x(push_arm, p.push));
        rig.set_rotation_x(ripper_arms, p.ripper);
        rig.at(ripper_beam).position = rip_pin;
        rig.at(ripper_beam).position.add(rot_x(rip_arm, p.ripper));
    }
};

inline std::optional<GraderRig> load_grader_rig(const std::string& path, std::string* err = nullptr) {
    using R = GraderRig;
    constexpr double WX = 3.31, WZ[3] = {-15.93, -0.07, 4.27}, RADIUS = 1.82, WIDTH = 1.56, KINGPIN = 2.45;
    constexpr double BALL[3] = {0, 2.8, -15.2}, CIRCLE[3] = {0, 2.4, -8.93}, LIFT_TOP[3] = {2.88, 8.45, -9.5}, LIFT_BOTTOM[3] = {2.0, 3.0, -8.93},
                     PUSH[3] = {0, 1.6, -17.25}, PUSH_END[3] = {0, 2.15, -19.05}, RIPPER[3] = {0, 1.5, 7.8}, RIPPER_END[3] = {0, 1.5, 9.6};
    const Mat4 G = Mat4{}
                       .make_rotation_y(3.141592653589793)
                       .multiply(Mat4{}.make_scale(R::K / 100, R::K / 100, R::K / 100))
                       .multiply(Mat4{}.make_translation(0, -R::AXLE_Y * 100, -R::Z0 * 100));
    auto parts = load_rig_parts(path, {"frame", "drawbar", "circle", "moldboard", "liftCylL", "liftCylR", "liftRodL", "liftRodR", "knuckleL", "knuckleR",
                                       "pushArms", "pushBlade", "ripperArms", "ripperBeam", "wheelFL", "wheelFR", "wheelML", "wheelMR", "wheelRL", "wheelRR"},
                                err);
    if (!parts) return std::nullopt;
    const Material paint = paint_material(), glass = glass_material(0.6);
    auto geo = [&](const std::string& name, const Vec3& origin) {
        Geo g = raw_geo(parts->at(name));
        g.apply_matrix4(G);
        g.translate(-origin.x, -origin.y, -origin.z);
        g.compute_vertex_normals();
        return g;
    };
    GraderRig gr;
    Rig& r = gr.rig;
    auto mesh = [&](int parent, const std::string& name, const Vec3& origin = {}) {
        const bool is_glass = name == "glass";
        return r.mesh(parent, geo(name, origin), is_glass ? glass : paint, !is_glass, true);
    };
    // A group at `at` holding the named part; its position is relative to `parent_at`. Added to `parent`
    // by the caller's order (three adds it later; adding now gives the same tree when the order matches).
    auto group = [&](int parent, const std::string& name, const Vec3& at, const Vec3& parent_at = {}) {
        const int g = r.group(parent);
        Vec3 p = at;
        r.at(g).position = p.sub(parent_at);
        mesh(g, name, at);
        return g;
    };
    mesh(0, "frame");
    if (parts->has("glass")) mesh(0, "glass");

    const Vec3 ball = R::Mp(BALL), circle_at = R::Mp(CIRCLE);
    gr.drawbar = group(0, "drawbar", ball);
    gr.circle = group(gr.drawbar, "circle", circle_at, ball);
    gr.moldboard = r.group(gr.circle);
    mesh(gr.moldboard, "moldboard", circle_at);

    auto axial = [&](const std::string& name, const Vec3& from, const Vec3& to) {
        Geo g = geo(name, from);
        Vec3 d = to;
        d.sub(from).normalize();
        g.apply_quaternion(Quat{}.set_from_unit_vectors(d, Vec3{0, 0, 1}));
        const int obj = r.group(0);
        r.mesh(obj, std::move(g), paint, true, true);
        return obj;
    };
    for (auto [s, side] : {std::pair{"L", -1.0}, std::pair{"R", 1.0}}) {
        const Vec3 top = R::Mp(LIFT_TOP, side), bottom = R::Mp(LIFT_BOTTOM, side);
        GraderRig::Lift l;
        l.top = top;
        l.barrel = axial(std::string("liftCyl") + s, top, bottom);
        l.rod = axial(std::string("liftRod") + s, bottom, top);
        l.bottom_local = bottom;
        l.bottom_local.sub(ball);
        gr.lifts.push_back(l);
    }

    gr.push_pin = R::Mp(PUSH);
    const Vec3 push_end = R::Mp(PUSH_END);
    gr.rip_pin = R::Mp(RIPPER);
    const Vec3 rip_end = R::Mp(RIPPER_END);
    gr.push_arms = group(0, "pushArms", gr.push_pin);
    gr.push_blade = group(0, "pushBlade", push_end);
    gr.ripper_arms = group(0, "ripperArms", gr.rip_pin);
    gr.ripper_beam = group(0, "ripperBeam", rip_end);

    const char* names[3][2] = {{"wheelFL", "wheelFR"}, {"wheelML", "wheelMR"}, {"wheelRL", "wheelRR"}};
    for (int k = 0; k < 3; k++)
        for (bool left : {true, false}) {
            const double side = left ? -1 : 1;
            const Vec3 c = R::M(WX * side, R::AXLE_Y, WZ[k]);
            WheelNode w;
            if (k == 0) {
                const Vec3 pin = R::M(KINGPIN * side, R::AXLE_Y, WZ[0]);
                // three builds the wheel group first and the knuckle group around it: the knuckle's mesh comes
                // before the wheel group among the knuckle's children.
                w.steer = group(0, left ? "knuckleL" : "knuckleR", pin);
                w.obj = r.group(w.steer);
                Vec3 p = c;
                r.at(w.obj).position = p.sub(pin);
            } else {
                w.obj = r.group(0);
                r.at(w.obj).position = c;
            }
            mesh(w.obj, names[k][left ? 0 : 1], c);
            w.front = k == 0;
            w.left = left;
            w.tandem = k - 1;
            w.centre = c;
            w.radius = RADIUS * R::K;
            w.width = WIDTH * R::K;
            gr.wheels.push_back(w);
        }
    gr.push_arm = push_end;
    gr.push_arm.sub(gr.push_pin);
    gr.rip_arm = rip_end;
    gr.rip_arm.sub(gr.rip_pin);
    gr.pose({});
    gr.mold_tip = R::M(0, 0.06, -8.6);
    gr.mold_tip.sub(circle_at);
    gr.push_tip = R::M(0, 1.7, -20.4);
    gr.push_tip.sub(push_end);
    for (double x : {0.0, 1.69, -1.69, 3.05, -3.05}) {
        Vec3 t = R::M(x, -0.14, 10.6);
        gr.ripper_tips.push_back(t.sub(rip_end));
    }
    gr.kingpin_x = KINGPIN * R::K;
    return gr;
}

}  // namespace machines
