// The heavy bulldozer's rig (the native game's own machine: the browser has none), as a DozerRig, so that the one Dozer
// drives it. Its model is made in art/HeavyBulldozer (HeavyBulldozer.py, export_game.py): one part a node, on the machine
// at rest. The numbers below are that folder's HeavyBulldozer.json, metres above the ground under the middle of the tracks.
//
// Over the browser's dozers it has a U-blade on push arms that each follow their pin, two tilt cylinders, a ripper with
// its four cylinders, and tracks of chain links over a raised sprocket.
#pragma once

#include "machines/dozer_rig.hpp"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace machines {

namespace dozer72 {
constexpr double ARM_X = 1.94, TILT_BASE[2] = {1.0422, 1.7572}, TILT_EYE[2] = {1.60, 3.92};  // y, z
constexpr double RIP_ARM[2] = {1.05, -2.95}, RIP_FRAME[2] = {1.8714, -4.2645}, RIP_TIP[2] = {0.2514, -4.2845}, SHANK_STEP = 1.02;
constexpr double RIP_LIFT_X = 0.83, RIP_LIFT_BASE[2] = {2.30, -2.90}, RIP_LIFT_EYE[2] = {1.8714, -4.2645};
constexpr double RIP_TILT_X = 0.36, RIP_TILT_BASE[2] = {1.75, -2.95}, RIP_TILT_EYE[2] = {2.5914, -4.2445};
constexpr double TRACK_X = 1.36, PITCH = 0.25711;
constexpr int SHOES = 50, ROLLERS = 7;
/// The pins' line (y, z), forwards along the ground, up round the front idler, over the sprocket.
constexpr double BELT[][2] = {
    {0.68, -2.8}, {0.5477, -2.7822}, {0.4248, -2.73}, {0.3201, -2.6471}, {0.2411, -2.5395}, {0.1934, -2.4148}, {0.1788, -2.2819}, {0.1729, -2.1481},
    {0.1671, -2.0144}, {0.1612, -1.8806}, {0.1554, -1.7468}, {0.15, -1.613}, {0.15, -1.4791}, {0.15, -1.3452}, {0.15, -1.2112}, {0.15, -1.0773},
    {0.15, -0.9434}, {0.15, -0.8095}, {0.15, -0.6756}, {0.15, -0.5417}, {0.15, -0.4078}, {0.15, -0.2739}, {0.15, -0.1399}, {0.15, -0.006},
    {0.15, 0.1279}, {0.15, 0.2618}, {0.15, 0.3957}, {0.15, 0.5296}, {0.15, 0.6635}, {0.15, 0.7975}, {0.15, 0.9314}, {0.15, 1.0653},
    {0.15, 1.1992}, {0.15, 1.3331}, {0.15, 1.467}, {0.15, 1.6009}, {0.1545, 1.7348}, {0.16, 1.8686}, {0.1654, 2.0024}, {0.1709, 2.1362},
    {0.1763, 2.27}, {0.1829, 2.4037}, {0.2148, 2.5333}, {0.2799, 2.6499}, {0.3736, 2.7451}, {0.4891, 2.8121}, {0.6182, 2.8462}, {0.7517, 2.8448},
    {0.8801, 2.8082}, {0.9942, 2.7389}, {1.0859, 2.6419}, {1.1487, 2.5241}, {1.1837, 2.3949}, {1.2154, 2.2648}, {1.2472, 2.1347}, {1.2789, 2.0046},
    {1.3106, 1.8745}, {1.3424, 1.7444}, {1.3741, 1.6143}, {1.4059, 1.4842}, {1.4376, 1.3541}, {1.4693, 1.224}, {1.5011, 1.0939}, {1.5328, 0.9638},
    {1.5645, 0.8337}, {1.5963, 0.7036}, {1.628, 0.5735}, {1.6597, 0.4434}, {1.6915, 0.3133}, {1.7232, 0.1832}, {1.755, 0.0531}, {1.7867, -0.077},
    {1.8184, -0.2071}, {1.8502, -0.3371}, {1.8819, -0.4672}, {1.9136, -0.5973}, {1.9454, -0.7274}, {1.9771, -0.8575}, {2.0089, -0.9876}, {2.0401, -1.1179},
    {2.0491, -1.2511}, {2.0245, -1.3824}, {1.9679, -1.5034}, {1.8864, -1.6095}, {1.8019, -1.7134}, {1.7173, -1.8172}, {1.6328, -1.9211}, {1.5483, -2.025},
    {1.4638, -2.1289}, {1.3793, -2.2327}, {1.2948, -2.3366}, {1.2103, -2.4405}, {1.1258, -2.5444}, {1.0399, -2.6471}, {0.9352, -2.73}, {0.8123, -2.7822},};
/// The blade's face from its edge up (y, z over the edge): what the grains meet.
constexpr double FACE[][2] = {{0, 0}, {0.29, -0.23}, {0.67, -0.38}, {1.07, -0.43}, {1.47, -0.38}, {1.83, -0.27}, {2.12, -0.16}};
/// The blade's plate, front and back (y, z over the edge), at the wings' roots and at their ends: what bodies meet.
constexpr double ROOT[][2] = {{0, 0.0441}, {0.6859, -0.3494}, {1.4999, -0.3487}, {2.12, -0.1468}, {-0.0913, -0.062}, {0.6599, -0.487}, {1.5369, -0.4837}, {2.171, -0.2772}};
constexpr double END[][2] = {{0, 0.80}, {0.6859, 0.2266}, {1.5199, 0.0474}, {2.22, 0.08}, {-0.0913, 0.6939}, {0.6599, 0.089}, {1.5569, -0.0876}, {2.271, -0.0504}};
}  // namespace dozer72

inline DozerSpec dozer_bz72() {
    DozerSpec s{"HEAVY BULLDOZER", "BZ-72", 0.5, 0, 25, 62, 0.85, {0.72, -1.05}, {0.62, 3.8}, {0.05, 4.36},
                {{{1.08, 2.62, 2.55}, {1.08, 1.05, 3.66}, "LeftLiftCylinder", "LeftLiftRod"}, {{-1.08, 2.62, 2.55}, {-1.08, 1.05, 3.66}, "RightLiftCylinder", "RightLiftRod"}},
                dozer72::TRACK_X, 0.74, {0.68, 2.35, 0.65}, {0.68, -2.3, 0.65}, 2.47, 2.12,
                // belly, engine, cab and tank, ripper
                {{{0.86, 0.4, 2.75}, {0, 0.95, 0}, 30000}, {{0.88, 0.8, 1.15}, {0, 2.05, 1.45}, 13000}, {{1.6, 0.9, 1.4}, {0, 2.7, -1.1}, 5500},
                 {{1.2, 0.5, 0.95}, {0, 1.9, -4.1}, 5500}},
                7000, 11000, {2.8, 0.9, 480000, 330000}, -6, 15, 900000, 18.6};
    s.pitch_min = -8;
    s.pitch_max = 8;
    s.tilt_max = 5;
    s.lift_speed = 10;
    s.pitch_speed = 8;
    s.tilt_speed = 6;
    s.wing_from = 1.45;
    s.wing_out = 0.8;
    s.ripper = DozerSpec::Ripper{-15, 32, 10, 14, 8, 110000};
    return s;
}

inline std::optional<DozerRig> load_dozer72_rig(const std::string& path, std::string* err = nullptr) {
    using namespace dozer72;
    const DozerSpec spec = dozer_bz72();
    auto loaded = load_dozer_rig(path, spec, err);  // the body, the blade on its joints, the lift cylinders
    if (!loaded) return std::nullopt;
    std::vector<std::string> need{"ripperArms", "ripperFrame", "trackShoe", "trackSprocket", "trackFrontIdler", "trackRearIdler", "trackRoller", "trackCarrier"};
    for (const std::string side : {"Left", "Right"})
        for (const char* n : {"PushArm", "TiltCylinder", "TiltRod", "RipperLiftCylinder", "RipperLiftRod", "RipperTiltCylinder", "RipperTiltRod"}) need.push_back(side + n);
    auto parts = load_rig_parts(path, need, err);
    if (!parts) return std::nullopt;
    DozerRig& d = *loaded;
    Rig& r = d.rig;
    const Material paint = paint_material();
    auto M = [&](double x, const double (&p)[2]) { return Vec3{x, p[0] - spec.ride, p[1] - spec.z_mid}; };
    auto less = [](Vec3 a, const Vec3& b) { return a.sub(b); };
    auto group = [&](int parent, const Vec3& p) {
        const int n = r.group(parent);
        r.at(n).position = p;
        return n;
    };
    // A part drawn on the machine at rest is moved to its own `origin`; the track's gear is in its own frame already, `y` up.
    auto finish = [&](int parent, Geo g, double y) {
        RepaintOptions o;
        o.hue0 = spec.hue0;
        o.hue1 = spec.hue1;
        o.paint_v = spec.paint_v;
        o.grey_scale = 0.9;
        o.ground_y = -y;
        o.dirt_height = 1.2;
        repaint(g, o);
        g.compute_vertex_normals();
        return r.mesh(parent, std::move(g), paint, true, true);
    };
    auto mesh = [&](int parent, const std::string& name, const Vec3& origin) {
        Geo g = raw_geo(parts->at(name));
        g.translate(-origin.x, -spec.ride - origin.y, -spec.z_mid - origin.z);
        return finish(parent, std::move(g), origin.y + spec.ride);
    };
    const double trunnion[2] = {spec.trunnion[0], spec.trunnion[1]}, pin[2] = {spec.pin[0], spec.pin[1]};
    const Vec3 middle = M(0, pin);
    auto aim = [&](const std::string& part, const std::string& rod, int on, const Vec3& on_at, const Vec3& from, int away, const Vec3& far_at, const Vec3& to) {
        DozerRig::Aim a;
        a.from = group(on, less(from, on_at));
        a.to = group(away, less(to, far_at));
        a.part = group(0, from);
        mesh(a.part, part, from);
        if (!rod.empty()) {
            a.rod = group(0, to);
            mesh(a.rod, rod, to);
        }
        a.d0 = less(to, from).normalize();
        return a;
    };
    // ---- the ripper: its arms, the frame that keeps its attitude, its shanks
    const Vec3 arm = M(0, RIP_ARM), frame = M(0, RIP_FRAME);
    d.ripper_arms = group(0, arm);
    mesh(d.ripper_arms, "ripperArms", arm);
    d.ripper_frame = group(d.ripper_arms, less(frame, arm));
    mesh(d.ripper_frame, "ripperFrame", frame);
    for (int k : {1, 0, -1}) d.ripper_tips.push_back(less(M(k * SHANK_STEP, RIP_TIP), frame));
    // ---- the push arms and the cylinders
    const Vec3 zero{};
    for (const double s : {1.0, -1.0}) {
        const std::string side = s > 0 ? "Left" : "Right";
        const Vec3 foot = M(s * ARM_X, trunnion);
        const auto push = aim(side + "PushArm", "", 0, zero, foot, d.tilt, middle, M(s * ARM_X, pin));
        d.push_arms.push_back(push);
        d.aims.push_back(aim(side + "TiltCylinder", side + "TiltRod", push.part, foot, M(s * ARM_X, TILT_BASE), d.tilt, middle, M(s * ARM_X, TILT_EYE)));
        d.aims.push_back(aim(side + "RipperLiftCylinder", side + "RipperLiftRod", 0, zero, M(s * RIP_LIFT_X, RIP_LIFT_BASE), d.ripper_frame, frame, M(s * RIP_LIFT_X, RIP_LIFT_EYE)));
        d.aims.push_back(aim(side + "RipperTiltCylinder", side + "RipperTiltRod", 0, zero, M(s * RIP_TILT_X, RIP_TILT_BASE), d.ripper_frame, frame, M(s * RIP_TILT_X, RIP_TILT_EYE)));
    }
    // ---- the blade as the earth and the rocks meet it
    const double w = spec.blade_half_w;
    for (size_t k = 0; k + 1 < std::size(FACE); ++k) {
        const double *a = FACE[k], *b = FACE[k + 1];
        for (const auto& v : {std::array{-w, a[0], a[1]}, {w, a[0], a[1]}, {w, b[0], b[1]}, {-w, a[0], a[1]}, {w, b[0], b[1]}, {-w, b[0], b[1]}})
            d.blade_shell.insert(d.blade_shell.end(), v.begin(), v.end());
    }
    auto hull = [&](double xa, const double (&a)[8][2], double xb, const double (&b)[8][2]) {
        std::vector<float> h;
        for (const auto& p : a) h.insert(h.end(), {float(xa), float(p[0]), float(p[1])});
        for (const auto& p : b) h.insert(h.end(), {float(xb), float(p[0]), float(p[1])});
        d.blade_hulls.push_back(std::move(h));
    };
    hull(-spec.wing_from, ROOT, spec.wing_from, ROOT);
    hull(spec.wing_from, ROOT, w + 0.07, END);
    hull(-spec.wing_from, ROOT, -w - 0.07, END);
    // ---- the tracks
    auto wheel = [&](const char* name, double y, double z, double radius) {
        for (int side : {0, 1}) {
            const int o = group(0, Vec3{side == 0 ? TRACK_X : -TRACK_X, y - spec.ride, z - spec.z_mid});
            const int m = finish(o, raw_geo(parts->at(name)), y);
            if (side == 1) r.set_rotation_y(m, 3.141592653589793);  // its outer face outwards
            d.wheels.push_back({o, radius, side});
        }
    };
    for (int k = 0; k < ROLLERS; ++k) wheel("trackRoller", 0.345, -1.62 + 0.54 * k, 0.195);
    wheel("trackFrontIdler", 0.68, 2.35, 0.5);
    wheel("trackRearIdler", 0.68, -2.3, 0.5);
    wheel("trackCarrier", 1.3662, 0.9085, 0.175);
    wheel("trackSprocket", 1.52, -1.22, 13 * PITCH / (2 * 3.141592653589793));  // thirteen links a turn
    auto& c = d.chain;
    c.shoes = SHOES;
    c.half_span = TRACK_X;
    c.loop.push_back(Vec2{BELT[0][1] - spec.z_mid, BELT[0][0] - spec.ride});
    for (size_t k = std::size(BELT); k-- > 0;) c.loop.push_back(Vec2{BELT[k][1] - spec.z_mid, BELT[k][0] - spec.ride});  // the other way round
    c.cum.push_back(0);
    for (size_t k = 1; k < c.loop.size(); ++k) c.cum.push_back(c.cum.back() + std::hypot(c.loop[k].x - c.loop[k - 1].x, c.loop[k].y - c.loop[k - 1].y));
    c.mesh = finish(0, raw_geo(parts->at("trackShoe")), 0.15);
    r.meshes.back().instances.assign(size_t(SHOES) * 2, std::array<float, 16>{});
    d.pose({});
    const double still[2] = {0, 0};
    d.tracks(still);
    r.update_world();
    return loaded;
}

}  // namespace machines
