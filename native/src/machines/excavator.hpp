// The tracked excavator (src/excavator.ts), ported step for step: hydraulic joints that ramp to the
// commanded speed and slow while cutting or loaded, a house collider that swings with the house, crawler
// tracks whose belts grip the soil through Janosi-Hanamoto shear (sub-stepped against a flow-controlled
// travel drive with a holding brake), ground contacts round the idlers and sprockets, the belly ploughing
// loose fill, ruts and spin-outs, the arm's and payload's weight on the chassis, the bucket cutting the
// ground into grains (GranularSim.excavate), bearing on it or on rock, the arm meeting other machines
// (tool_push.hpp), and a kinematic bucket body that follows the bucket. The same doubles in the same order
// as the browser's JavaScript and the same f32 values into Rapier, so a machine worked the same way on the
// same map moves and digs to the same bits (tests/excavator_tests.cpp).
//
// Boulders push back on the bucket through its contact pairs (propReaction: the bucket's collider meets only
// props, particles and debris); stones unearthed by the bucket come through GranularSim.on_native_cut and
// Stones::from_bucket where the world wires them. Not here yet (as in the browser, they come from other
// systems): loads pressed into props and moving decks under the tracks, track prints (drawing). The Walker Mk II is the
// same machine on four sprung track modules (track_modules.hpp), with its arm kept off them. The tracks' random throw of spun-out soil (Math.random in the browser) comes from
// `random`, which tests seed as the reference seeds Math.random.
#pragma once

#include "machines/breaker_rig.hpp"
#include "machines/excavator_rig.hpp"
#include "machines/grapple.hpp"
#include "machines/rock_handler_rig.hpp"
#include "machines/machine.hpp"
#include "machines/tool_push.hpp"
#include "machines/track_modules.hpp"
#include "machines/tracks.hpp"
#include "sim/granular.hpp"
#include "sim/world.hpp"
#include "terrain/js_exp.hpp"
#include "terrain/js_math.hpp"
#include "terrain/js_trig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace machines {

/// What the tracked excavator's body is, where the browser has it fixed for the EX-22: the defaults are those numbers.
struct ExcavatorBuild {
    double drive = 1;  // the suspension, the travel motors, the brakes and the belts' mass, over the EX-22's
    /// How gently the grousers' resistance sets in with slip, over the EX-22's: at a greater weight and height it would
    /// overshoot from one step to the next, and the machine tremble where it stands.
    double grip_ease = 1;
    double frame_mass = 4000, car_mass = 5000, house_mass = 9000, bucket_mass = 1400;  // kg (frame: each track's)
    double frame_r = 0.3;                                                             // the tracks' capsules
    double car_y = 0.23, car_half[2] = {0.18, 1.2};                                   // the car body: middle's height; half height, half length
    double house_half[3] = {1.25, 0.6, 1.5}, house_at[2] = {1.0, -0.4};               // y, z
    double boom_r = 0.32, stick_r = 0.24;                                             // as they meet other machines
    double bucket_scale = 1, full_load = 1.4;                                         // m³ whose weight the arm bears
    double belly_y = -0.05, belly_scale = 1;                                          // the car body's underside, and its length
};

/// ExcavatorSpec: what sets one excavator apart from another.
struct ExcavatorSpec {
    std::string name = "EXCAVATOR", model = "EX-22";
    double mass = 22000, arm_mass = 2600, arm_force = 150000, swing_torque = 70000;
    std::optional<double> bucket_open;  // deg past the stick line
    /// Travel and turning speed (and the ramp and power that reach them) over the browser's: 1 in the parity
    /// tests; the native game's excavator runs at 1.3 (a tuning the player asked for).
    double travel_scale = 1;
    double reverse_scale = 0;  // the same, backing up: 0: as forwards
    /// m/s forwards, in place of what travel_scale makes it (0: that). Backing up it is slower by reverse_scale over travel_scale.
    /// A machine with one also feels what it drives on and up (TravelLoad, track_drag), and is held to its speed downhill.
    double top_speed = 0;
    std::array<double, 2> firm = TravelLoad{}.firm;  // its rolling on firm ground
    /// The game's own: the bucket always comes up out of the ground. The browser slows the boom by how full the bucket is,
    /// counting all the earth over it: deep down that is several bucketfuls, the speed turns negative and the arm sinks when
    /// told up; and whatever stalls the arm holds it down too. And a leaning machine is not thrown over by its arm (arm_forces).
    bool comes_up = false;
    ExcavatorBuild build{};
    struct Reach { double min, max, speed, accel; };  // deg, deg/s, deg/s²
    std::optional<std::array<Reach, 4>> joints{};     // swing (its reach unused), boom, stick, bucket
    std::optional<std::array<double, 3>> start{};     // boom, stick, bucket when new (deg), where not the EX-22's
    /// A hydraulic breaker in the bucket's place (ExcavatorRig::breaker): T starts it, G stops it.
    struct Hammer {
        double blows = 6;      // a second
        double in_soil = 0.35;  // how deep its point goes into firm ground by the arm's weight alone (m)
    };
    std::optional<Hammer> hammer{};
    /// A mount for a grapple in the bucket's place (ExcavatorRig::grapple, grapple.hpp): T closes its jaws, G opens them, B and
    /// N turn it, C changes it for the other one. It hangs straight down as the arm moves, or as U and O tilt it.
    struct Handler {
        double moment = 162000;  // kg m, about the slewing axis: what the arm lifts
        double in_soil = 0.35;   // how deep its points go into firm ground (m)
    };
    std::optional<Handler> handler{};
    bool holds_earth() const { return !hammer && !handler; }
};

namespace excavator_detail {
constexpr double PI = 3.141592653589793, DEG = PI / 180;
constexpr double RIDE_HEIGHT = 0.6, RAY_LEN = 0.95, BUCKET_CAPACITY = 0.9;
constexpr double PUSH_LIMIT = 3.0, CUT_EASE = 7.0, CUT_MIN_SPEED = 0.85, STD_BUCKET = 2.1;
constexpr double SUSP_K = 160000, SUSP_C = 22000;
struct Travel {
    double max_speed = 1.5, turn_speed = 0.72, ramp = 0.72, decel = 2.5, motor_force = 100000, brake_force = 220000,
           stiffness = 600000, hold = 400000, belt_mass = 1800, internal = 0.035, lateral = 1.0, power = 66000;
};
constexpr Travel TRAVEL{};
constexpr double ARC_CONTACTS[3] = {35, 60, 82};
constexpr double ARC_STIFF = 3, ARC_LATERAL = 0.15, SINK_PRESSURE = 80000, SHEAR_SAT = 4;
struct Soil { double c, tan_phi, K, dig; };
constexpr Soil COMPACT{9000, 0.65, 0.035, 0.02}, LOOSE{2500, 0.62, 0.05, 0.06}, ROCK{0, 0.6, 0.01, 0};
}  // namespace excavator_detail

class Excavator : public Machine {
    friend struct ExcavatorProbe;  // tests/excavator_tests.cpp reads the private state the browser's reference writes out

public:
    double swing_speed() const override { return swing.vel; }
    double pull() const { return travel_load_.pull; }  // of its weight, what the tracks pull now
    double top_speed(bool back = false) const {
        const double k = back && spec.reverse_scale > 0 ? spec.reverse_scale : spec.travel_scale;
        return spec.top_speed > 0 ? spec.top_speed * k / spec.travel_scale : excavator_detail::TRAVEL.max_speed * k;
    }
    std::vector<sim::Bucket*> tools() override {
        if (!spec.holds_earth()) return {};
        return {&bucket_h};
    }
    using Terrain = sim::World::Terrain;
    using Grains = sim::GranularSim<Terrain>;
    struct Joint { double angle, vel, min, max, speed, accel; };
    static Joint joint(double angle, double min, double max, double speed_deg, double accel_deg) {
        using excavator_detail::DEG;
        return {angle * DEG, 0, min * DEG, max * DEG, speed_deg * DEG, accel_deg * DEG};
    }

    ExcavatorRig& rig;
    ExcavatorSpec spec;
    Joint swing = joint(0, -1e9, 1e9, 24, 22);
    Joint boom_j = joint(28, -45, 62, 18, 36);
    Joint stick_j = joint(-118, -160, -32, 24, 45);
    Joint bucket_j = joint(-110, -175, 12, 40, 80);
    sim::Bucket& bucket_h;
    double moved = 0;  // m³ dug
    bool cutting = false;
    double relief = 0;
    /// What held the arm this step: 1 rock or firm ground, 2 boulders and props, 4 another machine, 8 more earth than it can shove.
    int stalled_by = 0;
    Vec3 reaction{};  // the last the arm pushed its machine with (N)
    std::array<double, 2> belt_travel{0, 0}, belt{0, 0}, slip{0, 0};
    double total_mass = 0;
    /// Math.random for the soil a spinning track throws (tests seed it as the reference does).
    std::function<double()> random;
    DirtBody bucket_body = DIRT_NONE;
    DirtCollider bucket_collider = DIRT_NONE, house_collider = DIRT_NONE;
    /// The breaker: running, and what its blows do to what the chisel stands on (scenery::Breaking), from its point, which
    /// way it points; true when it struck something hard. `blows` counts them, `striking` is above 0 while it works on rock.
    bool hammering = false;
    std::function<bool(const Vec3& point, const Vec3& way)> on_blow;
    int blows = 0;
    double striking = 0;
    /// The rock handler's grapple, and whether what it holds is more than the arm lifts out there.
    std::optional<Grip> grip;
    bool overload = false;
    /// kg the arm lifts with its grapple where it is now.
    double lift_capacity() const {
        if (!grip) return 0;
        const Vec3 at = world_pos(rig.bucket);
        return three::jmin(grip->kind().most, spec.handler->moment / three::jmax(2, js::hypot({at.x - pose_[0], at.z - pose_[2]})));
    }
    /// The other grapple, when this one is empty.
    bool swap_grapple() {
        if (!grip || !grip->swap()) return false;
        spec.build.bucket_mass = grip->kind().mass;
        push_shapes_.clear();
        return true;
    }
    /// The Walker Mk II's four track modules, each on its own springs (none on two plain tracks).
    std::optional<TrackModules> modules;

    Excavator(sim::World& world, ExcavatorRig& r, double x, double z, double yaw = 0, ExcavatorSpec s = {})
        : Excavator(world, r, nullptr, x, z, yaw, std::move(s)) {}
    /// The Walker Mk II: four sprung track modules in place of the two tracks (track_modules.hpp).
    Excavator(sim::World& world, WalkerRig& w, double x, double z, double yaw, ExcavatorSpec s)
        : Excavator(world, w.arm, &w, x, z, yaw, std::move(s)) {}

private:
    Excavator(sim::World& world, ExcavatorRig& r, WalkerRig* walker, double x, double z, double yaw, ExcavatorSpec s)
        : rig(r), spec(std::move(s)), bucket_h(attach(world.grains(), r)), walker_(walker), world_(world), phys_(world.physics()),
          terrain_(world.terrain()), grains_(world.grains()) {
        using namespace excavator_detail;
        const ExcavatorBuild& B = spec.build;
        travel_load_.firm = spec.firm;
        random = [rng = sim::grain::Rng(0x5eed)]() mutable { return rng(); };
        tip_local_ = r.tip_local;
        mouth_local_ = r.mouth_local;
        opening_local_ = r.opening_local;
        opening_local_.normalize();
        const double y = terrain_.height_at(x, z) + (walker ? walker2::GROUND + 0.1 : RIDE_HEIGHT + 0.3);
        Quat q;
        q.set_from_axis_angle(Vec3{0, 1, 0}, yaw);
        DirtBodyDesc d{DIRT_BODY_DYNAMIC, {float(x), float(y), float(z)}, {float(q.x), float(q.y), float(q.z), float(q.w)},
                       {0, 0, 0}, {0, 0, 0}, 0.05f, 0.6f, 0, 0};
        body = must(phys_.add_body(d));
        if (walker) {
            // The chassis low between the modules, and the house over it, its counterweight at the chassis's height in the
            // mass (B.house_mass is the lighter part above): the machine stands on its tracks as heavy plant does.
            DirtColliderDesc fr{DIRT_SHAPE_ROUND_CUBOID, {float(B.car_half[0]), 0.38f, float(B.car_half[1])}, {0, float(B.car_y), 0},
                                {0, 0, 0, 1}, 1, 0.3f, 0, DIRT_MASS_GIVEN, float(B.car_mass), 1, groups::vehicle, nullptr, 0, 0.1f};
            must(phys_.add_collider(body, fr));
            house_off_ = Vec3{-0.45, B.house_at[0], B.house_at[1]};
            DirtColliderDesc hc{DIRT_SHAPE_CUBOID, {float(B.house_half[0]), float(B.house_half[1]), float(B.house_half[2])},
                                {float(house_off_.x), float(house_off_.y), float(house_off_.z)}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN,
                                float(B.house_mass), 1, groups::vehicle, nullptr, 0, 0};
            house_collider = must(phys_.add_collider(body, hc));
            modules.emplace(phys_, terrain_, body, *walker, spec.mass + spec.arm_mass + B.bucket_mass, B.frame_mass);
            tip_base_ = walker2::GAUGE;
            car_w_ = B.car_half[0] + 0.1;
        }
        const double half_span = r.half_span, shoe_w = r.shoe_width;
        half_span_ = half_span;
        const auto idl = r.idler, spr = r.sprocket;
        if (!walker) {
        tip_base_ = half_span + shoe_w / 2;
        const double frame_r = B.frame_r, frame_y = -RIDE_HEIGHT + 0.36 + frame_r;
        const double frame_half = (idl.z - spr.z) / 2 - 0.25, frame_z = (idl.z + spr.z) / 2;
        const float s2 = float(0.7071067811865476);
        for (double side : {-1.0, 1.0}) {
            DirtColliderDesc c{DIRT_SHAPE_CAPSULE, {float(frame_half), float(frame_r), 0}, {float(side * half_span), float(frame_y), float(frame_z)},
                               {s2, 0, 0, s2}, 1, 0.05f, 0, DIRT_MASS_GIVEN, float(B.frame_mass), 1, groups::vehicle, nullptr, 0, 0};
            must(phys_.add_collider(body, c));
        }
        car_w_ = three::jmax(0.5, half_span - shoe_w / 2 - 0.08);
        DirtColliderDesc cb{DIRT_SHAPE_ROUND_CUBOID, {float(car_w_ - 0.1), float(B.car_half[0]), float(B.car_half[1])}, {0, float(B.car_y), 0}, {0, 0, 0, 1}, 1, 0.3f, 0,
                            DIRT_MASS_GIVEN, float(B.car_mass), 1, groups::vehicle, nullptr, 0, 0.1f};
        must(phys_.add_collider(body, cb));
        house_off_ = Vec3{0, B.house_at[0], B.house_at[1]};
        DirtColliderDesc hc{DIRT_SHAPE_CUBOID, {float(B.house_half[0]), float(B.house_half[1]), float(B.house_half[2])},
                            {0, float(house_off_.y), float(house_off_.z)}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN, float(B.house_mass), 1,
                            groups::vehicle, nullptr, 0, 0};
        house_collider = must(phys_.add_collider(body, hc));
        }
        total_mass = spec.mass;
        // The kinematic bucket: a ball behind the cavity first, then the bucket's whole shell.
        DirtBodyDesc kd{DIRT_BODY_KINEMATIC_POSITION, {0, 0, 0}, {0, 0, 0, 1}, {0, 0, 0}, {0, 0, 0}, 0, 0, 0, 1};
        bucket_body = must(phys_.add_body(kd));
        const double ks = B.bucket_scale;
        Vec3 back = mouth_local_;
        back.add_scaled(opening_local_, -0.4 * ks);
        DirtColliderDesc ball{DIRT_SHAPE_BALL, {float(0.38 * ks), 0, 0}, {float(back.x), float(back.y), float(back.z)}, {0, 0, 0, 1}, 1, 0.5f, 0,
                              DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool, nullptr, 0, 0};
        bucket_collider = must(phys_.add_collider(bucket_body, ball));
        // Track contacts: under each roller, idler and sprocket, then round the idlers' fronts and the sprockets' backs.
        const std::vector<Vec3> none;
        const auto& pts = walker ? none : r.contacts;
        if (!pts.empty()) {
            double lo = std::numeric_limits<double>::infinity(), hi = -lo;
            for (const auto& p : pts) { lo = three::jmin(lo, p.z); hi = three::jmax(hi, p.z); }
            seg_len_ = (hi - lo) / (double(pts.size()) / 2 - 1);
        }
        shoe_width_ = shoe_w;
        for (const auto& p : pts) contacts_.push_back({Vec3{p.x, 0, p.z}, Vec3{0, -1, 0}, Vec3{0, 0, 1}, true, p.x > 0 ? 1 : -1, 0, 0, std::nullopt, 0});
        constexpr double SIDES[2] = {-1.0, 1.0};
        for (const double side : std::span(SIDES, walker ? 0 : 2))
            for (int wi = 0; wi < 2; ++wi) {
                const auto& w = wi == 0 ? idl : spr;
                const double front = wi == 0 ? 1 : -1;
                for (double deg : ARC_CONTACTS) {
                    const double a = (deg * PI) / 180;
                    const Vec3 dir{0, -js::cos(a), front * js::sin(a)};
                    Vec3 surf{side * half_span, w.y, w.z};
                    surf.add_scaled(dir, w.r + 0.05);
                    const Vec3 tan{0, front * js::sin(a), js::cos(a)};
                    surf.add_scaled(dir, -RIDE_HEIGHT);
                    contacts_.push_back({surf, dir, tan, false, int(side), 0, 0, std::nullopt, 0});
                }
            }
        dig_scale_ = three::jmax(1, bucket_capacity() / STD_BUCKET);
        if (spec.joints) {
            Joint* all[4] = {&swing, &boom_j, &stick_j, &bucket_j};
            for (size_t k = 0; k < 4; ++k) {
                const auto& r = (*spec.joints)[k];
                const double at = all[k]->angle / DEG;
                *all[k] = k == 0 ? joint(at, -1e9, 1e9, r.speed, r.accel) : joint(at, r.min, r.max, r.speed, r.accel);
            }
        }
        if (spec.start) {
            Joint* arm[3] = {&boom_j, &stick_j, &bucket_j};
            for (size_t k = 0; k < 3; ++k) arm[k]->angle = (*spec.start)[k] * DEG;
        }
        if (spec.bucket_open) bucket_j.max = *spec.bucket_open * DEG;
        // Boulders and logs meet the bucket's whole shell, not just a ball at its back.
        const auto hull = spec.hammer ? breaker_hull() : spec.handler ? r.grapple->tool().housing[0] : bucket_h.hull_points();
        if (!hull.empty()) {
            must(phys_.remove_collider(bucket_collider, false));
            DirtColliderDesc hd{DIRT_SHAPE_CONVEX_HULL, {}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_FROM_DENSITY, 0, 1, groups::tool,
                                hull.data(), uint32_t(hull.size() / 3), 0};
            bucket_collider = must(phys_.add_collider(bucket_body, hd));
        }
        if (spec.handler) {
            // (The one hull is only for the arm's queries against other machines.)
            must(phys_.set_collider_groups(bucket_collider, groups::g(groups::TOOL, 0)));
            grip.emplace(phys_, rig, body, bucket_body);
            spec.build.bucket_mass = grip->kind().mass;
        }
        must(read_body());
        sync_visual();
        prev_tip_ = tip_world();
        prev_tip_.apply_matrix4(root.inverse());
    }

public:
    Rig& model() override { return walker_ ? walker_->rig() : rig.rig; }
    std::array<double, 3> translation() const override { return {pose_[0], pose_[1], pose_[2]}; }
    Quat rotation() const { return Quat{pose_[3], pose_[4], pose_[5], pose_[6]}; }
    double speed() const override { return js::hypot({vel_[0], vel_[2]}); }
    double load() const { return bucket_h.load; }
    double bucket_capacity() const { return bucket_h.volume() != 0 ? bucket_h.volume() : excavator_detail::BUCKET_CAPACITY; }
    double cut_resist() const { return cut_resist_; }
    const ToolPush* push() const { return push_ ? &*push_ : nullptr; }

    void step(double dt, const Input& given) override {
        using namespace excavator_detail;
        must(read_body());
        Input in = given;
        if (grip) handle(in);
        const double load_frac = spec.comes_up ? three::jmin(1, load() / bucket_capacity()) : load() / bucket_capacity();
        relief = three::jmax(0, relief - dt);
        const double resist = cut_resist_;
        std::array<double, 4> saved{swing.angle, boom_j.angle, stick_j.angle, bucket_j.angle};
        drive_joint(swing, in.swing, dt, 1);
        drive_joint(boom_j, in.boom, dt, resist * (in.boom > 0 ? 1 - 0.3 * load_frac : 1));
        drive_joint(stick_j, in.stick, dt, resist);
        if (grip) hang(dt, in.bucket);
        else drive_joint(bucket_j, in.bucket, dt, resist);
        if (walker_) keep_arm_clear(saved);
        // The house's collider follows the swing.
        Quat sq;
        sq.set_from_axis_angle(Vec3{0, 1, 0}, swing.angle);
        Vec3 off{house_off_.x, 0, house_off_.z};
        off.apply_quaternion(sq);
        const float t[3] = {float(off.x), float(house_off_.y), float(off.z)}, rq[4] = {float(sq.x), float(sq.y), float(sq.z), float(sq.w)};
        must(phys_.set_collider_local(house_collider, t, rq));
        sync_visual();
        if (modules) ride_modules(dt, in);
        else tracks(dt, in);
        arm_forces(dt);
        rising_ = spec.comes_up && in.boom > 0.05;
        const bool prop_stall = prop_reaction(dt);
        const bool machine_stall = machine_reaction(dt);
        rising_ = rising_ && !machine_stall;
        if (rising_) saved[1] = boom_j.angle;  // whatever stops the other joints, the boom goes up
        const bool ground_stall = spec.hammer ? pick(dt, in) : grip ? touch_down(dt) : dig(dt, saved);
        stalled_by = (ground_stall ? 1 : 0) | (prop_stall ? 2 : 0) | (machine_stall ? 4 : 0) | (bearing_ >= 1 ? 8 : 0);
        if (ground_stall || prop_stall || machine_stall) {
            // Hydraulic stall: the arm stops rather than driving through what it cannot cut.
            const double up = boom_j.vel;
            restore(saved, 0.3);
            if (rising_) boom_j.vel = up;
            relief = 0.15;
        }
        if (grip) {
            const int had = grip->grips;
            grip->step(dt, in.aux1, in.aux2);
            if (grip->grips != had) push_shapes_.clear();
            moved = grip->carried;
        }
        // The kinematic bucket follows the bucket.
        const Mat4& bw = rig.rig.at(rig.tool_node()).world;
        Vec3 p, sc;
        Quat bq;
        bw.decompose(p, bq, sc);
        const float next[7] = {float(bw.e[12]), float(bw.e[13]), float(bw.e[14]), float(bq.x), float(bq.y), float(bq.z), float(bq.w)};
        must(phys_.set_next_kinematic(std::span(&bucket_body, 1), next));
        bucket_h.world = bw;  // the grains step next, with the bucket where it is now
    }

    void update_visual() override {
        must(read_body());
        sync_visual();
        if (modules) modules->pose();
        if (rig.breaker) pose_breaker();
        rig.update();
        if (!modules) rig.tracks(belt_travel[0], belt_travel[1]);
        rig.rig.update_world(&root);
    }

    /// The game's: boulders and pieces of rock lie in the bucket (hollow_bucket).
    void hollow() {
        if (spec.holds_earth()) bucket_plates_ = hollow_bucket(phys_, bucket_body, bucket_h, bucket_collider);
        push_shapes_.clear();
    }

    /// resetContacts: forget the track contacts' history and the drive (after a teleport or reset).
    void reset_contacts() {
        for (auto& c : contacts_) { c.prev.reset(); c.jl = 0; c.jt = 0; }
        belt = {0, 0}; belt_cmd_ = {0, 0}; belt_hold_ = {0, 0};
        if (grip) grip->release();
        if (modules) modules->reset();
        travel_load_.pull = 0;
    }

    void state(StateIo& io) override {
        for (Joint* k : {&swing, &boom_j, &stick_j, &bucket_j}) io(k->angle, k->vel);
        if (spec.hammer) io(hammering);
        if (grip) {
            int on = rig.grapple->on;
            io(on, rig.grapple->turn, rig.grapple->open, tilt_, grip->holding);
            if (io.loading) {
                if (!grip->held.empty()) { const bool again = grip->holding; grip->release(); grip->holding = again; }
                grip->put_on(on == 1 ? 1 : 0);
                spec.build.bucket_mass = grip->kind().mass;
                push_shapes_.clear();
            }
            io.tally(grip->carried);
        }
        io.tally(moved);
    }
    void let_go() override { if (grip) grip->release(); }
    void restored() override {
        must(read_body());
        if (modules) modules->reset();
        travel_load_.pull = 0;
        update_visual();
        bucket_h.world = rig.rig.at(rig.tool_node()).world;
        place_tool(phys_, bucket_body, bucket_h.world);
        prev_tip_ = tip_world();
        prev_tip_.apply_matrix4(root.inverse());
    }

    /// Debug/tests: how often the arm was held off the tracks and the chassis.
    int arm_held = 0;

    /// World-space direction the bucket's open face points (debug/tests).
    Vec3 opening_dir() const {
        Vec3 p, s;
        Quat q;
        rig.rig.at(rig.bucket).world.decompose(p, q, s);
        Vec3 o = opening_local_;
        return o.apply_quaternion(q);
    }
    Vec3 bucket_pos() const {
        const auto& e = rig.rig.at(rig.bucket).world.e;
        return {e[12], e[13], e[14]};
    }

private:
    struct Contact {
        Vec3 local, dir, tan;
        bool bottom;
        int side;
        double jl = 0, jt = 0;
        std::optional<Vec3> prev;
        double n = 0;
    };

    template <class T>
    static T must(dirt::Result<T> r) {
        if (!r) throw std::runtime_error("excavator: " + r.error().message);
        if constexpr (!std::is_void_v<T>) return std::move(*r);
    }

    /// The bucket as the grains see it: its triangles in its own frame, at the rig's loaded pose with the
    /// root group where it starts (BucketShape runs before the machine's first syncVisual).
    static sim::Bucket& attach(Grains& grains, ExcavatorRig& r) {
        const Mat4 id;
        r.rig.update_world(&id);
        if (r.breaker || r.grapple) return grains.attach_bucket(r.rig.at(r.bucket).world, {});  // a tool that holds no earth
        if (!r.bucket_shell.empty()) return grains.attach_bucket(r.rig.at(r.bucket).world, r.bucket_shell, false, true);
        Mat4 inv = r.rig.at(r.bucket).world;
        inv.invert();
        std::vector<double> tris;
        std::vector<int> stack{r.bucket};
        while (!stack.empty()) {
            const int i = stack.back();
            stack.pop_back();
            const Node& n = r.rig.at(i);
            if (n.mesh >= 0 && r.rig.meshes[size_t(n.mesh)].instances.empty()) {
                Mat4 m;
                m.multiply_matrices(inv, n.world);
                const auto& pos = r.rig.meshes[size_t(n.mesh)].geo.position;
                for (size_t k = 0; k + 3 <= pos.size(); k += 3) {
                    Vec3 v{pos[k], pos[k + 1], pos[k + 2]};
                    v.apply_matrix4(m);
                    tris.insert(tris.end(), {v.x, v.y, v.z});
                }
            }
            for (size_t c = n.children.size(); c-- > 0;) stack.push_back(n.children[c]);
        }
        return grains.attach_bucket(r.rig.at(r.bucket).world, tris);
    }

    dirt::Result<> read_body() {
        float p[7];
        if (auto r = phys_.read_poses(std::span(&body, 1), p); !r) return r;
        for (int k = 0; k < 7; ++k) pose_[k] = p[k];
        float v[6];
        if (auto r = phys_.read_velocities(std::span(&body, 1), v); !r) return r;
        for (int k = 0; k < 6; ++k) vel_[k] = v[k];
        return {};
    }
    Vec3 world_com() {
        float c[3];
        must(phys_.read_world_com(std::span(&body, 1), c));
        return {c[0], c[1], c[2]};
    }

    /// syncVisual and root.updateMatrixWorld(true): the root from the body, the joints, every world matrix.
    void sync_visual() {
        root.compose(Vec3{pose_[0], pose_[1], pose_[2]}, rotation(), Vec3{1, 1, 1});
        Rig& g = rig.rig;
        g.set_rotation_y(rig.house, swing.angle);
        g.set_rotation_x(rig.boom, -(boom_j.angle - rig.rest_boom));
        g.set_rotation_x(rig.stick, -(stick_j.angle - rig.rest_stick));
        g.set_rotation_x(rig.bucket, -(bucket_j.angle - rig.rest_bucket));
        rig.pose_grapple();
        g.update_world(&root);
    }
    /// The joints back to `saved`, their speeds cut, the pose redrawn and the tip's last place reset.
    void restore(const std::array<double, 4>& saved, double keep) {
        swing.angle = saved[0]; boom_j.angle = saved[1]; stick_j.angle = saved[2]; bucket_j.angle = saved[3];
        for (Joint* j : {&swing, &boom_j, &stick_j, &bucket_j}) j->vel *= keep;
        sync_visual();
        prev_tip_ = tip_world();
        prev_tip_.apply_matrix4(root.inverse());
    }
    Vec3 tip_world() const {
        Vec3 v = tip_local_;
        return v.apply_matrix4(rig.rig.at(rig.bucket).world);
    }
    Vec3 world_pos(int node) const {
        const auto& e = rig.rig.at(node).world.e;
        return {e[12], e[13], e[14]};
    }

    /// keepArmClear: nothing of the arm meets the machine's own solids, so a joint whose motion would push the stick or bucket
    /// further into a track module or the chassis stops, while motions that keep clear or back out go on. `saved`: the angles before this step's motion.
    void keep_arm_clear(const std::array<double, 4>& saved) {
        std::array<Joint*, 4> joints{&swing, &boom_j, &stick_j, &bucket_j};
        std::array<double, 4> now;
        for (int i = 0; i < 4; ++i) now[size_t(i)] = joints[size_t(i)]->angle;
        auto pose = [&](const std::array<double, 4>& a) {
            for (int i = 0; i < 4; ++i) joints[size_t(i)]->angle = a[size_t(i)];
            sync_visual();
        };
        pose(saved);
        const double before = arm_in_self();
        pose(now);
        if (arm_in_self() <= before + 1e-4) return;
        std::array<double, 4> ok = saved;
        for (int i = 0; i < 4; ++i) {
            if (now[size_t(i)] == saved[size_t(i)]) continue;
            std::array<double, 4> a = saved;
            a[size_t(i)] = now[size_t(i)];
            pose(a);
            if (arm_in_self() <= before + 1e-4) ok[size_t(i)] = now[size_t(i)];
        }
        pose(ok);
        if (arm_in_self() > before + 1e-4) pose(saved);
        for (int i = 0; i < 4; ++i)
            if (joints[size_t(i)]->angle != now[size_t(i)]) joints[size_t(i)]->vel = 0;
        arm_held++;
    }
    /// How deep the arm's probe points are inside the modules and the chassis (summed over the balls that fill them, m).
    double arm_in_self() const {
        constexpr double MARGIN = 0.06;
        const Rig& g = walker_->arm.rig;
        double pen = 0;
        for (const auto& pr : walker_->arm_probes) {
            const Mat4& pw = g.nodes[size_t(pr.obj)].world;
            Vec3 pc = pr.centre;
            pc.apply_matrix4(pw);
            for (const auto& h : walker_->hulls) {
                const Mat4& hw = g.nodes[size_t(h.obj)].world;
                Vec3 hc = h.centre;
                hc.apply_matrix4(hw);
                if (hc.distance_to(pc) > h.radius + pr.radius + MARGIN) continue;
                Mat4 m;
                m.multiply_matrices(hw.inverse(), pw);
                for (const auto& q : pr.pts) {
                    Vec3 p = q;
                    p.apply_matrix4(m);
                    if (p.distance_to(h.centre) > h.radius + MARGIN) continue;
                    for (const auto& [c, r] : h.spheres) {
                        const double e = r + MARGIN - p.distance_to(c);
                        if (e > 0) pen += e;
                    }
                }
            }
        }
        return pen;
    }

    void drive_joint(Joint& j, double cmd, double dt, double factor) {
        const double target = three::clamp(cmd, -1, 1) * j.speed * factor;
        const double dv = three::clamp(target - j.vel, -j.accel * dt, j.accel * dt);
        j.vel += dv;
        j.angle += j.vel * dt;
        if (j.angle < j.min) { j.angle = j.min; j.vel = 0; if (cmd < -0.3) relief = 0.1; }
        if (j.angle > j.max) { j.angle = j.max; j.vel = 0; if (cmd > 0.3) relief = 0.1; }
    }

    /// The flat index of a world point's nearest vertex, or none where JavaScript's typed array has none
    /// (`tr.loose[i] ?? 0`: an index past either end reads 0).
    std::optional<size_t> cell_of(double x, double z) const {
        const double ix = js::round(Terrain::to_grid(x)), iz = js::round(Terrain::to_grid(z));
        const double i = iz * double(Terrain::V) + ix;
        if (!(i >= 0 && i < double(Terrain::V) * double(Terrain::V))) return std::nullopt;
        return size_t(i);
    }

    struct Ground { excavator_detail::Soil s; double loose; };
    /// groundAt: the soil under a track contact.
    Ground ground_at(const Vec3& p) const {
        using namespace excavator_detail;
        const auto i = cell_of(p.x, p.z);
        const double loose = i ? double(terrain_.loose(*i)) : 0, soil = i ? double(terrain_.soil(*i)) : 0;
        if (loose + soil < 0.03) return {ROCK, loose};
        if (loose > 0.12) return {LOOSE, loose};
        return {COMPACT, loose};
    }

    /// All of it (the body's mass is without the arm's and the bucket's, which arm_forces puts on it).
    double weight() { return (must(phys_.read_mass_props(body))[0] + spec.arm_mass + spec.build.bucket_mass) * 9.81; }
    double drag_at(const Vec3& p) const {
        const auto i = cell_of(p.x, p.z);
        return i ? track_drag(terrain_.loose(*i), terrain_.soil(*i), world_.depth_at(p.x, p.z)) : 0;
    }
    TravelLoad travel_load_;

    void ride_modules(double dt, const Input& in);
    void tracks(double dt, const Input& in);
    void belly(const Vec3& pos, const Quat& rot, const Vec3& fwd, const Vec3& right, const Vec3& up);
    void work_ground(const Vec3& p, const Ground& g, double slip_speed, double slip_dir, const Vec3& fwd, const Vec3& right,
                     double normal, double area, double dt);
    void arm_forces(double dt);
    bool arm_reaction(Vec3 force, const Vec3& at, double dt);
    double liftable();
    bool prop_reaction(double dt);
    bool machine_reaction(double dt);
    bool dig(double dt, const std::array<double, 4>& saved);
    bool pick(double dt, const Input& in);
    void handle(Input& in);
    void hang(double dt, double cmd);
    bool touch_down(double dt);
    /// The breaker as boulders and logs meet it: its housing, and the chisel down to its point.
    static std::vector<float> breaker_hull() {
        std::vector<float> o;
        for (const auto& [y, r] : {std::pair{0.05, 0.24}, {-0.5, 0.28}, {rock_breaker::HOUSING_END, 0.26}, {rock_breaker::POINT + 0.12, 0.07}, {rock_breaker::POINT, 0.03}})
            for (double x : {-r, r})
                for (double z : {-r, r}) o.insert(o.end(), {float(x), float(y), float(z)});
        return o;
    }
    /// The chisel in its stroke (drawn up by the piston, struck down), and the hoses kicking with the oil.
    void pose_breaker() {
        ExcavatorRig::Breaker& b = *rig.breaker;
        const double f = beat_ - std::floor(beat_);
        b.up = f < 0.7 ? f / 0.7 : (1 - f) / 0.3;
        if (!hammering && beat_ == 0) b.up = 0;
        const double k = hammering ? 0.012 : 0;
        if (rig.hoses) rig.hoses->throb = {k * js::sin(beat_ * 2 * excavator_detail::PI), -k * js::sin(beat_ * 2 * excavator_detail::PI + 0.6)};
    }

    WalkerRig* walker_ = nullptr;
    Vec3 house_off_{0, 1.0, -0.4};
    sim::World& world_;
    dirt::Physics& phys_;
    Terrain& terrain_;
    Grains& grains_;
    Vec3 tip_local_, mouth_local_, opening_local_;
    double half_span_ = 1.15, tip_base_ = 1.45, car_w_ = 0.9, shoe_width_ = 0.6, seg_len_ = 0.4, dig_scale_ = 1, cut_resist_ = 1, prev_pen_ = 0, bearing_ = 0;
    std::array<double, 2> belt_cmd_{0, 0}, belt_target_{0, 0}, pl_{0, 0}, belt_hold_{0, 0};
    std::vector<Contact> contacts_;
    Vec3 prev_tip_;
    bool rising_ = false;
    double tilt_ = -excavator_detail::PI / 2;  // the way the grapple hangs (rad from level ahead)
    bool swap_prev_ = false, raise_ = false;
    double beat_ = 0;  // the hammer's stroke: whole numbers are blows
    double pose_[7] = {0, 0, 0, 0, 0, 0, 1};
    double vel_[6] = {0, 0, 0, 0, 0, 0};
    std::optional<ToolPush> push_;
    std::vector<PushShape> push_shapes_;
    std::vector<DirtCollider> bucket_plates_;  // hollow()
};

/// The Walker Mk II over its four modules: what the suspension bears, then the four belts, each with its own motor and its own
/// soil under it (the same drive and shear as tracks(), a module taken whole), the two on a side given one speed to run at.
inline void Excavator::ride_modules(double dt, const Input& in) {
    using namespace excavator_detail;
    using M = TrackModules;
    const double travel_k = in.throttle < 0 && spec.reverse_scale > 0 ? spec.reverse_scale : spec.travel_scale;
    const auto& target = belt_targets(spec.top_speed > 0 ? travel_load_.limited(in) : in, top_speed(in.throttle < 0), TRAVEL.turn_speed * travel_k, belt_target_);
    const bool travelling = std::fabs(in.throttle) > 0.02 || std::fabs(in.steer) > 0.02;
    ramp_belts(target, belt_cmd_, belt, TRAVEL.ramp * travel_k, TRAVEL.decel, dt);
    const Vec3 pos{pose_[0], pose_[1], pose_[2]};
    const Quat rot = rotation();
    Vec3 up{0, 1, 0}, fwd{0, 0, 1}, right{-1, 0, 0};
    for (Vec3* v : {&up, &fwd, &right}) v->apply_quaternion(rot);
    // The body's speed at its origin (Rapier gives its centre of mass's).
    const Vec3 com = world_com(), turning{vel_[3], vel_[4], vel_[5]};
    Vec3 lin{vel_[0], vel_[1], vel_[2]}, arm = pos, spin;
    arm.sub(com);
    lin.add(spin.cross_vectors(turning, arm));
    modules->feel(dt, pos, rot, lin, turning);
    modules->move_solids();

    const double drive = spec.build.drive;
    constexpr int SUB = 8;
    const double h = dt / SUB;
    std::array<double, 2> sums{0, 0};
    double motors = 0;
    std::vector<DirtBody> ib;
    std::vector<float> imp;
    Bearing b;
    for (size_t k = 0; k < 4; ++k) {
        M::Module& m = modules->modules[k];
        const size_t si = m.side > 0 ? 0 : 1;
        Vec3 v = m.pin;
        v.sub(pos);
        v = spin.cross_vectors(turning, v).add(lin);
        if (m.prop != DIRT_NONE) v.sub(surface_vel(phys_, m.prop, m.pin));
        const double vf = v.dot(m.along), vl = v.dot(right);
        // The soil under it, over the stations that touch.
        double cohesion = 0, tan_phi = 0, K = 0, drag = 0;
        int on = 0;
        std::array<Ground, M::STATIONS> soils;
        for (size_t i = 0; i < size_t(M::STATIONS); ++i) {
            if (!m.st[i].on) continue;
            soils[i] = ground_at(m.st[i].point);
            if (i < size_t(M::BOTTOM)) cohesion += soils[i].s.c;
            tan_phi += soils[i].s.tan_phi;
            K += soils[i].s.K;
            if (spec.top_speed > 0 && m.prop == DIRT_NONE) drag += drag_at(m.st[i].point);
            ++on;
        }
        if (on > 0) drag /= on;
        const double area = shoe_width_ * M::SEG;
        const bool bears = m.load > 0 && on > 0;
        const double fmax = bears ? cohesion * area + m.load * tan_phi / on : 0;
        if (bears) K /= on;
        double fl = 0, ft = 0;
        if (!bears) m.jl = m.jt = 0;
        for (int sub = 0; sub < SUB; ++sub) {
            double pull = 0;
            if (bears) {
                const double slip_l = m.belt - vf, slip_t = -vl;
                m.jl += slip_l * h;
                m.jt += slip_t * h;
                double s = js::hypot({m.jl, m.jt}) / K;
                if (s > SHEAR_SAT) {
                    m.jl *= SHEAR_SAT / s;
                    m.jt *= SHEAR_SAT / s;
                    s = SHEAR_SAT;
                }
                double l = 0, t = 0;
                if (s > 1e-9) {
                    const double mag = fmax * (1 - js::exp(-s)), cd = 0.1 * fmax / K;
                    l = mag * (m.jl / K) / s + (s < SHEAR_SAT ? cd * slip_l : 0);
                    t = mag * (m.jt / K) / s + (s < SHEAR_SAT ? cd * slip_t : 0);
                    const double lim = js::hypot({l, t}) / fmax;
                    if (lim > 1) { l /= lim; t /= lim; }
                }
                plough(m.load, slip_l / spec.build.grip_ease, slip_t / spec.build.grip_ease, pl_);
                pull = l + pl_[0];
                fl += pull / SUB;
                ft += (t + pl_[1]) / SUB;
            }
            // (Run away with downhill, the motor holds the belt back as its brake does: its power has no say in that.)
            const double e = belt_cmd_[si] - m.belt;
            const bool drives = travelling && e * m.belt >= -0.02;
            const double f_max = drives ? three::jmin(TRAVEL.motor_force * drive, TRAVEL.power * drive * travel_k / three::jmax(std::fabs(m.belt), 0.4)) : TRAVEL.brake_force * drive;
            m.held = three::clamp(m.held + e * h, -f_max / (TRAVEL.hold * drive), f_max / (TRAVEL.hold * drive));
            const double motor = three::clamp(TRAVEL.stiffness * drive * e + TRAVEL.hold * drive * m.held, -f_max, f_max);
            const double internal = (TRAVEL.internal + drag) * m.load * js::tanh(m.belt / 0.05);
            motors += motor / SUB;
            m.belt += ((motor - internal - pull) / (TRAVEL.belt_mass * drive)) * h;
        }
        m.travel += m.belt * dt;
        sums[si] += m.belt / 2;
        if (!bears) continue;
        Vec3 f = m.up;
        f.multiply_scalar(m.load).add_scaled(m.along, fl).add_scaled(right, ft).add_scaled(fwd, m.wall).multiply_scalar(dt);
        ib.push_back(body);
        for (double c : {f.x, f.y, f.z, m.pin.x, m.pin.y, m.pin.z}) imp.push_back(float(c));
        b.add(phys_, m.load * up.dot(m.up), 0.72, m.prop, m.pin);
        // The belts work the ground.
        if (m.prop != DIRT_NONE) continue;
        double px = 0, pz = 0;
        int n = 0;
        const double each = m.load / three::jmax(1, m.touching);
        for (size_t i = 0; i < size_t(M::BOTTOM); ++i) {
            const auto& s = m.st[i];
            if (!s.on) continue;
            if (std::fabs(vf) > 0.05 || std::fabs(m.belt) > 0.05) {
                terrain_.trample(s.point.x, s.point.z);
                px += s.point.x;
                pz += s.point.z;
                ++n;
                if (soils[i].loose <= 0.06) rut_ground(terrain_, s.point, m.along, shoe_width_, M::SEG, each, dt);
            }
            work_ground(s.point, soils[i], std::fabs(m.belt - vf), m.belt - vf, fwd, right, each, area, dt);
        }
        if (n) track_print(terrain_, traces, track_key(body, int(k)), px / n, pz / n, shoe_width_);
    }
    belt = sums;
    if (spec.top_speed > 0) travel_load_.feel(motors, weight(), dt);
    for (size_t s = 0; s < 2; ++s) belt_travel[s] += belt[s] * dt;
    if (!ib.empty()) must(phys_.apply_impulses(ib, imp, true));
    if (planted && b.load > 0) {
        Stance g;
        g.up = up;
        g.fwd = fwd;
        g.right = right;
        g.axle = pos;
        g.mass = must(phys_.read_mass_props(body))[0];
        g.tracks = true;
        g.turn = 0.6 * (belt[1] - belt[0]) / (2 * half_span_);  // (they scrub round, as any tracks)
        g.turn_accel = 1.5;
        g.settle = 3;  // the springs may be seen to work
        g.parked = !travelling && std::fabs(belt[0]) + std::fabs(belt[1]) < 0.3;
        stands = Standing{b, g};
    }
    belly(pos, rot, fwd, right, up);
}

inline void Excavator::tracks(double dt, const Input& in) {
    using namespace excavator_detail;
    const double travel_k = in.throttle < 0 && spec.reverse_scale > 0 ? spec.reverse_scale : spec.travel_scale;
    const auto& target = belt_targets(spec.top_speed > 0 ? travel_load_.limited(in) : in, top_speed(in.throttle < 0), TRAVEL.turn_speed * travel_k, belt_target_);
    const bool travelling = std::fabs(in.throttle) > 0.02 || std::fabs(in.steer) > 0.02;
    ramp_belts(target, belt_cmd_, belt, TRAVEL.ramp * travel_k, TRAVEL.decel, dt);
    const Vec3 pos{pose_[0], pose_[1], pose_[2]};
    const Quat rot = rotation();
    Vec3 up{0, 1, 0}, fwd{0, 0, 1}, right{-1, 0, 0};
    up.apply_quaternion(rot);
    fwd.apply_quaternion(rot);
    right.apply_quaternion(rot);
    int n_bottom = 0;
    for (const auto& c : contacts_) n_bottom += c.bottom ? 1 : 0;
    const double drive = spec.build.drive;
    const double kN = (SUSP_K * drive * 12) / n_bottom, cN = (SUSP_C * drive * 12) / n_bottom;
    const double area = shoe_width_ * seg_len_;

    // 1. Normal loads and ground properties at each contact (the rays all cast at once: nothing between
    // them changes the world).
    struct St {
        Contact* ct;
        Vec3 point, dir, tan;
        DirtCollider prop = DIRT_NONE;
        double normal = 0, vf = 0, vl = 0, fmax = 0, K = 0;
        Ground soil;
        double fl = 0, ft = 0;
    };
    const size_t nc = contacts_.size();
    std::vector<St> st(nc);
    std::vector<float> rays(nc * 7);
    std::vector<Vec3> origins(nc), pvs(nc);
    for (size_t i = 0; i < nc; ++i) {
        Contact& ct = contacts_[i];
        Vec3 origin = ct.local;
        origin.apply_quaternion(rot).add(pos);
        Vec3 dir = ct.dir, tan = ct.tan;
        dir.apply_quaternion(rot);
        tan.apply_quaternion(rot);
        Vec3 pv;
        if (ct.prev) { pv = origin; pv.sub(*ct.prev).divide_scalar(dt); }
        ct.prev = origin;
        origins[i] = origin;
        pvs[i] = pv;
        st[i].ct = &ct;
        st[i].dir = dir;
        st[i].tan = tan;
        const float ray[7] = {float(origin.x), float(origin.y), float(origin.z), float(dir.x), float(dir.y), float(dir.z), float(RAY_LEN)};
        std::copy_n(ray, 7, rays.begin() + ptrdiff_t(i * 7));
    }
    std::vector<float> toi(nc);
    std::vector<DirtCollider> hit_c(nc, DIRT_NONE);
    must(phys_.cast_rays_filtered(rays, true, groups::ground_query, body, toi, hit_c));
    for (size_t i = 0; i < nc; ++i) {
        St& s = st[i];
        Contact& ct = *s.ct;
        const bool hit = toi[i] >= 0;
        const double dist = hit ? double(toi[i]) : RAY_LEN;
        Vec3 point = origins[i];
        point.add_scaled(s.dir, dist);
        Vec3 pv = pvs[i];
        // Speed over what it stands on (a moving deck carries it).
        if (hit) {
            s.prop = hit_c[i];
            pv.sub(surface_vel(phys_, s.prop, point));
        }
        const double compression = RIDE_HEIGHT - dist;
        const double k = ct.bottom ? 1 : ARC_STIFF;
        const double normal = hit && compression > 0 ? three::jmax(0, k * (kN * compression + cN * pv.dot(s.dir))) : 0;
        ct.n = normal;
        s.soil = ground_at(point);
        s.point = point;
        s.normal = normal;
        s.vf = pv.dot(s.tan);
        s.vl = pv.dot(right);
        s.fmax = s.soil.s.c * area + normal * s.soil.s.tan_phi;
        s.K = s.soil.s.K;
    }

    // 2. Belts and soil shear, sub-stepped (stiff hydraulic drive against stiff soil).
    constexpr int SUB = 8;
    const double h = dt / SUB;
    std::array<double, 2> side_load{0, 0}, side_drag{0, 0};
    for (const auto& c : st) side_load[c.ct->side > 0 ? 0 : 1] += c.normal;
    const bool feels = spec.top_speed > 0;
    if (feels)
        for (const auto& c : st) side_drag[c.ct->side > 0 ? 0 : 1] += on_deck(phys_, c.prop) ? 0 : c.normal * drag_at(c.point);
    double motors = 0;
    for (int sub = 0; sub < SUB; ++sub) {
        std::array<double, 2> ground{0, 0};
        for (auto& c : st) {
            const int si = c.ct->side > 0 ? 0 : 1;
            if (c.normal <= 0) { c.ct->jl = 0; c.ct->jt = 0; continue; }
            const double slip_l = belt[si] - c.vf, slip_t = -c.vl;
            c.ct->jl += slip_l * h;
            c.ct->jt += slip_t * h;
            double m = js::hypot({c.ct->jl, c.ct->jt}) / c.K;
            if (m > SHEAR_SAT) {
                const double kk = SHEAR_SAT / m;
                c.ct->jl *= kk;
                c.ct->jt *= kk;
                m = SHEAR_SAT;
            }
            double fl = 0, ft = 0;
            const double lat = c.ct->bottom ? TRAVEL.lateral : ARC_LATERAL;
            if (m > 1e-9) {
                const double mag = c.fmax * (1 - js::exp(-m));
                fl = (mag * (c.ct->jl / c.K)) / m;
                ft = (lat * mag * (c.ct->jt / c.K)) / m;
                if (m < SHEAR_SAT) {
                    const double cd = (0.1 * c.fmax) / c.K;
                    fl += cd * slip_l;
                    ft += lat * cd * slip_t;
                    const double lim = js::hypot({fl, ft / lat}) / c.fmax;
                    if (lim > 1) { fl /= lim; ft /= lim; }
                }
            }
            if (c.ct->bottom) {
                plough(c.normal, slip_l / spec.build.grip_ease, slip_t / spec.build.grip_ease, pl_);
                fl += pl_[0];
                ft += pl_[1];
            }
            c.fl += fl / SUB;
            c.ft += ft / SUB;
            ground[si] += fl;
        }
        for (int si = 0; si < 2; ++si) {
            const double v = belt[si];
            // (Run away with downhill, the motor holds the belt back as its brake does.)
            const double f_max =
                travelling && !(feels && (belt_cmd_[si] - v) * v < -0.02) ? three::jmin(TRAVEL.motor_force * drive, TRAVEL.power * drive * travel_k / three::jmax(std::fabs(v), 0.4)) : TRAVEL.brake_force * drive;
            const double e = belt_cmd_[si] - v;
            belt_hold_[si] = three::clamp(belt_hold_[si] + e * h, -f_max / (TRAVEL.hold * drive), f_max / (TRAVEL.hold * drive));
            const double motor = three::clamp(TRAVEL.stiffness * drive * e + TRAVEL.hold * drive * belt_hold_[si], -f_max, f_max);
            const double internal = (TRAVEL.internal * side_load[si] + side_drag[si]) * js::tanh(v / 0.05);
            motors += motor / SUB;
            belt[si] += ((motor - internal - ground[si]) / (TRAVEL.belt_mass * drive)) * h;
        }
    }
    for (int si = 0; si < 2; ++si) belt_travel[si] += belt[si] * dt;
    if (feels) travel_load_.feel(motors, weight(), dt);

    // 3. Push the machine, and let the tracks work the ground.
    std::array<double, 2> slip_sum{0, 0}, slip_n{0, 0};
    std::array<double, 2> px{0, 0}, pz{0, 0}, pn{0, 0};  // where each track bears, for its print
    std::vector<DirtBody> ib;
    std::vector<float> imp;
    for (auto& c : st) {
        if (c.normal <= 0) continue;
        const int si = c.ct->side > 0 ? 0 : 1;
        Vec3 f = c.dir;
        f.multiply_scalar(-c.normal).add_scaled(c.tan, c.fl).add_scaled(right, c.ft);
        f.multiply_scalar(dt);
        ib.push_back(body);
        for (double v : {f.x, f.y, f.z, c.point.x, c.point.y, c.point.z}) imp.push_back(float(v));
        const double vb = belt[si];
        const double slip_speed = std::fabs(vb - c.vf);
        slip_sum[si] += slip_speed / three::jmax(three::jmax(std::fabs(vb), std::fabs(c.vf)), 0.1);
        slip_n[si]++;
        if (!c.ct->bottom || on_deck(phys_, c.prop)) continue;
        if (std::fabs(c.vf) > 0.05 || std::fabs(vb) > 0.05) {
            terrain_.trample(c.point.x, c.point.z);
            px[si] += c.point.x;
            pz[si] += c.point.z;
            pn[si]++;
            if (c.soil.loose <= 0.06) rut_ground(terrain_, c.point, c.tan, shoe_width_, seg_len_, c.normal, dt);
        }
        work_ground(c.point, c.soil, slip_speed, vb - c.vf, fwd, right, c.normal, area, dt);
    }
    if (!ib.empty()) must(phys_.apply_impulses(ib, imp, true));
    for (int si = 0; si < 2; ++si) slip[si] = slip_n[si] != 0 ? three::jmin(1, slip_sum[si] / slip_n[si]) : 0;
    for (int si = 0; si < 2; ++si)
        if (pn[si] != 0) track_print(terrain_, traces, track_key(body, si), px[si] / pn[si], pz[si] / pn[si], shoe_width_);
    if (planted) {
        Bearing b;
        for (const auto& c : st) b.add(phys_, c.normal, 0.72, c.prop, c.point);
        Stance g;
        g.up = up;
        g.fwd = fwd;
        g.right = right;
        g.axle = pos;
        g.mass = must(phys_.read_mass_props(body))[0];
        g.tracks = true;
        // The tracks scrub round: a pivot turns slower than the belts run.
        g.turn = 0.6 * (belt[1] - belt[0]) / (2 * half_span_);
        g.turn_accel = 2.5;
        g.parked = !travelling && std::fabs(belt[0]) + std::fabs(belt[1]) < 0.3;
        stands = Standing{b, g};
    }
    belly(pos, rot, fwd, right, up);
}

inline void Excavator::belly(const Vec3& pos, const Quat& rot, const Vec3& fwd, const Vec3& right, const Vec3& up) {
    using namespace excavator_detail;
    Terrain& tr = terrain_;
    if (up.y < 0.5) return;
    constexpr double SHORT[5] = {-1.65, -0.9, 0.0, 0.9, 1.65}, NARROW[2] = {-0.5, 0.5}, WIDE[5] = {-0.8, -0.4, 0.01, 0.4, 0.8}, LONG[11] = {-1.75, -1.4, -1.05, -0.7, -0.35, 0.0, 0.35, 0.7, 1.05, 1.4, 1.75};
    // Aground: the four modules bear less than half of it. A hundred tonnes on its belly crushes the crest it hangs on, firm or not.
    bool aground = false;
    if (modules) {
        double bears = 0;
        for (const auto& m : modules->modules) bears += m.load;
        aground = bears < 2 * modules->rest();
    }
    for (double lz : modules ? std::span<const double>(LONG) : std::span<const double>(SHORT))
        for (double lx : modules ? std::span<const double>(WIDE) : std::span<const double>(NARROW)) {
            Vec3 p{lx * car_w_, spec.build.belly_y, lz * spec.build.belly_scale};
            p.apply_quaternion(rot).add(pos);
            if (!Terrain::in_bounds(p.x, p.z, 3)) continue;
            const double ground = tr.height_at(p.x, p.z);
            if (ground < p.y - 0.02) continue;
            const size_t i = tr.index(int(js::round(Terrain::to_grid(p.x))), int(js::round(Terrain::to_grid(p.z))));
            const double loose = tr.loose(i);
            const double floor = aground ? p.y - 0.03 : three::jmax(p.y - 0.06, ground - loose);
            if (floor >= ground - 0.005) continue;
            const double got = tr.cut(p.x, p.z, fwd.x, fwd.z, car_w_ * 0.5, 0.45, floor, aground ? 0.06 : 0.4);
            if (got <= 0) continue;
            const double off = (tip_base_ + 0.35) * three::sign(lx);
            tr.deposit_at(p.x - right.x * off, p.z - right.z * off, got);
        }
}

inline void Excavator::work_ground(const Vec3& p, const Ground& g, double slip_speed, double slip_dir, const Vec3& fwd,
                                   const Vec3& right, double normal, double area, double dt) {
    using namespace excavator_detail;
    Terrain& tr = terrain_;
    if (!Terrain::in_bounds(p.x, p.z, 3)) return;
    const double ground = tr.height_at(p.x, p.z);
    // Sinkage in loose fill: material squeezes out sideways into low berms.
    if (g.loose > 0.06 && normal > 0) {
        const double press = three::jmin(1, normal / area / SINK_PRESSURE);
        const double vol = three::jmin((g.loose - 0.06) * area, 0.05 * press * dt * area);
        const double got = tr.cut(p.x, p.z, fwd.x, fwd.z, shoe_width_ / 2, seg_len_ / 2, ground - (g.loose - 0.06), vol);
        if (got > 0) {
            const double off = shoe_width_ / 2 + 0.3;
            tr.deposit_at(p.x + right.x * off, p.z + right.z * off, got / 2);
            tr.deposit_at(p.x - right.x * off, p.z - right.z * off, got / 2);
        }
    }
    // Spinning: grousers dig and fling soil out behind the direction the belt runs.
    if (slip_speed > 0.35 && g.s.dig > 0) {
        const double vol = g.s.dig * area * (slip_speed - 0.35) * dt;
        const double got = tr.cut(p.x, p.z, fwd.x, fwd.z, shoe_width_ / 2, seg_len_ / 2, ground - 0.1, vol);
        if (got > 0) {
            const double back = -three::sign(slip_dir) * (0.8 + random() * 0.6);
            tr.deposit_at(p.x + fwd.x * back, p.z + fwd.z * back, got);
        }
    }
}

inline void Excavator::arm_forces(double dt) {
    constexpr double g = 9.81;
    Vec3 boom_mid = world_pos(rig.stick);
    boom_mid.add(world_pos(rig.boom)).multiply_scalar(0.5);
    const Vec3 bucket_at = world_pos(rig.bucket);
    double bucket_mass = spec.build.bucket_mass + three::jmin(load(), spec.build.full_load) * 1700;
    const double ground = terrain_.height_at(bucket_at.x, bucket_at.z);
    bucket_mass *= three::clamp((bucket_at.y - ground) / 0.6, 0, 1);
    const Vec3 com = world_com();
    auto lever = [&](const Vec3& p) { return js::hypot({p.x - com.x, p.z - com.z}); };
    const double moment = spec.arm_mass * lever(boom_mid) + bucket_mass * lever(bucket_at);
    const double limit = 0.7 * total_mass * tip_base_;
    double k = moment > limit ? limit / moment : 1;
    if (spec.comes_up) {
        // Leaning, the machine bears less on its low side: what the arm may weigh there goes down with it (nothing from about
        // 45 degrees), or a machine at the edge of its own pit is thrown over as the full bucket comes up. As before up to 5 degrees.
        const Vec3 up = Vec3{0, 1, 0}.apply_quaternion(Quat{pose_[3], pose_[4], pose_[5], pose_[6]});
        const double lean = js::hypot({up.x, up.z});
        if (lean > 0.087) {
            const double dx = up.x / lean, dz = up.z / lean;
            const double down = spec.arm_mass * ((boom_mid.x - com.x) * dx + (boom_mid.z - com.z) * dz) +
                                bucket_mass * ((bucket_at.x - com.x) * dx + (bucket_at.z - com.z) * dz);
            const double left = limit * three::clamp(1 - (lean - 0.087) / 0.6, 0, 1) * 0.8;
            const double ease = three::clamp((lean - 0.087) / 0.05, 0, 1);
            if (down * k > left) k *= 1 + (left / (down * k) - 1) * ease;
        }
    }
    const DirtBody b2[2] = {body, body};
    const float imp[12] = {0, float(-spec.arm_mass * g * dt * k), 0, float(boom_mid.x), float(boom_mid.y), float(boom_mid.z),
                           0, float(-bucket_mass * g * dt * k), 0, float(bucket_at.x), float(bucket_at.y), float(bucket_at.z)};
    must(phys_.apply_impulses(b2, imp, true));
}

inline bool Excavator::arm_reaction(Vec3 force, const Vec3& at, double dt) {
    bool stall = false;
    const Vec3 com = world_com();
    const Vec3 r{at.x - com.x, 0, at.z - com.z};
    const double lever = three::jmax(r.length(), 1);
    Vec3 tan{-r.z, 0, r.x};
    tan.divide_scalar(lever);
    const double ft = force.dot(tan), ft_max = spec.swing_torque / lever;
    if (std::fabs(ft) > ft_max) {
        force.add_scaled(tan, three::sign(ft) * ft_max - ft);
        stall = true;
    }
    const double f = force.length();
    if (f > spec.arm_force) {
        force.multiply_scalar(spec.arm_force / f);
        stall = true;
    }
    force.multiply_scalar(liftable() * dt);
    // Coming up, what lies on the bucket weighs on the machine but does not throw it over.
    if (rising_) {
        const double most = 0.15 * total_mass * 9.81 * dt, l = force.length();
        if (l > most) force.multiply_scalar(most / l);
    }
    reaction = force;
    reaction.divide_scalar(dt);
    const float imp[6] = {float(force.x), float(force.y), float(force.z), float(at.x), float(at.y), float(at.z)};
    must(phys_.apply_impulses(std::span(&body, 1), imp, true));
    return stall;
}

inline double Excavator::liftable() {
    Vec3 up{0, 1, 0};
    up.apply_quaternion(rotation());
    const Terrain& T = terrain_;
    constexpr double e = 2;
    const double tx = pose_[0], tz = pose_[2];
    Vec3 n{T.height_at(tx - e, tz) - T.height_at(tx + e, tz), 2 * e, T.height_at(tx, tz - e) - T.height_at(tx, tz + e)};
    n.normalize();
    const double tilt = js::acos(three::clamp(up.dot(n), -1, 1));
    return three::clamp(1 - tilt / 0.35, 0, 1);
}

/// propReaction: boulders and other loose props the bucket touched last step push back on the machine with the
/// force it took to move them (a light stone riding in the bucket only with about its weight); beyond what the
/// rams give, the arm stalls.
inline bool Excavator::prop_reaction(double dt) {
    Vec3 imp, at, one;
    std::vector<DirtContactPoint> all;
    if (!bucket_plates_.empty()) {
        for (DirtCollider c : bucket_plates_) {
            const auto& some = tool_contacts(phys_, c);
            all.insert(all.end(), some.begin(), some.end());
        }
        std::stable_sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.other < b.other; });
    }
    // The game's: rocks lying in the bucket only weigh on the arm.
    Carried carried;
    if (!bucket_plates_.empty()) {
        carried = carried_in(phys_, bucket_h, bucket_plates_);
        std::erase_if(all, [&](const auto& c) { return carried.has(c.other); });
        if (carried.weight > 0) {
            // (Up to what the arm itself weighs, and as the arm's weight goes, not so much that it throws the machine over.)
            const double w = three::jmin(carried.weight, spec.arm_mass * 9.81) * liftable() * dt;
            const float down[6] = {0, float(-w * (rising_ ? 0.5 : 1)), 0, float(carried.at.x), float(carried.at.y), float(carried.at.z)};
            must(phys_.apply_impulses(std::span(&body, 1), down, true));
        }
    }
    if (grip) {
        std::vector<DirtCollider> own;
        grip->solids(own);
        for (DirtCollider c : own) {
            const bool held = grip->holds(c);
            for (const auto& k : tool_contacts(phys_, c))
                if (!held || !grip->holds(k.other)) all.push_back(k);
        }
        std::stable_sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.other < b.other; });
        if (!grip->held.empty()) {
            const Vec3 from = grip->load_at();
            const double w = three::jmin(grip->load(), spec.arm_mass) * 9.81 * liftable() * dt;
            const float down[6] = {0, float(-w), 0, float(from.x), float(from.y), float(from.z)};
            must(phys_.apply_impulses(std::span(&body, 1), down, true));
        }
    }
    const auto& cs = bucket_plates_.empty() && !grip ? tool_contacts(phys_, bucket_collider) : all;
    for (size_t k = 0; k < cs.size();) {
        const DirtCollider other = cs[k].other;
        one = Vec3{0, 0, 0};
        for (; k < cs.size() && cs[k].other == other; ++k) {
            const auto& c = cs[k];
            const double sgn = c.flipped ? -1 : 1, j = c.impulse;
            if (j <= 0) continue;
            one.x += -double(c.normal[0]) * j * sgn;
            one.y += -double(c.normal[1]) * j * sgn;
            one.z += -double(c.normal[2]) * j * sgn;
            at = Vec3{c.point[0], c.point[1], c.point[2]};
        }
        DirtColliderInfo info{};
        must(phys_.collider_info(std::span(&other, 1), std::span(&info, 1)));
        if (info.body != DIRT_NONE && info.dynamic) {
            const double m = must(phys_.read_mass_props(info.body))[0];
            if (m < total_mass * 0.05) {
                const double cap = m * 9.81 * 3 * dt, l = one.length();
                if (l > cap) one.multiply_scalar(cap / l);
            }
        }
        imp.add(one);
    }
    if (imp.length_sq() < 1e-6) return false;
    return arm_reaction(imp.divide_scalar(three::jmax(dt, 1e-4)), at, dt);
}

inline bool Excavator::machine_reaction(double dt) {
    if (push_shapes_.empty()) {
        PushShape bk{"bucket", {DIRT_QUERY_COLLIDER_SHAPE, {0, 0}, bucket_collider, {}, {}}, {}, {}};
        PushShape bm{"boom", {DIRT_QUERY_CAPSULE, {1, float(spec.build.boom_r)}, DIRT_NONE, {}, {}}, {}, {}};
        PushShape sk{"stick", {DIRT_QUERY_CAPSULE, {1, float(spec.build.stick_r)}, DIRT_NONE, {}, {}}, {}, {}};
        push_shapes_ = {bk, bm, sk};
        if (grip)
            for (const char* jaw : {"jaw L", "jaw R"}) push_shapes_.push_back({jaw, {DIRT_QUERY_CAPSULE, {1, 0.22f}, DIRT_NONE, {}, {}}, {}, {}});
        push_.emplace(phys_, pushed, spec.arm_force, std::vector<DirtBody>{body, bucket_body});
    }
    PushShape& bk = push_shapes_[0];
    PushShape& bm = push_shapes_[1];
    PushShape& sk = push_shapes_[2];
    // The bucket's collider sits at its body's origin (no offset), so its pose is the bucket's.
    Vec3 p, sc;
    rig.rig.at(rig.tool_node()).world.decompose(p, bk.rot, sc);
    bk.pos = world_pos(rig.tool_node());
    const Vec3 a = world_pos(rig.boom), b = world_pos(rig.stick), c = world_pos(rig.bucket);
    auto seg = [](PushShape& ps, const Vec3& from, const Vec3& to, double r) {
        Vec3 d = to;
        d.sub(from);
        const double len = d.length();
        const double inset = three::jmin(r + 0.1, len * 0.3);
        Vec3 f = from, t = to;
        f.add_scaled(d, inset / len);
        t.add_scaled(d, -inset / len);
        capsule_pose(f, t, ps.pos, ps.rot);
        ps.shape.half[0] = float(three::jmax(0.05, (len - 2 * inset) / 2));
    };
    seg(bm, a, b, spec.build.boom_r);
    seg(sk, b, c, spec.build.stick_r);
    if (grip)
        for (size_t j = 0; j < 2; ++j) {
            const auto& t = rig.grapple->tool();
            Vec3 to{0, t.tip.y * 0.6, (j ? -1 : 1) * 0.6};
            seg(push_shapes_[3 + j], world_pos(t.jaw[j]), to.apply_matrix4(rig.rig.at(t.jaw[j]).world), 0.22);
        }
    const PushResult r = push_->step(push_shapes_, dt);
    if (r.force.length_sq() < 1e-6) return false;
    return arm_reaction(r.force, r.at, dt) || r.stall;
}

inline bool Excavator::dig(double dt, const std::array<double, 4>& saved) {
    using namespace excavator_detail;
    const Vec3 tip = tip_world();
    Vec3 tip_l = tip;
    tip_l.apply_matrix4(root.inverse());
    Vec3 rp, rs;
    Quat rq;
    root.decompose(rp, rq, rs);
    Vec3 tip_vel = tip_l;
    tip_vel.sub(prev_tip_).divide_scalar(three::jmax(dt, 1e-4)).apply_quaternion(rq);
    prev_tip_ = tip_l;
    const double ground = terrain_.height_at(tip.x, tip.z);
    const double rock_y = terrain_.rock_at(tip.x, tip.z);
    cutting = false;
    Vec3 bp, bs;
    Quat bq;
    rig.rig.at(rig.bucket).world.decompose(bp, bq, bs);
    Vec3 opening = opening_local_;
    opening.apply_quaternion(bq);
    Vec3 teeth{0, 0, 1};
    teeth.apply_quaternion(bq);
    const double speed = tip_vel.length();
    Vec3 dir;
    if (speed > 1e-4) { dir = tip_vel; dir.divide_scalar(speed); }
    const bool scooping = speed > 0.05 && (dir.dot(opening) > 0.15 || dir.dot(teeth) > 0.6);
    const bool lifting_out = dir.y > 0.3;
    const bool pressing_down = !scooping && !lifting_out && dir.y < -0.2 && speed > 0.02;
    bucket_h.world = rig.rig.at(rig.bucket).world;
    const auto probe = grains_.excavate(bucket_h, false);
    const double push_rate = probe.pushed / three::jmax(dt, 1e-4);
    double bearing = 0;
    const double push_limit = PUSH_LIMIT * dig_scale_;
    if (push_rate > 2 * push_limit) bearing = three::jmin(1, (push_rate - 2 * push_limit) / push_limit);
    bearing_ = lifting_out ? 0 : bearing;
    if (bearing >= 1 && !lifting_out) {
        // Three times the limit: the arm can't shove that, it stalls and bears on the ground.
        const double up = boom_j.vel;
        restore(saved, 0.2);
        if (rising_) boom_j.vel = up;
        const Vec3 at = world_pos(rig.bucket);
        const double f = total_mass * 9.81 * 0.45;
        if (speed > 1e-3) arm_reaction(Vec3{-dir.x * f, -dir.y * f, -dir.z * f}, at, dt);
    }
    bucket_h.world = rig.rig.at(rig.bucket).world;
    const auto dug = grains_.excavate(bucket_h, true);
    moved += dug.native;
    const double rate = (dug.cut + dug.pushed) / three::jmax(dt, 1e-4) + bearing * dig_scale_;
    cut_resist_ = rate > 0.02 * dig_scale_ ? three::jmax(CUT_MIN_SPEED, 1 / (1 + rate / (CUT_EASE * dig_scale_))) : 1;
    cutting = rate > 0.02 * dig_scale_;
    const double solid_y = pressing_down ? three::jmax(rock_y, ground - 0.2) : rock_y;
    const double pen = solid_y - tip.y;
    bool stall = false;
    if (pen > 0) {
        const double f = three::jmin(pen * 2000000, spec.arm_force * (1 - bearing));
        Vec3 n{0, 1, 0};
        if (!pressing_down || rock_y > ground - 0.2) {
            constexpr double e = 0.35;
            const Terrain& T = terrain_;
            n.set(T.rock_at(tip.x - e, tip.z) - T.rock_at(tip.x + e, tip.z), 2 * e, T.rock_at(tip.x, tip.z - e) - T.rock_at(tip.x, tip.z + e));
            n.normalize();
        }
        arm_reaction(n.multiply_scalar(f), tip, dt);
        cutting = true;
        stall = pen > 0.08 && pen > prev_pen_ + 1e-4;
    }
    prev_pen_ = three::jmax(pen, 0);
    return stall;
}

/// The breaker's tool on the ground: the chisel's point goes a little way into earth and not into rock; what stands under it
/// carries the machine's weight on the arm. Struck, rock gives way in pieces (on_blow) and firm earth is loosened.
inline bool Excavator::pick(double dt, const Input& in) {
    using namespace excavator_detail;
    if (in.aux1 > 0.5) hammering = true;
    if (in.aux1 < -0.5) hammering = false;
    striking = three::jmax(0, striking - dt);
    const Vec3 tip = tip_world();
    Vec3 way = Vec3{0, rock_breaker::POINT, 0};
    way.apply_matrix4(rig.rig.at(rig.bucket).world);
    way.sub(world_pos(rig.bucket)).normalize();
    prev_tip_ = tip;
    prev_tip_.apply_matrix4(root.inverse());
    const double ground = terrain_.height_at(tip.x, tip.z), rock_y = terrain_.rock_at(tip.x, tip.z);
    const auto cell = cell_of(tip.x, tip.z);
    const double firm = ground - (cell ? double(terrain_.loose(*cell)) : 0);
    if (hammering) {
        const double was = beat_;
        beat_ += dt * spec.hammer->blows;
        if (std::floor(beat_) > std::floor(was)) {
            ++blows;
            if (on_blow && on_blow(tip, way)) striking = 0.4;
            // Earth under the point is broken up and gives way.
            if (tip.y < firm + 0.05 && rock_y < tip.y - 0.05)
                for (int k = 0; k < 9; ++k) {
                    const double x = tip.x + (k % 3 - 1) * Terrain::CELL, z = tip.z + (k / 3 - 1) * Terrain::CELL;
                    if (Terrain::in_bounds(x, z, 2)) (void)terrain_.loosen(x, z, tip.y - 0.12);
                }
        }
    } else if (beat_ != 0) {
        beat_ += dt * spec.hammer->blows;  // it finishes its stroke
        if (std::floor(beat_) > std::floor(beat_ - dt * spec.hammer->blows)) beat_ = 0;
    }
    const double solid_y = three::jmax(rock_y, firm - spec.hammer->in_soil);
    double pen = solid_y - tip.y;
    Vec3 at = tip;
    bool on_rock = rock_y > firm - spec.hammer->in_soil;
    // The housing does not go into the ground after the chisel.
    Vec3 foot{0, rock_breaker::HOUSING_END, 0};
    foot.apply_matrix4(rig.rig.at(rig.bucket).world);
    const double foot_pen = terrain_.height_at(foot.x, foot.z) - foot.y;
    if (foot_pen > pen) { pen = foot_pen; at = foot; on_rock = false; }
    cut_resist_ = tip.y < firm - 0.02 ? 0.6 : 1;
    cutting = striking > 0;
    bool stall = false;
    if (pen > 0) {
        Vec3 n{0, 1, 0};
        if (on_rock) {
            constexpr double e = 0.35;
            const Terrain& T = terrain_;
            n.set(T.rock_at(tip.x - e, tip.z) - T.rock_at(tip.x + e, tip.z), 2 * e, T.rock_at(tip.x, tip.z - e) - T.rock_at(tip.x, tip.z + e));
            n.normalize();
        }
        arm_reaction(n.multiply_scalar(three::jmin(pen * 2000000, spec.arm_force)), at, dt);
        stall = pen > 0.05 && pen > prev_pen_ + 1e-4;
    }
    prev_pen_ = three::jmax(pen, 0);
    return stall;
}

/// The rock handler's controls before its arm moves: the change of grapple; a load too heavy for the arm out there is set down
/// or left where it is; and the arm gives way upwards when the closing jaws' points stand on hard ground.
inline void Excavator::handle(Input& in) {
    const bool swap = in.aux3 > 0.5;
    if (swap && !swap_prev_) (void)swap_grapple();
    swap_prev_ = swap;
    const double m = grip->load(), most = lift_capacity();
    overload = m > most;
    if (overload) {
        in.boom = three::jmin(in.boom, 0);
        in.swing = in.stick = in.bucket = in.aux2 = 0;
    } else if (m > 0) {
        const double f = m / most;
        in.boom *= 1 - 0.45 * f;
        in.stick *= 1 - 0.3 * f;
        in.swing *= 1 - 0.3 * f;
    }
    if (raise_ && in.aux1 > 0.3 && grip->held.empty()) in.boom = three::jmax(in.boom, 0.6);
}
/// The grapple hangs as it is tilted, whatever the arm does (as far as its link goes).
inline void Excavator::hang(double dt, double cmd) {
    Joint& j = bucket_j;
    // Down is down, however the machine stands.
    const Mat4& house = rig.rig.at(rig.house).world;
    const double lean = std::asin(three::clamp(house.e[9], -1, 1));
    const double was = j.angle, arm = boom_j.angle + stick_j.angle + lean;
    tilt_ += three::clamp(cmd, -1, 1) * j.speed * 0.8 * dt;
    if (cmd != 0) tilt_ = three::clamp(tilt_, arm + j.min, arm + j.max);
    else if (std::fabs(tilt_ + excavator_detail::PI / 2) < 0.1) tilt_ = -excavator_detail::PI / 2;  // (let go near straight down: straight)
    const double want = three::clamp(tilt_ - arm, j.min, j.max);
    j.angle += three::clamp(want - j.angle, -j.speed * dt, j.speed * dt);
    j.vel = dt > 0 ? (j.angle - was) / dt : 0;
}
/// The grapple on the ground: its jaws' points go a little way into earth and not into rock.
inline bool Excavator::touch_down(double dt) {
    prev_tip_ = tip_world();
    prev_tip_.apply_matrix4(root.inverse());
    cutting = false;
    cut_resist_ = 1;
    static thread_local std::vector<Vec3> feet;
    grip->feet(feet);
    double pen = 0;
    Vec3 at;
    auto down_to = [&](const Vec3& p, double in_soil) {
        const double ground = terrain_.height_at(p.x, p.z), rock_y = terrain_.rock_at(p.x, p.z);
        const auto cell = cell_of(p.x, p.z);
        const double firm = ground - (cell ? double(terrain_.loose(*cell)) : 0);
        const double in = three::jmax(rock_y, firm - in_soil) - p.y;
        if (in > pen) { pen = in; at = p; }
    };
    for (const Vec3& p : feet) down_to(p, spec.handler->in_soil);
    // Its load comes down on the ground, not into it.
    grip->soles(feet);
    for (const Vec3& p : feet) down_to(p, 0.05);
    raise_ = pen > 0.02;
    bool stall = false;
    if (pen > 0) {
        arm_reaction(Vec3{0, three::jmin(pen * 2000000, spec.arm_force), 0}, at, dt);
        stall = pen > 0.05 && pen > prev_pen_ + 1e-4;
    }
    prev_pen_ = pen;
    return stall;
}

}  // namespace machines
