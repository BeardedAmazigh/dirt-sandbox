// The dump trucks (src/truck.ts): the DT-25 and the HT-30 on the shared running gear (chassis.hpp), with
// the frame and cab hulls, the tipping body's hull following the tip about its hinge, and the load's mass
// where the heap lies in the body (sim::Bed, the grains' heap).
#pragma once

#include "machines/chassis.hpp"

namespace machines {

namespace truck_detail {
constexpr double EARTH = 1700;  // loose earth, kg/m³
/// Running gear for a truck `k` times the first one's weight (truck.ts specFor).
inline ChassisSpec spec_for(const TruckSpec& t) {
    const double k = t.scale;
    ChassisSpec s;
    s.tyre = {{480000 * k, 52000 * k}, {640000 * k, 72000 * k}, 0.25, 0.4};
    s.drive = {11, 2.5, 95000 * k, 110000 * k, 1.1, 900 * k, 85000 * k, 40000 * k, 300000, 200000, 450, false};
    s.frame_bottom = t.frame_bottom;
    s.plough[0] = t.plough[0];
    s.plough[1] = t.plough[1];
    s.corner_g = 0.25;
    return s;
}
}  // namespace truck_detail

class DumpTruck : public Chassis {
public:
    TruckRig& rig;
    const TruckSpec& tspec;
    sim::Bed& bed;
    double tip = 0, tip_vel = 0;
    double empty_mass = 0;

    template <class Grains>
    DumpTruck(sim::World& world, Grains& grains, TruckRig& r, double x, double z, double yaw = 0)
        : Chassis(world, truck_detail::spec_for(*r.spec), r.kingpin_x, x,
                  world.terrain().height_at(x, z) + r.wheels[0].radius + 0.15, z, yaw),
          rig(r), tspec(*r.spec), bed(attach(grains, r)) {
        const TruckSpec& t = tspec;
        const auto flat = [](const std::vector<std::array<double, 3>>& pts) {
            std::vector<float> o;
            for (const auto& p : pts)
                for (double v : p) o.push_back(float(v));
            return o;
        };
        add_hull(flat(t.frame_hull), float(t.mass_frame), 0.5f, groups::vehicle);
        add_hull(flat(t.cab_hull), float(t.mass_front), 0.5f, groups::vehicle);
        // The body's outline: floor, tail ramp up to the lip, walls. It meets other machines and props,
        // not the ground.
        const sim::BedSpec& s = r.bed;
        const double hw = s.half_w + s.wall;
        std::vector<float> pts;
        for (double bx : {-hw, hw})
            for (double v : {bx, s.bottom_y, s.z_front + s.wall, bx, s.bottom_y, s.z_ramp, bx, s.lip_y - 0.05, s.z_tail, bx,
                             s.wall_top, s.z_tail + 0.35, bx, s.wall_top, s.z_front + s.wall})
                pts.push_back(float(v));
        body_collider_ = add_hull(pts, float(t.mass_body), 0.5f, groups::vehicle_no_ground);
        DirtColliderDesc pay{DIRT_SHAPE_CUBOID, {0.3f, 0.3f, 0.3f}, {0, 0, 0}, {0, 0, 0, 1}, 1, 0.5f, 0, DIRT_MASS_GIVEN, 1, 1, 0,
                             nullptr, 0, 0};
        payload_ = must(phys_.add_collider(body, pay));
        empty_mass = t.mass_frame + t.mass_front + t.mass_body;
        add_wheels(r.wheels);
        sync_visual();
        // The bed was attached where the body stood (attach: the same matrix as here, made before the
        // colliders, as the browser's root.updateMatrixWorld runs before attachBed).
        update_body_colliders();
    }

    double load() const { return bed.volume(); }
    double payload_mass() const { return payload_mass_; }
    double total_mass() const { return empty_mass + payload_mass_; }

    Rig& model() override { return rig.rig; }
    void step(double dt, const Input& in) override {
        using namespace chassis_detail;
        must(read_body());
        steer_step(dt, in);
        // Tipping: the ram lifts slowly against the load, and the body comes down under its weight.
        const bool lifting = in.boom >= 0;
        const auto a = actuate(tip, tip_vel, tip + in.boom * 10, lifting ? 8 * DEG : 12 * DEG, 30 * DEG, dt, 0, tspec.tip_max);
        tip = a[0];
        tip_vel = a[1];
        sync_visual();
        update_wheel_colliders();
        update_body_colliders();
        tyres(dt, in);
    }
    /// The root and rig pose from the body; the bed's world matrix for the grains.
    void sync_visual() {
        sync_root();
        const auto a = wheel_angles(steer);
        rig.pose(a[0], a[1], tip);
        rig.rig.update_world(&root);
        bed.world = rig.rig.at(rig.body).world;
        rig.heap(bed);  // the heap's surface, where the earth in the body lies
    }
    void update_visual() override {
        must(read_body());
        sync_visual();
        wheel_visuals(rig.rig);
    }

    void state(StateIo& io) override {
        Chassis::state(io);
        io(tip, tip_vel);
        io.tally(bed.h, bed.pour);
    }
    void restored() override {
        update_visual();
        update_body_colliders();
    }

    /// The game's: the bed is hollow to boulders and pieces of rock (floor, tail ramp, sides, headboard), in place of the
    /// browser's solid outline; earth heaped in it raises the floor under them.
    void open_bed() {
        const sim::BedSpec& s = rig.bed;
        must(phys_.remove_collider(body_collider_, false));
        const double hw = s.half_w + s.wall, t = 0.12;
        std::vector<float> hull;
        for (double bx : {-hw, hw})
            for (double v : {bx, s.bottom_y, s.z_front + s.wall, bx, s.bottom_y, s.z_ramp, bx, s.lip_y - 0.05, s.z_tail, bx, s.wall_top, s.z_tail + 0.35, bx, s.wall_top,
                             s.z_front + s.wall})
                hull.push_back(float(v));
        body_collider_ = add_hull(hull, float(tspec.mass_body), 0.5f, 0);  // its weight
        auto solid = [&](std::initializer_list<std::array<double, 2>> yz, double x0, double x1) {
            std::vector<float> pts;
            for (double x : {x0, x1})
                for (const auto& p : yz) pts.insert(pts.end(), {float(x), float(p[0]), float(p[1])});
            plates_.push_back(add_plate(phys_, body, pts, groups::vehicle_no_ground, 0.4f));
        };
        const double front = s.z_front + s.wall;
        solid({{s.floor_y, s.z_ramp}, {s.floor_y, front}, {s.bottom_y, s.z_ramp}, {s.bottom_y, front}}, -hw, hw);
        solid({{s.floor_y, s.z_ramp}, {s.lip_y, s.z_tail}, {s.bottom_y, s.z_ramp}, {s.lip_y - t, s.z_tail}}, -hw, hw);
        for (double side : {-1.0, 1.0})
            solid({{s.bottom_y, s.z_ramp}, {s.bottom_y, front}, {s.lip_y - t, s.z_tail}, {s.wall_top, s.z_tail + 0.35}, {s.wall_top, front}}, side * s.half_w, side * (hw + 0.06));
        solid({{s.bottom_y, s.z_front}, {s.bottom_y, front + 0.06}, {s.front_top, s.z_front}, {s.front_top, front + 0.06}}, -hw, hw);
        update_body_colliders();
    }

private:
    template <class Grains>
    sim::Bed& attach(Grains& grains, TruckRig& r) {
        sync_root();
        const auto a = wheel_angles(steer);
        r.pose(a[0], a[1], tip);
        r.rig.update_world(&root);
        return grains.attach_bed(r.rig.at(r.body).world, r.bed);
    }

    /// The body's collider follows its tip; the load's mass sits where the heap is.
    void update_body_colliders() {
        using namespace chassis_detail;
        const Quat rq = axis_angle(1, 0, 0, -tip);
        const float hinge[3] = {float(rig.hinge.x), float(rig.hinge.y), float(rig.hinge.z)};
        const float q[4] = {float(rq.x), float(rq.y), float(rq.z), float(rq.w)};
        must(phys_.set_collider_local(body_collider_, hinge, q));
        if (!plates_.empty()) {
            // The floor (and the ramp behind it) stands as high as the earth on it would lie level, a little less.
            const sim::BedSpec& s = rig.bed;
            const double deep = 0.6 * bed.volume() / (2 * s.half_w * (s.z_front - s.z_tail));
            lift_ += three::clamp(deep - lift_, -0.02, 0.005);
            for (size_t k = 0; k < plates_.size(); ++k) {
                Vec3 at{0, k < 2 ? lift_ : 0, 0};
                at.apply_quaternion(rq).add(rig.hinge);
                const float p[3] = {float(at.x), float(at.y), float(at.z)};
                must(phys_.set_collider_local(plates_[k], p, q));
            }
        }
        const double mass = bed.volume() * truck_detail::EARTH;
        Vec3 at;
        if (bed.mass_centre(at)) at.apply_quaternion(rq).add(rig.hinge);
        else at = rig.hinge;
        Vec3 d = at;
        d.sub(payload_at_);
        if (std::fabs(mass - payload_mass_) > 25 || d.length_sq() > 0.01) {
            payload_mass_ = mass;
            payload_at_ = at;
            const float t[3] = {float(at.x), float(at.y), float(at.z)};
            must(phys_.set_collider_local(payload_, t, nullptr));
            must(phys_.set_collider_mass(payload_, float(three::jmax(1, mass))));
        }
    }

    DirtCollider body_collider_ = DIRT_NONE, payload_ = DIRT_NONE;
    std::vector<DirtCollider> plates_;  // open_bed: floor, ramp, sides, headboard
    double lift_ = 0;
    double payload_mass_ = 0;
    Vec3 payload_at_;
};

}  // namespace machines
