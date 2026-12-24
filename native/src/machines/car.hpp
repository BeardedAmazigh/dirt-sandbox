// The cars (src/car.ts): the site car and the crew wagon, on the shared running gear (chassis.hpp), with
// one hull collider from the body's side profile.
#pragma once

#include "machines/chassis.hpp"

#include <string>
#include <vector>

namespace machines {

/// A car's make-up (car.ts CarSpec): name, weight, running gear and the side profile of its body.
struct CarSpec {
    std::string name, model;
    double mass = 0;
    ChassisSpec chassis;
    std::vector<std::array<double, 2>> profile;  // (y, z) points
    double half_width = 0;
};

/// SITE_CAR: a ~2.3 t estate, rear-wheel drive, quick on firm ground.
inline const CarSpec& site_car() {
    static const CarSpec s = [] {
        CarSpec c;
        c.name = "SITE CAR";
        c.model = "SC-4";
        c.mass = 2300;
        c.chassis.tyre = {{110000, 6500}, {120000, 7000}, 0.2, 0.3};
        c.chassis.drive = {25, 4, 15000, 95000, 0.45, 450, 19000, 9000, 40000, 30000, 80, false};
        c.chassis.frame_bottom = -0.2;
        c.chassis.plough[0] = -0.6;
        c.chassis.plough[1] = 3.2;
        c.chassis.corner_g = 0.55;
        c.chassis.tyre_kt = 0.035;
        c.chassis.relax = 0.3;
        c.chassis.rear_grip = 1.15;
        c.chassis.brake_front = 0.65;
        c.chassis.traction = true;
        c.chassis.abs_recover = 14;
        c.chassis.abs_shear = 2.4;
        c.profile = {{-0.2, -0.5}, {-0.2, 3.55}, {-0.05, 3.85}, {0.05, 4.06}, {0.6, 4.06}, {0.72, 2.75}, {1.75, 1.85},
                     {1.78, -1.36}, {0.12, -1.43}, {-0.05, -1.0}};
        c.half_width = 0.95;
        return c;
    }();
    return s;
}
/// CREW_WAGON: an old ~2.5 t estate with four-wheel drive.
inline const CarSpec& crew_wagon() {
    static const CarSpec s = [] {
        CarSpec c;
        c.name = "CREW WAGON";
        c.model = "CW-70";
        c.mass = 2500;
        c.chassis.tyre = {{95000, 5800}, {105000, 6400}, 0.2, 0.3};
        c.chassis.drive = {22, 3.5, 19000, 80000, 0.6, 550, 20000, 10000, 40000, 30000, 75, true};
        c.chassis.frame_bottom = -0.03;
        c.chassis.plough[0] = -0.9;
        c.chassis.plough[1] = 3.4;
        c.chassis.corner_g = 0.5;
        c.chassis.tyre_kt = 0.035;
        c.chassis.relax = 0.3;
        c.chassis.rear_grip = 1.15;
        c.chassis.brake_front = 0.65;
        c.chassis.traction = true;
        c.chassis.abs_recover = 14;
        c.chassis.abs_shear = 2.4;
        c.profile = {{-0.03, -0.75}, {-0.03, 3.4}, {0.05, 3.85}, {0.86, 3.83}, {0.92, 2.5}, {1.42, 1.9}, {1.42, -1.0}, {0.1, -1.17}};
        c.half_width = 0.98;
        return c;
    }();
    return s;
}

class Car : public Chassis {
public:
    const CarSpec& spec;
    CarRig& rig;
    double odometer = 0;  // metres driven

    Car(sim::World& world, CarRig& r, const CarSpec& s, double x, double z, double yaw = 0)
        : Chassis(world, s.chassis, r.kingpin_x, x, world.terrain().height_at(x, z) + r.wheels[0].radius + 0.15, z, yaw),
          spec(s), rig(r) {
        // One hull for the body, from its side profile.
        std::vector<float> hull;
        for (double hx : {-s.half_width, s.half_width})
            for (const auto& p : s.profile)
                for (double v : {hx, p[0], p[1]}) hull.push_back(float(v));
        add_hull(hull, float(s.mass), 0.35f, groups::vehicle);
        add_wheels(r.wheels);
        sync_visual();
    }

    Rig& model() override { return rig.rig; }
    void state(StateIo& io) override {
        Chassis::state(io);
        io.tally(odometer);
    }
    void step(double dt, const Input& in) override {
        must(read_body());
        steer_step(dt, in);
        sync_visual();
        update_wheel_colliders();
        tyres(dt, in);
        odometer += speed() * dt;
    }
    void sync_visual() {
        sync_root();
        const auto a = wheel_angles(steer);
        rig.pose(a[0], a[1]);
    }
    /// After the physics: the body's new pose, the wheels' spin and droop.
    void update_visual() override {
        must(read_body());
        sync_visual();
        wheel_visuals(rig.rig);
    }
};

}  // namespace machines
