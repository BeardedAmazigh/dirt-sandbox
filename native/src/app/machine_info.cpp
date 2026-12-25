// What the HUD and the multiplayer session need of a machine, without any drawing (hud.hpp): its figures, its gear, its reset.
#include "app/hud.hpp"

#include <algorithm>
#include <cmath>

namespace app::hud {

using machines::Driven;

Info info_of(Driven::Entry& e) {
    Info i;
    i.speed = e.machine->speed();
    if (auto* x = e.excavator) {
        // excavator.ts: the spec's name, model and travel label; the walker is special.
        i.name = x->spec.name;
        i.model = x->spec.model;
        i.travel_label = "TRACKS";
        i.special = bool(x->modules);
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        if (x->spec.hammer) {
            i.load_label = "HAMMER";
            i.load_unit = "/s";
            i.capacity = x->spec.hammer->blows;
            i.load = x->hammering ? i.capacity : 0;
        }
        if (x->grip) {
            const bool sorting = x->rig.rig.at(x->rig.grapple->tools[1].root).visible;  // (as a guest sees it too)
            i.model += sorting ? " \xC2\xB7 SORTING GRAPPLE" : " \xC2\xB7 ROCK GRAPPLE";
            i.load_label = "GRAPPLE";
            i.load_unit = "t";
            i.load = x->grip->load() / 1000;
            i.capacity = x->lift_capacity() / 1000;
        }
        i.moved = x->moved;
        i.top_speed = machines::excavator_detail::TRAVEL.max_speed * x->spec.travel_scale;
    } else if (auto* x = e.loader) {
        i.name = "WHEEL LOADER";
        i.model = "WL-19";
        i.travel_label = "WHEELS";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.backhoe) {
        const bool loader = x->seat == machines::BackhoeLoader::Seat::loader;
        i.name = "BACKHOE LOADER";
        i.model = "BL-8";
        i.travel_label = loader ? "WHEELS" : "BRAKED";
        i.load_label = loader ? "LOADER" : "BACKHOE";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.dozer) {
        i.name = x->spec.name;
        i.model = x->spec.model;
        i.travel_label = "TRACKS";
        i.load_label = "BLADE";
        i.load = x->load;
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.trencher) {
        i.name = "CHAIN TRENCHER";
        i.model = "CT-19";
        i.travel_label = "TRACKS";
        i.load_label = "DEPTH";
        i.load_unit = "m";
        i.load = x->depth;
        i.capacity = machines::Trencher::DEPTH;
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.grader) {
        i.name = "MOTOR GRADER";
        i.model = "MG-14";
        i.travel_label = "WHEELS";
        i.load_label = "BLADE";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved;
        i.top_speed = x->top_speed();
    } else if (auto* x = e.recovery) {
        i.name = "RECOVERY CRANE";
        i.model = "RC-30";
        i.travel_label = "TRACKS";
        i.load_label = "HOOK";
        i.load_unit = i.moved_unit = "t";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved();
        i.top_speed = x->top_speed();
    } else if (auto* x = e.crane) {
        const bool mc = e.name == "crane MC-60";
        i.name = mc ? "MOBILE CRANE" : "TRUCK CRANE";
        i.model = mc ? "MC-60" : "TC-16";
        i.travel_label = "WHEELS";
        i.load_label = "HOOK";
        i.load_unit = i.moved_unit = "t";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved();
        i.top_speed = x->top_speed();
    } else if (auto* x = e.transporter) {
        i.name = "TRANSPORTER";
        i.model = "TL-60";
        i.travel_label = "WHEELS";
        i.load_label = "DECK";
        i.load_unit = i.moved_unit = "t";
        i.moved_label = "HAULED";
        i.load = x->load();
        i.capacity = x->bucket_capacity();
        i.moved = x->moved();
        i.top_speed = x->top_speed();
    } else if (auto* x = dynamic_cast<machines::DumpTruck*>(e.machine.get())) {
        i.name = x->tspec.name;
        i.model = x->tspec.model;
        i.travel_label = "WHEELS";
        i.load_label = "BODY";
        i.load = x->load();
        i.capacity = x->tspec.capacity;
        i.moved = x->bed.poured;
        i.top_speed = x->top_speed();
    } else if (auto* x = dynamic_cast<machines::Car*>(e.machine.get())) {
        i.name = x->spec.name;
        i.model = x->spec.model;
        i.travel_label = "WHEELS";
        i.no_load = true;
        i.moved_label = "DRIVEN";
        i.moved_unit = "m";
        i.capacity = 1;
        i.moved = x->odometer;
        i.top_speed = x->top_speed();
    } else if (e.chassis) {
        i.name = e.name;
        i.travel_label = "WHEELS";
        i.top_speed = e.chassis->top_speed();
    }
    return i;
}

void apply_gear(Driven::Entry& e, Gear& g, machines::Input& c) {
    if (g.cruise) {
        if (c.throttle < -0.05) g.cruise = false;
        else c.throttle = 1;
    }
    const double share = g.share();
    if (e.chassis) e.chassis->speed_limit = share;
    else c.throttle *= share;
}

void reset_machine(sim::World& world, Driven::Entry& e) {
    auto& m = *e.machine;
    auto& phys = world.physics();
    const auto t = m.translation();
    const double y = world.terrain().height_at(t[0], t[2]) + 1.5;
    // new Euler().setFromQuaternion(root.quaternion, 'YXZ').y
    const auto q = machines::world_quat(m.root);
    const double m11 = 1 - 2 * (q.y * q.y + q.z * q.z), m13 = 2 * (q.x * q.z + q.w * q.y);
    const double m23 = 2 * (q.y * q.z - q.w * q.x), m31 = 2 * (q.x * q.z - q.w * q.y), m33 = 1 - 2 * (q.x * q.x + q.y * q.y);
    const double yaw = std::abs(std::clamp(m23, -1.0, 1.0)) < 0.9999999 ? std::atan2(m13, m33) : std::atan2(-m31, m11);
    const float pose[7] = {float(t[0]), float(y), float(t[2]), 0, float(std::sin(yaw / 2)), 0, float(std::cos(yaw / 2))};
    const float zero[6] = {0, 0, 0, 0, 0, 0};
    (void)phys.set_poses(std::span(&m.body, 1), pose, true);
    (void)phys.set_velocities(std::span(&m.body, 1), zero, true);
    if (e.transporter) e.transporter->bring_trailer();
    Driven::reset_contacts(e);
}

}  // namespace app::hud
