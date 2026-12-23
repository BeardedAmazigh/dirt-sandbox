// The machines that drive in the app, every one of the Fleet's: the excavator (6.5c-1, excavator.hpp), the wheel
// loader, the backhoe loader and the motor grader (6.5c-3), the two dozers (6.5c-2), the two dump trucks and two
// cars on their chassis (6.5b), the two truck cranes, the recovery crane, the transporter and the walking
// excavator (6.5d: crane.hpp, recovery.hpp, transporter.hpp, legs.hpp), at the Fleet's spawn spots and in the
// browser's order (main.ts), stepped where the browser steps its machines (the active machine takes the player's
// controls, the others an idle input; the excavator is the active one at the start, as in the browser), and
// their Fleet placements (hook blocks and the trailer included) moved to their bodies each frame. They share one
// register of machines being pushed by a tool (machineContact.ts), and one Stones (stones.ts). As in main.ts: the
// TC-16's hook takes hold of no machine, the recovery crane's hooks not of the truck cranes' hook blocks nor
// theirs of its hooks, and the transporter carries what stands on its deck. Last, the native game's own
// chain trencher, heavy excavator and heavy bulldozer. On the game's map the browser's two dozers are left out, and
// every machine starts before its door of the hangar (fleet.hpp spot).
#pragma once

#include "machines/backhoe.hpp"
#include "machines/car.hpp"
#include "machines/crane.hpp"
#include "machines/dozer.hpp"
#include "machines/excavator.hpp"
#include "machines/fleet.hpp"
#include "machines/grader.hpp"
#include "machines/loader.hpp"
#include "machines/recovery.hpp"
#include "machines/transporter.hpp"
#include "machines/trencher.hpp"
#include "machines/truck.hpp"
#include "sim/world.hpp"

#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

namespace machines {

class Driven {
public:
    struct Entry {
        std::string name;              // as the Fleet places it
        std::unique_ptr<Machine> machine;
        Chassis* chassis = nullptr;      // a wheeled machine, or
        Excavator* excavator = nullptr;  // the excavator, or
        Dozer* dozer = nullptr;          // a dozer, or
        WheelLoader* loader = nullptr;   // the wheel loader, or
        BackhoeLoader* backhoe = nullptr;  // the backhoe loader, or
        MotorGrader* grader = nullptr;   // the motor grader
        TruckCrane* crane = nullptr;     // a truck crane, or
        RecoveryCrane* recovery = nullptr;  // the recovery crane, or
        Transporter* transporter = nullptr;  // the transporter, or
        Trencher* trencher = nullptr;    // the chain trencher
        size_t placed = 0;             // index into Fleet::placed
        /// The machine's other bodies' placements (hook blocks, the trailer): Fleet::placed index, world matrix.
        std::vector<std::pair<size_t, const Mat4*>> parts;
        Vec3 start{};                  // where it began (for the smoke run's check): a saved game's, where it was left
        Vec3 home{};                   // where a new game has it
    };

    /// The chassis for each of the Fleet's driven rigs that loaded. The world must outlive this.
    Driven(sim::World& world, Fleet& fleet) : fleet_(fleet), phys_(world.physics()), stones_(world.terrain()) {
        constexpr double PI = std::numbers::pi;
        stones_.rate = 0.6;  // the game's digging turns up 40% fewer rocks than the browser's (the player's choice)
        auto index_of = [&](const std::string& name) -> std::optional<size_t> {
            for (size_t i = 0; i < fleet.placed.size(); ++i)
                if (fleet.placed[i].name == name) return i;
            return std::nullopt;
        };
        auto add = [&](const std::string& name, std::unique_ptr<Machine> m) {
            const auto i = index_of(name);
            if (!i) return;
            Entry e{name, std::move(m)};
            e.placed = *i;
            e.chassis = dynamic_cast<Chassis*>(e.machine.get());
            e.excavator = dynamic_cast<Excavator*>(e.machine.get());
            e.dozer = dynamic_cast<Dozer*>(e.machine.get());
            e.loader = dynamic_cast<WheelLoader*>(e.machine.get());
            e.backhoe = dynamic_cast<BackhoeLoader*>(e.machine.get());
            e.grader = dynamic_cast<MotorGrader*>(e.machine.get());
            e.crane = dynamic_cast<TruckCrane*>(e.machine.get());
            e.recovery = dynamic_cast<RecoveryCrane*>(e.machine.get());
            e.transporter = dynamic_cast<Transporter*>(e.machine.get());
            e.trencher = dynamic_cast<Trencher*>(e.machine.get());
            auto part = [&](const std::string& n, const Mat4* w) {
                if (const auto k = index_of(n)) e.parts.push_back({*k, w});
            };
            if (e.crane) part(name + " hook", &e.crane->hook_world);
            if (e.recovery)
                for (size_t h = 0; h < e.recovery->hooks.size() && h < 2; ++h) part(h == 0 ? "recovery hook L" : "recovery hook R", &e.recovery->hooks[h].world);
            if (e.transporter) part("transporter trailer", &e.transporter->trailer_world);
            if (e.dozer) e.dozer->game_tuning();  // the game's dozers: rocks piled at the blade push back less
            static const Mat4 world_origin{};  // the ropes are posed in world space
            if (e.crane || e.recovery) part(name + " ropes", &world_origin);
            if (e.chassis) e.chassis->water_at = [&world](double x, double z) { return double(world.depth_at(x, z)); };
            e.machine->pushed = &pushed_;
            const auto t = e.machine->translation();
            e.home = e.start = Vec3{t[0], t[1], t[2]};
            list_.push_back(std::move(e));
        };
        // The browser's spawn spots (main.ts), or the hangar's on the game's map, as the Fleet uses.
        if (fleet.excavator) {
            ExcavatorSpec game;
            game.travel_scale = 1.3;  // the game's excavator travels and turns 30 % faster than the browser's
            const Spot at = spot("excavator", {4, 6, PI * 0.85});
            add("excavator", std::make_unique<Excavator>(world, *fleet.excavator, at.x, at.z, at.yaw, game));
        }
        if (fleet.loader) {
            const Spot at = spot("loader", {-7, 13, -PI * 0.25});
            add("loader", std::make_unique<WheelLoader>(world, *fleet.loader, at.x, at.z, at.yaw));
        }
        if (fleet.backhoe) {
            const Spot at = spot("backhoe", {9, 17, PI * 0.4});
            add("backhoe", std::make_unique<BackhoeLoader>(world, *fleet.backhoe, at.x, at.z, at.yaw));
        }
        if (fleet.dozer) {
            const Spot at = spot("dozer BZ-24", {30, -1.5, PI * 0.25});
            add("dozer BZ-24", std::make_unique<Dozer>(world, stones_, *fleet.dozer, at.x, at.z, at.yaw));
        }
        if (fleet.crawler) {
            const Spot at = spot("dozer CZ-7", {33, -6, PI * 0.25});
            add("dozer CZ-7", std::make_unique<Dozer>(world, stones_, *fleet.crawler, at.x, at.z, at.yaw));
        }
        if (fleet.grader) {
            const Spot at = spot("grader", {-16, 2, -PI * 0.5});
            add("grader", std::make_unique<MotorGrader>(world, *fleet.grader, at.x, at.z, at.yaw));
        }
        if (fleet.truck) {
            const Spot at = spot("truck", {12, -4, PI * 0.62});
            add("truck", std::make_unique<DumpTruck>(world, world.grains(), *fleet.truck, at.x, at.z, at.yaw));
        }
        if (fleet.hauler) {
            const Spot at = spot("hauler", {19, -11, PI * 0.62});
            add("hauler", std::make_unique<DumpTruck>(world, world.grains(), *fleet.hauler, at.x, at.z, at.yaw));
        }
        if (fleet.crane) {
            const Spot at = spot("crane TC-16", {24, 8, PI * 0.5});
            add("crane TC-16", std::make_unique<TruckCrane>(world, *fleet.crane, at.x, at.z, at.yaw));
        }
        if (fleet.crane2) {
            const Spot at = spot("crane MC-60", {-8, 24, PI * 0.5});
            add("crane MC-60", std::make_unique<TruckCrane>(world, *fleet.crane2, at.x, at.z, at.yaw));
        }
        if (fleet.recovery) {
            const Spot at = spot("recovery", {-28, 20, -PI * 0.5});
            add("recovery", std::make_unique<RecoveryCrane>(world, *fleet.recovery, at.x, at.z, at.yaw));
        }
        if (fleet.transporter) {
            const Spot at = spot("transporter", {-24.6, 57, 0.19});
            add("transporter", std::make_unique<Transporter>(world, *fleet.transporter, at.x, at.z, at.yaw));
        }
        if (fleet.car) {
            const Spot at = spot("car", {-3, -1, -PI * 0.3});
            add("car", std::make_unique<Car>(world, *fleet.car, site_car(), at.x, at.z, at.yaw));
        }
        if (fleet.wagon) {
            const Spot at = spot("wagon", {-16, -12, -PI * 0.75});
            add("wagon", std::make_unique<Car>(world, *fleet.wagon, crew_wagon(), at.x, at.z, at.yaw));
        }
        if (fleet.walker) {
            const Spot at = spot("walker", {-4, -14, PI * 0.15});
            add("walker", std::make_unique<Excavator>(world, *fleet.walker, at.x, at.z, at.yaw, walker_spec()));
        }
        if (fleet.trencher) {
            const Spot at = spot("trencher", {TRENCHER_SPOT[0], TRENCHER_SPOT[1], TRENCHER_SPOT[2]});
            add("trencher", std::make_unique<Trencher>(world, stones_, *fleet.trencher, at.x, at.z, at.yaw));
        }
        if (fleet.excavator90) {
            const Spot at = spot("excavator90", {EXCAVATOR90_SPOT[0], EXCAVATOR90_SPOT[1], EXCAVATOR90_SPOT[2]});
            add("excavator90", std::make_unique<Excavator>(world, *fleet.excavator90, at.x, at.z, at.yaw, excavator90_spec()));
        }
        if (fleet.dozer72) {
            const Spot at = spot("dozer BZ-72", {DOZER72_SPOT[0], DOZER72_SPOT[1], DOZER72_SPOT[2]});
            add("dozer BZ-72", std::make_unique<Dozer>(world, stones_, *fleet.dozer72, at.x, at.z, at.yaw));
        }
        // Who takes hold of what (main.ts).
        TruckCrane* tc16 = nullptr;
        std::vector<TruckCrane*> cranes;
        RecoveryCrane* rec = nullptr;
        for (auto& e : list_) {
            bodies_.push_back(e.machine->body);
            if (e.crane) { cranes.push_back(e.crane); if (e.name == "crane TC-16") tc16 = e.crane; }
            if (e.recovery) rec = e.recovery;
            if (e.transporter) transporter_ = e.transporter;
        }
        if (tc16) tc16->no_lift.insert(bodies_.begin(), bodies_.end());
        if (rec) {
            for (auto* c : cranes) rec->no_lift.insert(c->hook);
            for (DirtBody h : rec->hook_bodies())
                for (auto* c : cranes) c->no_lift.insert(h);
        }
        sync();
    }

    /// One fixed step: the active machine takes `controls`, the rest an idle input (main.ts).
    void step(double dt, const Input& controls) {
        const Input idle{};
        // What rides on the transporter's deck: woken with it while it is driven (it moves under them).
        if (transporter_) {
            transporter_->update_carried(bodies_);
            bool driven = active().transporter == transporter_;
            for (size_t i = 0; i < list_.size(); ++i)
                if (remote_on_.size() > i && remote_on_[i] && list_[i].transporter == transporter_) driven = true;
            if (driven && !transporter_->carried.empty()) (void)phys_.wake_up(transporter_->carried, true);
        }
        for (size_t i = 0; i < list_.size(); ++i) {
            const bool remote = i < remote_on_.size() && remote_on_[i];
            list_[i].machine->step(dt, remote ? remote_[i] : i == active_ ? controls : idle);
        }
    }
    /// Multiplayer (docs/NATIVE_MULTIPLAYER.md): machine i takes another player's controls from now on, in place of
    /// the idle input (and of this player's, should it be the active one).
    void drive_remote(size_t i, const Input& in) {
        if (i >= list_.size()) return;
        if (remote_.size() != list_.size()) { remote_.assign(list_.size(), {}); remote_on_.assign(list_.size(), 0); }
        remote_[i] = in;
        remote_on_[i] = 1;
    }
    /// Machine i is no other player's any more.
    void release(size_t i) {
        if (i < remote_on_.size()) remote_on_[i] = 0;
    }
    bool remote(size_t i) const { return i < remote_on_.size() && remote_on_[i]; }
    /// Per frame, after the steps: each machine's model posed from its body and its placement moved there.
    void sync() {
        for (auto& e : list_) {
            e.machine->update_visual();
            fleet_.placed[e.placed].root = e.machine->root;
            for (const auto& [k, w] : e.parts) fleet_.placed[k].root = *w;
        }
    }

    /// How far the machine has gone from where it began, along the ground (m).
    static double travelled(const Entry& e) {
        const auto t = e.machine->translation();
        return std::hypot(t[0] - e.start.x, t[2] - e.start.z);
    }

    size_t size() const { return list_.size(); }
    bool empty() const { return list_.empty(); }
    Entry& active() { return list_[active_]; }
    const Entry& active() const { return list_[active_]; }
    const std::vector<Entry>& entries() const { return list_; }
    /// The next machine takes the controls (V / Tab).
    void next() {
        if (!list_.empty()) active_ = (active_ + 1) % list_.size();
    }
    /// A machine picked by its place in the list (the top bar's pictures).
    void select(size_t i) {
        if (i < list_.size()) active_ = i;
    }
    size_t active_index() const { return active_; }
    Entry& at(size_t i) { return list_[i]; }

    /// main.ts WALKER_SPEC.
    static ExcavatorSpec walker_spec() { return {"WALKING EXCAVATOR", "STRIDER", 100000, 12000, 640000, 480000, 65}; }
    /// The heavy excavator: 90 t with its arm (17 t) and bucket (5 t). As far as its joints go nothing of the arm touches
    /// (art/HeavyExcavator_90T checks it); everything moves slower than the EX-22's.
    static ExcavatorSpec excavator90_spec() {
        ExcavatorSpec s;
        s.name = "HEAVY EXCAVATOR";
        s.model = "EX-90";
        s.mass = 68000;
        s.arm_mass = 17000;
        s.arm_force = 460000;
        s.swing_torque = 420000;
        s.travel_scale = 1.1;
        s.joints = {{{0, 0, 20, 14}, {-42, 58, 14, 24}, {-125, -32, 18, 32}, {-150, 3, 32, 60}}};
        ExcavatorBuild& b = s.build;
        b.drive = 90.0 / 26;  // the weight on the tracks over the EX-22's
        b.grip_ease = 4;
        b.frame_mass = 11000;
        b.car_mass = 8000;
        b.house_mass = 38000;
        b.bucket_mass = 5000;
        b.frame_r = 0.42;
        b.car_y = 0.53;
        b.car_half[0] = 0.32;
        b.car_half[1] = 1.15;
        b.house_half[0] = 1.75;
        b.house_half[1] = 0.95;
        b.house_half[2] = 2.9;
        b.house_at[0] = 1.95;
        b.house_at[1] = -1.45;
        b.boom_r = 0.5;
        b.stick_r = 0.42;
        b.bucket_scale = 1.7;
        b.full_load = 4.7;
        b.belly_y = 0.12;
        b.belly_scale = 1.4;
        return s;
    }

private:
    Fleet& fleet_;
    dirt::Physics& phys_;
    PushedRegistry pushed_;
    std::vector<DirtBody> bodies_;
    Transporter* transporter_ = nullptr;
    Stones stones_;

public:
    /// The stones the machines turn up (stones.ts): the app wires them to the boulders and the grains' native cuts.
    Stones& stones() { return stones_; }

private:
    std::vector<Entry> list_;
    size_t active_ = 0;
    std::vector<Input> remote_;
    std::vector<uint8_t> remote_on_;
};

}  // namespace machines
