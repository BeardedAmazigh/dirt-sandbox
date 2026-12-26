// The machines that drive in the app, every one of the Fleet's: the excavator (6.5c-1, excavator.hpp), the wheel
// loader, the backhoe loader and the motor grader (6.5c-3), the two dozers (6.5c-2), the two dump trucks and two
// cars on their chassis (6.5b), the two truck cranes, the recovery crane, the transporter and the walking
// excavator (6.5d: crane.hpp, recovery.hpp, transporter.hpp, track_modules.hpp), at the Fleet's spawn spots and in the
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
#include "machines/planted.hpp"
#include "machines/recovery.hpp"
#include "machines/transporter.hpp"
#include "machines/trencher.hpp"
#include "machines/truck.hpp"
#include "sim/world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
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
        double home_ground = 0;          // the ground's height there, then;
        std::vector<double> new_state;   // its joints and tools as a new game has them, and
        std::vector<float> new_poses;    // its moving bodies' poses (7 floats each)
    };

    /// The chassis for each of the Fleet's driven rigs that loaded. The world must outlive this.
    Driven(sim::World& world, Fleet& fleet) : fleet_(fleet), phys_(world.physics()), stones_(world.terrain()) {
        stones_.rate = 0.6;  // the game's digging turns up 40% fewer rocks than the browser's (the player's choice)
        put_in(world, fleet, 0);
        originals_ = list_.size();
        relations(0);
        sync();
    }

    /// One more machine of a type that is out already, while the world is being made (a room with several of a type,
    /// docs/NATIVE_MULTIPLAYER.md): `one` is build_fleet's of it alone. It stands before the free door
    /// nearest its type's, or in front of what stands there. Returns its place in the list; nothing, and the list as it was, if it could not be made.
    std::optional<size_t> add_copy(sim::World& world, std::unique_ptr<Fleet> one) {
        if (!one || one->placed.empty()) return std::nullopt;
        Fleet& f = *one;
        const size_t i = list_.size(), at = fleet_.adopt(std::move(one));
        put_in(world, f, at);
        if (list_.size() == i) return std::nullopt;
        relations(i);
        standing_ = true;
        const bool placed = to_hangar(i, world.terrain());
        standing_ = false;
        if (!placed) return std::nullopt;
        const auto t = list_[i].machine->translation();
        list_[i].start = Vec3{t[0], t[1], t[2]};
        sync();
        return i;
    }
    /// How many machines the game has without those: the first of the list.
    size_t originals() const { return originals_; }
    /// How many of each type there are.
    Counts counts() const {
        Counts c{};
        for (const auto& e : list_)
            if (const int k = type_of(e.name); k >= 0) ++c[size_t(k)];
        return c;
    }

private:
    /// A machine for each rig of `fleet`, whose placements begin at `offset` in the whole fleet's.
    void put_in(sim::World& world, Fleet& fleet, size_t offset) {
        constexpr double PI = std::numbers::pi;
        const size_t first = list_.size();
        auto index_of = [&](const std::string& name) -> std::optional<size_t> {
            for (size_t i = 0; i < fleet.placed.size(); ++i)
                if (fleet.placed[i].name == name) return i;
            return std::nullopt;
        };
        auto add = [&](const std::string& name, std::unique_ptr<Machine> m) {
            const auto i = index_of(name);
            if (!i) return;
            Entry e{name, std::move(m)};
            e.placed = offset + *i;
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
                if (const auto k = index_of(n)) e.parts.push_back({offset + *k, w});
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
            e.machine->planted = mapgen::highland();
            const auto t = e.machine->translation();
            e.home = e.start = Vec3{t[0], t[1], t[2]};
            e.home_ground = world.terrain().height_at(t[0], t[2]);
            StateIo io;
            e.machine->state(io);
            e.new_state = std::move(io.v);
            const auto moving = e.machine->moving_bodies();
            e.new_poses.resize(moving.size() * 7);
            (void)phys_.read_poses(moving, e.new_poses);
            list_.push_back(std::move(e));
        };
        // The browser's spawn spots (main.ts), or the hangar's on the game's map, as the Fleet uses.
        if (fleet.excavator) {
            const Spot at = spot("excavator", {4, 6, PI * 0.85});
            add("excavator", std::make_unique<Excavator>(world, *fleet.excavator, at.x, at.z, at.yaw, excavator_spec()));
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
        if (fleet.breaker) {
            const Spot at = spot("breaker", {BREAKER_SPOT[0], BREAKER_SPOT[1], BREAKER_SPOT[2]});
            add("breaker", std::make_unique<Excavator>(world, *fleet.breaker, at.x, at.z, at.yaw, breaker_spec()));
        }
        if (fleet.rock_handler) {
            const Spot at = spot("rock handler", {ROCK_HANDLER_SPOT[0], ROCK_HANDLER_SPOT[1], ROCK_HANDLER_SPOT[2]});
            add("rock handler", std::make_unique<Excavator>(world, *fleet.rock_handler, at.x, at.z, at.yaw, rock_handler_spec()));
        }
        // The game's buckets and beds carry pieces of rock.
        if (mapgen::highland())
            for (size_t i = first; i < list_.size(); ++i) {
                auto& e = list_[i];
                if (e.excavator) e.excavator->hollow();
                if (e.loader) e.loader->hollow();
                if (e.backhoe) e.backhoe->hollow();
                if (auto* t = dynamic_cast<DumpTruck*>(e.machine.get())) t->open_bed();
            }
    }
    /// Who takes hold of what (main.ts), the machines from the `from`th on being new.
    void relations(size_t from) {
        for (size_t i = from; i < list_.size(); ++i) {
            bodies_.push_back(list_[i].machine->body);
            if (list_[i].transporter) transporters_.push_back(list_[i].transporter);
        }
        for (auto& e : list_) {
            if (e.crane && e.name == "crane TC-16") e.crane->no_lift.insert(bodies_.begin(), bodies_.end());
            if (!e.recovery) continue;
            for (auto& o : list_) {
                if (!o.crane) continue;
                e.recovery->no_lift.insert(o.crane->hook);
                for (DirtBody h : e.recovery->hook_bodies()) o.crane->no_lift.insert(h);
            }
        }
    }

public:
    /// One fixed step: the active machine takes `controls`, the rest an idle input (main.ts).
    void step(double dt, const Input& controls) {
        const Input idle{};
        // What rides on the transporter's deck: woken with it while it is driven (it moves under them).
        for (Transporter* t : transporters_) {
            t->update_carried(bodies_);
            bool driven = active().transporter == t;
            for (size_t i = 0; i < list_.size(); ++i)
                if (remote(i) && list_[i].transporter == t) driven = true;
            if (driven && !t->carried.empty()) (void)phys_.wake_up(t->carried, true);
        }
        for (size_t i = 0; i < list_.size(); ++i) {
            list_[i].machine->step(dt, remote(i) ? remote_[i] : i == active_ ? controls : idle);
            hold_ground(phys_, *list_[i].machine, dt);
        }
    }
    /// What hangs from the cranes' hooks and in the grapples now.
    void hanging(std::vector<DirtBody>& out) const {
        out.clear();
        for (const auto& e : list_) {
            if (e.crane && e.crane->load_body != DIRT_NONE) out.push_back(e.crane->load_body);
            if (e.recovery)
                for (const DirtBody b : e.recovery->loads()) out.push_back(b);
            if (e.excavator && e.excavator->grip)
                for (const auto& h : e.excavator->grip->held) out.push_back(h.body);
        }
    }
    /// Multiplayer (docs/NATIVE_MULTIPLAYER.md): machine i takes another player's controls from now on, in place of
    /// the idle input (and of this player's, should it be the active one).
    void drive_remote(size_t i, const Input& in) {
        if (i >= list_.size()) return;
        if (remote_.size() != list_.size()) { remote_.resize(list_.size()); remote_on_.resize(list_.size(), 0); }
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

    /// m.resetContacts(): each machine's own.
    static void reset_contacts(Entry& e) {
        if (e.transporter) e.transporter->reset_contacts();
        else if (e.crane) e.crane->reset_contacts();
        else if (e.chassis) e.chassis->reset_contacts();
        else if (e.excavator) e.excavator->reset_contacts();
        else if (e.dozer) e.dozer->reset_contacts();
        else if (e.trencher) e.trencher->reset_contacts();
        else if (e.recovery) e.recovery->reset_contacts();
        else if (e.loader) e.loader->reset_contacts();
        else if (e.backhoe) e.backhoe->reset_contacts();
        else if (e.grader) e.grader->reset_contacts();
    }
    /// The hard reset: machine i made new before its own door of the hangar, or where another machine stands there (another
    /// player's of the same type, say) right in front of that one; failing that (the ground is dug up) in the nearest free bay. Its joints and tools are as a new game
    /// has them; what it has done, and a truck's load, stay. False: no room was found, nothing is changed.
    bool to_hangar(size_t i, const sim::World::Terrain& terrain) {
        if (i >= list_.size()) return false;
        Entry& e = list_[i];
        const auto place = hangar_place(e, terrain);
        if (!place) return false;
        const Vec3 by{(*place)[0] - e.home.x, (*place)[1], (*place)[2] - e.home.z};
        e.machine->let_go();
        const auto moving = e.machine->moving_bodies();
        std::vector<float> poses = e.new_poses, still(moving.size() * 6, 0.f);
        for (size_t k = 0; k < moving.size(); ++k) {
            poses[k * 7] = float(poses[k * 7] + by.x);
            poses[k * 7 + 1] = float(poses[k * 7 + 1] + by.y);
            poses[k * 7 + 2] = float(poses[k * 7 + 2] + by.z);
        }
        (void)phys_.set_poses(moving, poses, true);
        (void)phys_.set_velocities(moving, still, true);
        StateIo io;
        io.v = e.new_state;
        io.loading = io.fresh = true;
        e.machine->state(io);
        reset_contacts(e);
        if (e.chassis) (void)e.chassis->read_body();
        e.machine->restored();
        return true;
    }

    /// A machine set down somewhere, facing `yaw` (the scripted runs').
    void put(std::string_view name, double x, double z, double yaw, const sim::World::Terrain& terrain, double over = 1) {
        for (auto& e : list_) {
            if (e.name != name) continue;
            const float p[7] = {float(x), float(terrain.height_at(x, z) + over), float(z), 0, float(std::sin(yaw / 2)), 0, float(std::cos(yaw / 2))};
            (void)phys_.set_poses(std::span(&e.machine->body, 1), p, true);
            e.machine->restored();
            e.start = {x, double(p[1]), z};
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

    /// The game's excavators over what they first were in it: 30 % faster forwards (and turning), 15 % backing up; and
    /// their buckets always come up out of the ground.
    static ExcavatorSpec game_excavator(ExcavatorSpec s) {
        s.reverse_scale = s.travel_scale * 1.15;
        s.travel_scale *= 1.3;
        s.comes_up = true;
        return s;
    }
    /// The game's EX-22: it travelled and turned 30 % faster than the browser's, and now as game_excavator.
    static ExcavatorSpec excavator_spec() {
        ExcavatorSpec s;
        s.travel_scale = 1.3;
        return game_excavator(s);
    }
    /// The Walker Mk II, the four-track industrial excavator: the walker's 100 t and its arm (main.ts WALKER_SPEC) on four sprung
    /// track modules of 6.5 t. The chassis carries the engine's and the counterweight's mass low: 2.3 m up in all.
    static ExcavatorSpec walker_spec() {
        ExcavatorSpec s{"WALKER MK II", "FOUR-TRACK", 100000, 12000, 640000, 480000, 65};
        s.top_speed = 9 / 3.6;
        ExcavatorBuild& b = s.build;
        b.drive = 114.0 / 26 / 2;  // of each module's motor: as strong for the weight as the EX-22's two
        b.grip_ease = 4;
        b.frame_mass = 6500;
        b.car_mass = 49000;
        b.house_mass = 25000;
        b.car_y = -0.66;
        b.car_half[0] = 1.5;
        b.car_half[1] = 3.5;
        b.house_half[0] = 2.55;
        b.house_half[1] = 1.875;
        b.house_half[2] = 3;
        b.house_at[0] = 3.15;
        b.house_at[1] = -1.275;
        b.bucket_scale = 1.5;
        b.belly_y = -1.2;
        b.belly_scale = 2.1;
        return game_excavator(s);
    }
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
        s.top_speed = 9 / 3.6;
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
        return game_excavator(s);
    }
    /// The rock breaker: 36 t with its arm (5.2 t) and hammer (3.2 t), as far as its joints go nothing of the arm touches
    /// (art/HydraulicBreakerExcavator checks it).
    static ExcavatorSpec breaker_spec() {
        ExcavatorSpec s;
        s.name = "ROCK BREAKER";
        s.model = "RB-36";
        s.mass = 27600;
        s.arm_mass = 5200;
        s.arm_force = 230000;
        s.swing_torque = 130000;
        s.travel_scale = 1.15;
        s.joints = {{{0, 0, 23, 20}, {-42, 58, 17, 32}, {-125, -32, 22, 40}, {-92, 40, 36, 70}}};
        s.start = {{28, -100, -30}};
        s.hammer = ExcavatorSpec::Hammer{};
        s.top_speed = 11 / 3.6;
        s.firm = {0.11, 0.22};  // the hammer's weight leans it onto the front of its tracks
        ExcavatorBuild& b = s.build;
        b.drive = 36.0 / 26;
        b.grip_ease = 1.6;
        b.frame_mass = 4700;
        b.car_mass = 4200;
        b.house_mass = 14000;
        b.bucket_mass = 3200;
        b.frame_r = 0.33;
        b.car_y = 0.29;
        b.car_half[0] = 0.2;
        b.car_half[1] = 0.8;
        b.house_half[0] = 1.34;
        b.house_half[1] = 0.67;
        b.house_half[2] = 2.2;
        b.house_at[0] = 1.33;
        b.house_at[1] = -1.1;
        b.boom_r = 0.34;
        b.stick_r = 0.28;
        b.belly_y = -0.01;
        b.belly_scale = 1.15;
        return game_excavator(s);
    }
    /// The rock handler: 50 t with its arm (7.8 t) and a grapple (3.6 or 2.9 t), as far as its joints go nothing of the arm
    /// touches (art/HeavyRockHandler50T checks it).
    static ExcavatorSpec rock_handler_spec() {
        ExcavatorSpec s;
        s.name = "ROCK HANDLER";
        s.model = "RH-50";
        s.mass = 38600;
        s.arm_mass = 7800;
        s.arm_force = 420000;
        s.swing_torque = 260000;
        s.travel_scale = 1.1;
        s.joints = {{{0, 0, 21, 18}, {-30, 52, 15, 26}, {-125, -32, 19, 34}, {-92, 20, 32, 60}}};
        s.start = {{28, -62, -56}};
        s.handler = ExcavatorSpec::Handler{};
        s.top_speed = 10 / 3.6;
        ExcavatorBuild& b = s.build;
        b.drive = 50.0 / 26;
        b.grip_ease = 2.2;
        b.frame_mass = 6200;
        b.car_mass = 5200;
        b.house_mass = 21000;
        b.bucket_mass = 3600;
        b.frame_r = 0.36;
        b.car_y = 0.33;
        b.car_half[0] = 0.23;
        b.car_half[1] = 1.0;
        b.house_half[0] = 1.55;
        b.house_half[1] = 0.76;
        b.house_half[2] = 2.6;
        b.house_at[0] = 1.45;
        b.house_at[1] = -1.1;
        b.boom_r = 0.4;
        b.stick_r = 0.32;
        b.belly_y = 0.03;
        b.belly_scale = 1.3;
        return game_excavator(s);
    }

private:
    /// Where there is room for a machine before the hangar: x, how much higher than at its first place, z.
    std::optional<std::array<double, 3>> hangar_place(const Entry& e, const sim::World::Terrain& terrain) {
        using H = mapgen::HangarSite;
        const bool hangar = mapgen::highland();
        const bool wide = e.name == "walker";
        const double behind = [&] {
            for (const auto& p : HANGAR_LINE)
                if (p.name == e.name) return p.behind;
            return 4.0;
        }();
        const double ahead = e.name == "transporter" ? 7.5 : 9.0;
        const double ground0 = e.home_ground;
        const auto own = e.machine->moving_bodies();
        // A capsule lying along the bay, as wide as a machine: does it meet any other's body? And is the ground flat there?
        // Machines made since the last step are unknown to the physics' queries: those that stand facing out, by their place.
        // (The truck cranes' booms reach far over what is in front of them.)
        auto front = [](std::string_view name) { return name == "crane MC-60" ? 26.8 : name == "crane TC-16" ? 12.0 : name == "transporter" ? 7.5 : 9.0; };
        struct Stands { double x, z0, z1, half; };
        std::vector<Stands> stands;
        if (standing_)
            for (const auto& o : list_) {
                if (&o == &e) continue;
                const Vec3 out = Vec3{0, 0, 1}.apply_quaternion(world_quat(o.machine->root));
                if (out.z < 0.98) continue;
                const auto at = o.machine->translation();
                const int k = type_of(o.name);
                stands.push_back({at[0], at[2] - (k < 0 ? 4.0 : HANGAR_LINE[k].behind), at[2] + front(o.name), o.name == "walker" ? 6.0 : 2.4});
            }
        auto free = [&](double x, double z) -> std::optional<double> {
            for (const auto& o : stands)
                if (std::fabs(o.x - x) < o.half + (wide ? 6.0 : 2.4) - 0.01 && z - behind < o.z1 - 0.2 && z + front(e.name) > o.z0 + 0.2) return std::nullopt;
            double lo = 1e9, hi = -1e9;
            for (double dx = -2.5; dx <= 2.5; dx += 1.25)
                for (double dz = -behind; dz <= 5; dz += 1.25) {
                    const double h = terrain.height_at(x + dx, z + dz);
                    lo = std::min(lo, h);
                    hi = std::max(hi, h);
                }
            if (hi - lo > 0.7 && hangar) return std::nullopt;
            constexpr double R = 2.4;
            for (double side : {-3.6, 0.0, 3.6}) {
                if (!wide && side != 0) continue;
                DirtQueryShape q{};
                q.kind = DIRT_QUERY_CAPSULE;
                q.half[0] = float((behind + ahead) / 2 - R);
                q.half[1] = float(R);
                q.collider = DIRT_NONE;
                q.position[0] = float(x + side);
                q.position[1] = float(hi + R + 0.25);
                q.position[2] = float(z + (ahead - behind) / 2);
                q.rotation[0] = 0.70710678f;  // along z
                q.rotation[3] = 0.70710678f;
                const auto met = phys_.shape_contacts(q, groups::machine_query, own);
                if (!met) return std::nullopt;
                for (const auto& c : *met)
                    if (c.distance < 0) return std::nullopt;
            }
            return hi - ground0;
        };
        if (!hangar) {  // the browser's map has none: its first place, or beside it
            for (int ring = 0; ring < 6; ++ring)
                for (int k = 0; k < (ring ? 8 : 1); ++k) {
                    const double x = e.home.x + ring * 8 * std::cos(k * 0.7853981633974483), z = e.home.z + ring * 8 * std::sin(k * 0.7853981633974483);
                    if (const auto up = free(x, z)) return std::array<double, 3>{x, *up, z};
                }
            return std::nullopt;
        }
        std::vector<double> xs;
        for (int k = 0; k < H::SPOTS; ++k) xs.push_back(H::x(k));
        std::sort(xs.begin(), xs.end(), [&](double a, double b) { return std::fabs(a - e.home.x) < std::fabs(b - e.home.x); });
        if (standing_)  // a room without some types has doors free: beside the first one rather than in its way
            for (double x : xs)
                if (const auto up = free(x, e.home.z)) return std::array<double, 3>{x, *up, e.home.z};
        for (double out = 0; out <= 36; out += out == 0 ? behind + ahead : 1.5)  // before its door, or before what stands there, arm and all
            if (const auto up = free(e.home.x, e.home.z + out)) return std::array<double, 3>{e.home.x, *up, e.home.z + out};
        for (const double out : {0.0, 21.0})  // the other doors, then a second line on the apron
            for (double x : xs)
                if (const auto up = free(x, e.home.z + out)) return std::array<double, 3>{x, *up, e.home.z + out};
        if (standing_)  // a full yard: wherever there is room, the nearest rows first, then the ground beside the apron
            for (double out = 0; out <= 60; out += 1.5)
                for (double dx = -84; dx <= 84; dx += 3.5)
                    if (const auto up = free(H::CX + dx, e.home.z + out)) return std::array<double, 3>{H::CX + dx, *up, e.home.z + out};
        return std::nullopt;
    }

    Fleet& fleet_;
    dirt::Physics& phys_;
    PushedRegistry pushed_;
    std::vector<DirtBody> bodies_;
    std::vector<Transporter*> transporters_;
    size_t originals_ = 0;
    bool standing_ = false;  // hangar_place: the physics may not have the other machines yet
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
