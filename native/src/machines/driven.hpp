// The machines that drive in the app: the excavator (6.5c-1, excavator.hpp), the wheel loader, the backhoe
// loader and the motor grader (6.5c-3, loader.hpp, backhoe.hpp, grader.hpp), the two dozers (6.5c-2,
// dozer.hpp), and the Fleet's two dump trucks and two cars, each on its chassis (6.5b, truck.hpp, car.hpp), at
// the Fleet's spawn spots and in the browser's order (main.ts), stepped where the browser steps its machines (the active machine takes the
// player's controls, the others an idle input; the excavator is the active one at the start, as in the
// browser), and their Fleet placements moved to their bodies each frame. They share one register of
// machines being pushed by a tool (machineContact.ts), and one Stones (stones.ts). The other machines stay where the Fleet put them
// until their own phases (6.5c, 6.5d).
#pragma once

#include "machines/backhoe.hpp"
#include "machines/car.hpp"
#include "machines/dozer.hpp"
#include "machines/excavator.hpp"
#include "machines/fleet.hpp"
#include "machines/grader.hpp"
#include "machines/loader.hpp"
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
        size_t placed = 0;             // index into Fleet::placed
        Vec3 start{};                  // where it began (for the smoke run's check)
    };

    /// The chassis for each of the Fleet's driven rigs that loaded. The world must outlive this.
    Driven(sim::World& world, Fleet& fleet) : fleet_(fleet), stones_(world.terrain()) {
        constexpr double PI = std::numbers::pi;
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
            if (e.chassis) e.chassis->water_at = [&world](double x, double z) { return double(world.depth_at(x, z)); };
            e.machine->pushed = &pushed_;
            const auto t = e.machine->translation();
            e.start = Vec3{t[0], t[1], t[2]};
            list_.push_back(std::move(e));
        };
        // The browser's spawn spots (main.ts), as the Fleet uses.
        if (fleet.excavator) add("excavator", std::make_unique<Excavator>(world, *fleet.excavator, 4, 6, PI * 0.85));
        if (fleet.loader) add("loader", std::make_unique<WheelLoader>(world, *fleet.loader, -7, 13, -PI * 0.25));
        if (fleet.backhoe) add("backhoe", std::make_unique<BackhoeLoader>(world, *fleet.backhoe, 9, 17, PI * 0.4));
        if (fleet.dozer) add("dozer BZ-24", std::make_unique<Dozer>(world, stones_, *fleet.dozer, 30, -1.5, PI * 0.25));
        if (fleet.crawler) add("dozer CZ-7", std::make_unique<Dozer>(world, stones_, *fleet.crawler, 33, -6, PI * 0.25));
        if (fleet.grader) add("grader", std::make_unique<MotorGrader>(world, *fleet.grader, -16, 2, -PI * 0.5));
        if (fleet.truck) add("truck", std::make_unique<DumpTruck>(world, world.grains(), *fleet.truck, 12, -4, PI * 0.62));
        if (fleet.hauler) add("hauler", std::make_unique<DumpTruck>(world, world.grains(), *fleet.hauler, 19, -11, PI * 0.62));
        if (fleet.car) add("car", std::make_unique<Car>(world, *fleet.car, site_car(), -3, -1, -PI * 0.3));
        if (fleet.wagon) add("wagon", std::make_unique<Car>(world, *fleet.wagon, crew_wagon(), -16, -12, -PI * 0.75));
        sync();
    }

    /// One fixed step: the active machine takes `controls`, the rest an idle input (main.ts).
    void step(double dt, const Input& controls) {
        const Input idle{};
        for (size_t i = 0; i < list_.size(); ++i) list_[i].machine->step(dt, i == active_ ? controls : idle);
    }
    /// Per frame, after the steps: each machine's model posed from its body and its placement moved there.
    void sync() {
        for (auto& e : list_) {
            e.machine->update_visual();
            fleet_.placed[e.placed].root = e.machine->root;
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

private:
    Fleet& fleet_;
    PushedRegistry pushed_;
    Stones stones_;
    std::vector<Entry> list_;
    size_t active_ = 0;
};

}  // namespace machines
