// The machines that drive in the app (Phase 6.5b): the Fleet's two cars and two dump trucks, each on its
// chassis (car.hpp, truck.hpp) at the Fleet's spawn spot, stepped where the browser steps its machines
// (main.ts: the active machine takes the player's controls, the others an idle input), and their Fleet
// placements moved to their bodies each frame. The other machines stay where the Fleet put them until
// their own phases (6.5c, 6.5d).
#pragma once

#include "machines/car.hpp"
#include "machines/fleet.hpp"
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
        std::unique_ptr<Chassis> chassis;
        size_t placed = 0;             // index into Fleet::placed
        Vec3 start{};                  // where it began (for the smoke run's check)
    };

    /// The chassis for each of the Fleet's driven rigs that loaded. The world must outlive this.
    Driven(sim::World& world, Fleet& fleet) : fleet_(fleet) {
        constexpr double PI = std::numbers::pi;
        auto index_of = [&](const std::string& name) -> std::optional<size_t> {
            for (size_t i = 0; i < fleet.placed.size(); ++i)
                if (fleet.placed[i].name == name) return i;
            return std::nullopt;
        };
        auto add = [&](const std::string& name, std::unique_ptr<Chassis> c) {
            const auto i = index_of(name);
            if (!i) return;
            c->water_at = [&world](double x, double z) { return double(world.depth_at(x, z)); };
            const auto t = c->translation();
            list_.push_back({name, std::move(c), *i, Vec3{t[0], t[1], t[2]}});
        };
        // The browser's spawn spots (main.ts), as the Fleet uses.
        if (fleet.truck) add("truck", std::make_unique<DumpTruck>(world, world.grains(), *fleet.truck, 12, -4, PI * 0.62));
        if (fleet.hauler) add("hauler", std::make_unique<DumpTruck>(world, world.grains(), *fleet.hauler, 19, -11, PI * 0.62));
        if (fleet.car) add("car", std::make_unique<Car>(world, *fleet.car, site_car(), -3, -1, -PI * 0.3));
        if (fleet.wagon) add("wagon", std::make_unique<Car>(world, *fleet.wagon, crew_wagon(), -16, -12, -PI * 0.75));
        sync();
    }

    /// One fixed step: the active machine takes `controls`, the rest an idle input (main.ts).
    void step(double dt, const Input& controls) {
        const Input idle{};
        for (size_t i = 0; i < list_.size(); ++i) list_[i].chassis->step(dt, i == active_ ? controls : idle);
    }
    /// Per frame, after the steps: each machine's model posed from its body and its placement moved there.
    void sync() {
        for (auto& e : list_) {
            e.chassis->update_visual();
            fleet_.placed[e.placed].root = e.chassis->root;
        }
    }

    /// How far the machine has gone from where it began, along the ground (m).
    static double travelled(const Entry& e) {
        const auto t = e.chassis->translation();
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
    std::vector<Entry> list_;
    size_t active_ = 0;
};

}  // namespace machines
