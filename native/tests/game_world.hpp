// The game's whole world without its picture, for the tests that need all of it (save_tests, scene_tests).
#pragma once

#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "render/model_pack.hpp"
#include "save/save_game.hpp"
#include "scenery/breaking.hpp"
#include "scenery/forest.hpp"
#include "scenery/rocks.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <stdexcept>

/// The game's world as App::init_world makes it, without the renderer.
struct Game {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<machines::Fleet> fleet;
    std::unique_ptr<scenery::Forest> forest;
    std::unique_ptr<scenery::Boulders> boulders;
    std::unique_ptr<scenery::Rocks> rocks;
    std::unique_ptr<scenery::Props> props;
    std::unique_ptr<machines::Driven> driven;
    std::vector<scenery::TreeHitter> hitters;
    machines::Input in;

    Game(core::Jobs& jobs, const std::string& models, const std::string& own, const machines::Counts& counts = machines::one_of_each()) {
        auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
        if (!made) throw std::runtime_error(made.error().message);
        world = std::move(*made);
        auto& W = *world;
        auto& T = W.terrain();
        std::string err;
        const auto veg = render::load_model_pack(models + "/vegetation.glb", &err), pack = render::load_model_pack(models + "/rocks.glb", &err);
        if (!veg || !pack) throw std::runtime_error(err);
        std::vector<scenery::RockShape> shapes;
        for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) {
            const auto& g = pack->geo.at("rock" + std::to_string(v));
            shapes.push_back({&g.position, g.position});
        }
        fleet = machines::build_fleet(T, models, own, "", counts);
        forest = std::make_unique<scenery::Forest>(W.physics(), T, scenery::place_trees(T), *veg, [] { return 0.5; });
        boulders = std::make_unique<scenery::Boulders>(W.physics(), T, shapes, false, scenery::Boulders::GAME_MAX);
        boulders->dug_groups = scenery::Boulders::DUG_DEBRIS;
        rocks = std::make_unique<scenery::Rocks>(W.physics(), T, shapes);
        props = std::make_unique<scenery::Props>(W.physics(), T);
        driven = std::make_unique<machines::Driven>(W, *fleet);
        struct Level { double height_at(double, double) const { return 0; } };
        for (size_t t = 0; t < counts.size(); ++t)  // (App::make_copies)
            for (int k = 1; k < counts[t]; ++k)
                if (!driven->add_copy(W, machines::build_fleet(Level{}, models, own, std::string(machines::HANGAR_LINE[t].name)))) throw std::runtime_error("no copy");
        driven->stones().spawn_boulder = [this](double x, double y, double z, double s, double vx, double vy, double vz) {
            return boulders->spawn(x, y, z, s, vx, vy, vz) != nullptr;
        };
        for (const auto& e : driven->entries()) {
            auto* m = e.machine.get();
            for (sim::Bucket* bk : m->tools())
                hitters.push_back({m->body, [&W, bk](double x, double z, double r, double y0, double y1) { return W.grains().bucket_touches(*bk, x, z, r, y0, y1); },
                                   [bk] { return machines::world_pos(bk->world); }, [m] { return m->swing_speed(); }});
            if (m->tools().empty())
                hitters.push_back({m->body, [](double, double, double, double, double) { return false; },
                                   [m] { const auto t = m->translation(); return three::Vec3{t[0], t[1], t[2]}; }, [m] { return m->swing_speed(); }});
        }
        W.before_physics = [this](sim::World&) { forest->before_step(hitters); };
        W.after_physics = [this](sim::World& w) {
            boulders->surface(w.terrain(), sim::World::STEP);
            forest->step(sim::World::STEP, hitters);
            props->step(sim::World::STEP, hitters);
        };
        W.before_step = [this](sim::World&) { driven->step(sim::World::STEP, in); };
    }
    save::Parts parts() { return {*world, driven.get(), boulders.get(), forest.get(), props.get(), rocks.get()}; }
    void run(double seconds) {
        for (int k = 0; k < int(seconds * 60); ++k) {
            auto r = world->frame(sim::World::STEP);
            if (!r) throw std::runtime_error(r.error().message);
            driven->sync();
            if (r->surface) {
                const auto& s = *r->surface;
                forest->on_surface_changed(world->terrain(), s[0], s[1], s[2], s[3]);
                props->on_surface_changed(world->terrain(), s[0], s[1], s[2], s[3]);
            }
        }
    }
    machines::Driven::Entry& at(const std::string& name) {
        for (size_t i = 0; i < driven->size(); ++i)
            if (driven->at(i).name == name) return driven->at(i);
        throw std::runtime_error("no " + name);
    }
    /// A machine put down somewhere, facing yaw, a little over the ground.
    void put(const std::string& name, double x, double z, double yaw) {
        auto* m = at(name).machine.get();
        const float p[7] = {float(x), float(world->terrain().height_at(x, z) + 1.2), float(z), 0, float(std::sin(yaw / 2)), 0, float(std::cos(yaw / 2))};
        (void)world->physics().set_poses(std::span(&m->body, 1), p, true);
        m->restored();
    }
    double earth() {
        double v = world->terrain().total_material() + world->grains().count() * sim::grain::VOL;
        for (const auto& e : driven->entries())
            if (auto* t = dynamic_cast<machines::DumpTruck*>(e.machine.get())) v += t->bed.volume();
        return v;
    }
    std::vector<float> poses(const std::vector<DirtBody>& b) {
        std::vector<float> p(b.size() * 7);
        if (!b.empty()) (void)world->physics().read_poses(b, p);
        return p;
    }
    std::vector<DirtBody> loose_bodies() {
        std::vector<DirtBody> b;
        for (const auto& i : boulders->items) b.push_back(i.body);
        for (const auto& p : forest->pieces) if (p.body != DIRT_NONE) b.push_back(p.body);
        for (const auto& m : props->movers) b.push_back(m.body);
        for (const auto& l : props->loose) b.push_back(l.body);
        for (const auto& d : props->debris) b.push_back(d.body);
        return b;
    }
    std::vector<DirtBody> machine_bodies() {
        std::vector<DirtBody> b;
        for (const auto& e : driven->entries())
            for (DirtBody x : e.machine->moving_bodies()) b.push_back(x);
        return b;
    }
};
