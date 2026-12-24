// Saved games (src/save/save_game.hpp): the game's whole world on its own map, every machine worked, a truck loaded, trees
// felled and props broken; saved, put back into a world just made, and the two compared: the ground, the water, every
// machine's place and joints, boulders, trees, props, grains and earth. Then both go on for a while, and the loaded one
// must behave as the one that was never closed: nothing jumps, falls through or is thrown about. Damaged files are refused.
// Usage: dirt_save_tests <browser models dir> <own models dir>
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

namespace {
int failures = 0;
void expect(bool ok, const char* what, double v) {
    std::printf("  %-4s %-62s %10.4f\n", ok ? "ok" : "FAIL", what, v);
    failures += !ok;
}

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

    Game(core::Jobs& jobs, const std::string& models, const std::string& own) {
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
        fleet = machines::build_fleet(T, models, own);
        forest = std::make_unique<scenery::Forest>(W.physics(), T, scenery::place_trees(T), *veg, [] { return 0.5; });
        boulders = std::make_unique<scenery::Boulders>(W.physics(), T, shapes, false, scenery::Boulders::GAME_MAX);
        boulders->dug_groups = scenery::Boulders::DUG_DEBRIS;
        rocks = std::make_unique<scenery::Rocks>(W.physics(), T, shapes);
        props = std::make_unique<scenery::Props>(W.physics(), T);
        driven = std::make_unique<machines::Driven>(W, *fleet);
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

double farthest(const std::vector<float>& a, const std::vector<float>& b) {
    if (a.size() != b.size()) return 1e9;
    double far_ = 0;
    for (size_t i = 0; i < a.size(); i += 7) far_ = std::max(far_, std::hypot(double(a[i]) - b[i], double(a[i + 1]) - b[i + 1], double(a[i + 2]) - b[i + 2]));
    return far_;
}
double ground_apart(const sim::World::Terrain& a, const sim::World::Terrain& b, size_t* over = nullptr, double than = 1e9) {
    double d = 0;
    for (size_t i = 0; i < size_t(a.V) * a.V; ++i) {
        const double k = std::fabs(a.height(i) - b.height(i));
        d = std::max(d, k);
        if (over && k > than) ++*over;
    }
    return d;
}
}  // namespace

int main(int argc, char** argv) try {
    const std::string models = argc > 1 ? argv[1] : "../public/models", own = argc > 2 ? argv[2] : "assets/models";
    using clock = std::chrono::steady_clock;
    auto ms = [](clock::time_point t) { return std::chrono::duration<double, std::milli>(clock::now() - t).count(); };
    core::Jobs jobs;
    mapgen::use_highland(true);
    Game a(jobs, models, own);
    a.run(0.5);
    {   // The game's fallen trees fade out and go, bodies and all; the standing ones stay.
        auto& F = *a.forest;
        int ti = 0;
        while (F.state[size_t(ti)].collider == DIRT_NONE) ++ti;
        const auto t = F.trees[size_t(ti)];
        const int x = int(sim::World::Terrain::to_grid(t.x)), z = int(sim::World::Terrain::to_grid(t.z));
        const auto bodies_before = a.world->physics().counts()->bodies;
        F.linger = 2;
        for (int b = -6; b <= 6; ++b)
            for (int c = -6; c <= 6; ++c) (void)a.world->terrain().take(x + c, z + b, 1.2);
        F.on_surface_changed(a.world->terrain(), x - 9, z - 9, x + 9, z + 9);
        const size_t down = size_t(std::count_if(F.state.begin(), F.state.end(), [](const auto& s) { return s.fallen; }));
        expect(down >= 1 && F.pieces.size() >= down && F.seen(ti) == 1, "a tree undermined falls (trees)", double(down));
        a.run(2 + 1.25);
        expect(F.seen(ti) > 0.3 && F.seen(ti) < 0.7 && !F.pieces.empty(), "it fades out bit by bit (left to see)", F.seen(ti));
        a.run(1.6);
        expect(F.pieces.empty() && a.world->physics().counts()->bodies == bodies_before, "then it is gone, its bodies too (pieces left)", double(F.pieces.size()));
        expect(size_t(std::count_if(F.state.begin(), F.state.end(), [](const auto& s) { return s.fallen; })) == down, "and no standing tree with it", double(down));
        F.linger = 0;
    }
    // Work: the bulldozer pushes and rips in the meadow, the excavators dig where they are put, a lorry is driven through
    // trees, a truck carries earth and tips a little, the crane sets up, the backhoe turns its seat round.
    a.put("dozer BZ-72", -12, -44, 2.36);
    a.put("excavator", -39, -2, 0);
    const auto& tree = [&]() -> const scenery::Tree& {  // a standing tree with room before it
        for (const auto& t : a.forest->trees)
            if (std::hypot(t.x, t.z) < 160 && std::hypot(t.x - 56, t.z - 24) > 80 && a.world->depth_at(t.x, t.z - 12) < 0.01) return t;
        return a.forest->trees[0];
    }();
    a.put("wagon", tree.x, tree.z - 9, 0);
    {
        auto& truck = dynamic_cast<machines::DumpTruck&>(*a.at("truck").machine);
        truck.bed.fill(5);
    }
    {   // Rock broken: a wall, one of the map's boulders, a bedded rock.
        scenery::Breaking breaking(a.world->physics(), *a.boulders, a.rocks.get());
        auto& T = a.world->terrain();
        for (int k = 0; k < 20; ++k) breaking.strike(T, {-187, T.height_at(-187, -229) - 0.05, -229}, {0, -1, 0});
        for (int k = 0; k < 40 && a.boulders->gone.empty(); ++k) {
            const auto& p = a.boulders->read_poses();
            breaking.strike(T, {p[70], p[71], p[72]}, {0, -1, 0});
        }
        const auto& q = a.rocks->placed[3];
        for (int k = 0; k < 90 && !a.rocks->gone[3]; ++k) breaking.strike(T, {q.x, q.y, q.z}, {0, -1, 0});
        expect(breaking.broken > 0.3 && a.boulders->gone.size() == 1 && a.rocks->gone[3], "rock was broken before the save (m3)", breaking.broken);
        int cut = 0, held = 0;
        for (const auto& it : a.boulders->items) { cut += it.solid != nullptr; held += it.fixed; }
        expect(cut > 3 && held == 1, "rocks are cut to shapes of their own", cut);
    }
    for (const auto& e : a.driven->entries()) {
        const size_t i = size_t(&e - a.driven->entries().data());
        machines::Input in;
        in.throttle = e.name == "transporter" ? 0.3 : e.name.starts_with("crane") ? 0 : 0.5;
        in.steer = 0.2;
        in.boom = e.excavator || e.dozer || e.trencher ? -0.7 : e.name == "truck" ? 0.25 : 0.4;
        in.stick = 0.4;
        in.bucket = e.excavator ? 0.5 : 0;
        in.swing = 0.1;
        in.aux1 = 1;
        in.aux2 = e.dozer ? -1 : 0.5;
        if (e.name == "wagon") in = {.throttle = 1};
        if (e.excavator) in.throttle = 0;
        if (e.backhoe) e.backhoe->toggle_seat();
        a.driven->drive_remote(i, in);
    }
    a.run(4);
    for (int i = 0; i < int(a.props->breakables.size()) && a.props->broken < 3; i += 7) (void)a.props->restore_broken(i);
    for (size_t i = 0; i < a.driven->size(); ++i) a.driven->release(i);
    a.run(6);  // till they have rolled out: a loaded game starts at rest
    for (int k = 0; k < 400; ++k) (void)a.world->grains().spill(-30 + (k % 20) * 0.12, a.world->terrain().height_at(-30, 10) + 1 + (k / 20) * 0.12, 10, 0, 0, 0);
    // Water where there was none, and the deepest cell deeper: as read back from the simulation.
    {
        std::vector<float> d = a.world->depths();
        for (size_t b = 300; b < 306; ++b)
            for (size_t c = 300; c < 306; ++c) d[b * 1024 + c] = 0.4f;
        a.world->set_depth(0, 1024, d.data());
    }
    a.driven->select(3);

    save::Info info;
    info.when = 1790000000;
    info.played = 754.5;
    info.machine = a.driven->active().name;
    info.yaw = 1.25f;
    info.mission = info.canal = true;
    info.best = 0.4f;
    info.gears = {4, 3, 2};
    auto pa = a.parts();
    auto t0 = clock::now();
    const save::Bytes bytes = save::capture(pa, info);
    std::printf("saved in %.0f ms: %.2f MB; %u grains, %d trees down, %d logs broken, %zu boulders (%d dug), %d props broken\n", ms(t0), double(bytes.size()) / 1e6, a.world->grains().count(),
                a.forest->knocked, a.forest->broken, a.boulders->items.size(), a.boulders->unearthed, a.props->broken);
    expect(a.forest->knocked > 0, "the lorry felled a tree", a.forest->knocked);
    expect(a.props->broken >= 3, "props broken", a.props->broken);
    expect(a.boulders->unearthed > 0, "stones dug up", a.boulders->unearthed);
    expect(a.world->grains().count() > 300, "loose grains", a.world->grains().count());

    // The file.
    const std::string file = (std::filesystem::temp_directory_path() / "dirt_save_test.dirt").string();
    expect(save::write_file(file, bytes).has_value(), "written", 1);
    const auto slot = save::look(file);
    expect(slot.used && slot.error.empty() && slot.info.machine == info.machine && slot.info.when == info.when && slot.info.played == info.played &&
               slot.info.gears == info.gears && slot.info.canal && !slot.info.won && slot.info.best == info.best,
           "the menu reads its header", 1);
    const auto back = save::read_file(file);
    expect(back && *back == bytes, "read back whole", 1);
    std::filesystem::remove(file);
    expect(!save::look(file).used, "an empty slot is empty", 1);
    {
        auto bad = bytes;
        bad[bad.size() / 2] ^= 1;
        expect(!save::open(bad), "a damaged file is refused", 1);
        expect(!save::open(std::span(bytes).first(bytes.size() - 100)), "a file cut short is refused", 1);
        bad = bytes;
        bad[4] = 99;
        expect(!save::open(bad), "another version's file is refused", 1);
        expect(!save::open(std::span(bytes).first(3)), "a stub is refused", 1);
    }

    // Into a world just made.
    Game b(jobs, models, own);
    auto pb = b.parts();
    const auto opened = save::open(bytes);
    if (!opened) { std::printf("FATAL %s\n", opened.error().c_str()); return 2; }
    t0 = clock::now();
    if (auto r = save::apply(*opened, pb); !r) { std::printf("FATAL load: %s\n", r.error().c_str()); return 2; }
    std::printf("loaded in %.0f ms\n", ms(t0));
    size_t none = 0;
    expect(ground_apart(a.world->terrain(), b.world->terrain(), &none) < 0.002, "ground: farthest apart (m)", ground_apart(a.world->terrain(), b.world->terrain()));
    expect(std::fabs(a.earth() - b.earth()) < 5, "earth in all (m3 apart)", std::fabs(a.earth() - b.earth()));
    expect(b.world->grains().count() == a.world->grains().count(), "grains", b.world->grains().count());
    expect(farthest(a.poses(a.machine_bodies()), b.poses(b.machine_bodies())) < 1e-4, "machines: farthest apart (m)", farthest(a.poses(a.machine_bodies()), b.poses(b.machine_bodies())));
    expect(farthest(a.poses(a.loose_bodies()), b.poses(b.loose_bodies())) < 1e-4, "loose things: farthest apart (m)", farthest(a.poses(a.loose_bodies()), b.poses(b.loose_bodies())));
    expect(b.driven->active_index() == 3, "the machine that was driven", double(b.driven->active_index()));
    {
        double off = 0;
        for (size_t i = 0; i < a.driven->size(); ++i) {
            machines::StateIo x, y;
            a.driven->at(i).machine->state(x);
            b.driven->at(i).machine->state(y);
            if (x.v.size() != y.v.size()) off = 1e9;
            else for (size_t k = 0; k < x.v.size(); ++k) off = std::max(off, std::fabs(x.v[k] - y.v[k]));
        }
        expect(off == 0, "machines' joints and counters: farthest apart", off);
        const double la = dynamic_cast<machines::DumpTruck&>(*a.at("truck").machine).bed.volume(), lb = dynamic_cast<machines::DumpTruck&>(*b.at("truck").machine).bed.volume();
        expect(la > 1 && la == lb, "the truck's load (m3)", lb);
    }
    expect(b.forest->knocked == a.forest->knocked && b.forest->pieces.size() == a.forest->pieces.size() && b.props->debris.size() == a.props->debris.size() && b.props->span_up == a.props->span_up,
           "trees down, props broken", b.forest->knocked);
    {
        // The water: what the simulation starts from holds the saved depth on the ground as it now is.
        const auto w = b.world->take_start_water();
        double off = 0;
        size_t wet = 0;
        for (size_t z = 0; z < 1024; ++z)
            for (size_t x = 0; x < 1024; ++x) {
                const size_t j = z * 1024 + x;
                double sum = 0;
                if (w.depth[j] > 0) {
                    ++wet;
                    const auto& T = b.world->terrain();
                    for (size_t k = 0; k < 4; ++k) {
                        const size_t i = (z * 2 + k / 2) * size_t(T.V) + x * 2 + k % 2;
                        const double bed = (T.height(i) + T.height(i + 1) + T.height(i + size_t(T.V)) + T.height(i + size_t(T.V) + 1)) / 4;
                        sum += std::max(0.0, double(w.bed[j]) + double(w.depth[j]) - bed) / 4;
                    }
                }
                const double want = a.world->depths()[j];
                if (want > 0.0015) off = std::max(off, std::fabs(sum - want));
            }
        expect(off < 0.002 && wet > 1000, "water: a cell's depth, farthest apart (m)", off);
        expect(std::fabs(w.depth[302 * 1024 + 302] - 0.4) < 1e-3, "water where there was none (m)", w.depth[302 * 1024 + 302]);
    }

    // Both go on, nobody at the controls: what moves in the loaded one moved in the other.
    const auto ma = a.poses(a.machine_bodies()), mb = b.poses(b.machine_bodies()), lb = b.poses(b.loose_bodies());
    const double ea = a.earth(), eb = b.earth();
    b.run(0.1);
    expect(farthest(mb, b.poses(b.machine_bodies())) < 0.08, "0.1 s on, machines moved at most (m)", farthest(mb, b.poses(b.machine_bodies())));
    a.run(3);
    b.run(2.9);
    const auto ma2 = a.poses(a.machine_bodies()), mb2 = b.poses(b.machine_bodies());
    const double went_a = farthest(ma, ma2), went_b = farthest(mb, mb2);
    std::printf("       3 s on: machines moved at most %.3f m in the game that went on, %.3f m in the loaded one\n", went_a, went_b);
    if (went_b > 0.2) {
        size_t k = 0;
        for (const auto& e : b.driven->entries())
            for (size_t j = 0; j < e.machine->moving_bodies().size(); ++j, k += 7)
                std::printf("       %-14s %zu: %.3f m, was %.3f m\n", e.name.c_str(), j, std::hypot(mb2[k] - mb[k], mb2[k + 1] - mb[k + 1], mb2[k + 2] - mb[k + 2]),
                            std::hypot(ma2[k] - ma[k], ma2[k + 1] - ma[k + 1], ma2[k + 2] - ma[k + 2]));
    }
    // A machine still rolling out, or a hook still swinging, stood still when saved.
    expect(went_b < 1, "3 s on, the loaded game's machines moved at most (m)", went_b);
    {
        const auto x = a.poses(a.loose_bodies()), y = b.poses(b.loose_bodies());
        {
            double most = 0;
            bool same = a.boulders->items.size() == b.boulders->items.size();
            for (size_t i = 0; same && i < a.boulders->items.size(); ++i) {
                const auto &x = a.boulders->items[i], &y = b.boulders->items[i];
                same = (x.solid != nullptr) == (y.solid != nullptr) && x.fixed == y.fixed && x.variant == y.variant;
                most = std::max(most, std::fabs(a.boulders->volume(x) / b.boulders->volume(y) - 1));
            }
            expect(same && most < 0.002, "the cut rocks have their shapes (volumes apart by, share)", most);
        }
        const size_t nb = b.boulders->items.size(), np = nb + (b.loose_bodies().size() - nb - b.props->movers.size() - b.props->loose.size() - b.props->debris.size());
        for (size_t i = 0; i + 7 <= std::min(lb.size(), y.size()); i += 7) {
            const double d = std::hypot(y[i] - lb[i], y[i + 1] - lb[i + 1], y[i + 2] - lb[i + 2]);
            if (d > 0.5)
                std::printf("       %s %zu from %.1f %.1f %.1f: %.2f m, other game's %.2f m from it\n", i / 7 < nb ? "boulder" : i / 7 < np ? "log" : "prop", i / 7, lb[i], lb[i + 1], lb[i + 2], d,
                            i + 7 <= x.size() ? std::hypot(y[i] - x[i], y[i + 1] - x[i + 1], y[i + 2] - x[i + 2]) : -1.0);
        }
    }
    const double threw = farthest(lb, b.poses(b.loose_bodies()));
    expect(b.loose_bodies().size() * 7 != lb.size() || threw < 3, "3 s on, loose things moved at most (m)", threw);
    expect(std::fabs((b.earth() - eb) - (a.earth() - ea)) < 1, "3 s on, earth neither made nor lost (m3)", b.earth() - eb);
    expect(b.forest->knocked == a.forest->knocked && b.props->broken == a.props->broken, "3 s on, no more trees down or props broken", b.forest->knocked + b.props->broken);
    // Saved again, it is the same kind of save.
    expect(save::open(save::capture(pb, info)).has_value(), "the loaded game can be saved", 1);

    std::printf("save: %s\n", failures ? "FAILED" : "all passed");
    return failures ? 1 : 0;
} catch (const std::exception& e) {
    std::printf("FATAL %s\n", e.what());
    return 2;
}
