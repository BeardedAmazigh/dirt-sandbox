// The native trees as bodies (src/scenery/trees.hpp: trunks, the contact filter, felling, logs and their
// breaking, chips) against the browser's own (tests/reference/make_trees_reference.ts): the same map and
// vegetation pack, the forest built before the boulders and rocks as main.ts does, and the DT-25, the BZ-24 and
// the excavator driven into the broadleaf stand south-west of the start site, the recorded inputs replayed in the
// native game loop (sim::World: the forest told the machines' motion before the physics step, stepped after it,
// and told where the ground changed each frame). Each machine's pose, the trees knocked and logs broken, the
// pieces, the chips, every tree's strain, the boulders, the grains and, at the end, the ground must have the same
// bits as the browser's. Portable (Windows, Linux). Usage: dirt_trees_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/dozer.hpp"
#include "machines/excavator.hpp"
#include "machines/truck.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
#include "scenery/forest.hpp"
#include "scenery/trees.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <bit>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

namespace {
uint32_t fnv(const uint32_t* u, size_t n) {
    uint32_t h = 0x811c9dc5u;
    for (size_t i = 0; i < n; ++i) { h ^= u[i]; h *= 0x01000193u; }
    return h;
}
uint32_t hash_f32(const float* a, size_t n) { return fnv(reinterpret_cast<const uint32_t*>(a), n); }
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "trees_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/trees_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x31455254) { std::printf("FATAL bad magic\n"); return 2; }
    const int steps = int(next());

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    W.grains().limit = sim::grain::CPU_LIMIT;
    std::string err;
    const auto veg = render::load_model_pack(models + "/vegetation.glb", &err);
    if (!veg) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    const auto pack = render::load_model_pack(models + "/rocks.glb", &err);
    if (!pack) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    std::vector<scenery::RockShape> shapes;
    for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) {
        const auto& g = pack->geo.at("rock" + std::to_string(v));
        shapes.push_back({&g.position, scenery::hull_source(g.position, g.colour)});
    }
    auto bz = machines::load_dozer_rig(models + "/dozer.glb", machines::dozer_bz24(), &err);
    if (!bz) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto erig = machines::load_excavator_rig(models + "/excavator.glb", &err);
    if (!erig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto trig = machines::load_truck_rig(models + "/truck.glb", machines::truck_dt25(), &err);
    if (!trig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    constexpr double PI = std::numbers::pi;
    // Math.random, as the reference seeds it: the chips and the excavator's spun-out soil draw on the one sequence.
    sim::grain::Rng rng(0x5eed);
    auto random = [&rng] { return rng(); };
    machines::PushedRegistry pushed;
    std::unique_ptr<scenery::Forest> forest;
    std::unique_ptr<scenery::Boulders> boulders;
    std::unique_ptr<scenery::Rocks> rocks;
    machines::Stones stones(W.terrain());
    std::unique_ptr<machines::Excavator> exc;
    std::unique_ptr<machines::Dozer> dozer;
    std::unique_ptr<machines::DumpTruck> truck;
    try {
        // As main.ts: the forest, then the boulders, the stones that come up as boulders, the bedded rocks, the machines.
        forest = std::make_unique<scenery::Forest>(W.physics(), W.terrain(), scenery::place_trees(W.terrain()), *veg, random);
        boulders = std::make_unique<scenery::Boulders>(W.physics(), W.terrain(), shapes, true);
        stones.spawn_boulder = [&](double x, double y, double z, double s, double vx, double vy, double vz) {
            return boulders->spawn(x, y, z, s, vx, vy, vz) != nullptr;
        };
        W.grains().on_native_cut = [&](double x, double y, double z, double vol, double spread) { stones.from_bucket(x, y, z, vol, spread); };
        rocks = std::make_unique<scenery::Rocks>(W.physics(), W.terrain(), shapes);
        exc = std::make_unique<machines::Excavator>(W, *erig, -27, -157.5, PI / 2);
        dozer = std::make_unique<machines::Dozer>(W, stones, *bz, -32, -164.5, PI / 2);
        truck = std::make_unique<machines::DumpTruck>(W, W.grains(), *trig, -42, -173, PI / 2);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    exc->random = random;
    std::vector<machines::Machine*> fleet{exc.get(), dozer.get(), truck.get()};
    for (auto* m : fleet) m->pushed = &pushed;
    // As main.ts: every machine's tools, then the machines with none.
    std::vector<scenery::TreeHitter> hitters;
    for (auto* m : fleet)
        for (sim::Bucket* bk : m->tools())
            hitters.push_back({m->body, [&W, bk](double x, double z, double r, double y0, double y1) { return W.grains().bucket_touches(*bk, x, z, r, y0, y1); },
                               [bk] { return machines::world_pos(bk->world); }, [m] { return m->swing_speed(); }});
    for (auto* m : fleet)
        if (m->tools().empty())
            hitters.push_back({m->body, [](double, double, double, double, double) { return false; },
                               [m, &W] {
                                   float p[7];
                                   (void)W.physics().read_poses(std::span(&m->body, 1), p);
                                   return three::Vec3{p[0], p[1], p[2]};
                               },
                               [m] { return m->swing_speed(); }});

    std::vector<int> map_trees, near_trees;
    for (size_t i = 0; i < forest->trees.size(); ++i) {
        if (forest->state[i].collider == DIRT_NONE) continue;
        map_trees.push_back(int(i));
        const auto& t = forest->trees[i];
        if (t.x > -45 && t.x < 0 && t.z > -185 && t.z < -145) near_trees.push_back(int(i));
    }
    std::printf("%zu trees, %zu with trunks, %zu near the scene\n", forest->trees.size(), map_trees.size(), near_trees.size());

    int bad = 0, step = -1, shown = 0;
    long compared = 0;
    bool stop = false;
    auto check = [&](double mine, const std::string& what, int idx = -1) {
        const double r = next();
        ++compared;
        if (std::bit_cast<uint64_t>(mine) == std::bit_cast<uint64_t>(r) || (std::isnan(mine) && std::isnan(r))) return;
        if (shown < 30 && ++shown) {
            if (idx >= 0) std::printf("  step %d %s %d: %.17g, browser %.17g\n", step, what.c_str(), idx, mine, r);
            else std::printf("  step %d %s: %.17g, browser %.17g\n", step, what.c_str(), mine, r);
        }
        ++bad;
    };

    machines::Input ins[3];
    W.before_step = [&](sim::World&) {
        if (stop) return;
        for (auto& in : ins) {
            in = machines::Input{};
            in.throttle = next();
            in.steer = next();
            in.swing = next();
            in.boom = next();
            in.stick = next();
            in.bucket = next();
        }
        for (size_t k = 0; k < fleet.size(); ++k) fleet[k]->step(sim::World::STEP, ins[k]);
    };
    W.before_physics = [&](sim::World&) { forest->before_step(hitters); };
    W.after_physics = [&](sim::World& w) {
        boulders->surface(w.terrain(), sim::World::STEP);
        forest->step(sim::World::STEP, hitters);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* mn[] = {"excavator", "dozer", "truck"};
    auto list = [&] {
        const int n = int(next());
        if (n != int(forest->pieces.size())) {
            std::printf("  step %d: %zu pieces, browser %d\n", step, forest->pieces.size(), n);
            ++bad;
            stop = true;
            return;
        }
        const auto poses = forest->read_piece_poses();
        for (int i = 0; i < n; ++i) {
            const auto& pc = forest->pieces[size_t(i)];
            check(pc.tree, "piece tree", i);
            check(pc.y0, "piece y0", i);
            check(pc.y1, "piece y1", i);
            check(pc.body != DIRT_NONE ? 1 : 0, "piece body", i);
            check(pc.log != DIRT_NONE ? 1 : 0, "piece log", i);
            for (int k = 0; k < 7; ++k) check(pc.body != DIRT_NONE ? double(poses[size_t(i) * 7 + size_t(k)]) : 0.0, "piece pose", i);
            check(pc.strain, "piece strain", i);
            check(pc.quiet, "piece quiet", i);
            check(pc.age, "piece age", i);
        }
        const int nn = int(next());
        if (nn != int(near_trees.size())) { std::printf("  %zu trees near, browser %d\n", near_trees.size(), nn); ++bad; stop = true; return; }
        for (const int i : near_trees) {
            check(i, "near tree");
            check(forest->state[size_t(i)].fallen ? 1 : 0, "tree fallen", i);
            check(forest->state[size_t(i)].strain, "tree strain", i);
        }
    };
    std::vector<double> strains;
    std::vector<float> pp;
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        for (size_t k = 0; k < fleet.size(); ++k) {
            float p[7], v[6];
            (void)w.physics().read_poses(std::span(&fleet[k]->body, 1), p);
            (void)w.physics().read_velocities(std::span(&fleet[k]->body, 1), v);
            for (int i = 0; i < 7; ++i) check(p[i], std::string(mn[k]) + " " + pf[i]);
            for (int i = 0; i < 6; ++i) check(v[i], std::string(mn[k]) + " " + pf[7 + i]);
        }
        check(forest->knocked, "knocked");
        check(forest->broken, "broken");
        check(double(forest->pieces.size()), "pieces");
        check(double(forest->chips.parts.size()), "chips");
        const auto poses = forest->read_piece_poses();
        pp.clear();
        for (size_t i = 0; i < forest->pieces.size(); ++i)
            if (forest->pieces[i].body != DIRT_NONE) pp.insert(pp.end(), poses.begin() + std::ptrdiff_t(i * 7), poses.begin() + std::ptrdiff_t(i * 7 + 7));
        check(double(hash_f32(pp.data(), pp.size())), "piece poses hash");
        strains.clear();
        for (const int i : map_trees) strains.push_back(forest->state[size_t(i)].strain);
        check(double(fnv(reinterpret_cast<const uint32_t*>(strains.data()), strains.size() * 2)), "strains hash");
        // The boulders.
        std::vector<DirtBody> bodies;
        for (const auto& b : boulders->items) bodies.push_back(b.body);
        std::vector<uint8_t> sleeping(bodies.size());
        (void)w.physics().read_sleeping(bodies, sleeping);
        int awake = 0;
        for (const uint8_t s : sleeping) awake += s ? 0 : 1;
        const auto& ps = boulders->read_poses();
        check(awake, "boulders awake");
        check(double(hash_f32(ps.data(), ps.size())), "boulder poses hash");
        const uint32_t gn = w.grains().count();
        check(gn, "grains");
        check(double(hash_f32(w.grains().positions().data(), size_t(gn) * 3)), "grains hash");
        if (step % 30 == 29) list();
        if (bad > 200) stop = true;
    };
    auto ground = [&W](double x, double z) { return W.terrain().height_at(x, z); };
    for (step = 0; step < steps && !stop; ++step) {
        auto fr = W.frame(sim::World::STEP);
        if (!fr || fr->steps != 1) {
            std::printf("FATAL frame %d: %s\n", step, fr ? "not one step" : fr.error().message.c_str());
            return 2;
        }
        try {
            // Per frame, as main.ts: Terrain.update tells the forest where the ground changed; the machines'
            // visuals; the forest's update (the chips).
            if (fr->surface) forest->on_surface_changed(W.terrain(), (*fr->surface)[0], (*fr->surface)[1], (*fr->surface)[2], (*fr->surface)[3]);
            for (auto* m : fleet) m->update_visual();
            forest->update(sim::World::STEP, ground);
        } catch (const std::exception& e) {
            std::printf("FATAL step %d: %s\n", step, e.what());
            return 2;
        }
    }
    if (!stop) {
        auto& T = W.terrain();
        const size_t VV = size_t(T.V) * T.V;
        std::vector<float> soil(VV), loose(VV);
        std::vector<uint32_t> pressed(VV);
        for (size_t i = 0; i < VV; ++i) { soil[i] = T.soil(i); loose[i] = T.loose(i); pressed[i] = T.pressed(i); }
        const double total = T.total_material(), rt = next();
        const double h[3] = {double(hash_f32(soil.data(), VV)), double(hash_f32(loose.data(), VV)), double(fnv(pressed.data(), VV))};
        const char* hn[3] = {"soil", "loose", "pressed"};
        if (std::bit_cast<uint64_t>(total) != std::bit_cast<uint64_t>(rt)) { std::printf("  total material %.17g, browser %.17g\n", total, rt); ++bad; }
        for (int k = 0; k < 3; ++k)
            if (h[k] != next()) { std::printf("  the ground's %s differs from the browser's\n", hn[k]); ++bad; }
        if (at != ref.size()) { std::printf("  %zu values left unread\n", ref.size() - at); ++bad; }
    }
    std::printf("trees: %d knocked, %d logs broken, %zu pieces\n", forest->knocked, forest->broken, forest->pieces.size());
    std::printf("trees: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
