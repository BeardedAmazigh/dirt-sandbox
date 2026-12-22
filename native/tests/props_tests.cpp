// The native props as bodies (src/scenery/props.hpp: the yard's free bodies and loose blocks, cones, barriers and
// bales, the breakables and their breaking, the bridge's colliders, the heaps in the bays) against the browser's own
// (tests/reference/make_props_reference.ts): the same map, the props built after the forest, the boulders and the
// rocks as main.ts does, and the BZ-24, the DT-25, the excavator and the site car driven into the yard's panels, sign
// and pipes, a power-line pole and the farm's fences, the recorded inputs replayed in the native game loop
// (sim::World: the props stepped after the forest, and told where the ground changed each frame). Each machine's
// pose, the pieces broken, every mover's, loose body's and piece's pose, the boulders, the grains and, at the end, the
// ground must have the same bits as the browser's. Portable (Windows, Linux).
// Usage: dirt_props_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "traces_check.hpp"
#include "machines/car.hpp"
#include "machines/dozer.hpp"
#include "machines/excavator.hpp"
#include "machines/truck.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
#include "scenery/forest.hpp"
#include "scenery/crops.hpp"
#include "scenery/ground_cover.hpp"
#include "scenery/props.hpp"
#include "scenery/props_geometry.hpp"
#include "scenery/trees.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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
    std::ifstream f(std::filesystem::path(data) / "props_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/props_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x31505250) { std::printf("FATAL bad magic\n"); return 2; }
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
    auto crig = machines::load_car_rig(models + "/car.glb", machines::car_sc4(), &err);
    if (!crig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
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
    std::unique_ptr<machines::Car> car;
    std::unique_ptr<scenery::Props> props;
    std::unique_ptr<scenery::Crops> crops;
    std::unique_ptr<scenery::GroundCover> cover;
    try {
        // As main.ts: the forest, then the boulders, the stones that come up as boulders, the bedded rocks, the machines.
        forest = std::make_unique<scenery::Forest>(W.physics(), W.terrain(), scenery::place_trees(W.terrain()), *veg, random);
        boulders = std::make_unique<scenery::Boulders>(W.physics(), W.terrain(), shapes, true);
        stones.spawn_boulder = [&](double x, double y, double z, double s, double vx, double vy, double vz) {
            return boulders->spawn(x, y, z, s, vx, vy, vz) != nullptr;
        };
        W.grains().on_native_cut = [&](double x, double y, double z, double vol, double spread) { stones.from_bucket(x, y, z, vol, spread); };
        rocks = std::make_unique<scenery::Rocks>(W.physics(), W.terrain(), shapes);
        props = std::make_unique<scenery::Props>(W.physics(), W.terrain());
        crops = std::make_unique<scenery::Crops>(W.terrain());
        cover = std::make_unique<scenery::GroundCover>(W.terrain());
        cover->update(W.terrain(), -25, 32);  // the window round the machines' work
        exc = std::make_unique<machines::Excavator>(W, *erig, -27, 41, PI / 2);
        dozer = std::make_unique<machines::Dozer>(W, stones, *bz, -24, 23.4, -PI / 2);
        truck = std::make_unique<machines::DumpTruck>(W, W.grains(), *trig, -22, 30.2, -PI / 2);
        car = std::make_unique<machines::Car>(W, *crig, machines::site_car(), 30, 139.5, PI / 2);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    exc->random = random;
    std::vector<machines::Machine*> fleet{exc.get(), dozer.get(), truck.get(), car.get()};
    for (auto* m : fleet) m->pushed = &pushed;
    // The prints (traces.ts), attached to this terrain and stepped once a frame, as main.ts does.
    machines::Traces traces;
    traces.attach([&W](double x, double z) { return W.terrain().height_at(x, z); });
    for (auto* m : fleet) m->traces = &traces;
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

    machines::Input ins[4];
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
        props->step(sim::World::STEP, hitters);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* mn[] = {"excavator", "dozer", "truck", "car"};
    auto poses_of = [&](const std::vector<DirtBody>& bodies) {
        std::vector<float> p(bodies.size() * 7);
        (void)W.physics().read_poses(bodies, p);
        return p;
    };
    auto movers = [&] { std::vector<DirtBody> b; for (const auto& m : props->movers) b.push_back(m.body); return b; };
    auto loose = [&] { std::vector<DirtBody> b; for (const auto& m : props->loose) b.push_back(m.body); return b; };
    auto debris = [&] { std::vector<DirtBody> b; for (const auto& m : props->debris) b.push_back(m.body); return b; };
    auto crop_hashes = [&] {
        for (int k = 0; k < 2; ++k) {
            const auto& m = crops->matrices[size_t(k)];
            check(double(m.size()), "crops", k);
            check(double(hash_f32(m.empty() ? nullptr : m[0].data(), m.size() * 16)), "crop matrices hash", k);
        }
    };
    auto list = [&] {
        const int n = int(next());
        if (n != int(props->breakables.size())) { std::printf("  step %d: %zu breakables, browser %d\n", step, props->breakables.size(), n); ++bad; stop = true; return; }
        for (int i = 0; i < n; ++i) check(props->breakables[size_t(i)].broken ? 1 : 0, "broken", i);
        const char* names[3] = {"mover", "loose", "debris"};
        int k = 0;
        for (const auto& bodies : {movers(), loose(), debris()}) {
            const int m = int(next());
            if (m != int(bodies.size())) { std::printf("  step %d: %zu %s, browser %d\n", step, bodies.size(), names[k], m); ++bad; stop = true; return; }
            const auto p = poses_of(bodies);
            for (size_t i = 0; i < p.size(); ++i) check(p[i], std::string(names[k]) + " pose", int(i / 7));
            ++k;
        }
    };
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        for (size_t k = 0; k < fleet.size(); ++k) {
            float p[7], v[6];
            (void)w.physics().read_poses(std::span(&fleet[k]->body, 1), p);
            (void)w.physics().read_velocities(std::span(&fleet[k]->body, 1), v);
            for (int i = 0; i < 7; ++i) check(p[i], std::string(mn[k]) + " " + pf[i]);
            for (int i = 0; i < 6; ++i) check(v[i], std::string(mn[k]) + " " + pf[7 + i]);
        }
        check(props->broken, "props broken");
        check(double(props->debris.size()), "debris");
        { const auto p = poses_of(movers()); check(double(hash_f32(p.data(), p.size())), "movers hash"); }
        { const auto p = poses_of(loose()); check(double(hash_f32(p.data(), p.size())), "loose hash"); }
        { const auto p = poses_of(debris()); check(double(hash_f32(p.data(), p.size())), "debris hash"); }
        check(forest->knocked, "knocked");
        check(double(forest->pieces.size()), "pieces");
        // The boulders.
        const auto& ps = boulders->read_poses();
        check(double(hash_f32(ps.data(), ps.size())), "boulder poses hash");
        const uint32_t gn = w.grains().count();
        check(gn, "grains");
        check(double(hash_f32(w.grains().positions().data(), size_t(gn) * 3)), "grains hash");
        if (step % 30 == 29) list();
        if (bad > 200) stop = true;
    };
    // As built: the world's bodies and colliders, the props' lists, the ground with the yard's heaps.
    {
        step = -1;
        const auto counts = W.physics().counts();
        check(counts ? double(counts->bodies) : -1, "bodies");
        check(counts ? double(counts->colliders) : -1, "colliders");
        check(double(props->breakables.size()), "breakables");
        check(double(props->movers.size()), "movers");
        check(double(props->loose.size()), "loose");
        check(double(props->boxes.size()), "boxes");
        check(W.terrain().total_material(), "total material");
        crop_hashes();
        list();
    }
    for (step = 0; step < steps && !stop; ++step) {
        auto fr = W.frame(sim::World::STEP);
        if (!fr || fr->steps != 1) {
            std::printf("FATAL frame %d: %s\n", step, fr ? "not one step" : fr.error().message.c_str());
            return 2;
        }
        try {
            // Per frame, as main.ts: Terrain.update tells the forest and the props where the ground changed; the
            // machines' visuals.
            if (fr->surface) {
                const auto& r = *fr->surface;
                forest->on_surface_changed(W.terrain(), r[0], r[1], r[2], r[3]);
                props->on_surface_changed(W.terrain(), r[0], r[1], r[2], r[3]);
                crops->on_surface_changed(W.terrain(), r[0], r[1], r[2], r[3]);
                cover->on_surface_changed(W.terrain(), r[0], r[1], r[2], r[3]);
            }
            for (auto* m : fleet) m->update_visual();
        } catch (const std::exception& e) {
            std::printf("FATAL step %d: %s\n", step, e.what());
            return 2;
        }
        traces.update(sim::World::STEP);
        if (step % 60 == 0 && !stop)
            for (const auto& [n, v] : traces_check::values(traces)) check(v, n);
    }
    if (!stop) {
        crop_hashes();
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
        for (const auto& [n, v] : traces_check::values(traces)) check(v, n);
        for (const auto& [n, v] : traces_check::treads()) check(v, n);
        if (at != ref.size()) { std::printf("  %zu values left unread\n", ref.size() - at); ++bad; }
    }
    // The meshes the renderer makes of them: every model has triangles, every point is finite.
    {
        namespace pg = scenery::props_geo;
        std::vector<machines::Geo> geos;
        for (const auto& m : props->models) geos.push_back(pg::model(m));
        geos.push_back(pg::model(props->fixed_parts));
        for (auto g : {pg::cone(), pg::bale(), pg::barrier(), pg::block(), pg::unit_box(), pg::corn(), pg::wheat()}) geos.push_back(std::move(g));
        for (size_t i = 0; i + 1 < props->tips.size(); ++i) geos.push_back(pg::span(props->tips[i], props->tips[i + 1]));
        size_t tris = 0, bad_geo = 0;
        for (const auto& g : geos) {
            tris += g.position.size() / 9;
            bool ok = !g.position.empty() && g.position.size() % 9 == 0 && g.colour.size() == g.position.size();
            for (float v : g.position) ok = ok && std::isfinite(v);
            for (float v : g.colour) ok = ok && std::isfinite(v) && v >= 0;
            bad_geo += ok ? 0 : 1;
        }
        std::printf("props: %zu meshes, %zu triangles, %zu bad\n", geos.size(), tris, bad_geo);
        // DIRT_PROPS_DUMP=<file>: the yard and the farm as built (models at their placements), raw f32 triangles
        // (x, y, z, r, g, b each vertex), to look at.
        if (const char* dump = std::getenv("DIRT_PROPS_DUMP")) {
            std::vector<float> out;
            auto put = [&](const machines::Geo& g, const three::Mat4& m) {
                for (size_t i = 0; i < g.position.size(); i += 3) {
                    three::Vec3 v{g.position[i], g.position[i + 1], g.position[i + 2]};
                    v.apply_matrix4(m);
                    out.insert(out.end(), {float(v.x), float(v.y), float(v.z), g.colour[i], g.colour[i + 1], g.colour[i + 2]});
                }
            };
            std::vector<DirtBody> mb;
            for (const auto& m : props->movers) mb.push_back(m.body);
            const auto mp = poses_of(mb);
            for (size_t i = 0; i < props->movers.size(); ++i) {
                three::Mat4 m;
                m.compose({mp[i * 7], mp[i * 7 + 1], mp[i * 7 + 2]}, three::Quat{mp[i * 7 + 3], mp[i * 7 + 4], mp[i * 7 + 5], mp[i * 7 + 6]}, {1, 1, 1});
                put(geos[size_t(props->movers[i].model)], m);
            }
            put(geos[props->models.size()], three::Mat4{});
            std::vector<DirtBody> lb;
            for (const auto& l : props->loose) lb.push_back(l.body);
            const auto lp = poses_of(lb);
            const machines::Geo loose_geo[4] = {pg::block(), pg::cone(), pg::barrier(), pg::bale()};
            for (size_t i = 0; i < props->loose.size(); ++i) {
                three::Mat4 m;
                m.compose({lp[i * 7], lp[i * 7 + 1], lp[i * 7 + 2]}, three::Quat{lp[i * 7 + 3], lp[i * 7 + 4], lp[i * 7 + 5], lp[i * 7 + 6]}, {1, 1, 1});
                put(loose_geo[int(props->loose[i].kind)], m);
            }
            const auto ub = pg::unit_box();
            for (const auto& b : props->breakables)
                for (const auto& part : b.parts) {
                    three::Mat4 m = part.pose, sc;
                    if (part.slot >= 0) {
                        m.multiply(sc.make_scale(part.size.x, part.size.y, part.size.z));
                        machines::Geo g = ub;
                        const auto c = props->boxes[size_t(part.slot)].col;
                        for (size_t i = 0; i < g.colour.size(); i += 3) { g.colour[i] = float(c.r); g.colour[i + 1] = float(c.g); g.colour[i + 2] = float(c.b); }
                        put(g, m);
                    } else put(geos[size_t(part.model)], m);
                }
            for (size_t i = 0; i + 1 < props->tips.size(); ++i) put(pg::span(props->tips[i], props->tips[i + 1]), three::Mat4{});
            const machines::Geo crop_geo[2] = {pg::corn(), pg::wheat()};
            for (int k = 0; k < 2; ++k)
                for (size_t i = 0; i < crops->matrices[size_t(k)].size(); i += 7) {  // every 7th plant: enough to see
                    three::Mat4 m;
                    for (int e = 0; e < 16; ++e) m.e[size_t(e)] = crops->matrices[size_t(k)][i][size_t(e)];
                    put(crop_geo[k], m);
                }
            std::ofstream o(dump, std::ios::binary);
            o.write(reinterpret_cast<const char*>(out.data()), std::streamsize(out.size() * 4));
            std::printf("props: %zu triangles written to %s\n", out.size() / 18, dump);
        }
        if (bad_geo) ++bad;
    }
    std::printf("props: %d broken, %zu debris\n", props->broken, props->debris.size());
    {
        // The ground cover (scenery.ts Grass, Bushes): a full window of tufts with some flowers, the bushes over
        // the map, every matrix finite; those where the machines worked trampled.
        size_t gone = 0, nan = 0;
        for (const auto* list : {&cover->grass, &cover->flowers, &cover->bushes})
            for (const auto& it : *list) {
                gone += it.hidden;
                for (double e : it.m.e) nan += !std::isfinite(e);
            }
        std::printf("ground cover: %zu tufts, %zu flowers, %zu bushes; %zu trampled, %zu not finite\n", cover->grass.size(),
                    cover->flowers.size(), cover->bushes.size(), gone, nan);
        if (cover->grass.size() < 2000 || cover->flowers.empty() || cover->bushes.size() < 100 || nan || !gone) ++bad;
    }
    std::printf("props: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
