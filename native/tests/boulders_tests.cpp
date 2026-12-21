// The native boulders and rocks as bodies (src/scenery/boulders.hpp) and the machines' tools meeting them (the
// dozer's and the excavator's propReaction, Stones.from_bucket and spawn) against the browser's own
// (tests/reference/make_boulders_reference.ts): the same map and rock pack, the boulders placed, put to sleep and
// the rocks bedded, the BZ-24 pushing into the quarry rubble and the excavator digging among the boulders, the
// operators' recorded inputs replayed in the native game loop (sim::World, boulders surfacing after each physics
// step). The boulders as placed, both machines' state, the boulders' count, the stones turned up and every
// boulder's pose after every step, the grains and, at the end, the ground must have the same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_boulders_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/dozer.hpp"
#include "machines/excavator.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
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

namespace machines {
struct CrawlerProbe {
    static dirt::Result<> read_body(Crawler& x) { return x.read_body(); }
};
struct ExcavatorProbe {
    static dirt::Result<> read_body(Excavator& x) { return x.read_body(); }
};
}  // namespace machines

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
    std::ifstream f(std::filesystem::path(data) / "boulders_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/boulders_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x31444c42) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    // The reference's GranularSim is made with the 'main' solver: its grain limit is CPU_LIMIT.
    W.grains().limit = sim::grain::CPU_LIMIT;
    std::string err;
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
    constexpr double PI = std::numbers::pi;
    machines::PushedRegistry pushed;
    std::unique_ptr<scenery::Boulders> boulders;
    std::unique_ptr<scenery::Rocks> rocks;
    machines::Stones stones(W.terrain());
    std::unique_ptr<machines::Dozer> dozer;
    std::unique_ptr<machines::Excavator> exc;
    try {
        // As main.ts: the boulders, the stones that come up as boulders, the bedded rocks, then the machines.
        boulders = std::make_unique<scenery::Boulders>(W.physics(), W.terrain(), shapes, true);
        stones.spawn_boulder = [&](double x, double y, double z, double s, double vx, double vy, double vz) {
            return boulders->spawn(x, y, z, s, vx, vy, vz) != nullptr;
        };
        W.grains().on_native_cut = [&](double x, double y, double z, double vol, double spread) { stones.from_bucket(x, y, z, vol, spread); };
        rocks = std::make_unique<scenery::Rocks>(W.physics(), W.terrain(), shapes);
        dozer = std::make_unique<machines::Dozer>(W, stones, *bz, -6, -15, PI);
        exc = std::make_unique<machines::Excavator>(W, *erig, 9, -21, PI * 1.1);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    dozer->pushed = &pushed;
    exc->pushed = &pushed;
    W.after_physics = [&](sim::World& w) { boulders->surface(w.terrain(), sim::World::STEP); };

    int bad = 0, step = -1, shown = 0;
    long compared = 0;
    bool stop = false;
    auto check = [&](double mine, const std::string& what, int idx = -1) {
        const double r = next();
        ++compared;
        if (std::bit_cast<uint64_t>(mine) == std::bit_cast<uint64_t>(r) || (std::isnan(mine) && std::isnan(r))) return;
        if (shown < 24 && ++shown) {
            if (idx >= 0) std::printf("  step %d %s %d: %.17g, browser %.17g\n", step, what.c_str(), idx, mine, r);
            else std::printf("  step %d %s: %.17g, browser %.17g\n", step, what.c_str(), mine, r);
        }
        ++bad;
    };
    auto list = [&](bool with_dug) {
        const int n = int(next());
        if (n != int(boulders->items.size())) {
            std::printf("  step %d: %zu boulders, browser %d\n", step, boulders->items.size(), n);
            ++bad;
            stop = true;
            return;
        }
        const auto& ps = boulders->read_poses();
        for (int i = 0; i < n; ++i) {
            const auto& b = boulders->items[size_t(i)];
            check(b.variant, "boulder variant", i);
            check(b.slot, "boulder slot", i);
            check(b.size, "boulder size", i);
            if (with_dug) check(b.dug ? 1 : 0, "boulder dug", i);
            for (int k = 0; k < 7; ++k) check(ps[size_t(i) * 7 + size_t(k)], "boulder pose", i);
        }
    };

    // The boulders as placed and the rocks.
    step = -1;
    list(false);
    check(double(rocks->colliders.size()), "rock colliders");
    const int steps = int(next());
    std::printf("placed: %zu boulders, %zu rock colliders; %d values, %d differ\n", boulders->items.size(), rocks->colliders.size(), int(compared), bad);
    if (stop) return 1;

    machines::Input din, ein;
    auto read_in = [&](machines::Input& in) {
        in = machines::Input{};
        in.throttle = next();
        in.steer = next();
        in.swing = next();
        in.boom = next();
        in.stick = next();
        in.bucket = next();
    };
    W.before_step = [&](sim::World&) {
        if (stop) return;
        read_in(din);
        read_in(ein);
        dozer->step(sim::World::STEP, din);
        exc->step(sim::World::STEP, ein);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* jf[] = {"lift", "pitch", "tilt", "lift vel", "pitch vel", "tilt vel"};
    const char* ej[] = {"swing", "swing vel", "boom", "boom vel", "stick", "stick vel", "bucket", "bucket vel"};
    std::vector<uint8_t> sleeping;
    std::vector<DirtBody> bodies;
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        float v[6];
        // The dozer.
        if (auto r = machines::CrawlerProbe::read_body(*dozer); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        {
            const auto t = dozer->translation();
            const auto q = dozer->rotation();
            (void)w.physics().read_velocities(std::span(&dozer->body, 1), v);
            const double pv[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
            for (int i = 0; i < 13; ++i) check(pv[i], std::string("dozer ") + pf[i]);
            for (int i = 0; i < 3; ++i) check(dozer->j[size_t(i)], std::string("dozer ") + jf[i]);
            for (int i = 0; i < 3; ++i) check(dozer->jv[size_t(i)], std::string("dozer ") + jf[3 + i]);
            check(dozer->load, "dozer load");
            check(dozer->moved, "dozer dug");
            check(dozer->stones, "dozer stones");
            check(dozer->relief, "dozer relief");
            check(dozer->cutting ? 1 : 0, "dozer cutting");
        }
        // The excavator.
        if (auto r = machines::ExcavatorProbe::read_body(*exc); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        {
            const auto t = exc->translation();
            const auto q = exc->rotation();
            (void)w.physics().read_velocities(std::span(&exc->body, 1), v);
            const double pv[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
            for (int i = 0; i < 13; ++i) check(pv[i], std::string("excavator ") + pf[i]);
            const machines::Excavator::Joint* js[] = {&exc->swing, &exc->boom_j, &exc->stick_j, &exc->bucket_j};
            for (int i = 0; i < 4; ++i) { check(js[i]->angle, ej[2 * i]); check(js[i]->vel, ej[2 * i + 1]); }
            check(exc->relief, "excavator relief");
            check(exc->moved, "excavator dug");
            check(exc->load(), "excavator load");
            check(exc->cutting ? 1 : 0, "excavator cutting");
        }
        // The boulders.
        const size_t n = boulders->items.size();
        bodies.resize(n);
        sleeping.resize(n);
        for (size_t i = 0; i < n; ++i) bodies[i] = boulders->items[i].body;
        (void)w.physics().read_sleeping(bodies, sleeping);
        int awake = 0;
        for (const uint8_t s : sleeping) awake += s ? 0 : 1;
        const auto& ps = boulders->read_poses();
        check(double(n), "boulders");
        check(boulders->unearthed, "unearthed");
        check(stones.count, "stones");
        check(awake, "boulders awake");
        check(double(hash_f32(ps.data(), ps.size())), "boulder poses hash");
        // The grains.
        const uint32_t gn = w.grains().count();
        const double rn = next(), rh = next();
        if (double(gn) != rn || double(hash_f32(w.grains().positions().data(), size_t(gn) * 3)) != rh) {
            if (shown < 24 && ++shown)
                std::printf("  step %d: grains %u (hash %u), browser %.0f (hash %.0f)\n", step, gn,
                            hash_f32(w.grains().positions().data(), size_t(gn) * 3), rn, rh);
            ++bad;
        }
        if (step % 30 == 29) list(true);
        if (bad > 200) stop = true;
    };
    for (step = 0; step < steps && !stop; ++step) {
        if (auto r = W.frame(sim::World::STEP); !r || r->steps != 1) {
            std::printf("FATAL frame %d: %s\n", step, r ? "not one step" : r.error().message.c_str());
            return 2;
        }
        // Per frame, as main.ts: the machines' visuals.
        dozer->update_visual();
        exc->update_visual();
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
    const auto dt = dozer->translation(), et = exc->translation();
    std::printf("dozer: at (%.2f, %.2f, %.2f), dug %.3f m3, %d stones; excavator at (%.2f, %.2f), dug %.3f m3\n", dt[0], dt[1], dt[2], dozer->moved,
                dozer->stones, et[0], et[2], exc->moved);
    std::printf("boulders: %zu, %d unearthed, %d stones\n", boulders->items.size(), boulders->unearthed, stones.count);
    std::printf("boulders: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
