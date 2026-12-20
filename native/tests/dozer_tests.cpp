// The native dozers (src/machines/crawler.hpp, dozer.hpp, stones.hpp) against the browser's own Dozer
// (tests/reference/make_dozer_reference.ts): the same map, the BZ-24 and the CZ-7 at their spawn spots with their
// real rigs and a DT-25 parked in the CZ-7's way, the operators' recorded inputs replayed in the native game loop
// (sim::World), each dozer's visuals updated after every step as the game does per frame. The BZ-24 cuts and
// pushes heaps, backs up, tilts and pitches its blade and back-drags; the CZ-7 cuts a strip and pushes the truck.
// The rigs as the machines read them, every machine's state after every step, the grains, the stones and, at the
// end, the ground must have the same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_dozer_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/dozer.hpp"
#include "machines/truck.hpp"
#include "terrain/mapgen.hpp"
#include "sim/world.hpp"

#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

namespace machines {
/// The dozers' and crawlers' private state, as the reference writes it out.
struct CrawlerProbe {
    static const auto& contacts(const Crawler& x) { return x.contacts_; }
    static double seg_len(const Crawler& x) { return x.seg_len_; }
    static const auto& belt_cmd(const Crawler& x) { return x.belt_cmd_; }
    static const auto& belt_hold(const Crawler& x) { return x.belt_hold_; }
    static dirt::Result<> read_body(Crawler& x) { return x.read_body(); }
};
struct DozerProbe {
    static const Vec3& prev_edge(const Dozer& x) { return x.prev_edge_; }
    static double prev_pen(const Dozer& x) { return x.prev_pen_; }
    static double hold_ref(const Dozer& x) { return x.hold_ref_ ? *x.hold_ref_ : NAN; }
    static double spill_debt(const Dozer& x) { return x.spill_debt_; }
    static const terrain::BladeCut& cut(const Dozer& x) { return x.cut_; }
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
    using CP = machines::CrawlerProbe;
    using DP = machines::DozerProbe;
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "dozer_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/dozer_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x315a4f44) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto bz = machines::load_dozer_rig(models + "/dozer.glb", machines::dozer_bz24(), &err);
    if (!bz) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto cz = machines::load_dozer_rig(models + "/crawler.glb", machines::dozer_cz7(), &err);
    if (!cz) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto trig = machines::load_truck_rig(models + "/truck.glb", machines::truck_dt25(), &err);
    if (!trig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    constexpr double PI = std::numbers::pi;
    machines::PushedRegistry pushed;
    machines::Stones stones(W.terrain());
    std::unique_ptr<machines::Dozer> d0, d1;
    std::unique_ptr<machines::DumpTruck> truck;
    try {
        d0 = std::make_unique<machines::Dozer>(W, stones, *bz, 30, -1.5, PI * 0.25);
        d1 = std::make_unique<machines::Dozer>(W, stones, *cz, 33, -6, PI * 0.25);
        truck = std::make_unique<machines::DumpTruck>(W, W.grains(), *trig, 47, 8, PI * 0.75);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    truck->water_at = [&W](double x, double z) { return double(W.depth_at(x, z)); };
    machines::Dozer* dz[2] = {d0.get(), d1.get()};
    for (auto* d : dz) d->pushed = &pushed;
    truck->pushed = &pushed;

    int bad = 0, step = -1, shown = 0;
    long compared = 0;
    bool stop = false;
    std::string label;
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
    auto v3 = [&](const three::Vec3& v, const std::string& what, int idx = -1) { check(v.x, what, idx); check(v.y, what, idx); check(v.z, what, idx); };

    // The rigs as the machines read them.
    for (auto* d : dz) {
        const std::string n = d->spec.model;
        const auto& cs = CP::contacts(*d);
        const int nc = int(next());
        if (nc != int(cs.size())) { std::printf("FATAL %s: %d contacts, browser %d\n", n.c_str(), int(cs.size()), nc); return 2; }
        for (int i = 0; i < nc; ++i) {
            v3(cs[size_t(i)].local, n + " contact local", i);
            v3(cs[size_t(i)].dir, n + " contact dir", i);
            v3(cs[size_t(i)].tan, n + " contact tan", i);
        }
        check(CP::seg_len(*d), n + " seg len");
        check(d->total_mass, n + " total mass");
        const auto& S = d->blade_h.shape;
        check(S.cx, n + " blade cx");
        check(S.half_w, n + " blade half width");
        check(S.cavity_volume, n + " blade cavity volume");
        check(double(S.hull.size()), n + " blade hull size");
        check(d->blade_h.volume(), n + " blade volume");
        const auto hull = d->blade_h.hull_points();
        check(double(hull.size()), n + " blade hull points");
        check(double(hash_f32(hull.data(), hull.size())), n + " blade hull hash");
        v3(DP::prev_edge(*d), n + " edge");
    }
    const int steps = int(next());
    std::printf("rigs: %d values, %d differ\n", int(compared), bad);

    const machines::Input idle;
    W.before_step = [&](sim::World&) {
        if (stop) return;
        for (auto* d : dz) {
            machines::Input in;
            in.throttle = next();
            in.steer = next();
            in.swing = next();
            in.boom = next();
            in.stick = next();
            in.bucket = next();
            d->step(sim::World::STEP, in);
        }
        truck->step(sim::World::STEP, idle);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* jf[] = {"lift", "pitch", "tilt", "lift vel", "pitch vel", "tilt vel"};
    const char* cf[] = {"cut loose", "cut native", "cut area native", "cut area loose", "heap", "on rock", "cut nx", "cut nz", "cut nv"};
    const char* tf[] = {"steer", "steerVel", "torque", "brake", "hold", "gear", "tip", "tipVel", "payload", "bed volume"};
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        float v[6];
        for (auto* d : dz) {
            const std::string n = d->spec.model;
            if (auto r = CP::read_body(*d); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
            const auto t = d->translation();
            const auto q = d->rotation();
            (void)w.physics().read_velocities(std::span(&d->body, 1), v);
            const double pv[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
            for (int i = 0; i < 13; ++i) check(pv[i], n + " " + pf[i]);
            for (int i = 0; i < 3; ++i) check(d->j[size_t(i)], n + " " + jf[i]);
            for (int i = 0; i < 3; ++i) check(d->jv[size_t(i)], n + " " + jf[3 + i]);
            const auto& bc = CP::belt_cmd(*d);
            const auto& bh = CP::belt_hold(*d);
            for (int i = 0; i < 2; ++i) check(d->belt[size_t(i)], n + " belt", i);
            for (int i = 0; i < 2; ++i) check(bc[size_t(i)], n + " belt cmd", i);
            for (int i = 0; i < 2; ++i) check(bh[size_t(i)], n + " belt hold", i);
            for (int i = 0; i < 2; ++i) check(d->belt_travel[size_t(i)], n + " belt travel", i);
            for (int i = 0; i < 2; ++i) check(d->slip[size_t(i)], n + " slip", i);
            check(d->load, n + " load");
            check(d->moved, n + " dug");
            check(d->stones, n + " stones");
            check(d->cutting ? 1 : 0, n + " cutting");
            check(d->relief, n + " relief");
            check(DP::prev_pen(*d), n + " prev pen");
            check(DP::hold_ref(*d), n + " hold ref");
            check(DP::spill_debt(*d), n + " spill debt");
            const auto& c = DP::cut(*d);
            const double cv[] = {c.loose, c.native, c.area_native, c.area_loose, c.heap, c.on_rock, c.nx, c.nz, c.nv};
            for (int i = 0; i < 9; ++i) check(cv[i], n + " " + cf[i]);
            v3(DP::prev_edge(*d), n + " edge");
            const auto& cs = CP::contacts(*d);
            for (int i = 0; i < int(cs.size()); ++i) {
                check(cs[size_t(i)].jl, n + " contact jl", i);
                check(cs[size_t(i)].jt, n + " contact jt", i);
                check(cs[size_t(i)].n, n + " contact n", i);
            }
            const auto* push = d->push();
            check(push ? push->stats.impulse : 0, n + " push impulse");
            check(push ? push->stats.stalls : 0, n + " push stalls");
            check(push ? push->stats.steps : 0, n + " push steps");
        }
        machines::DumpTruck& m = *truck;
        if (auto r = m.read_body(); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        const auto tt = m.translation();
        const auto tq = m.rotation();
        (void)w.physics().read_velocities(std::span(&m.body, 1), v);
        const double tv[] = {tt[0], tt[1], tt[2], tq.x, tq.y, tq.z, tq.w, v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) check(tv[i], std::string("truck ") + pf[i]);
        const double td[] = {m.steer, m.steer_vel, m.torque(), m.brake_pedal(), m.hold_pedal(), m.gear(), m.tip, m.tip_vel, m.payload_mass(), m.bed.volume()};
        for (int i = 0; i < 10; ++i) check(td[i], std::string("truck ") + tf[i]);
        const uint32_t n = w.grains().count();
        const double rn = next(), rh = next();
        if (double(n) != rn || double(hash_f32(w.grains().positions().data(), size_t(n) * 3)) != rh) {
            if (shown < 24 && ++shown)
                std::printf("  step %d: grains %u (hash %u), browser %.0f (hash %.0f)\n", step, n,
                            hash_f32(w.grains().positions().data(), size_t(n) * 3), rn, rh);
            ++bad;
        }
        if (bad > 200) stop = true;
    };
    for (step = 0; step < steps && !stop; ++step) {
        if (auto r = W.frame(sim::World::STEP); !r || r->steps != 1) {
            std::printf("FATAL frame %d: %s\n", step, r ? "not one step" : r.error().message.c_str());
            return 2;
        }
        // Per frame, as main.ts: the machines' visuals (a dozer's blade control reads the pose they leave).
        for (auto* d : dz) d->update_visual();
    }
    if (!stop) {
        check(stones.count, "stones count");
        next();  // the stones' debt: private to Stones, compared through the dozers' stone counts and draws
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
    for (auto* d : dz) {
        const auto t = d->translation();
        std::printf("%s: at (%.2f, %.2f, %.2f), dug %.3f m3, heap %.2f m3\n", d->spec.model, t[0], t[1], t[2], d->moved, d->load);
    }
    const auto tt = truck->translation();
    std::printf("truck: at (%.2f, %.2f); pushed %d steps\n", tt[0], tt[2], d1->push() ? d1->push()->stats.steps : 0);
    std::printf("dozers: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
