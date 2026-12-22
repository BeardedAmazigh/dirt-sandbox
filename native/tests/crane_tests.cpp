// The native wheeled cranes (src/machines/crane.hpp) against the browser's own TruckCrane
// (tests/reference/make_crane_reference.ts): the same map, the TC-16 and the MC-60 at their spawn spots with their
// real rigs, the operators' recorded inputs replayed in the native game loop (sim::World), the visuals updated after
// every step as the game does per frame. The TC-16 drives, sets up on its outriggers, luffs, slews, pays out and
// reels in its hook, stows its boom and drives off; the MC-60 sets up, lowers its hook onto a site car parked under
// it, lifts it, slews round and sets it down. The rigs as the cranes read them, their state after every step (hook
// blocks and outriggers among it), the car's, the grains and, at the end, the ground must have the same bits as the
// browser's.
// Portable (Windows, Linux). Usage: dirt_crane_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/car.hpp"
#include "machines/crane.hpp"
#include "terrain/mapgen.hpp"
#include "sim/world.hpp"

#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace {
uint32_t fnv(const uint32_t* u, size_t n) {
    uint32_t h = 0x811c9dc5u;
    for (size_t i = 0; i < n; ++i) { h ^= u[i]; h *= 0x01000193u; }
    return h;
}
uint32_t hash_f32(const float* a, size_t n) { return fnv(reinterpret_cast<const uint32_t*>(a), n); }
constexpr double PI = 3.141592653589793;
}  // namespace

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "crane_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/crane_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x314e5243) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto rig1 = machines::load_crane_rig(models + "/crane.glb", machines::crane_tc16(), &err);
    if (!rig1) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto rig2 = machines::load_crane_rig(models + "/crane2.glb", machines::crane_mc25(), &err);
    if (!rig2) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto car_rig = machines::load_car_rig(models + "/car.glb", machines::car_sc4(), &err);
    if (!car_rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    std::unique_ptr<machines::TruckCrane> c1, c2;
    std::unique_ptr<machines::Car> car;
    auto water = [&W](double x, double z) { return double(W.depth_at(x, z)); };
    try {
        c1 = std::make_unique<machines::TruckCrane>(W, *rig1, 24, 8, PI * 0.5);
        c2 = std::make_unique<machines::TruckCrane>(W, *rig2, -8, 24, PI * 0.5);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    c1->water_at = water;
    c2->water_at = water;
    c1->no_lift.insert(c1->body);
    c1->no_lift.insert(c2->body);
    machines::TruckCrane* cranes[2] = {c1.get(), c2.get()};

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
    auto v3 = [&](const three::Vec3& v, const std::string& what, int idx = -1) { check(v.x, what, idx); check(v.y, what, idx); check(v.z, what, idx); };
    auto count = [&](size_t mine, const char* what) {
        const int n = int(next());
        if (n != int(mine)) { std::printf("FATAL %d %s, browser %d\n", int(mine), what, n); std::exit(2); }
    };

    // The rigs as the cranes read them.
    for (const machines::CraneRig* r : {&*rig1, &*rig2}) {
        v3(r->slew_axis, "slew axis");
        v3(r->boom_pivot, "boom pivot");
        check(r->boom_rest, "boom rest");
        v3(r->tip, "tip");
        v3(r->luff_block, "luff block");
        v3(r->house_sheave, "house sheave");
        v3(r->house_box.centre, "house box centre");
        v3(r->house_box.half, "house box half");
        v3(r->boom_box.centre, "boom box centre");
        v3(r->boom_box.half, "boom box half");
        check(r->hook_top, "hook top");
        check(r->hook_throat, "hook throat");
        check(r->stroke, "stroke");
        check(r->kingpin_x, "kingpin");
        count(r->outriggers.size(), "outriggers");
        for (size_t i = 0; i < r->outriggers.size(); ++i) {
            const auto& o = r->outriggers[i];
            v3(o.jack, "jack", int(i));
            check(o.left ? 1 : 0, "jack left", int(i));
            check(o.front ? 1 : 0, "jack front", int(i));
        }
        count(r->wheels.size(), "wheels");
        for (size_t i = 0; i < r->wheels.size(); ++i) {
            const auto& w = r->wheels[i];
            v3(w.centre, "wheel centre", int(i));
            check(w.radius, "wheel radius", int(i));
            check(w.width, "wheel width", int(i));
            check(w.front ? 1 : 0, "wheel front", int(i));
            check(w.left ? 1 : 0, "wheel left", int(i));
        }
    }
    const int steps = int(next());
    std::printf("rigs: %d values, %d differ\n", int(compared), bad);

    W.before_step = [&](sim::World&) {
        if (stop) return;
        const double park = next(), cx = next(), cz = next(), cyaw = next();
        if (park != 0) {
            car = std::make_unique<machines::Car>(W, *car_rig, machines::site_car(), cx, cz, cyaw);
            car->water_at = water;
            c1->no_lift.insert(car->body);
        }
        machines::Input in[2];
        for (auto& i : in) {
            i.throttle = next();
            i.steer = next();
            i.swing = next();
            i.boom = next();
            i.stick = next();
            i.bucket = next();
            i.aux1 = next();
            i.aux2 = next();
        }
        for (int k = 0; k < 2; ++k) cranes[k]->step(sim::World::STEP, in[k]);
        if (car) car->step(sim::World::STEP, machines::Input{});
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* df[] = {"steer", "steer vel", "torque", "brake", "hold", "gear"};
    const char* cf[] = {"slew", "slew vel", "luff", "luff vel", "hoist", "hoist vel", "beam", "capacity", "overload", "set up", "delivered", "load"};
    const char* lf[] = {"ram", "n", "comp", "comp rate", "reach", "hit"};
    const char* wf[] = {"w", "comp", "compRate", "jl", "jt", "n", "spin", "abs", "hold"};
    auto body_state = [&](sim::World& w, DirtBody b, const std::string& who) {
        float p[7], v[6];
        (void)w.physics().read_poses(std::span(&b, 1), p);
        (void)w.physics().read_velocities(std::span(&b, 1), v);
        const double pv[] = {p[0], p[1], p[2], p[3], p[4], p[5], p[6], v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) check(pv[i], who + " " + pf[i]);
    };
    auto drive_state = [&](machines::Chassis& m, const std::string& who) {
        const double dv[] = {m.steer, m.steer_vel, m.torque(), m.brake_pedal(), m.hold_pedal(), m.gear()};
        for (int i = 0; i < 6; ++i) check(dv[i], who + " " + df[i]);
    };
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        for (int k = 0; k < 2; ++k) {
            machines::TruckCrane& M = *cranes[k];
            const std::string who = k ? "MC-60" : "TC-16";
            body_state(w, M.body, who);
            drive_state(M, who);
            const double cv[] = {M.slew, M.slew_vel, M.luff, M.luff_vel, M.hoist, M.hoist_vel, M.beam, M.capacity,
                                 M.overload ? 1.0 : 0.0, M.on_outriggers() ? 1.0 : 0.0, M.moved(), M.load()};
            for (int i = 0; i < 12; ++i) check(cv[i], who + " " + cf[i]);
            body_state(w, M.hook, who + " hook");
            for (int i = 0; i < int(M.legs.size()); ++i) {
                const auto& l = M.legs[size_t(i)];
                const double lv[] = {l.ram, l.n, l.comp, l.comp_rate, l.reach, l.hit ? 1.0 : 0.0};
                for (int j = 0; j < 6; ++j) check(lv[j], who + " leg " + lf[j], i);
            }
            for (int i = 0; i < int(M.wheels.size()); ++i) {
                const auto& wh = M.wheels[size_t(i)];
                const double wv[] = {wh.w, wh.comp, wh.comp_rate, wh.jl, wh.jt, wh.n, wh.spin, wh.abs, wh.hold};
                for (int j = 0; j < 9; ++j) check(wv[j], who + " wheel " + wf[j], i);
            }
        }
        if (car) {
            body_state(w, car->body, "car");
            drive_state(*car, "car");
        }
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
        for (auto* c : cranes) c->update_visual();  // per frame, as main.ts
        if (car) car->update_visual();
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
    for (int k = 0; k < 2; ++k) {
        const auto t = cranes[k]->translation();
        std::printf("%s: at (%.2f, %.2f, %.2f), slew %.1f, luff %.1f, hoist %.2f, delivered %.2f t\n", k ? "MC-60" : "TC-16", t[0], t[1], t[2],
                    cranes[k]->slew * 180 / PI, cranes[k]->luff * 180 / PI, cranes[k]->hoist, cranes[k]->moved());
    }
    std::printf("crane: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
