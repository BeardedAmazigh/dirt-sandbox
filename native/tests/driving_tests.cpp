// The native wheeled machines (src/machines/chassis.hpp, car.hpp, truck.hpp) against the browser's own Car and
// DumpTruck (tests/reference/make_driving_reference.ts): the same map, the same four machines at their spawn
// spots with their real rigs, the same scripted driving and the same grains poured into the truck, run in the
// native game loop (sim::World). Every machine's body pose and velocities, drive state, tip and payload, and
// every wheel's state must have the same bits after every step, as must the grains and, at the end, the ground.
// Portable (Windows, Linux). Usage: dirt_driving_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/car.hpp"
#include "machines/driven.hpp"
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

namespace {
uint32_t fnv(const uint32_t* u, size_t n) {
    uint32_t h = 0x811c9dc5u;
    for (size_t i = 0; i < n; ++i) { h ^= u[i]; h *= 0x01000193u; }
    return h;
}
uint32_t hash_f32(const float* a, size_t n) { return fnv(reinterpret_cast<const uint32_t*>(a), n); }

machines::Input drive(int kind, int s) {
    machines::Input i;
    if (kind == 0) {
        if (s >= 20 && s < 200) i.throttle = 1;
        else if (s >= 200 && s < 320) { i.throttle = 1; i.steer = 0.6; }
        else if (s >= 320 && s < 380) i.throttle = -1;
        else if (s >= 380 && s < 440) i.throttle = 0;
        else if (s >= 440 && s < 560) { i.throttle = -1; i.steer = -0.5; }
        else if (s >= 560 && s < 720) { i.throttle = 0.5; i.steer = 1; }
    } else if (kind == 1) {
        if (s >= 40 && s < 260) { i.throttle = 0.7; i.steer = -0.3; }
        else if (s >= 260 && s < 330) i.throttle = -0.6;
        else if (s >= 330 && s < 500) { i.throttle = -1; i.steer = 0.8; }
        else if (s >= 500 && s < 720) i.throttle = 1;
    } else if (kind == 2) {
        if (s >= 150 && s < 300) i.throttle = 1;
        else if (s >= 300 && s < 360) { i.throttle = 1; i.steer = -1; }
        else if (s >= 360 && s < 440) i.throttle = -0.8;
        else if (s >= 440 && s < 600) i.boom = 1;
        else if (s >= 600) { i.boom = -1; i.throttle = 0.6; }
    } else {
        if (s >= 10 && s < 260) i.throttle = 0.8;
        else if (s >= 260 && s < 400) { i.throttle = 0.8; i.steer = js::sin(s / 20.0); }
        else if (s >= 400 && s < 470) i.throttle = -1;
        else if (s >= 470 && s < 720) { i.throttle = -1; i.steer = 0.4; }
    }
    return i;
}
}  // namespace

/// The app's set-up (machines::Driven on the Fleet's rigs, as app.cpp makes it): the active machine (the
/// excavator, as in the browser) driven for 5 s at full throttle with a gentle turn, the seventeen others idle; their
/// placements follow, the hook blocks' and the trailer's too.
int app_fleet(core::Jobs& jobs, const std::string& models) {
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    auto fleet = machines::build_fleet(W.terrain(), models, models + "/../../native/assets/models");
    if (!fleet->errors.empty()) { std::printf("FATAL fleet: %s\n", fleet->errors[0].c_str()); return 2; }
    std::unique_ptr<machines::Driven> driven;
    try {
        driven = std::make_unique<machines::Driven>(W, *fleet);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    int bad = 0;
    auto expect = [&](bool ok, const std::string& what) {
        if (!ok) { std::printf("  FAIL %s\n", what.c_str()); ++bad; }
    };
    expect(driven->size() == 19, "nineteen driven machines");
    machines::Input go;
    go.throttle = 1;
    go.steer = 0.25;
    W.before_step = [&](sim::World&) { driven->step(sim::World::STEP, go); };
    const size_t before = fleet->draws().size();
    for (int f = 0; f < 300; ++f) {
        if (auto r = W.frame(sim::World::STEP); !r) { std::printf("FATAL frame: %s\n", r.error().message.c_str()); return 2; }
        driven->sync();
    }
    for (const auto& e : driven->entries()) {
        const double d = machines::Driven::travelled(e);
        const auto t = e.machine->translation();
        const auto& root = fleet->placed[e.placed].root.e;
        std::printf("app fleet: %s went %.1f m, at %.1f km/h\n", e.name.c_str(), d, e.machine->speed() * 3.6);
        if (&e == &driven->active()) expect(d > (e.excavator ? 3 : 5), e.name + " drove off");  // tracks: 1.5 m/s at most
        else expect(d < 1, e.name + " stayed put");
        expect(root[12] == t[0] && root[14] == t[2], e.name + "'s placement follows its body");
        const size_t want_parts = e.crane ? 2 : e.recovery ? 3 : e.transporter ? 1 : 0;  // the cranes' ropes too
        expect(e.parts.size() == want_parts, e.name + "'s hook blocks or trailer are placed");
        for (const auto& [k, w] : e.parts) {
            const auto& pr = fleet->placed[k].root.e;
            if (fleet->placed[k].name.ends_with(" ropes")) {  // posed in world space: the placement stays at the origin
                const auto& rope = fleet->placed[k].rig->nodes[1];
                const double dx = rope.position.x - t[0], dz = rope.position.z - t[2];
                expect(pr[12] == 0 && pr[13] == 0 && pr[14] == 0 && std::hypot(dx, dz) < 40 && rope.scale.y > 0.1,
                       fleet->placed[k].name + " hang from their machine");
                continue;
            }
            expect(pr[12] == w->e[12] && pr[13] == w->e[13] && pr[14] == w->e[14] && pr[13] != 0, fleet->placed[k].name + " follows its body");
        }
    }
    expect(fleet->draws().size() == before, "the same placements to draw");
    std::printf("app fleet: %s\n", bad ? "FAILED" : "ok");
    return bad ? 1 : 0;
}

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "driving_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/driving_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x31565244) { std::printf("FATAL bad magic\n"); return 2; }
    const int steps = int(next()), nm = int(next());
    std::vector<int> kinds;
    for (int k = 0; k < nm; ++k) kinds.push_back(int(next()));

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    std::vector<std::unique_ptr<machines::TruckRig>> trucks;
    std::vector<std::unique_ptr<machines::CarRig>> cars;
    std::vector<machines::Chassis*> ms;
    std::vector<std::unique_ptr<machines::Chassis>> owned;
    constexpr double PI = std::numbers::pi;
    try {
        for (int kind : kinds) {
            std::unique_ptr<machines::Chassis> m;
            if (kind >= 2) {
                auto r = machines::load_truck_rig(models + (kind == 2 ? "/truck.glb" : "/truck2.glb"),
                                                  kind == 2 ? machines::truck_dt25() : machines::truck_ht30(), &err);
                if (!r) { std::printf("FATAL %s\n", err.c_str()); return 2; }
                trucks.push_back(std::make_unique<machines::TruckRig>(std::move(*r)));
                const double x = kind == 2 ? 12 : 19, z = kind == 2 ? -4 : -11;
                m = std::make_unique<machines::DumpTruck>(W, W.grains(), *trucks.back(), x, z, PI * 0.62);
            } else {
                auto r = machines::load_car_rig(models + (kind == 0 ? "/car.glb" : "/wagon.glb"),
                                                kind == 0 ? machines::car_sc4() : machines::car_cw(), &err);
                if (!r) { std::printf("FATAL %s\n", err.c_str()); return 2; }
                cars.push_back(std::make_unique<machines::CarRig>(std::move(*r)));
                m = kind == 0 ? std::make_unique<machines::Car>(W, *cars.back(), machines::site_car(), -3, -1, -PI * 0.3)
                              : std::make_unique<machines::Car>(W, *cars.back(), machines::crew_wagon(), -16, -12, -PI * 0.75);
            }
            m->water_at = [&W](double x, double z) { return double(W.depth_at(x, z)); };
            ms.push_back(m.get());
            owned.push_back(std::move(m));
        }
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }

    const char* names[] = {"site car", "crew wagon", "DT-25", "HT-30"};
    const char* fields[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz", "steer", "steerVel",
                            "torque", "brake", "hold", "gear", "tip", "tipVel", "payload", "bed volume"};
    const char* wfields[] = {"w", "comp", "compRate", "jl", "jt", "n", "spin", "abs", "hold"};
    int bad = 0, step = 0;
    int shown[8] = {};
    long compared = 0;
    bool stop = false;
    auto check = [&](double mine, const char* what, int m, int wheel, int field) {
        const double r = next();
        ++compared;
        if (std::bit_cast<uint64_t>(mine) == std::bit_cast<uint64_t>(r) || (std::isnan(mine) && std::isnan(r))) return;
        if (shown[m] < 6 && ++shown[m])
            std::printf("  step %d %s %s%s%s: %.17g, browser %.17g\n", step, names[kinds[size_t(m)]], wheel >= 0 ? "wheel " : "",
                        wheel >= 0 ? std::to_string(wheel).c_str() : "", what, mine, r);
        (void)field;
        ++bad;
    };
    W.before_step = [&](sim::World& w) {
        if (stop) return;
        for (size_t k = 0; k < ms.size(); ++k) {
            const auto in = drive(kinds[k], step);
            ms[k]->step(sim::World::STEP, in);
        }
        const int spills = int(next());
        for (int k = 0; k < spills; ++k) {
            double v[7];
            for (double& x : v) x = next();
            const bool ok = w.grains().spill(v[0], v[1], v[2], v[3], v[4], v[5]);
            if (ok != (v[6] != 0)) { std::printf("  step %d: spill %d %s, browser's %s\n", step, k, ok ? "taken" : "refused", v[6] ? "taken" : "refused"); ++bad; }
        }
    };
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        for (size_t k = 0; k < ms.size(); ++k) {
            machines::Chassis& m = *ms[k];
            if (auto r = m.read_body(); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
            const auto t = m.translation();
            const auto q = m.rotation();
            float v[6];
            (void)w.physics().read_velocities(std::span(&m.body, 1), v);
            const double vals[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5], m.steer, m.steer_vel,
                                   m.torque(), m.brake_pedal(), m.hold_pedal(), m.gear()};
            int fi = 0;
            for (double x : vals) { check(x, fields[fi], int(k), -1, fi); ++fi; }
            if (auto* tr = dynamic_cast<machines::DumpTruck*>(&m)) {
                check(tr->tip, fields[19], int(k), -1, 19);
                check(tr->tip_vel, fields[20], int(k), -1, 20);
                check(tr->payload_mass(), fields[21], int(k), -1, 21);
                check(tr->bed.volume(), fields[22], int(k), -1, 22);
            } else {
                for (int j = 19; j < 23; ++j) check(0, fields[j], int(k), -1, j);
            }
            const int nwh = int(next());
            if (nwh != int(m.wheels.size())) { std::printf("FATAL step %d: %d wheels, browser %d\n", step, int(m.wheels.size()), nwh); std::exit(2); }
            for (int j = 0; j < nwh; ++j) {
                const auto& wh = m.wheels[size_t(j)];
                const double wv[] = {wh.w, wh.comp, wh.comp_rate, wh.jl, wh.jt, wh.n, wh.spin, wh.abs, wh.hold};
                for (int x = 0; x < 9; ++x) check(wv[x], wfields[x], int(k), j, x);
            }
        }
        const uint32_t n = w.grains().count();
        const double rn = next(), rh = next();
        if (double(n) != rn || double(hash_f32(w.grains().positions().data(), size_t(n) * 3)) != rh) {
            if (bad < 12) std::printf("  step %d: grains %u (hash %u), browser %.0f (hash %.0f)\n", step, n,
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
    }
    for (size_t k = 0; k < ms.size(); ++k) {
        const auto t = ms[k]->translation();
        std::printf("%s: at (%.2f, %.2f, %.2f), %.2f m/s\n", names[kinds[k]], t[0], t[1], t[2], ms[k]->speed());
    }
    std::printf("driving: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    if (bad) return 1;
    return app_fleet(jobs, models);
}
