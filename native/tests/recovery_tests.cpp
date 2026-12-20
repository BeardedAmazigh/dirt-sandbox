// The native recovery crane (src/machines/recovery.hpp) against the browser's own RecoveryCrane
// (tests/reference/make_recovery_reference.ts): the same map, the RC-30 at its spawn spot with its real rig, the
// operator's recorded inputs replayed in the native game loop (sim::World), the visuals updated after every step as
// the game does per frame. The crane drives, lowers its boom and both hooks onto a site car parked under them,
// lifts it, slews, sets it down, lets go and drives off. The rig as the crane reads it, its state after every step
// (tracks, hook blocks), the car's, the grains and, at the end, the ground must have the same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_recovery_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/car.hpp"
#include "machines/recovery.hpp"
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

namespace machines {
/// The crawler's private state, as the reference writes it out.
struct CrawlerProbe {
    static const auto& contacts(const Crawler& x) { return x.contacts_; }
    static double seg_len(const Crawler& x) { return x.seg_len_; }
    static const auto& belt_cmd(const Crawler& x) { return x.belt_cmd_; }
    static const auto& belt_hold(const Crawler& x) { return x.belt_hold_; }
};
}  // namespace machines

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
    std::ifstream f(std::filesystem::path(data) / "recovery_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/recovery_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x31564352) { std::printf("FATAL bad magic\n"); return 2; }

    using CP = machines::CrawlerProbe;
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto rrig = machines::load_recovery_rig(models + "/recovery.glb", &err);
    if (!rrig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto car_rig = machines::load_car_rig(models + "/car.glb", machines::car_sc4(), &err);
    if (!car_rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    std::unique_ptr<machines::RecoveryCrane> crane;
    std::unique_ptr<machines::Car> car;
    auto water = [&W](double x, double z) { return double(W.depth_at(x, z)); };
    try {
        crane = std::make_unique<machines::RecoveryCrane>(W, *rrig, -28, 20, -PI * 0.5);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    machines::RecoveryCrane& M = *crane;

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

    // The rig as the crane reads it.
    v3(rrig->slew_axis, "slew axis");
    v3(rrig->boom_foot, "boom foot");
    v3(rrig->head, "head");
    v3(rrig->house_centre, "house centre");
    v3(rrig->boom_centre, "boom centre");
    check(rrig->boom_slope, "boom slope");
    count(rrig->sheaves.size(), "sheaves");
    for (size_t i = 0; i < rrig->sheaves.size(); ++i) {
        v3(rrig->sheaves[i], "sheave", int(i));
        check(rrig->throat[i], "throat", int(i));
    }
    const auto& cts = CP::contacts(M);
    count(cts.size(), "contacts");
    for (size_t i = 0; i < cts.size(); ++i) {
        v3(cts[i].local, "contact local", int(i));
        v3(cts[i].dir, "contact dir", int(i));
        v3(cts[i].tan, "contact tan", int(i));
    }
    check(CP::seg_len(M), "segment length");
    check(M.total_mass, "total mass");
    const int steps = int(next());
    std::printf("rig: %d values, %d differ\n", int(compared), bad);

    W.before_step = [&](sim::World&) {
        if (stop) return;
        const double park = next(), cx = next(), cz = next(), cyaw = next();
        if (park != 0) {
            car = std::make_unique<machines::Car>(W, *car_rig, machines::site_car(), cx, cz, cyaw);
            car->water_at = water;
        }
        machines::Input in;
        in.throttle = next();
        in.steer = next();
        in.swing = next();
        in.boom = next();
        in.stick = next();
        in.bucket = next();
        in.aux1 = next();
        in.aux2 = next();
        M.step(sim::World::STEP, in);
        if (car) car->step(sim::World::STEP, machines::Input{});
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* df[] = {"steer", "steer vel", "torque", "brake", "hold", "gear"};
    const char* cf[] = {"slew", "slew vel", "luff", "luff vel", "hoist", "hoist vel", "capacity", "overload", "load", "delivered"};
    auto body_state = [&](sim::World& w, DirtBody b, const std::string& who) {
        float p[7], v[6];
        (void)w.physics().read_poses(std::span(&b, 1), p);
        (void)w.physics().read_velocities(std::span(&b, 1), v);
        const double pv[] = {p[0], p[1], p[2], p[3], p[4], p[5], p[6], v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) check(pv[i], who + " " + pf[i]);
    };
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        body_state(w, M.body, "crane");
        const auto& bc = CP::belt_cmd(M);
        const auto& bh = CP::belt_hold(M);
        for (int i = 0; i < 2; ++i) check(M.belt[size_t(i)], "belt", i);
        for (int i = 0; i < 2; ++i) check(bc[size_t(i)], "belt cmd", i);
        for (int i = 0; i < 2; ++i) check(bh[size_t(i)], "belt hold", i);
        for (int i = 0; i < 2; ++i) check(M.belt_travel[size_t(i)], "belt travel", i);
        for (int i = 0; i < 2; ++i) check(M.slip[size_t(i)], "slip", i);
        const double cv[] = {M.slew, M.slew_vel, M.luff, M.luff_vel, M.hoist, M.hoist_vel, M.capacity, M.overload ? 1.0 : 0.0, M.load(), M.moved()};
        for (int i = 0; i < 10; ++i) check(cv[i], std::string("crane ") + cf[i]);
        for (size_t i = 0; i < M.hooks.size(); ++i) {
            body_state(w, M.hooks[i].body, "hook " + std::to_string(i));
            check(M.hooks[i].rope_len, "rope length", int(i));
            check(M.hooks[i].sling ? 1 : 0, "slung", int(i));
        }
        for (size_t i = 0; i < cts.size(); ++i) {
            check(cts[i].jl, "contact jl", int(i));
            check(cts[i].jt, "contact jt", int(i));
            check(cts[i].n, "contact n", int(i));
        }
        if (car) {
            body_state(w, car->body, "car");
            const double dv[] = {car->steer, car->steer_vel, car->torque(), car->brake_pedal(), car->hold_pedal(), car->gear()};
            for (int i = 0; i < 6; ++i) check(dv[i], std::string("car ") + df[i]);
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
        M.update_visual();  // per frame, as main.ts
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
    const auto t = M.translation();
    std::printf("RC-30: at (%.2f, %.2f, %.2f), slew %.1f, luff %.1f, hoist %.2f, delivered %.2f t\n", t[0], t[1], t[2], M.slew * 180 / PI,
                M.luff * 180 / PI, M.hoist, M.moved());
    std::printf("recovery: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
