// The native transporter (src/machines/transporter.hpp) against the browser's own Transporter
// (tests/reference/make_transporter_reference.ts): the same map, the TL-60 at its spawn spot with its real rig, the
// driver's recorded inputs replayed in the native game loop (sim::World), the visuals updated after every step as
// the game does per frame. It drives off and stops, lets its ramps down onto the ground; a site car drives up them
// onto the deck (standing on the ramps and the deck through its tyre rays, its grip going by its speed over them);
// the transporter carries it off far enough to count as hauled, lets the ramps down, and the car backs off. The rig
// as the machine reads it, the tractor's, the trailer's and the car's state after every step, the grains and, at
// the end, the ground must have the same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_transporter_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "traces_check.hpp"
#include "machines/car.hpp"
#include "machines/transporter.hpp"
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
/// The transporter's private state, as the reference writes it out.
struct TransporterProbe {
    static const auto& contacts(const Transporter& x) { return x.contacts_; }
    static double bogie_z(const Transporter& x) { return x.bogie_z_; }
    static const auto& ramp_vel(const Transporter& x) { return x.ramp_vel_; }
    static double jt(const Transporter& x) { return x.jt_; }
    static double jl(const Transporter& x) { return x.jl_; }
    static double axle_spin(const Transporter& x) { return x.axle_spin_; }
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
    std::ifstream f(std::filesystem::path(data) / "transporter_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/transporter_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x314e5254) { std::printf("FATAL bad magic\n"); return 2; }

    using TP = machines::TransporterProbe;
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto trig = machines::load_transporter_rig(models + "/transporter.glb", &err);
    if (!trig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto car_rig = machines::load_car_rig(models + "/car.glb", machines::car_sc4(), &err);
    if (!car_rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    std::unique_ptr<machines::Car> car;
    auto water = [&W](double x, double z) { return double(W.depth_at(x, z)); };
    std::unique_ptr<machines::Transporter> tl;
    try {
        tl = std::make_unique<machines::Transporter>(W, *trig, -24.6, 57, 0.19);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    tl->water_at = water;
    machines::Transporter& M = *tl;
    // The prints (traces.ts), attached to this terrain and stepped once a frame, as main.ts does.
    machines::Traces traces;
    traces.attach([&W](double x, double z) { return W.terrain().height_at(x, z); });
    tl->traces = &traces;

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
    auto count = [&](size_t mine, const char* what) {
        const int n = int(next());
        if (n != int(mine)) { std::printf("FATAL %d %s, browser %d\n", int(mine), what, n); std::exit(2); }
    };

    // The rig as the machine reads it.
    count(trig->wheels.size(), "wheels");
    for (size_t i = 0; i < trig->wheels.size(); ++i) {
        const auto& w = trig->wheels[i];
        const double v[] = {w.centre.x, w.centre.y, w.centre.z, w.radius, w.width, w.front ? 1.0 : 0.0, w.left ? 1.0 : 0.0};
        for (double x : v) check(x, "wheel", int(i));
    }
    count(trig->axles.size(), "axles");
    for (size_t i = 0; i < trig->axles.size(); ++i) {
        check(trig->axles[i].z, "axle z", int(i));
        check(trig->axles[i].y, "axle y", int(i));
        check(trig->axles[i].r, "axle r", int(i));
    }
    check(TP::bogie_z(M), "bogie z");
    check(M.total_mass(), "total mass");
    const int steps = int(next());
    std::printf("rig: %d values, %d differ\n", int(compared), bad);

    W.before_step = [&](sim::World&) {
        if (stop) return;
        const double park = next(), cx = next(), cz = next(), cyaw = next();
        if (park != 0) {
            car = std::make_unique<machines::Car>(W, *car_rig, machines::site_car(), cx, cz, cyaw);
            car->water_at = water;
            car->traces = &traces;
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
        if (car) {
            const DirtBody both[2] = {M.body, car->body};
            M.update_carried(both);
        } else M.update_carried(std::span(&M.body, 1));
        M.step(sim::World::STEP, in[0]);
        if (car) car->step(sim::World::STEP, in[1]);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* df[] = {"steer", "steer vel", "torque", "brake", "hold", "gear"};
    const char* wf[] = {"w", "comp", "compRate", "jl", "jt", "n", "spin", "abs", "hold"};
    const char* rf[] = {"ramp L", "ramp R", "ramp L vel", "ramp R vel", "ramps down", "jt", "jl", "axle spin"};
    auto body_state = [&](sim::World& w, DirtBody b, const std::string& who) {
        float p[7], v[6];
        (void)w.physics().read_poses(std::span(&b, 1), p);
        (void)w.physics().read_velocities(std::span(&b, 1), v);
        const double pv[] = {p[0], p[1], p[2], p[3], p[4], p[5], p[6], v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) check(pv[i], who + " " + pf[i]);
    };
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        body_state(w, M.body, "tractor");
        const double dv[] = {M.steer, M.steer_vel, M.torque(), M.brake_pedal(), M.hold_pedal(), M.gear()};
        for (int i = 0; i < 6; ++i) check(dv[i], df[i]);
        for (int i = 0; i < int(M.wheels.size()); ++i) {
            const auto& wh = M.wheels[size_t(i)];
            const double wv[] = {wh.w, wh.comp, wh.comp_rate, wh.jl, wh.jt, wh.n, wh.spin, wh.abs, wh.hold};
            for (int j = 0; j < 9; ++j) check(wv[j], std::string("wheel ") + wf[j], i);
        }
        body_state(w, M.trailer, "trailer");
        const auto& rv = TP::ramp_vel(M);
        const double r[] = {M.ramps[0], M.ramps[1], rv[0], rv[1], M.ramps_down ? 1.0 : 0.0, TP::jt(M), TP::jl(M), TP::axle_spin(M)};
        for (int i = 0; i < 8; ++i) check(r[i], rf[i]);
        const auto& cs = TP::contacts(M);
        for (size_t i = 0; i < cs.size(); ++i) {
            check(cs[i].comp, "trailer comp", int(i));
            check(cs[i].comp_rate, "trailer comp rate", int(i));
            check(cs[i].n, "trailer n", int(i));
        }
        check(M.load(), "load");
        check(M.moved(), "hauled");
        if (car) {
            body_state(w, car->body, "car");
            const double cv[] = {car->steer, car->steer_vel, car->torque(), car->brake_pedal(), car->hold_pedal(), car->gear()};
            for (int i = 0; i < 6; ++i) check(cv[i], std::string("car ") + df[i]);
            for (int i = 0; i < int(car->wheels.size()); ++i) {
                const auto& wh = car->wheels[size_t(i)];
                const double wv[] = {wh.w, wh.comp, wh.comp_rate, wh.jl, wh.jt, wh.n, wh.spin, wh.abs, wh.hold};
                for (int j = 0; j < 9; ++j) check(wv[j], std::string("car wheel ") + wf[j], i);
            }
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
        traces.update(sim::World::STEP);
        if (step % 60 == 0 && !stop)
            for (const auto& [n, v] : traces_check::values(traces)) check(v, n);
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
        for (const auto& [n, v] : traces_check::values(traces)) check(v, n);
        if (at != ref.size()) { std::printf("  %zu values left unread\n", ref.size() - at); ++bad; }
    }
    const auto t = M.translation();
    std::printf("TL-60: at (%.2f, %.2f, %.2f), %.2f m/s, ramps %.1f %.1f\n", t[0], t[1], t[2], M.speed(), M.ramps[0] * 180 / PI, M.ramps[1] * 180 / PI);
    std::printf("transporter: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
