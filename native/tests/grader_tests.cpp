// The native motor grader (src/machines/grader.hpp) against the browser's own MotorGrader
// (tests/reference/make_grader_reference.ts): the same map, the MG-14 at its spawn spot with its real rig and a
// DT-25 parked in its way, the operator's recorded inputs replayed in the native game loop (sim::World), the
// grader's visuals updated after every step as the game does per frame. The grader grades a strip with the
// moldboard angled, banks and shifts it, rips, lowers its push blade and pushes the truck. The rig as the
// machine reads it, both machines' state after every step, the grains and, at the end, the ground must have the
// same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_grader_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "traces_check.hpp"
#include "machines/grader.hpp"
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
/// The grader's private state, as the reference writes it out.
struct GraderProbe {
    static double cmd(const MotorGrader& x) { return x.cmd_; }
    static double wheelbase(const MotorGrader& x) { return x.wheelbase_; }
    static dirt::Result<> read_body(MotorGrader& x) { return x.read_body(); }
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
    using GP = machines::GraderProbe;
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "grader_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/grader_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x31445247) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto grig = machines::load_grader_rig(models + "/grader.glb", &err);
    if (!grig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto trig = machines::load_truck_rig(models + "/truck.glb", machines::truck_dt25(), &err);
    if (!trig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    constexpr double PI = std::numbers::pi;
    machines::PushedRegistry pushed;
    std::unique_ptr<machines::MotorGrader> grader;
    std::unique_ptr<machines::DumpTruck> truck;
    try {
        grader = std::make_unique<machines::MotorGrader>(W, *grig, -16, 2, -PI * 0.5);
        truck = std::make_unique<machines::DumpTruck>(W, W.grains(), *trig, -37, 1, 0.1);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    truck->water_at = [&W](double x, double z) { return double(W.depth_at(x, z)); };
    grader->pushed = &pushed;
    truck->pushed = &pushed;
    // The prints (traces.ts), attached to this terrain and stepped once a frame, as main.ts does.
    machines::Traces traces;
    traces.attach([&W](double x, double z) { return W.terrain().height_at(x, z); });
    grader->traces = &traces;
    truck->traces = &traces;
    machines::MotorGrader& G = *grader;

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

    // The rig as the machine reads it.
    v3(grig->mold_tip, "mold tip");
    v3(grig->push_tip, "push tip");
    check(grig->kingpin_x, "kingpin x");
    const int nt = int(next());
    if (nt != int(grig->ripper_tips.size())) { std::printf("FATAL %d ripper tips, browser %d\n", int(grig->ripper_tips.size()), nt); return 2; }
    for (int i = 0; i < nt; ++i) v3(grig->ripper_tips[size_t(i)], "ripper tip", i);
    const int nw = int(next());
    if (nw != int(grig->wheels.size())) { std::printf("FATAL %d wheels, browser %d\n", int(grig->wheels.size()), nw); return 2; }
    for (int i = 0; i < nw; ++i) {
        const auto& w = grig->wheels[size_t(i)];
        v3(w.centre, "wheel centre", i);
        check(w.radius, "wheel radius", i);
        check(w.width, "wheel width", i);
        check(w.front ? 1 : 0, "wheel front", i);
        check(w.left ? 1 : 0, "wheel left", i);
        check(w.tandem, "wheel tandem", i);
    }
    for (const auto& b : G.blades) {
        const auto& S = b.bucket->shape;
        check(S.cx, b.name + " cx");
        check(S.half_w, b.name + " half width");
        check(S.cavity_volume, b.name + " cavity volume");
        check(double(S.hull.size()), b.name + " hull size");
        check(b.bucket->volume(), b.name + " volume");
        const auto hull = b.bucket->hull_points();
        check(double(hull.size()), b.name + " hull points");
        check(double(hash_f32(hull.data(), hull.size())), b.name + " hull hash");
        v3(b.normal, b.name + " normal");
        v3(b.prev_tip, b.name + " tip");
        v3(b.prev_w, b.name + " place");
    }
    check(G.total_mass, "total mass");
    check(GP::wheelbase(G), "wheelbase");
    const int steps = int(next());
    std::printf("rig: %d values, %d differ\n", int(compared), bad);

    const machines::Input idle;
    W.before_step = [&](sim::World&) {
        if (stop) return;
        machines::Input in;
        in.throttle = next();
        in.steer = next();
        in.swing = next();
        in.boom = next();
        in.stick = next();
        in.bucket = next();
        in.aux1 = next();
        in.aux2 = next();
        G.step(sim::World::STEP, in);
        truck->step(sim::World::STEP, idle);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* jn[] = {"lift", "bank", "circle", "shift", "push", "ripper"};
    const char* wf[] = {"w", "hold", "jl", "jt", "spin", "comp", "comp rate", "n"};
    const char* tf[] = {"steer", "steerVel", "torque", "brake", "hold", "gear", "tip", "tipVel", "payload", "bed volume"};
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        float v[6];
        if (auto r = GP::read_body(G); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        const auto t = G.translation();
        const auto q = G.rotation();
        (void)w.physics().read_velocities(std::span(&G.body, 1), v);
        const double pv[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) check(pv[i], std::string("grader ") + pf[i]);
        check(G.steer, "grader steer");
        check(G.steer_vel, "grader steer vel");
        for (int i = 0; i < 6; ++i) check(G.j[size_t(i)], std::string("grader ") + jn[i]);
        for (int i = 0; i < 6; ++i) check(G.jv[size_t(i)], std::string("grader ") + jn[i] + " vel");
        check(GP::cmd(G), "grader cmd");
        check(G.cut_resist(), "grader cut resist");
        check(G.cutting ? 1 : 0, "grader cutting");
        check(G.moved, "grader dug");
        check(G.ripped, "grader ripped");
        check(G.load(), "grader load");
        for (const auto& b : G.blades) {
            check(b.bucket->load, b.name + " load");
            check(b.bucket->dragged, b.name + " dragged");
            check(b.prev_pen, b.name + " prev pen");
            v3(b.prev_tip, b.name + " tip");
            v3(b.prev_w, b.name + " place");
        }
        for (int i = 0; i < int(G.wheels.size()); ++i) {
            const auto& wh = G.wheels[size_t(i)];
            const double wv[] = {wh.w, wh.hold, wh.jl, wh.jt, wh.spin, wh.comp, wh.comp_rate, wh.n};
            for (int k = 0; k < 8; ++k) check(wv[k], std::string("grader wheel ") + wf[k], i);
        }
        const auto* push = G.push();
        check(push ? push->stats.impulse : 0, "grader push impulse");
        check(push ? push->stats.stalls : 0, "grader push stalls");
        check(push ? push->stats.steps : 0, "grader push steps");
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
        G.update_visual();  // per frame, as main.ts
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
    const auto gt = G.translation();
    const auto tt = truck->translation();
    std::printf("grader: at (%.2f, %.2f, %.2f), dug %.3f m3, ripped %.3f m3, load %.2f m3; truck at (%.2f, %.2f), pushed %d steps\n", gt[0], gt[1],
                gt[2], G.moved, G.ripped, G.load(), tt[0], tt[2], G.push() ? G.push()->stats.steps : 0);
    std::printf("grader: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
