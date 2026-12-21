// The native wheel loader (src/machines/loader.hpp) against the browser's own WheelLoader
// (tests/reference/make_loader_reference.ts): the same map, the WL-19 at its spawn spot with its real rig and a
// DT-25 parked within reach, the operator's recorded inputs replayed in the native game loop (sim::World), the
// loader's visuals updated after every step as the game does per frame. The loader digs into the meadow, lifts
// a load, backs up turning, drives to the truck, dumps over its side and pushes it with the bucket. The rig as
// the machine reads it, both machines' state after every step, the grains and, at the end, the ground must have
// the same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_loader_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "traces_check.hpp"
#include "machines/loader.hpp"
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
/// The loader's private state, as the reference writes it out.
struct LoaderProbe {
    static double cmd(const WheelLoader& x) { return x.cmd_; }
    static double prev_pen(const WheelLoader& x) { return x.prev_pen_; }
    static const Vec3& prev_tip(const WheelLoader& x) { return x.prev_tip_; }
    static const Vec3& prev_bucket_w(const WheelLoader& x) { return x.prev_bucket_w_; }
    static dirt::Result<> read_body(WheelLoader& x) { return x.read_body(); }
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
    using LP = machines::LoaderProbe;
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "loader_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/loader_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x3152444c) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto lrig = machines::load_loader_rig(models + "/loader.glb", &err);
    if (!lrig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto trig = machines::load_truck_rig(models + "/truck.glb", machines::truck_dt25(), &err);
    if (!trig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    constexpr double PI = std::numbers::pi;
    machines::PushedRegistry pushed;
    std::unique_ptr<machines::WheelLoader> loader;
    std::unique_ptr<machines::DumpTruck> truck;
    try {
        loader = std::make_unique<machines::WheelLoader>(W, *lrig, -7, 13, -PI * 0.25);
        truck = std::make_unique<machines::DumpTruck>(W, W.grains(), *trig, -22, 20, PI * 0.2);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    truck->water_at = [&W](double x, double z) { return double(W.depth_at(x, z)); };
    loader->pushed = &pushed;
    truck->pushed = &pushed;
    // The prints (traces.ts), attached to this terrain and stepped once a frame, as main.ts does.
    machines::Traces traces;
    traces.attach([&W](double x, double z) { return W.terrain().height_at(x, z); });
    loader->traces = &traces;
    truck->traces = &traces;
    machines::WheelLoader& L = *loader;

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
    v3(lrig->tip_local, "tip local");
    v3(lrig->arm_pivot, "arm pivot");
    v3(lrig->bucket_pin, "bucket pin");
    check(0, "arm rest");
    const int nw = int(next());
    if (nw != int(lrig->wheels.size())) { std::printf("FATAL %d wheels, browser %d\n", int(lrig->wheels.size()), nw); return 2; }
    for (int i = 0; i < nw; ++i) {
        const auto& w = lrig->wheels[size_t(i)];
        v3(w.centre, "wheel centre", i);
        check(w.radius, "wheel radius", i);
        check(w.width, "wheel width", i);
        check(w.front ? 1 : 0, "wheel front", i);
        check(w.left ? 1 : 0, "wheel left", i);
    }
    const auto& S = L.bucket_h().shape;
    check(S.cx, "bucket cx");
    check(S.half_w, "bucket half width");
    check(S.cavity_volume, "bucket cavity volume");
    check(double(S.hull.size()), "bucket hull size");
    check(L.bucket_h().volume(), "bucket volume");
    const auto hull = L.bucket_h().hull_points();
    check(double(hull.size()), "bucket hull points");
    check(double(hash_f32(hull.data(), hull.size())), "bucket hull hash");
    check(L.total_mass, "total mass");
    v3(LP::prev_tip(L), "tip");
    v3(LP::prev_bucket_w(L), "bucket");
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
        L.step(sim::World::STEP, in);
        truck->step(sim::World::STEP, idle);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* jf[] = {"steer", "steer vel", "arm", "arm vel", "tilt", "tilt vel"};
    const char* wf[] = {"w", "hold", "jl", "jt", "spin", "comp", "comp rate", "n"};
    const char* tf[] = {"steer", "steerVel", "torque", "brake", "hold", "gear", "tip", "tipVel", "payload", "bed volume"};
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        float v[6];
        if (auto r = LP::read_body(L); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        const auto t = L.translation();
        const auto q = L.rotation();
        (void)w.physics().read_velocities(std::span(&L.body, 1), v);
        const double pv[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) check(pv[i], std::string("loader ") + pf[i]);
        const double jv[] = {L.steer, L.steer_vel, L.arm, L.arm_vel, L.tilt, L.tilt_vel};
        for (int i = 0; i < 6; ++i) check(jv[i], std::string("loader ") + jf[i]);
        check(LP::cmd(L), "loader cmd");
        check(L.cut_resist(), "loader cut resist");
        check(L.cutting ? 1 : 0, "loader cutting");
        check(L.moved, "loader dug");
        check(L.load(), "loader load");
        check(LP::prev_pen(L), "loader prev pen");
        v3(LP::prev_tip(L), "loader tip");
        v3(LP::prev_bucket_w(L), "loader bucket");
        for (int i = 0; i < int(L.wheels.size()); ++i) {
            const auto& wh = L.wheels[size_t(i)];
            const double wv[] = {wh.w, wh.hold, wh.jl, wh.jt, wh.spin, wh.comp, wh.comp_rate, wh.n};
            for (int k = 0; k < 8; ++k) check(wv[k], std::string("loader wheel ") + wf[k], i);
        }
        const auto* push = L.push();
        check(push ? push->stats.impulse : 0, "loader push impulse");
        check(push ? push->stats.stalls : 0, "loader push stalls");
        check(push ? push->stats.steps : 0, "loader push steps");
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
        L.update_visual();  // per frame, as main.ts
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
    {
        // The earth in the body shows: the heap's surface (granular.ts Bed's mesh) stands over the floor where it lies.
        const auto& tr = truck->rig;
        const auto& hm = tr.rig.meshes[size_t(tr.heap_mesh)];
        const double vol = truck->bed.volume();
        size_t above = 0;
        for (size_t i = 0; i + 2 < hm.geo.position.size(); i += 3)
            if (hm.geo.position[i + 1] > truck->bed.floor_at(hm.geo.position[i + 2]) + 0.01) ++above;
        std::printf("loader: truck bed %.2f m3, heap version %u, %zu of %u heap vertices over the floor\n", vol,
                    unsigned(hm.version), above, hm.geo.vertices());
        if (vol > 0.05 && (above == 0 || hm.version == 0)) { std::printf("  the earth in the truck is not drawn\n"); ++bad; }
        // No grain lost or made twice: each is still in play, baked into the ground or merged into the body.
        const auto& ty = W.grains().tally();
        std::printf("loader: grain tally %llu added, %llu baked, %llu into the body, %u in play\n", static_cast<unsigned long long>(ty.added),
                    static_cast<unsigned long long>(ty.baked), static_cast<unsigned long long>(ty.bedded), W.grains().count());
        if (ty.added != ty.baked + ty.bedded + W.grains().count()) { std::printf("  grains lost or duplicated\n"); ++bad; }
        if (vol > 0.05 && ty.bedded == 0) { std::printf("  earth in the body but no grain went in\n"); ++bad; }
    }
    const auto lt = L.translation();
    const auto tt = truck->translation();
    std::printf("loader: at (%.2f, %.2f, %.2f), dug %.3f m3, load %.2f m3; truck at (%.2f, %.2f), payload %.0f kg, pushed %d steps\n", lt[0], lt[1],
                lt[2], L.moved, L.load(), tt[0], tt[2], truck->payload_mass(), L.push() ? L.push()->stats.steps : 0);
    std::printf("loader: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
