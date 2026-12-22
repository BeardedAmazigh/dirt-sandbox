// The native backhoe loader (src/machines/backhoe.hpp) against the browser's own BackhoeLoader
// (tests/reference/make_backhoe_reference.ts): the same map, the BL-8 at its spawn spot with its real rig, the
// operator's recorded inputs (the seat toggle among them) replayed in the native game loop (sim::World), the
// machine's visuals updated after every step as the game does per frame. The loader end digs and lifts a load;
// the seat turned round, the stabilisers let down, the backhoe digs, is held off the machine, swings and dumps;
// the stabilisers come up and the machine drives off. The rig as the machine reads it, the machine's state after
// every step, the grains and, at the end, the ground must have the same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_backhoe_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "traces_check.hpp"
#include "machines/backhoe.hpp"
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
/// The backhoe's private state, as the reference writes it out.
struct BackhoeProbe {
    static double cmd(const BackhoeLoader& x) { return x.cmd_; }
    static dirt::Result<> read_body(BackhoeLoader& x) { return x.read_body(); }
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
    using BP = machines::BackhoeProbe;
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "backhoe_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/backhoe_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x314c4842) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto brig = machines::load_backhoe_rig(models + "/backhoe.glb", &err);
    if (!brig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    machines::PushedRegistry pushed;
    std::unique_ptr<machines::BackhoeLoader> machine;
    try {
        machine = std::make_unique<machines::BackhoeLoader>(W, *brig, 9, 17, 3.141592653589793 * 0.4);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    machine->pushed = &pushed;
    // The prints (traces.ts), attached to this terrain and stepped once a frame, as main.ts does.
    machines::Traces traces;
    traces.attach([&W](double x, double z) { return W.terrain().height_at(x, z); });
    machine->traces = &traces;
    machines::BackhoeLoader& M = *machine;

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

    // The rig as the machine reads it.
    v3(brig->ldr_tip_local, "loader tip local");
    v3(brig->hoe_tip_local, "backhoe tip local");
    check(machines::BackhoeRig::OY, "axle height");
    count(brig->pad_local.size(), "pads");
    for (size_t i = 0; i < brig->pad_local.size(); ++i) v3(brig->pad_local[i], "pad local", int(i));
    count(brig->hoe_probes.size(), "probes");
    for (size_t i = 0; i < brig->hoe_probes.size(); ++i) v3(brig->hoe_probes[i], "probe", int(i));
    count(brig->wheels.size(), "wheels");
    for (size_t i = 0; i < brig->wheels.size(); ++i) {
        const auto& w = brig->wheels[i];
        v3(w.centre, "wheel centre", int(i));
        check(w.radius, "wheel radius", int(i));
        check(w.width, "wheel width", int(i));
        check(w.front ? 1 : 0, "wheel front", int(i));
        check(w.left ? 1 : 0, "wheel left", int(i));
    }
    const machines::BackhoeTool* tools[2] = {&M.loader, &M.hoe};
    const char* tn[2] = {"loader", "backhoe"};
    for (int t = 0; t < 2; ++t) {
        const auto& h = *tools[t]->h;
        const std::string n = tn[t];
        check(h.shape.cx, n + " cx");
        check(h.shape.half_w, n + " half width");
        check(h.shape.cavity_volume, n + " cavity volume");
        check(double(h.shape.hull.size()), n + " hull size");
        check(h.volume(), n + " volume");
        const auto hull = h.hull_points();
        check(double(hull.size()), n + " hull points");
        check(double(hash_f32(hull.data(), hull.size())), n + " hull hash");
        v3(tools[t]->prev_tip, n + " tip");
    }
    check(M.total_mass, "total mass");
    const int steps = int(next());
    std::printf("rig: %d values, %d differ\n", int(compared), bad);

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
        if (next() != 0) M.toggle_seat();
        M.step(sim::World::STEP, in);
    };
    const char* pf[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* jf[] = {"steer", "steer vel", "arm", "arm vel", "bucketF", "bucketF vel", "swing", "swing vel", "boom", "boom vel",
                        "dipper", "dipper vel", "bucket", "bucket vel"};
    const char* wf[] = {"angle", "w", "hold", "jl", "jt", "spin", "comp", "comp rate", "n"};
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        float v[6];
        if (auto r = BP::read_body(M); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        const auto t = M.translation();
        const auto q = M.rotation();
        (void)w.physics().read_velocities(std::span(&M.body, 1), v);
        const double pv[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) check(pv[i], std::string("backhoe ") + pf[i]);
        const double jv[] = {M.steer, M.steer_vel, M.arm, M.arm_vel, M.bucket_f, M.bucket_f_vel, M.swing, M.swing_vel,
                             M.boom, M.boom_vel, M.dipper, M.dipper_vel, M.bucket, M.bucket_vel};
        for (int i = 0; i < 14; ++i) check(jv[i], std::string("backhoe ") + jf[i]);
        check(M.stab[0], "stab", 0);
        check(M.stab[1], "stab", 1);
        check(M.stab_vel, "stab vel");
        check(M.pad_n[0], "pad force", 0);
        check(M.pad_n[1], "pad force", 1);
        check(BP::cmd(M), "cmd");
        check(M.moved, "dug");
        check(M.hoe_held, "hoe held");
        check(M.seat == machines::BackhoeLoader::Seat::loader ? 0 : 1, "seat");
        for (int k = 0; k < 2; ++k) {
            const auto& T = *tools[k];
            const std::string n = tn[k];
            check(T.cut_resist, n + " cut resist");
            check(T.cutting ? 1 : 0, n + " cutting");
            check(T.h->load, n + " load");
            check(T.prev_pen, n + " prev pen");
            v3(T.prev_tip, n + " tip");
        }
        for (int i = 0; i < int(M.wheels.size()); ++i) {
            const auto& wh = M.wheels[size_t(i)];
            const double wv[] = {wh.angle, wh.w, wh.hold, wh.jl, wh.jt, wh.spin, wh.comp, wh.comp_rate, wh.n};
            for (int k = 0; k < 9; ++k) check(wv[k], std::string("wheel ") + wf[k], i);
        }
        for (int k = 0; k < 2; ++k) {
            const auto& s = tools[k]->push->stats;
            const std::string n = tn[k];
            check(s.impulse, n + " push impulse");
            check(s.stalls, n + " push stalls");
            check(s.steps, n + " push steps");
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
    const auto p = M.translation();
    std::printf("backhoe: at (%.2f, %.2f, %.2f), dug %.3f m3, loads %.2f / %.2f m3, backhoe held %d steps\n", p[0], p[1], p[2], M.moved,
                M.loader.h->load, M.hoe.h->load, M.hoe_held);
    std::printf("backhoe: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
