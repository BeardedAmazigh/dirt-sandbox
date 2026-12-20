// The native walking excavator (src/machines/legs.hpp, walker_rig.hpp, the walker's parts of excavator.hpp)
// against the browser's own (tests/reference/make_walker_reference.ts): the same map, the walker at its spawn
// spot with its real rig and the game's spec, the operator's recorded inputs replayed in the native game loop
// (sim::World): it walks, turns, re-centres its feet, digs, sweeps its arm past its own legs (held off them) and
// backs away. The rig and legs as the machine reads them, its state after every step, the grains and, at the end,
// the ground must have the same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_walker_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/excavator.hpp"
#include "terrain/mapgen.hpp"
#include "sim/world.hpp"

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
/// The walker's and its legs' private state, as the reference writes it out.
struct WalkerProbe {
    static double tip_base(const Excavator& x) { return x.tip_base_; }
    static double dig_scale(const Excavator& x) { return x.dig_scale_; }
    static double prev_pen(const Excavator& x) { return x.prev_pen_; }
    static dirt::Result<> read_body(Excavator& x) { return x.read_body(); }
    static const three::Vec3& centre(const Legs& l) { return l.centre_; }
    static double cmd_v(const Legs& l) { return l.cmd_v_; }
    static double cmd_w(const Legs& l) { return l.cmd_w_; }
    static double sway_on(const Legs& l) { return l.sway_on_; }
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
    using P = machines::WalkerProbe;
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "walker_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/walker_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x314b4c57) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    // The reference's GranularSim is made with the 'main' solver, so its grain limit starts (and stays) at
    // CPU_LIMIT; the walker's big bucket reaches it.
    W.grains().limit = sim::grain::CPU_LIMIT;
    std::string err;
    auto wrig = machines::load_walker_rig(models + "/walker.glb", &err);
    if (!wrig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    constexpr double PI = std::numbers::pi;
    const machines::ExcavatorSpec spec{"WALKING EXCAVATOR", "STRIDER", 100000, 12000, 640000, 480000, 65};
    machines::PushedRegistry pushed;
    std::unique_ptr<machines::Excavator> exc;
    try {
        exc = std::make_unique<machines::Excavator>(W, *wrig, -4, -14, PI * 0.15, spec);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    exc->pushed = &pushed;
    const machines::Legs& legs = *exc->legs;

    int bad = 0, step = -1, shown = 0;
    long compared = 0;
    bool stop = false;
    auto check = [&](double mine, const char* what, int idx = -1) {
        const double r = next();
        ++compared;
        if (std::bit_cast<uint64_t>(mine) == std::bit_cast<uint64_t>(r) || (std::isnan(mine) && std::isnan(r))) return;
        if (shown < 24 && ++shown) {
            if (idx >= 0) std::printf("  step %d %s %d: %.17g, browser %.17g\n", step, what, idx, mine, r);
            else std::printf("  step %d %s: %.17g, browser %.17g\n", step, what, mine, r);
        }
        ++bad;
    };
    auto v3 = [&](const three::Vec3& v, const char* what, int idx = -1) { check(v.x, what, idx); check(v.y, what, idx); check(v.z, what, idx); };
    auto count = [&](size_t mine, const char* what) {
        const int n = int(next());
        if (n != int(mine)) { std::printf("FATAL %d %s, browser %d\n", int(mine), what, n); std::exit(2); }
        return n;
    };

    // The rig and the legs as the machine reads them.
    const auto& R = wrig->arm;
    v3(R.tip_local, "rig tip");
    v3(R.mouth_local, "rig mouth");
    v3(R.opening_local, "rig opening");
    check(R.bucket_width, "rig bucket width");
    check(R.rest_boom, "rig rest boom");
    check(R.rest_stick, "rig rest stick");
    check(R.rest_bucket, "rig rest bucket");
    count(wrig->legs.size(), "legs");
    for (int i = 0; i < int(wrig->legs.size()); ++i) {
        const auto& l = wrig->legs[size_t(i)];
        v3(l.Y, "leg Y", i); v3(l.H, "leg H", i); v3(l.K, "leg K", i); v3(l.A, "leg A", i); v3(l.axis, "leg axis", i);
        check(l.sole_below_ankle, "leg sole", i);
    }
    count(wrig->leg_hulls.size(), "leg hulls");
    for (int i = 0; i < int(wrig->leg_hulls.size()); ++i) {
        const auto& h = wrig->leg_hulls[size_t(i)];
        v3(h.centre, "hull centre", i);
        check(h.radius, "hull radius", i);
        count(h.spheres.size(), "hull spheres");
        for (const auto& [c, r] : h.spheres) { v3(c, "hull sphere", i); check(r, "hull sphere r", i); }
    }
    count(wrig->arm_probes.size(), "arm probes");
    for (int i = 0; i < int(wrig->arm_probes.size()); ++i) {
        const auto& p = wrig->arm_probes[size_t(i)];
        v3(p.centre, "probe centre", i);
        check(p.radius, "probe radius", i);
        count(p.pts.size(), "probe points");
        for (const auto& q : p.pts) v3(q, "probe point", i);
    }
    for (int i = 0; i < int(legs.feet().size()); ++i) {
        const auto& l = legs.feet()[size_t(i)];
        v3(l.home, "leg home", i);
        check(l.yaw0, "leg yaw0", i); check(l.thigh_ang0, "leg thigh0", i); check(l.shin_ang0, "leg shin0", i);
        check(l.L1, "leg L1", i); check(l.L2, "leg L2", i); check(l.reach[0], "leg reach min", i); check(l.reach[1], "leg reach max", i);
        v3(l.foot, "leg foot at rest", i);
    }
    v3(P::centre(legs), "legs centre");
    check(legs.tip_base, "legs tip base");
    const auto& S = exc->bucket_h.shape;
    check(S.cx, "bucket cx");
    check(S.half_w, "bucket half width");
    check(S.cavity_volume, "bucket cavity volume");
    check(double(S.hull.size()), "bucket hull size");
    check(exc->bucket_h.volume(), "bucket volume");
    const auto hull = exc->bucket_h.hull_points();
    check(double(hull.size()), "bucket hull points");
    check(double(hash_f32(hull.data(), hull.size())), "bucket hull hash");
    check(P::tip_base(*exc), "tip base");
    check(P::dig_scale(*exc), "dig scale");
    check(exc->bucket_j.max, "bucket open");
    const int steps = int(next());
    std::printf("rig: %d values, %d differ\n", int(compared), bad);

    machines::Input in;
    const machines::Input idle;
    W.before_step = [&](sim::World&) {
        if (stop) return;
        in = idle;
        in.throttle = next();
        in.steer = next();
        in.swing = next();
        in.boom = next();
        in.stick = next();
        in.bucket = next();
        exc->step(sim::World::STEP, in);
    };
    const char* efields[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* jnames[] = {"swing", "swing vel", "boom", "boom vel", "stick", "stick vel", "bucket", "bucket vel"};
    std::string ename;
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        if (auto r = P::read_body(*exc); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        const auto t = exc->translation();
        const auto q = exc->rotation();
        float v[6];
        (void)w.physics().read_velocities(std::span(&exc->body, 1), v);
        const double ev[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) { ename = std::string("walker ") + efields[i]; check(ev[i], ename.c_str()); }
        const machines::Excavator::Joint* js[] = {&exc->swing, &exc->boom_j, &exc->stick_j, &exc->bucket_j};
        for (int i = 0; i < 4; ++i) { check(js[i]->angle, jnames[2 * i]); check(js[i]->vel, jnames[2 * i + 1]); }
        check(exc->cut_resist(), "cut resist");
        check(exc->relief, "relief");
        check(exc->moved, "dug");
        check(exc->cutting ? 1 : 0, "cutting");
        check(exc->load(), "load");
        check(P::prev_pen(*exc), "prev pen");
        check(exc->arm_held, "arm held");
        check(legs.phase(), "legs phase");
        check(P::cmd_v(legs), "legs cmd v");
        check(P::cmd_w(legs), "legs cmd w");
        check(P::sway_on(legs), "legs sway on");
        check(legs.speed, "legs speed");
        check(legs.footfalls, "footfalls");
        for (int i = 0; i < int(legs.feet().size()); ++i) {
            const auto& l = legs.feet()[size_t(i)];
            check(l.planted ? 1 : 0, "foot planted", i);
            check(l.swing, "foot swing", i);
            check(l.load, "foot load", i);
            v3(l.foot, "foot", i);
            v3(l.want, "foot want", i);
        }
        const auto* push = exc->push();
        check(push ? push->stats.impulse : 0, "push impulse");
        check(push ? push->stats.stalls : 0, "push stalls");
        check(push ? push->stats.steps : 0, "push steps");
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
    const auto t = exc->translation();
    std::printf("walker: at (%.2f, %.2f, %.2f), dug %.3f m3, %d footfalls, arm held %d times\n", t[0], t[1], t[2], exc->moved, legs.footfalls,
                exc->arm_held);
    std::printf("walker: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
