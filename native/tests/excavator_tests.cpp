// The native excavator (src/machines/excavator.hpp, tracks.hpp, tool_push.hpp) against the browser's own
// Excavator (tests/reference/make_excavator_reference.ts): the same map, the excavator at its spawn spot with
// its real rig and a DT-25 parked beside it, the operator's recorded inputs replayed in the native game loop
// (sim::World): it drives up, digs, loads the truck twice and presses its bucket onto the truck. The rig as the
// machine reads it, both machines' state after every step, the grains and, at the end, the ground must have the
// same bits as the browser's.
// Portable (Windows, Linux). Usage: dirt_excavator_tests <data dir> <models dir>
#include "core/jobs.hpp"
#include "machines/excavator.hpp"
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
/// The excavator's private state, as the reference writes it out.
struct ExcavatorProbe {
    static const auto& contacts(const Excavator& x) { return x.contacts_; }
    static double seg_len(const Excavator& x) { return x.seg_len_; }
    static double car_w(const Excavator& x) { return x.car_w_; }
    static double tip_base(const Excavator& x) { return x.tip_base_; }
    static double dig_scale(const Excavator& x) { return x.dig_scale_; }
    static double prev_pen(const Excavator& x) { return x.prev_pen_; }
    static const auto& belt_cmd(const Excavator& x) { return x.belt_cmd_; }
    static const auto& belt_hold(const Excavator& x) { return x.belt_hold_; }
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
    using P = machines::ExcavatorProbe;
    const std::string data = argc > 1 ? argv[1] : "tests/data", models = argc > 2 ? argv[2] : "../public/models";
    std::ifstream f(std::filesystem::path(data) / "excavator_ref.f64", std::ios::binary | std::ios::ate);
    if (!f) { std::printf("FATAL cannot read %s/excavator_ref.f64\n", data.c_str()); return 2; }
    std::vector<double> ref(size_t(f.tellg()) / 8);
    f.seekg(0);
    f.read(reinterpret_cast<char*>(ref.data()), std::streamsize(ref.size() * 8));
    size_t at = 0;
    auto next = [&] { return ref.at(at++); };
    if (next() != 0x31435845) { std::printf("FATAL bad magic\n"); return 2; }

    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
    if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    std::string err;
    auto erig = machines::load_excavator_rig(models + "/excavator.glb", &err);
    if (!erig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    auto trig = machines::load_truck_rig(models + "/truck.glb", machines::truck_dt25(), &err);
    if (!trig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
    constexpr double PI = std::numbers::pi;
    machines::PushedRegistry pushed;
    std::unique_ptr<machines::Excavator> exc;
    std::unique_ptr<machines::DumpTruck> truck;
    try {
        exc = std::make_unique<machines::Excavator>(W, *erig, 4, 6, PI * 0.85);
        truck = std::make_unique<machines::DumpTruck>(W, W.grains(), *trig, 10.3, 4.5, PI * 0.85);
    } catch (const std::exception& e) {
        std::printf("FATAL %s\n", e.what());
        return 2;
    }
    truck->water_at = [&W](double x, double z) { return double(W.depth_at(x, z)); };
    exc->pushed = &pushed;
    truck->pushed = &pushed;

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

    // The rig as the machine reads it.
    const auto& R = *erig;
    v3(R.tip_local, "rig tip");
    v3(R.mouth_local, "rig mouth");
    v3(R.opening_local, "rig opening");
    check(R.bucket_width, "rig bucket width");
    check(R.rest_boom, "rig rest boom");
    check(R.rest_stick, "rig rest stick");
    check(R.rest_bucket, "rig rest bucket");
    check(R.half_span, "rig half span");
    check(R.shoe_width, "rig shoe width");
    for (const auto* w : {&R.idler, &R.sprocket}) { check(w->y, "rig round y"); check(w->z, "rig round z"); check(w->r, "rig round r"); }
    const int npts = int(next());
    if (npts != int(R.contacts.size())) { std::printf("FATAL %d track points, browser %d\n", int(R.contacts.size()), npts); return 2; }
    for (int i = 0; i < npts; ++i) v3(R.contacts[size_t(i)], "rig track point", i);
    const auto& S = exc->bucket_h.shape;
    check(S.cx, "bucket cx");
    check(S.half_w, "bucket half width");
    check(S.cavity_volume, "bucket cavity volume");
    check(double(S.hull.size()), "bucket hull size");
    check(exc->bucket_h.volume(), "bucket volume");
    const auto hull = exc->bucket_h.hull_points();
    check(double(hull.size()), "bucket hull points");
    check(double(hash_f32(hull.data(), hull.size())), "bucket hull hash");
    const auto& cs = P::contacts(*exc);
    const int nc = int(next());
    if (nc != int(cs.size())) { std::printf("FATAL %d contacts, browser %d\n", int(cs.size()), nc); return 2; }
    for (int i = 0; i < nc; ++i) {
        v3(cs[size_t(i)].local, "contact local", i);
        v3(cs[size_t(i)].dir, "contact dir", i);
        v3(cs[size_t(i)].tan, "contact tan", i);
    }
    check(P::seg_len(*exc), "seg len");
    check(P::car_w(*exc), "car width");
    check(P::tip_base(*exc), "tip base");
    check(P::dig_scale(*exc), "dig scale");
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
        truck->step(sim::World::STEP, idle);
    };
    const char* efields[] = {"x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"};
    const char* jnames[] = {"swing", "swing vel", "boom", "boom vel", "stick", "stick vel", "bucket", "bucket vel"};
    const char* tfields[] = {"steer", "steerVel", "torque", "brake", "hold", "gear", "tip", "tipVel", "payload", "bed volume"};
    std::string ename, tname;
    W.after_step = [&](sim::World& w) {
        if (stop) return;
        // The excavator.
        if (auto r = P::read_body(*exc); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        const auto t = exc->translation();
        const auto q = exc->rotation();
        float v[6];
        (void)w.physics().read_velocities(std::span(&exc->body, 1), v);
        const double ev[] = {t[0], t[1], t[2], q.x, q.y, q.z, q.w, v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) { ename = std::string("excavator ") + efields[i]; check(ev[i], ename.c_str()); }
        const machines::Excavator::Joint* js[] = {&exc->swing, &exc->boom_j, &exc->stick_j, &exc->bucket_j};
        for (int i = 0; i < 4; ++i) { check(js[i]->angle, jnames[2 * i]); check(js[i]->vel, jnames[2 * i + 1]); }
        const auto& bc = P::belt_cmd(*exc);
        const auto& bh = P::belt_hold(*exc);
        for (int i = 0; i < 2; ++i) check(exc->belt[size_t(i)], "belt", i);
        for (int i = 0; i < 2; ++i) check(bc[size_t(i)], "belt cmd", i);
        for (int i = 0; i < 2; ++i) check(bh[size_t(i)], "belt hold", i);
        for (int i = 0; i < 2; ++i) check(exc->belt_travel[size_t(i)], "belt travel", i);
        check(exc->cut_resist(), "cut resist");
        check(exc->relief, "relief");
        check(exc->moved, "dug");
        check(exc->cutting ? 1 : 0, "cutting");
        check(exc->load(), "load");
        check(P::prev_pen(*exc), "prev pen");
        for (int i = 0; i < 2; ++i) check(exc->slip[size_t(i)], "slip", i);
        for (int i = 0; i < int(cs.size()); ++i) {
            check(cs[size_t(i)].jl, "contact jl", i);
            check(cs[size_t(i)].jt, "contact jt", i);
            check(cs[size_t(i)].n, "contact n", i);
        }
        const auto* push = exc->push();
        check(push ? push->stats.impulse : 0, "push impulse");
        check(push ? push->stats.stalls : 0, "push stalls");
        check(push ? push->stats.steps : 0, "push steps");
        // The truck.
        machines::DumpTruck& m = *truck;
        if (auto r = m.read_body(); !r) { std::printf("FATAL read: %s\n", r.error().message.c_str()); std::exit(2); }
        const auto tt = m.translation();
        const auto tq = m.rotation();
        (void)w.physics().read_velocities(std::span(&m.body, 1), v);
        const double tv[] = {tt[0], tt[1], tt[2], tq.x, tq.y, tq.z, tq.w, v[0], v[1], v[2], v[3], v[4], v[5]};
        for (int i = 0; i < 13; ++i) { tname = std::string("truck ") + efields[i]; check(tv[i], tname.c_str()); }
        const double td[] = {m.steer, m.steer_vel, m.torque(), m.brake_pedal(), m.hold_pedal(), m.gear(), m.tip, m.tip_vel, m.payload_mass(), m.bed.volume()};
        for (int i = 0; i < 10; ++i) { tname = std::string("truck ") + tfields[i]; check(td[i], tname.c_str()); }
        // The grains.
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
    const auto t = exc->translation(), tt = truck->translation();
    std::printf("excavator: at (%.2f, %.2f, %.2f), dug %.3f m3; truck at (%.2f, %.2f), bed %.3f m3\n", t[0], t[1], t[2], exc->moved,
                tt[0], tt[2], truck->bed.volume());
    std::printf("excavator: %d steps, %ld values compared, %d differ from the browser's\n", step, compared, bad);
    return bad ? 1 : 0;
}
