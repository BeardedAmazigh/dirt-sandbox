// How the game's dozers ride while they work (not a browser parity test: the game's own tunings).
// Each dozer, at its spawn spot with the game's settings, makes passes up and down the same strip with the blade
// held in the ground, as a player cutting a trench does: forward, back up, forward again, the heap growing at the end.
// The body must stay steady: no climbing onto its own spill, no rolling onto one track, no hopping.
// The old ride (the browser's, before the game's ride fixes) rocked back and forth on 44-49% of the steps, and the CZ-7
// came to rest on its track frames in its own ruts and stuck there. --browser-ride runs it for comparison.
// Portable (Windows, Linux). Usage: dirt_dozer_ride_tests <models dir> [--verbose] [--browser-ride] [--plan trench|work|pit] [--machine BZ-24|CZ-7|BZ-72] [--own <the native models dir>] [--nudge N]
#include "core/jobs.hpp"
#include "machines/dozer.hpp"
#include "machines/dozer72_rig.hpp"
#include "render/model_pack.hpp"
#include "scenery/boulders.hpp"
#include "terrain/mapgen.hpp"
#include "sim/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <numbers>
#include <string>

namespace machines {
struct CrawlerProbe {
    /// What the tracks' contacts bear (N).
    static double load(const Crawler& x) {
        double n = 0;
        for (const auto& c : x.contacts_) n += c.n;
        return n;
    }
};
}  // namespace machines

int main(int argc, char** argv) {
    const std::string models = argc > 1 ? argv[1] : "../public/models";
    bool verbose = false, browser_ride = false;
    std::string only_plan, only_machine, own = "assets/models";
    int nudge = 0;  // starts N x 3 cm further on: another run of the same plan (digging is chaotic: one run proves little)
    for (int k = 2; k < argc; ++k) {
        if (std::strcmp(argv[k], "--verbose") == 0) verbose = true;
        if (std::strcmp(argv[k], "--plan") == 0 && k + 1 < argc) only_plan = argv[k + 1];
        if (std::strcmp(argv[k], "--machine") == 0 && k + 1 < argc) only_machine = argv[k + 1];
        if (std::strcmp(argv[k], "--own") == 0 && k + 1 < argc) own = argv[k + 1];
        if (std::strcmp(argv[k], "--nudge") == 0 && k + 1 < argc) nudge = std::atoi(argv[k + 1]);
        if (std::strcmp(argv[k], "--browser-ride") == 0) browser_ride = true;  // the old ride, to compare
    }
    constexpr double PI = std::numbers::pi;
    int bad = 0;
    auto expect = [&](bool ok, const char* what, double v, double limit) {
        std::printf("  %-4s %-44s %8.3f (limit %.3f)\n", ok ? "ok" : "FAIL", what, v, limit);
        if (!ok) ++bad;
    };
    struct Case { const char* name; const char* file; machines::DozerSpec spec; double x, z; };
    const Case cases[] = {{"BZ-24", "/dozer.glb", machines::dozer_bz24(), 30, -1.5}, {"CZ-7", "/crawler.glb", machines::dozer_cz7(), 33, -6}, {"BZ-72", "/dozer72.glb", machines::dozer_bz72(), 30, -1.5}};
    // Two plans: "trench" (passes up and down one strip, blade in) and "work" (as a player drives: pushes with
    // the blade in while steering left and right, stops, reverses turning, pushes over the spill it left), and "pit"
    // (the player's recording: turning on the spot and pushing every way in the hole and the spill it made). The
    // stones dug up are bodies and the ground's colliders follow the digging, as in the game's loop.
    for (int plan = 0; plan < 3; ++plan)
    for (const auto& c : cases) {
        const char* plan_name = plan == 0 ? "trench" : plan == 1 ? "work" : "pit";
        if ((!only_plan.empty() && only_plan != plan_name) || (!only_machine.empty() && only_machine != c.name)) continue;
        std::printf("%s, %s\n", c.name, plan_name);
        core::Jobs jobs;
        auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
        if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
        sim::World& W = **made;
        std::string err;
        auto rig = c.spec.ripper ? machines::load_dozer72_rig(own + c.file, &err) : machines::load_dozer_rig(models + c.file, c.spec, &err);
        if (!rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
        const auto pack = render::load_model_pack(models + "/rocks.glb", &err);
        if (!pack) { std::printf("FATAL %s\n", err.c_str()); return 2; }
        std::vector<scenery::RockShape> shapes;
        for (int v = 0; pack->geo.count("rock" + std::to_string(v)); ++v) {
            const auto& g = pack->geo.at("rock" + std::to_string(v));
            shapes.push_back({&g.position, scenery::hull_source(g.position, g.colour)});
        }
        scenery::Boulders boulders(W.physics(), W.terrain(), shapes);
        machines::Stones stones(W.terrain());
        if (!browser_ride) { boulders.dug_groups = scenery::Boulders::DUG_DEBRIS; stones.rate = 0.6; }
        stones.spawn_boulder = [&](double x, double y, double z, double s, double vx, double vy, double vz) {
            return boulders.spawn(x, y, z, s, vx, vy, vz) != nullptr;
        };
        W.after_physics = [&](sim::World& w) { boulders.surface(w.terrain(), sim::World::STEP); };
        machines::PushedRegistry pushed;
        std::unique_ptr<machines::Dozer> d;
        try { d = std::make_unique<machines::Dozer>(W, stones, *rig, c.x + 0.03 * nudge, c.z, PI * 0.25); } catch (const std::exception& e) {
            std::printf("FATAL %s\n", e.what());
            return 2;
        }
        d->pushed = &pushed;
        if (browser_ride) d->prop_relief = 0.45;
        else d->game_tuning();

        // The plan: settle, blade down into the ground, then passes: forward 11 s, back 8 s; the last one a long push.
        const double hz = 1 / sim::World::STEP;
        int step = 0;
        double t = 0, max_roll = 0, hop_s = 0;
        double sum_tilt_rate = 0, steep_s = 0;
        int samples = 0, chatter = 0;
        double prev_w[2] = {0, 0};
        double side_sum = 0, side_max = 0, idle_drift = 0, prev_yaw_rate = 0, yaw_max = 0, jolt = 0, prev_v[3] = {0, 0, 0}, sway = 0;
        int side_n = 0, idle_n = 0, wiggle = 0;
        bool idle = false;
        three::Vec3 prev_up{0, 1, 0};
        const double settle = 1.5, lower = 1.2, fwd = 11, back = 8;
        const int passes = 4;
        const double total = plan == 0 ? settle + lower + passes * (fwd + back) + 6 : 75;
        W.before_step = [&](sim::World&) {
            machines::Input in;
            const double p = t - settle - lower;
            idle = false;
            if (t < settle) {
            } else if (t < settle + lower) in.boom = -1;
            else if (plan == 1) {
                // 12 s cycles: push 6 s steering in pulses, stop 1.5 s, reverse turning 3 s, stop 1.5 s.
                const int k = int(p / 12);
                const double q = p - k * 12;
                const double sgn = (k % 2) ? -1 : 1;
                if (q < 6) {
                    in.throttle = 1;
                    if (q > 1.5 && q < 2.7) in.steer = sgn;
                    else if (q > 4 && q < 4.8) in.steer = -sgn;
                } else if (q < 7.5) idle = q > 6.8;
                else if (q < 10.5) { in.throttle = -1; in.steer = sgn; if (q < 8) in.boom = 0.6; }
                else { idle = q > 11.3; if (q > 11) in.boom = -0.6; }
            } else if (plan == 2) {
                // 7 s cycles, the turn's side changing: turn on the spot 1.6 s, push 2.4 s with a flick of the
                // steering, turn back a little, reverse 1.8 s steering.
                const int k = int(p / 7);
                const double q = p - k * 7;
                const double sgn = (k % 3) == 1 ? -1 : 1;
                if (q < 1.6) in.steer = sgn;
                else if (q < 4) { in.throttle = 1; if (q < 2.4) in.boom = -0.7; if (q > 2.6 && q < 3) in.steer = -sgn; }
                else if (q < 4.6) in.steer = -sgn;
                else if (q < 6.4) { in.throttle = -1; if (q < 5) in.boom = 0.7; if (q > 5.2) in.steer = sgn; }
                else idle = q > 6.85;  // stopped for half a second
            } else {
                const int k = int(p / (fwd + back));
                const double q = p - k * (fwd + back);
                if (k >= passes) in.throttle = 1;
                else if (q < fwd) in.throttle = 1;
                else { in.throttle = -1; if (q < fwd + 0.6) in.boom = 0.6; else if (q > fwd + back - 0.8) in.boom = -0.6; }
            }
            d->step(sim::World::STEP, in);
        };
        W.after_step = [&](sim::World&) {
            t = ++step / hz;
            d->update_visual();
            const auto q = d->rotation();
            three::Vec3 up{0, 1, 0}, fw{0, 0, 1};
            up.apply_quaternion(q);
            fw.apply_quaternion(q);
            const double pitch = std::asin(std::clamp(fw.y, -1.0, 1.0)) * 180 / PI;
            three::Vec3 side{0, 0, 0};
            side.cross_vectors(up, fw);
            const double roll = std::asin(std::clamp(side.y, -1.0, 1.0)) * 180 / PI;
            const auto tr = d->translation();
            if (t < settle) { prev_up = up; return; }
            float v[6];
            (void)W.physics().read_velocities(std::span(&d->body, 1), v);
            max_roll = std::max(max_roll, std::fabs(roll));
            if (std::fabs(v[1]) > 0.5) hop_s += 1 / hz;
            if (std::fabs(pitch) > 12) steep_s += 1 / hz;
            // Rocking from one step to the next: a pitch or roll rate that flips sign every step.
            const double wp = v[3] * side.x + v[4] * side.y + v[5] * side.z, wr = v[3] * fw.x + v[4] * fw.y + v[5] * fw.z;
            if ((wp * prev_w[0] < 0 && std::fabs(wp - prev_w[0]) > 0.15) || (wr * prev_w[1] < 0 && std::fabs(wr - prev_w[1]) > 0.15)) {
                ++chatter;
                if (verbose) std::printf("    rocking at %.2f s: pitch rate %.2f then %.2f, roll rate %.2f then %.2f\n", t, prev_w[0], wp, prev_w[1], wr);
            }
            prev_w[0] = wp;
            prev_w[1] = wr;
            // Sliding sideways (the body's speed across its tracks), creeping when stopped, and the heading
            // wiggling (a yaw rate that keeps flipping sign).
            const double vside = std::fabs(v[0] * side.x + v[2] * side.z);
            side_sum += vside;
            side_max = std::max(side_max, vside);
            ++side_n;
            if (verbose && idle && std::hypot(v[0], v[2]) > 0.08)
                std::printf("    creeping at %.2f s: %.2f m/s, along %.2f, vy %.2f, belts %.2f %.2f, tracks carry %.0f%%, pitch %.1f\n", t, std::hypot(v[0], v[2]),
                            v[0] * fw.x + v[2] * fw.z, v[1], d->belt[0], d->belt[1], 100 * machines::CrawlerProbe::load(*d) / (d->total_mass * 9.81), pitch);
            if (idle) { idle_drift += std::hypot(v[0], v[2]); ++idle_n; }
            const double wy = v[3] * up.x + v[4] * up.y + v[5] * up.z;
            if (wy * prev_yaw_rate < 0 && std::fabs(wy - prev_yaw_rate) > 0.05) ++wiggle;
            yaw_max = std::max(yaw_max, std::fabs(wy) * 180 / PI);
            // Jolts: how hard the body is thrown about (its acceleration, mean over the steps); sway: how fast it
            // pitches and rolls (mean deg/s).
            jolt += std::hypot(v[0] - prev_v[0], v[1] - prev_v[1], v[2] - prev_v[2]) * hz;
            sway += std::hypot(wp, wr) * 180 / PI;
            for (int a = 0; a < 3; ++a) prev_v[a] = v[a];
            prev_yaw_rate = wy;
            const double turn = std::acos(std::clamp(up.dot(prev_up), -1.0, 1.0)) * 180 / PI * hz;
            sum_tilt_rate += turn;
            ++samples;
            prev_up = up;
            if (verbose && step % int(hz / 2) == 0)
                std::printf("  t %5.1f heading %5.1f at %6.2f %6.2f pitch %5.1f roll %5.1f vy %5.2f heap %5.2f m3 cut %5.2f m3 slip %4.2f %4.2f tracks carry %3.0f%%\n", t,
                            std::atan2(fw.x, fw.z) * 180 / PI, tr[0], tr[2], pitch, roll, v[1], d->load, d->moved, d->slip[0], d->slip[1],
                            100 * machines::CrawlerProbe::load(*d) / (d->total_mass * 9.81));
        };
        while (t < total) if (auto r = W.frame(sim::World::STEP * 1.0000001); !r) { std::printf("FATAL step: %s\n", r.error().message.c_str()); return 2; }
        std::printf("  dug %.1f m3, heap %.1f m3\n", d->moved, d->load);
        expect(side_sum / side_n < 0.12, "mean sideways slide (m/s)", side_sum / side_n, 0.12);
        expect(side_max < 0.6, "worst sideways slide (m/s)", side_max, 0.6);
        expect(idle_n == 0 || idle_drift / idle_n < 0.05, "creep when stopped (m/s)", idle_n ? idle_drift / idle_n : 0, 0.05);
        expect(100.0 * wiggle / samples < 3, "steps the heading wiggles (%)", 100.0 * wiggle / samples, 3);
        std::printf("  stones %d; fastest turn %.0f deg/s\n", stones.count, yaw_max);
        expect(jolt / samples < 2.2, "mean jolt (m/s2)", jolt / samples, 2.2);
        expect(sway / samples < 6, "mean pitch and roll rate (deg/s)", sway / samples, 6);
        if (plan >= 1) {
            // The pit's own walls and heaps lean it more, over 9 runs (--nudge): the game's BZ-72 6.7 to 10.8, the browser's two
            // 8.1 to 11.9 and 10.9 to 17.8 (turning across the wall, tracks down, no jolt).
            const double lean = plan != 2 ? 10 : d->total_mass > 40000 ? 16 : 20;
            expect(max_roll < lean, "worst roll (deg)", max_roll, lean);
            expect(100.0 * chatter / samples < 5, "steps rocking back and forth (%)", 100.0 * chatter / samples, 5);
            continue;
        }
        expect(d->moved > 15, "earth cut (m3, at least)", d->moved, 15);
        expect(max_roll < 10, "worst roll (deg)", max_roll, 10);  // the strip itself slopes 7 deg
        expect(steep_s < 3, "time pitched over 12 deg (s)", steep_s, 3);
        expect(hop_s < 1, "time moving up/down over 0.5 m/s (s)", hop_s, 1);
        expect(100.0 * chatter / samples < 5, "steps rocking back and forth (%)", 100.0 * chatter / samples, 5);
        expect(sum_tilt_rate / samples < 7, "mean tilt rate (deg/s)", sum_tilt_rate / samples, 7);
    }
    std::printf(bad ? "FAILED: %d\n" : "all passed\n", bad);
    return bad ? 1 : 0;
}
