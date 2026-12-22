// How the game's dozers ride while they work (not a browser parity test: the game's own tunings).
// Each dozer, at its spawn spot with the game's settings, makes passes up and down the same strip with the blade
// held in the ground, as a player cutting a trench does: forward, back up, forward again, the heap growing at the end.
// The body must stay steady: no climbing onto its own spill, no rolling onto one track, no hopping.
// The old ride (the browser's, before the game's ride fixes) rocked back and forth on 44-49% of the steps, and the CZ-7
// came to rest on its track frames in its own ruts and stuck there. --browser-ride runs it for comparison.
// Portable (Windows, Linux). Usage: dirt_dozer_ride_tests <models dir> [--verbose] [--browser-ride]
#include "core/jobs.hpp"
#include "machines/dozer.hpp"
#include "terrain/mapgen.hpp"
#include "sim/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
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
    for (int k = 2; k < argc; ++k) {
        if (std::strcmp(argv[k], "--verbose") == 0) verbose = true;
        if (std::strcmp(argv[k], "--browser-ride") == 0) browser_ride = true;  // the old ride, to compare
    }
    constexpr double PI = std::numbers::pi;
    int bad = 0;
    auto expect = [&](bool ok, const char* what, double v, double limit) {
        std::printf("  %-4s %-44s %8.3f (limit %.3f)\n", ok ? "ok" : "FAIL", what, v, limit);
        if (!ok) ++bad;
    };
    struct Case { const char* name; const char* file; machines::DozerSpec spec; double x, z; };
    const Case cases[] = {{"BZ-24", "/dozer.glb", machines::dozer_bz24(), 30, -1.5}, {"CZ-7", "/crawler.glb", machines::dozer_cz7(), 33, -6}};
    for (const auto& c : cases) {
        core::Jobs jobs;
        auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 4, {}});
        if (!made) { std::printf("FATAL world: %s\n", made.error().message.c_str()); return 2; }
        sim::World& W = **made;
        std::string err;
        auto rig = machines::load_dozer_rig(models + c.file, c.spec, &err);
        if (!rig) { std::printf("FATAL %s\n", err.c_str()); return 2; }
        machines::Stones stones(W.terrain());
        machines::PushedRegistry pushed;
        std::unique_ptr<machines::Dozer> d;
        try { d = std::make_unique<machines::Dozer>(W, stones, *rig, c.x, c.z, PI * 0.25); } catch (const std::exception& e) {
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
        three::Vec3 prev_up{0, 1, 0};
        const double settle = 1.5, lower = 1.2, fwd = 11, back = 8;
        const int passes = 4;
        const double total = settle + lower + passes * (fwd + back) + 6;
        W.before_step = [&](sim::World&) {
            machines::Input in;
            const double p = t - settle - lower;
            if (t < settle) {
            } else if (t < settle + lower) in.boom = -1;
            else {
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
            const double turn = std::acos(std::clamp(up.dot(prev_up), -1.0, 1.0)) * 180 / PI * hz;
            sum_tilt_rate += turn;
            ++samples;
            prev_up = up;
            if (verbose && step % int(hz / 2) == 0)
                std::printf("  t %5.1f heading %5.1f at %6.2f %6.2f pitch %5.1f roll %5.1f vy %5.2f heap %5.2f m3 cut %5.2f m3 slip %4.2f %4.2f tracks carry %3.0f%%\n", t,
                            std::atan2(fw.x, fw.z) * 180 / PI, tr[0], tr[2], pitch, roll, v[1], d->load, d->moved, d->slip[0], d->slip[1],
                            100 * machines::CrawlerProbe::load(*d) / (d->total_mass * 9.81));
        };
        while (t < total) if (auto r = W.step(); !r) { std::printf("FATAL step: %s\n", r.error().message.c_str()); return 2; }
        std::printf("%s: dug %.1f m3, heap %.1f m3\n", c.name, d->moved, d->load);
        expect(d->moved > 15, "earth cut (m3, at least)", d->moved, 15);
        expect(max_roll < 8, "worst roll (deg)", max_roll, 8);
        expect(steep_s < 3, "time pitched over 12 deg (s)", steep_s, 3);
        expect(hop_s < 1, "time moving up/down over 0.5 m/s (s)", hop_s, 1);
        expect(100.0 * chatter / samples < 5, "steps rocking back and forth (%)", 100.0 * chatter / samples, 5);
        expect(sum_tilt_rate / samples < 7, "mean tilt rate (deg/s)", sum_tilt_rate / samples, 7);
    }
    std::printf(bad ? "FAILED: %d\n" : "all passed\n", bad);
    return bad ? 1 : 0;
}
