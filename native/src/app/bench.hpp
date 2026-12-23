// The benchmark (Phase 7.2, docs/NATIVE_PHASE7.md): the browser's scripted scenarios (src/bench.ts), played
// in the native game loop with the same controls, and measured the same way, so the two builds' reports can
// be compared scenario by scenario on the same machine.
//
// As in the browser:
// - the controls follow simulation time (fixed 60 Hz steps), not the clock: every run asks the same work of the
//   simulation whatever the frame rate;
// - the scenarios run in a fixed order, one after another, on the map as the previous one left it;
// - each one settles for `warm` simulated seconds, then is measured for `measure`;
// - a scenario's controls go to its machine through the game's own input path (gears included).
//
// Portable (no window, no GPU): the app drives it (app.cpp, --bench), and tests/bench_tests.cpp runs it headless.
#pragma once

#include "machines/driven.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace app::bench {

struct Scenario {
    const char* name;
    const char* what;
    double warm, measure;  // simulated seconds
    int pour = 0;          // grains kept in play (the grains-* scenarios)
    double pour_x = 0, pour_z = 0;
};

/// bench.ts SCENARIOS, in its order.
inline const std::vector<Scenario>& scenarios() {
    static const std::vector<Scenario> s{
        {"idle", "Map at rest, excavator parked, nothing moving. The floor cost of the world.", 20, 20},
        {"dig", "Excavator digging cycle: dig, lift, swing and dump, swing back (10 s, repeated).", 4, 40},
        {"dozer", "Bulldozer pushing a heap: blade down, forward 6 s, blade up, back 4 s (repeated).", 3, 30},
        {"haul", "Transporter driving with the wheel loader on its deck, through a turn.", 3, 25},
        {"water", "River bank breached: a 30 m trench cut below river level, water running into it.", 2, 30},
        {"grains-3k", "Grains poured to keep 3,000 in play.", 8, 15, 3000, 44, 14},
        {"grains-6k", "Grains poured to keep 6,000 in play.", 8, 15, 6000, 44, 22},
        {"grains-12k", "Grains poured to keep 12,000 in play (or as many as the solver takes).", 8, 15, 12000, 52, 14},
        {"grains-24k", "Grains poured to keep 24,000 in play (or as many as the solver takes).", 8, 15, 24000, 52, 22},
    };
    return s;
}

/// bench.ts cycle(): a repeating timeline of [seconds, controls] pairs.
inline machines::Input cycle(double t, std::initializer_list<std::pair<double, machines::Input>> parts) {
    double period = 0;
    for (const auto& p : parts) period += p.first;
    double u = std::fmod(t, period);
    for (const auto& [d, in] : parts) {
        if (u < d) return in;
        u -= d;
    }
    return {};
}

/// A scenario's controls at simulated time t (s since it started): bench.ts `input`.
inline machines::Input controls(const Scenario& s, double t) {
    const std::string_view n = s.name;
    auto in = [](double throttle, double steer, double swing, double boom, double stick, double bucket) {
        machines::Input i;
        i.throttle = throttle; i.steer = steer; i.swing = swing; i.boom = boom; i.stick = stick; i.bucket = bucket;
        return i;
    };
    if (n == "dig")
        return cycle(t, {{2.5, in(0, 0, 0, -1, 1, 0)}, {2.5, in(0, 0, 0, 1, -0.3, 1)}, {2.5, in(0, 0, 1, 0, 0, -1)}, {2.5, in(0, 0, -1, -0.4, 0, 0)}});
    if (n == "dozer") return cycle(t, {{1, in(0, 0, 0, -1, 0, 0)}, {6, in(0.8, 0, 0, 0, 0, 0)}, {1, in(0, 0, 0, 1, 0, 0)}, {4, in(-0.8, 0, 0, 0, 0, 0)}});
    if (n == "haul") return t < 12 ? in(0.8, 0, 0, 0, 0, 0) : t < 20 ? in(0.5, 0.6, 0, 0, 0, 0) : in(-1, 0, 0, 0, 0, 0);
    return {};
}

/// bench.ts stat(): mean and nearest-rank quantiles.
struct Stat {
    double avg = NAN, p50 = NAN, p95 = NAN, p99 = NAN, max = NAN;
};
inline Stat stat(std::vector<double> a) {
    Stat s;
    if (a.empty()) return s;
    double sum = 0;
    for (double v : a) sum += v;
    std::sort(a.begin(), a.end());
    auto q = [&](double f) { return a[std::min(a.size() - 1, size_t(std::floor(f * double(a.size()))))]; };
    return {sum / double(a.size()), q(0.5), q(0.95), q(0.99), a.back()};
}

/// What one frame took (the app measures it; the headless test gives the clock's).
struct FrameSample {
    double wall_ms = 0;               // the frame's real time
    double cpu_ms = 0;                // the CPU's work for it, present included
    double world_ms = 0;              // sim::World::frame (its steps and the terrain's frame half)
    std::optional<double> gpu_ms;     // GPU timestamps, when the device has them
};

class Bench {
public:
    /// The scenarios asked for: "all", or names (bench.ts ?bench=dig,water). `scale` shortens every scenario's
    /// settling and measuring (CI checks the scripts run; timings need the full length on real hardware).
    Bench(sim::World& w, machines::Driven& d, const std::vector<std::string>& names, double scale = 1) : w_(w), d_(d), scale_(scale) {
        const bool all = std::find(names.begin(), names.end(), "all") != names.end();
        for (const auto& s : scenarios())
            if (all || std::find(names.begin(), names.end(), s.name) != names.end()) queue_.push_back(&s);
        for (const auto& n : names) {
            bool known = n == "all";
            for (const auto& s : scenarios()) known = known || n == s.name;
            if (!known) unknown_.push_back(n);
        }
        next();
    }

    /// Names asked for that are not scenarios (the app says so and stops).
    const std::vector<std::string>& unknown() const { return unknown_; }
    bool done() const { return cur_ == nullptr; }
    const Scenario* current() const { return cur_; }
    bool measuring() const { return measuring_; }
    /// Where the camera looks (bench.ts setFocus); none: on the machine being driven.
    const std::optional<std::array<double, 3>>& focus() const { return focus_; }
    double seconds_left() const { return cur_ ? std::max(0.0, (cur_->warm + cur_->measure) * scale_ - t_) : 0; }
    size_t index() const { return results_.size() + 1; }
    size_t total() const { return results_.size() + queue_.size() + (cur_ ? 1 : 0); }

    /// Before each fixed step: this step's controls for the active machine, and the pour (bench.ts beforeStep).
    machines::Input before_step() {
        if (!cur_) return {};
        // The previous step's own times (the world keeps running totals).
        const auto& st = w_.stats();
        if (measuring_ && have_prev_) {
            const double a = st.total_actors_ms - prev_.total_actors_ms, g = st.total_grains_ms - prev_.total_grains_ms;
            const double r = st.total_rapier_ms - prev_.total_rapier_ms, x = st.total_relax_ms - prev_.total_relax_ms;
            step_machines_.push_back(a);
            step_grains_.push_back(g);
            step_rapier_.push_back(r);
            step_relax_.push_back(x);
            step_total_.push_back(a + g + r + x);
        }
        prev_ = st;
        have_prev_ = true;
        const auto t0 = std::chrono::steady_clock::now();
        if (cur_->pour) pour();
        const machines::Input in = controls(*cur_, t_);
        if (measuring_) script_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return in;
    }

    /// After each fixed step: the clock (bench.ts afterStep).
    void after_step() {
        if (!cur_) return;
        t_ += 1.0 / 60;
        ++steps_;
        ++frame_steps_;
    }

    /// At the end of each frame (bench.ts afterFrame): its times, and on to the next phase.
    void after_frame(const FrameSample& f) {
        if (!cur_) return;
        if (measuring_) {
            frame_ms_.push_back(f.wall_ms);
            cpu_ms_.push_back(f.cpu_ms);
            world_ms_.push_back(std::max(0.0, f.world_ms - script_ms_));
            if (f.gpu_ms) gpu_ms_.push_back(*f.gpu_ms);
            steps_in_frame_.push_back(double(frame_steps_));
            grains_.push_back(double(w_.grains().count()));
            if (auto c = w_.physics().counts()) awake_.push_back(double(c->awake));
        }
        frame_steps_ = 0;
        script_ms_ = 0;
        if (!measuring_ && t_ >= cur_->warm * scale_) start_measuring();
        else if (measuring_ && t_ >= (cur_->warm + cur_->measure) * scale_) {
            finish();
            next();
        }
    }

    /// The report (bench.ts report()'s JSON: version, date, env, results), with `env` from the app.
    std::string json(const std::map<std::string, std::string>& env, const std::map<std::string, double>& memory_mb) const {
        std::string o = "{\n \"version\": 1,\n \"build\": \"native\",\n \"env\": {";
        bool first = true;
        for (const auto& [k, v] : env) {
            o += std::format("{}\n  \"{}\": \"{}\"", first ? "" : ",", k, escape(v));
            first = false;
        }
        o += "\n },\n \"memory\": {";
        first = true;
        for (const auto& [k, v] : memory_mb) {
            o += std::format("{}\n  \"{}\": {}", first ? "" : ",", k, num(v, 1));
            first = false;
        }
        o += "\n },\n \"results\": [";
        for (size_t i = 0; i < results_.size(); ++i) o += (i ? ",\n  " : "\n  ") + results_[i];
        o += "\n ]\n}\n";
        return o;
    }

    /// One line per scenario, for the console.
    const std::vector<std::string>& lines() const { return lines_; }
    size_t results() const { return results_.size(); }

private:
    void next() {
        focus_.reset();
        cur_ = nullptr;
        if (queue_.empty()) return;
        cur_ = queue_.front();
        queue_.erase(queue_.begin());
        t_ = 0;
        steps_ = 0;
        measuring_ = false;
        setup(*cur_);
    }

    bool activate(const std::string& name) {
        for (size_t i = 0; i < d_.size(); ++i)
            if (d_.at(i).name == name) {
                d_.select(i);
                return true;
            }
        return false;
    }

    /// bench.ts setup(): the machine to drive, where to look, and each scenario's own preparation.
    void setup(const Scenario& s) {
        const std::string_view n = s.name;
        if (n == "dozer") activate("dozer BZ-24") || activate("dozer BZ-72");  // the game's map has the BZ-72 alone
        else if (n == "haul") place_loader_on_deck();
        else activate("excavator");
        if (n == "water") cut_trench();
        if (s.pour) {
            rnd_ = uint32_t(s.pour);
            focus_ = std::array<double, 3>{s.pour_x, w_.terrain().height_at(s.pour_x, s.pour_z), s.pour_z};
        }
    }

    /// main.ts placeOnDeck: the loader set on the trailer's deck, at rest, and the transporter driven.
    void place_loader_on_deck() {
        machines::Driven::Entry *tr = nullptr, *ld = nullptr;
        for (size_t i = 0; i < d_.size(); ++i) {
            if (d_.at(i).transporter) tr = &d_.at(i);
            if (d_.at(i).name == "loader") ld = &d_.at(i);
        }
        if (!tr) return;
        if (ld) {
            float p[7];
            auto& phys = w_.physics();
            if (phys.read_poses(std::span(&tr->transporter->trailer, 1), p)) {
                const three::Quat q{p[3], p[4], p[5], p[6]};
                three::Vec3 at{0, 1.45, -7.3};
                at.apply_quaternion(q);
                const float pose[7] = {float(at.x + p[0]), float(at.y + p[1]), float(at.z + p[2]), p[3], p[4], p[5], p[6]};
                const float zero[6] = {};
                (void)phys.set_poses(std::span(&ld->machine->body, 1), pose, true);
                (void)phys.set_velocities(std::span(&ld->machine->body, 1), zero, true);
            }
        }
        activate(tr->name);
    }

    /// bench.ts water setup: south from the river at x = 60, from inside the channel out to a pit, 1.2 m below
    /// the river's surface, 2.5 m wide and reaching 30 m past the bank.
    void cut_trench() {
        using T = sim::World::Terrain;
        const double x = 60;
        double zc = 0;
        for (double z = -200; z < 200; z += 0.5)
            if (std::fabs(mapgen::river_at(x, z).sd) < 0.5) {
                zc = z;
                break;
            }
        const auto r = mapgen::river_at(x, zc);
        const double floor = r.level - 1.2;
        const int ix0 = int(std::round((x - 1.25 + T::HALF) / T::CELL)), ix1 = int(std::round((x + 1.25 + T::HALF) / T::CELL));
        const int iz0 = int(std::round((zc + r.half_w - 1 + T::HALF) / T::CELL)), iz1 = int(std::round((zc + r.half_w + 30 + T::HALF) / T::CELL));
        auto& t = w_.terrain();
        for (int iz = iz0; iz <= iz1; ++iz)
            for (int ix = ix0; ix <= ix1; ++ix) {
                const double wx = ix * T::CELL - T::HALF, wz = iz * T::CELL - T::HALF;
                const double dd = t.height_at(wx, wz) - floor;
                if (dd > 0) t.take(ix, iz, dd);
            }
        trench_ = {x, floor, zc + r.half_w + 12};
        focus_ = std::array<double, 3>{x, r.level, zc + r.half_w + 12};
    }

    /// bench.ts seeded(): mulberry32.
    double rnd() {
        rnd_ += 0x6d2b79f5u;
        uint32_t t = rnd_;
        t = (t ^ (t >> 15)) * (t | 1u);
        t ^= t + (t ^ (t >> 7)) * (t | 61u);
        return double(t ^ (t >> 14)) / 4294967296.0;
    }

    /// bench.ts pour(): keeps the target in play, from a hopper 3–5 m over a 2.5 m square, 160 grains a step at most.
    void pour() {
        const auto& s = *cur_;
        auto& g = w_.grains();
        int k = std::min(160, s.pour - int(g.count()));
        const double y0 = w_.terrain().height_at(s.pour_x, s.pour_z);
        while (k-- > 0) {
            const double x = s.pour_x + (rnd() - 0.5) * 2.5, z = s.pour_z + (rnd() - 0.5) * 2.5;
            const double y = y0 + 3 + rnd() * 2, vx = (rnd() - 0.5) * 0.4, vy = -1 - rnd(), vz = (rnd() - 0.5) * 0.4;
            if (!g.spill(x, y, z, vx, vy, vz)) break;
        }
    }

    void start_measuring() {
        measuring_ = true;
        wall0_ = std::chrono::steady_clock::now();
        frame_ms_.clear(); cpu_ms_.clear(); world_ms_.clear(); gpu_ms_.clear(); steps_in_frame_.clear(); grains_.clear(); awake_.clear();
        step_machines_.clear(); step_grains_.clear(); step_rapier_.clear(); step_relax_.clear(); step_total_.clear();
        have_prev_ = false;
        steps_ = 0;
    }

    static double mean(const std::vector<double>& a) {
        if (a.empty()) return 0;
        double s = 0;
        for (double v : a) s += v;
        return s / double(a.size());
    }
    static std::string num(double v, int digits) {
        if (!std::isfinite(v)) return "null";
        const double k = std::pow(10.0, digits);
        return std::format("{}", std::round(v * k) / k);
    }
    static std::string stat_json(const Stat& s) {
        return std::format("{{\"avg\": {}, \"p50\": {}, \"p95\": {}, \"p99\": {}, \"max\": {}}}", num(s.avg, 2), num(s.p50, 2), num(s.p95, 2),
                           num(s.p99, 2), num(s.max, 2));
    }
    static std::string escape(const std::string& v) {
        std::string o;
        for (char c : v) {
            if (c == '"' || c == '\\') o += '\\';
            if (uint8_t(c) >= 0x20) o += c;
        }
        return o;
    }

    void finish() {
        measuring_ = false;
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0_).count();
        const double sim = double(steps_) / 60;
        std::vector<double> ft;
        for (double v : frame_ms_)
            if (v > 0) ft.push_back(v);
        std::vector<double> sorted = ft;
        std::sort(sorted.begin(), sorted.end());
        std::vector<double> worst(sorted.begin() + std::ptrdiff_t(std::floor(double(sorted.size()) * 0.99)), sorted.end());
        const double avg_frame = mean(ft), worst_avg = worst.empty() ? NAN : mean(worst);
        const double cpu = mean(cpu_ms_), world = mean(world_ms_);
        const Stat fs = stat(ft);
        const double gmax = grains_.empty() ? 0 : *std::max_element(grains_.begin(), grains_.end());
        std::string r = std::format(
            "{{\"name\": \"{}\", \"what\": \"{}\", \"simSeconds\": {}, \"wallSeconds\": {}, \"simSpeed\": {}, \"frames\": {}, \"fpsAvg\": {}, "
            "\"fps1Low\": {}, \"frameMs\": {}, \"frameCpuMs\": {{\"sim\": {}, \"render\": {}}}, \"mainBusy\": {}, \"stepsPerFrame\": {}, "
            "\"stepMs\": {{\"total\": {}, \"machines\": {}, \"grains\": {}, \"rapier\": {}, \"relax\": {}}}, \"gpuMs\": {}, "
            "\"grains\": {{\"avg\": {}, \"max\": {}}}, \"awakeBodies\": {}}}",
            cur_->name, escape(cur_->what), num(sim, 1), num(wall, 1), num(wall > 0 ? sim / wall : 0, 2), ft.size(), num(1000 / avg_frame, 1),
            num(1000 / worst_avg, 1), stat_json(fs), num(world, 2), num(std::max(0.0, cpu - world), 2),
            num(avg_frame > 0 ? cpu / avg_frame : 0, 2), num(mean(steps_in_frame_), 2), stat_json(stat(step_total_)), stat_json(stat(step_machines_)),
            stat_json(stat(step_grains_)), stat_json(stat(step_rapier_)), stat_json(stat(step_relax_)),
            gpu_ms_.empty() ? std::string("null") : stat_json(stat(gpu_ms_)), num(mean(grains_), 0), num(gmax, 0), num(mean(awake_), 0));
        results_.push_back(std::move(r));
        lines_.push_back(std::format("{:<11} {:>6.1f} fps (1% low {:>5.1f})  sim speed {:.2f}  step {:.2f} ms (grains {:.2f}, rapier {:.2f})  "
                                     "GPU {} ms  grains {:.0f}/{:.0f}",
                                     cur_->name, 1000 / avg_frame, 1000 / worst_avg, wall > 0 ? sim / wall : 0, stat(step_total_).avg,
                                     stat(step_grains_).avg, stat(step_rapier_).avg,
                                     gpu_ms_.empty() ? std::string("-") : std::format("{:.2f}", stat(gpu_ms_).avg), mean(grains_), gmax));
    }

    sim::World& w_;
    machines::Driven& d_;
    double scale_;
    std::vector<const Scenario*> queue_;
    std::vector<std::string> unknown_;
    const Scenario* cur_ = nullptr;
    double t_ = 0;
    uint64_t steps_ = 0;
    int frame_steps_ = 0;
    bool measuring_ = false;
    double script_ms_ = 0;
    uint32_t rnd_ = 0;
    std::optional<std::array<double, 3>> focus_;
    std::chrono::steady_clock::time_point wall0_;
    sim::World::Stats prev_{};
    bool have_prev_ = false;
    std::vector<double> frame_ms_, cpu_ms_, world_ms_, gpu_ms_, steps_in_frame_, grains_, awake_;
    std::vector<double> step_machines_, step_grains_, step_rapier_, step_relax_, step_total_;
    std::vector<std::string> results_, lines_;

public:
    /// The water scenario's trench (x, floor height, z of its middle), for the test.
    std::array<double, 3> trench_{NAN, NAN, NAN};
};

}  // namespace app::bench
