// How fast the heavy tracked machines go, and what slows them (not a browser parity test): a course of lanes is laid out over
// the game's map, one kind of ground or slope each, and a machine is driven down every one. On firm, level ground it must reach
// the top speed the garage gives it; loose fill, water and a climb each slow it, more the deeper or steeper; downhill it is
// held at its top speed; uneven ground neither stops it nor throws it about. The trencher also with its boom in the ground.
// Usage: dirt_travel_tests <the game's own models' dir> <the other models' dir> --machine NAME [--print] [--lane NAME] [--verbose]
#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"
#include "water/water_common.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace {
constexpr double STEP = sim::World::STEP, DEG = 3.141592653589793 / 180, KMH = 3.6;
struct Lane {
    const char* name;
    double grade = 0;     // deg, up along the lane
    double loose = 0;     // m of fill on it
    double soil = 1.2;    // m of native soil
    double water = 0;     // m deep
    double bumps = 0;     // m, high to low
};
const Lane LANES[] = {{"firm"}, {"back"}, {"rock", 0, 0, 0}, {"loose", 0, 0.25}, {"deep loose", 0, 0.8}, {"shallow water", 0, 0, 1.2, 0.3},
                      {"deep water", 0, 0, 1.2, 1.2}, {"up 5", 5}, {"up 10", 10}, {"up 16", 16}, {"up 22", 22}, {"down 10", -10}, {"down 20", -20},
                      {"rough", 0, 0, 1.2, 0, 0.5}, {"trench 0.3", 0, 0, 3}, {"trench 0.9", 0, 0, 3}, {"trench 1.8", 0, 0, 3}, {"trench 0.3 up", 10, 0, 3}};
constexpr size_t LANE_N = std::size(LANES);
constexpr double WIDE = 18, X0 = -200, Z0 = -240, RUN = 28, END = -118, BASE = 70;
double middle(size_t k) { return X0 + WIDE * double(k); }
}  // namespace

int main(int argc, char** argv) {
    const std::string own = argc > 1 ? argv[1] : "assets/models", models = argc > 2 ? argv[2] : "../public/models";
    bool print = false, verbose = false;
    std::string name, only;
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--print")) print = true;
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--machine") && k + 1 < argc) name = argv[k + 1];
        if (!std::strcmp(argv[k], "--lane") && k + 1 < argc) only = argv[k + 1], print = true;
    }
    int bad = 0;
    auto expect = [&](bool ok, const char* what, double v) {
        std::printf("  %-4s %-62s %8.3f\n", ok ? "ok" : print ? "no" : "FAIL", what, v);
        bad += !ok;
    };
    mapgen::use_highland(true);
    core::Jobs jobs;
    auto map = mapgen::build_map(&jobs);
    using T = sim::World::Terrain;
    // The lanes, each on its own causeway of rock (level for RUN m, then its grade).
    for (int iz = 0; iz < T::V; ++iz)
        for (int ix = 0; ix < T::V; ++ix) {
            const double x = ix * T::CELL - T::HALF, z = iz * T::CELL - T::HALF;
            const int k = int(std::floor((x - X0) / WIDE + 0.5));
            if (k < 0 || k >= int(LANE_N) || z > END + 6 || z < Z0 - 12) continue;
            const Lane& L = LANES[k];
            double y = BASE + std::max(0.0, z - (Z0 + RUN)) * std::tan(L.grade * DEG);
            if (L.bumps > 0) y += L.bumps / 4 * (std::sin(x * 1.1 + z * 0.35) + std::sin(z * 1.0 - x * 0.4));
            const size_t i = size_t(iz) * T::V + size_t(ix);
            map.rock[i] = map.bed[i] = float(y - L.soil - L.loose);
            map.soil[i] = float(L.soil);
            map.loose[i] = float(L.loose);
            map.water[i] = -std::numeric_limits<float>::infinity();
            map.fresh[i] = 0;
            map.disturbed[i] = map.pressed[i] = map.paved[i] = map.paved_k[i] = map.sand[i] = 0;
        }
    auto made = sim::World::create(std::move(map), {&jobs, 2, {}});
    if (!made) { std::printf("FATAL %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    {
        std::vector<float> d = W.depths();
        const size_t S = water::kCoarse;
        for (size_t b = 0; b < S; ++b)
            for (size_t a = 0; a < S; ++a) {
                const double x = (double(a) + 0.5) * 0.5 - T::HALF, z = (double(b) + 0.5) * 0.5 - T::HALF;
                const int k = int(std::floor((x - X0) / WIDE + 0.5));
                if (k >= 0 && k < int(LANE_N) && z < END + 6 && z > Z0 - 12) d[b * S + a] = float(LANES[k].water);
            }
        W.set_depth(0, uint32_t(S), d.data());
    }
    auto fleet = machines::build_fleet(W.terrain(), models, own);
    machines::Driven driven(W, *fleet);
    size_t which = driven.size();
    for (size_t i = 0; i < driven.size(); ++i)
        if (driven.at(i).name == name) which = i;
    if (which == driven.size()) { std::printf("FATAL no machine '%s'\n", name.c_str()); return 2; }
    auto& e = driven.at(which);
    driven.select(which);
    machines::Input in;
    W.before_step = [&](sim::World&) { driven.step(STEP, in); };
    const DirtBody body = e.machine->body;
    auto fatal = [](const auto& r) { std::printf("FATAL %s\n", r.error().message.c_str()); std::exit(2); };

    struct Seen { double speed = 0, top = 0, least_up = 1, rock = 0, went = 0, depth = 0, aside = 0, pull = 0, section = 0; };
    std::map<std::string, Seen> seen;
    std::printf("%s\n", name.c_str());
    for (size_t k = 0; k < LANE_N; ++k) {
        const Lane& L = LANES[k];
        const bool trench = !std::strncmp(L.name, "trench", 6), back = !std::strcmp(L.name, "back") || trench;
        if ((trench && !e.trencher) || (!only.empty() && only != L.name)) continue;
        const double x = middle(k), z = Z0 + 4 + (trench && L.grade != 0 ? RUN : 0), yaw = back ? 3.141592653589793 : 0;
        const float p[7] = {float(x), float(W.terrain().height_at(x, z) + (name == "walker" ? 2.6 : 1.0)), float(z), 0, float(std::sin(yaw / 2)), 0, float(std::cos(yaw / 2))}, still[6] = {};
        (void)W.physics().set_poses(std::span(&body, 1), p, true);
        (void)W.physics().set_velocities(std::span(&body, 1), still, true);
        e.machine->restored();
        machines::Driven::reset_contacts(e);
        const double drive = back ? -1 : 1, deep = trench ? std::atof(L.name + 7) : 0;
        Seen s;
        double sum = 0, turn = 0;
        int n = 0, m = 0;
        double from = 0, t_go = trench ? 18 : 2;
        for (double t = 0; t < 60; t += STEP) {
            in = {};
            if (t > t_go) in.throttle = drive;
            // The boom held at the depth asked for.
            if (trench && t > 1) in.boom = std::clamp((e.trencher->depth - deep) * 6, -1.0, 1.0);
            if (auto r = W.frame(STEP); !r) fatal(r);
            driven.sync();
            float q[7], v[6];
            (void)W.physics().read_poses(std::span(&body, 1), q);
            (void)W.physics().read_velocities(std::span(&body, 1), v);
            const double gone = q[2] - z, speed = std::hypot(double(v[0]), double(v[1]), double(v[2]));
            const double up = 1 - 2.0 * (double(q[3]) * q[3] + double(q[5]) * q[5]);
            if (verbose && std::fmod(t, 0.5) < STEP) std::printf("      %5.1f s %5.1f m  %5.2f m/s up %.3f\n", t, gone, speed, up);
            if (t < t_go) { from = gone; continue; }
            s.top = std::max(s.top, speed);
            s.least_up = std::min(s.least_up, up);
            s.aside = std::max(s.aside, std::fabs(q[0] - x));
            // Measured once at speed: past the level start and the first of the slope.
            const bool there = trench ? t > t_go + 5 : gone > RUN + 14;
            if (there) {
                sum += speed; ++n;
                s.pull += e.excavator ? e.excavator->pull() : e.trencher->pull();
                turn += v[3] * double(v[3]) + v[5] * double(v[5]); ++m;
                if (trench) s.depth += e.trencher->depth, s.section += e.trencher->section();
            }
            s.went = gone - from;
            if (gone > END - z - 14 || t > t_go + (trench ? 17 : 58)) break;
        }
        s.speed = n ? sum / n * KMH : 0;
        s.top *= KMH;
        s.rock = std::sqrt(turn / std::max(1, m)) / DEG;
        s.depth /= std::max(1, n);
        s.section /= std::max(1, n);
        s.pull /= std::max(1, n);
        std::printf("  %-14s %5.1f km/h (fastest %5.1f)  went %5.1f m  up %.3f  rocking %5.1f deg/s  off line %.2f m  pull %.3f", L.name, s.speed, s.top, s.went, s.least_up, s.rock, s.aside, s.pull);
        if (trench) std::printf("  %.2f m deep, cutting %.2f m2", s.depth, s.section);
        std::printf("\n");
        std::fflush(stdout);
        seen[L.name] = s;
    }
    if (print) return 0;

    // The top speeds the player asked for (km/h), and that the garage and the HUD say the same.
    const std::map<std::string, double> asked{{"walker", 9}, {"trencher", 10}, {"excavator90", 9}, {"breaker", 11}, {"rock handler", 10}};
    if (!asked.count(name)) { std::printf("FATAL no top speed known for '%s'\n", name.c_str()); return 2; }
    const double top = asked.at(name), said = (e.excavator ? e.excavator->top_speed() : e.trencher->top_speed()) * KMH;
    expect(std::fabs(said - top) < 0.01, "top speed as the garage says it (km/h)", said);
    auto v = [&](const char* lane) { return seen.at(lane).speed; };
    expect(std::fabs(v("firm") - top) < 0.03 * top, "firm level ground: at its top speed (km/h)", v("firm"));
    expect(std::fabs(v("rock") - top) < 0.03 * top, "bare rock: at its top speed (km/h)", v("rock"));
    expect(v("back") > 0.8 * top && v("back") < 1.03 * top, "backing up (km/h)", v("back"));
    // (The trencher's tracks press a thin layer flat at once, down to the firm ground: Crawler::work_ground.)
    expect(v("loose") < (e.trencher ? 1.01 : 0.98) * top && v("loose") > 0.75 * top, e.trencher ? "thin loose fill, pressed flat: no faster (km/h)" : "loose fill slows it a little (km/h)", v("loose"));
    expect(v("deep loose") < 0.95 * v("loose") && v("deep loose") > 0.5 * top, "deep fill more (km/h)", v("deep loose"));
    expect(v("shallow water") < 0.98 * top && v("shallow water") > 0.7 * top, "shallow water slows it a little (km/h)", v("shallow water"));
    expect(v("deep water") < 0.9 * v("shallow water") && v("deep water") > 0.4 * top, "deep water more (km/h)", v("deep water"));
    expect(v("up 5") < 0.99 * top && v("up 5") > 0.8 * top, "5 degrees up: a little slower (km/h)", v("up 5"));
    expect(v("up 10") < 0.93 * v("up 5"), "10 degrees up: slower (km/h)", v("up 10"));
    expect(v("up 16") < 0.9 * v("up 10"), "16 degrees up: slower still (km/h)", v("up 16"));
    expect(v("up 22") < 0.92 * v("up 16") && v("up 22") > 0.3 * top, "22 degrees up: slowest, but it climbs (km/h)", v("up 22"));
    expect(std::fabs(v("down 10") - top) < 0.04 * top, "10 degrees down: held at its top speed (km/h)", v("down 10"));
    expect(std::fabs(v("down 20") - top) < 0.04 * top, "20 degrees down: held at its top speed (km/h)", v("down 20"));
    expect(v("rough") > 0.6 * top && v("rough") < 1.03 * top, "uneven ground does not stop it (km/h)", v("rough"));
    double least_up = 1, rocking = 0, aside = 0;
    for (const auto& [lane, s] : seen) least_up = std::min(least_up, s.least_up), rocking = std::max(rocking, s.rock), aside = std::max(aside, s.aside);
    expect(least_up > 0.85, "upright all along (least up)", least_up);
    expect(rocking < 10, "not thrown about (deg/s of rocking)", rocking);
    expect(aside < 3, "straight down every lane (m aside)", aside);
    if (e.trencher) {
        for (const char* lane : {"trench 0.3", "trench 0.9", "trench 1.8", "trench 0.3 up"})
            expect(std::fabs(seen.at(lane).depth - std::atof(lane + 7)) < 0.1, (std::string(lane) + ": as deep as asked (m)").c_str(), seen.at(lane).depth);
        expect(v("trench 0.3") < 0.7 * top && v("trench 0.3") > 0.3 * top, "a shallow trench: well under its top speed (km/h)", v("trench 0.3"));
        expect(v("trench 0.9") < 0.6 * v("trench 0.3"), "a deeper one slower (km/h)", v("trench 0.9"));
        expect(v("trench 1.8") < 0.65 * v("trench 0.9") && v("trench 1.8") > 0.8, "full depth at the chain's pace (km/h)", v("trench 1.8"));
        expect(v("trench 0.3 up") < 1.05 * v("trench 0.3"), "uphill no faster than on the level (km/h)", v("trench 0.3 up"));
    }
    std::printf(bad ? "%d BAD\n" : "travel: ok\n", bad);
    return bad ? 1 : 0;
}
