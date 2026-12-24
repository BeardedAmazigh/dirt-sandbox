// How the game's machines ride (not a browser parity test): every one of them driven the same way on the game's map: off, a
// slalom, let go, stopped; then across a hillside and parked there. They must hold the ground: no skating sideways, no
// swaying after the wheel is let go, no creeping when parked.
// Usage: dirt_ride_tests <the game's own models' dir> <the other models' dir> [--verbose] [--machine NAME] [--part K/N]
#include "core/jobs.hpp"
#include "machines/driven.hpp"
#include "machines/fleet.hpp"
#include "sim/world.hpp"
#include "terrain/mapgen.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

namespace {
constexpr double STEP = sim::World::STEP;
int bad = 0;
struct Place { double x = 0, z = 0, yaw = 0, slope = 0; };
/// The best stretch for `len` m of driving whose slope is near `want` (rise over run, across the way driven).
Place find(sim::World& W, double want, double len) {
    const auto& T = W.terrain();
    Place best;
    double best_cost = 1e9;
    for (double x = -200; x <= 200; x += 8)
        for (double z = -200; z <= 200; z += 8)
            for (int k = 0; k < 8; ++k) {
                const double yaw = k * 0.7853981633974483, fx = std::sin(yaw), fz = std::cos(yaw), rx = -fz, rz = fx;
                double cost = 0;
                bool ok = true;
                for (double d = -8; d <= len && ok; d += 4)
                    for (double s : {-10.0, -5.0, 0.0, 5.0, 10.0}) {
                        const double px = x + fx * d + rx * s, pz = z + fz * d + rz * s;
                        using H = mapgen::HangarSite;
                        if (std::fabs(px) > 235 || std::fabs(pz) > 235 || (std::fabs(px - H::CX) < H::HX + 8 && std::fabs(pz - H::CZ) < H::HZ + 12)) { ok = false; break; }
                        const auto i = T.index(int(std::lround(sim::World::Terrain::to_grid(px))), int(std::lround(sim::World::Terrain::to_grid(pz))));
                        if (W.depth_at(px, pz) > 0.01 || T.soil(i) < 0.6) { ok = false; break; }
                        const double e = 1.5;
                        const double across = (T.height_at(px + rx * e, pz + rz * e) - T.height_at(px - rx * e, pz - rz * e)) / (2 * e);
                        const double along = (T.height_at(px + fx * e, pz + fz * e) - T.height_at(px - fx * e, pz - fz * e)) / (2 * e);
                        cost += std::fabs(std::fabs(across) - want) + std::fabs(along);
                    }
                if (ok && cost < best_cost) best_cost = cost, best = {x, z, yaw, want};
            }
    return best;
}
/// Where the axle that does not steer is, ahead of the machine's origin.
template <class Wheels>
double rear_of(const Wheels& wheels) {
    for (const auto& w : wheels)
        if (!w.front) return w.local.z;
    return 0;
}
struct Seen {
    double skate = 0, skate_max = 0, sway = 0, rock = 0, creep = 0, turned = 0, went = 0, tilt = 0;
};
}  // namespace

int main(int argc, char** argv) {
    const std::string own = argc > 1 ? argv[1] : "assets/models", models = argc > 2 ? argv[2] : "../public/models";
    bool verbose = false;
    std::string only;
    int part = 0, parts = 1;
    for (int k = 3; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--verbose")) verbose = true;
        if (!std::strcmp(argv[k], "--machine") && k + 1 < argc) only = argv[k + 1];
        if (!std::strcmp(argv[k], "--part") && k + 1 < argc) std::sscanf(argv[k + 1], "%d/%d", &part, &parts);
    }
    mapgen::use_highland(true);
    core::Jobs jobs;
    auto made = sim::World::create(mapgen::build_map(&jobs), {&jobs, 2, {}});
    if (!made) { std::printf("FATAL %s\n", made.error().message.c_str()); return 2; }
    sim::World& W = **made;
    auto fleet = machines::build_fleet(W.terrain(), models, own);
    machines::Driven driven(W, *fleet);
    const Place flat = find(W, 0, 90), hill = find(W, 0.27, 48);
    std::printf("flat at %.0f, %.0f; hillside at %.0f, %.0f\n", flat.x, flat.z, hill.x, hill.z);
    size_t which = 0;
    machines::Input in;
    W.before_step = [&](sim::World&) { driven.select(which); driven.step(STEP, in); };
    for (size_t i = 0; i < driven.size(); ++i) {
        auto& e = driven.at(i);
        if ((!only.empty() && e.name != only) || int(i) % parts != part) continue;
        which = i;
        const DirtBody body = e.machine->body;
        const std::vector<DirtBody> all = e.machine->moving_bodies();
        const bool tracks = e.excavator || e.dozer || e.recovery || e.trencher;
        for (const Place& at : {flat, hill}) {
            const bool slope = at.slope > 0;
            machines::Driven::Entry& m = e;
            // Set down square to the ground.
            {
                auto& T = W.terrain();
                three::Vec3 n{(T.height_at(at.x - 2, at.z) - T.height_at(at.x + 2, at.z)) / 4, 1, (T.height_at(at.x, at.z - 2) - T.height_at(at.x, at.z + 2)) / 4};
                three::Quat q, turn;
                q.set_from_unit_vectors(three::Vec3{0, 1, 0}, n.normalize());
                turn.set_from_axis_angle(three::Vec3{0, 1, 0}, at.yaw);
                q.multiply(turn);
                const float p[7] = {float(at.x), float(T.height_at(at.x, at.z) + (e.excavator && e.name == "walker" ? 3.6 : 1.0)), float(at.z), float(q.x), float(q.y), float(q.z), float(q.w)}, still[6] = {};
                (void)W.physics().set_poses(std::span(&body, 1), p, true);
                (void)W.physics().set_velocities(std::span(&body, 1), still, true);
                m.machine->restored();
            }
            if (e.transporter) e.transporter->bring_trailer();
            driven.reset_contacts(e);
            Seen s;
            int n = 0, m_n = 0, rock_n = 0;
            double t = 0;
            three::Vec3 parked;
            const double total = slope ? 17 : 21;
            for (int k = 0; t < total; ++k, t += STEP) {
                in = {};
                if (!slope) {
                    if (t > 2 && t < 17) in.throttle = 1;
                    if (t > 6 && t < 8) in.steer = 1;
                    if (t > 9 && t < 11) in.steer = -1;
                    if (t > 12 && t < 13) in.steer = 1;
                } else if (t > 2 && t < 8) in.throttle = 1;
                if (e.machine->speed() > 7) in.throttle *= 0.2;  // the fast ones: the course is short
                if (auto r = W.frame(STEP); !r) { std::printf("FATAL %s\n", r.error().message.c_str()); return 2; }
                driven.sync();
                float p[7], v[6], com[3];
                (void)W.physics().read_poses(std::span(&body, 1), p);
                (void)W.physics().read_velocities(std::span(&body, 1), v);
                (void)W.physics().read_world_com(std::span(&body, 1), com);
                const three::Quat q{p[3], p[4], p[5], p[6]};
                three::Vec3 up{0, 1, 0}, right{-1, 0, 0}, fwd{0, 0, 1};
                up.apply_quaternion(q); right.apply_quaternion(q); fwd.apply_quaternion(q);
                // The rear axle's speed sideways (the tracks' middle for a crawler).
                three::Vec3 r{0, -0.5, e.loader ? rear_of(e.loader->wheels) : e.backhoe ? rear_of(e.backhoe->wheels) : 0};
                r.apply_quaternion(q).add(three::Vec3{p[0] - com[0], p[1] - com[1], p[2] - com[2]});
                const three::Vec3 w{v[3], v[4], v[5]};
                three::Vec3 at_axle{v[0] + w.y * r.z - w.z * r.y, v[1] + w.z * r.x - w.x * r.z, v[2] + w.x * r.y - w.y * r.x};
                const double side = at_axle.dot(right), yaw_rate = w.dot(up);
                three::Vec3 tilt = w;
                tilt.add_scaled(up, -yaw_rate);
                if (t < 2) { if (t + STEP >= 2) parked = {p[0], p[1], p[2]}; continue; }
                if (in.throttle != 0) {
                    s.skate += side * side; s.skate_max = std::max(s.skate_max, std::fabs(side)); ++n;
                    s.rock += tilt.length_sq(); ++rock_n;
                    s.tilt = std::max(s.tilt, tilt.length());
                }
                // Straight again: what is left of the turning.
                if (!slope && t > 14.5 && t < 17) { s.sway += yaw_rate * yaw_rate; ++m_n; }
                s.turned = std::max(s.turned, std::fabs(yaw_rate));
                if (in.throttle != 0) { s.went = std::hypot(p[0] - parked.x, p[2] - parked.z); }
                if (slope && t > 14 && t < 14 + STEP) parked = {p[0], p[1], p[2]};
                if (slope && t > 14) s.creep = std::hypot(p[0] - parked.x, p[2] - parked.z);
                if (verbose && k % 20 == 0) std::printf("   %5.2f v %.2f side %.3f yaw %.3f tilt %.3f up %.3f along %.4f right.y %.3f fwd.y %.3f\n", t, std::hypot(v[0], v[2]), side, yaw_rate, tilt.length(), up.y, at_axle.dot(fwd), right.y, fwd.y);
            }
            s.skate = std::sqrt(s.skate / std::max(1, n));
            s.sway = std::sqrt(s.sway / std::max(1, m_n));
            s.rock = std::sqrt(s.rock / std::max(1, rock_n));
            // (The walking excavator goes from foot to foot, its body high above them: it may lean a little, not fall.)
            const bool walks = e.name == "walker";
            const double skate_most = walks ? 0.6 : 0.12, sway_most = 0.05, creep_most = walks ? 0.3 : 0.03;
            float p[7];
            (void)W.physics().read_poses(std::span(&body, 1), p);
            three::Vec3 stands{0, 1, 0};
            stands.apply_quaternion(three::Quat{p[3], p[4], p[5], p[6]});
            const bool ok = stands.y > 0.9 && s.skate < skate_most && s.sway < sway_most && s.creep < creep_most && s.went > 3;
            std::printf("  %-4s %-12s %-5s %s went %5.1f m, turned %.2f rad/s, skating %.3f (most %.2f) m/s, sway %.3f rad/s, rocking %.3f (most %.2f) rad/s, creep %.3f m, up %.3f\n", ok ? "ok" : "FAIL",
                        e.name.c_str(), slope ? "hill" : "flat", tracks ? "T" : "W", s.went, s.turned, s.skate, s.skate_max, s.sway, s.rock, s.tilt, s.creep, stands.y);
            std::fflush(stdout);
            bad += !ok;
        }
        (void)driven.to_hangar(i, W.terrain());
    }
    std::printf(bad ? "%d BAD\n" : "ride: ok\n", bad);
    return bad ? 1 : 0;
}
