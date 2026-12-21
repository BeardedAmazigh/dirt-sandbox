// The travel controls and track-on-soil helpers the crawler machines share (src/tracks.ts), ported line
// for line: each track's commanded belt speed from the lever and steering, the belts' ramping, the
// grousers ploughing the soil when a shoe slides, and the rut a loaded shoe presses into native soil.
// trackPrint lays a track's print (traces.hpp).
#pragma once

#include "machines/chassis.hpp"
#include "terrain/js_exp.hpp"
#include "terrain/js_math.hpp"

#include <array>
#include <cmath>

namespace machines {

/// excavator.ts travelSteer: backing, the machine heads the way it is steered (as a car does).
inline double travel_steer(const Input& in) { return in.throttle < -0.05 ? -in.steer : in.steer; }

namespace tracks_detail {
/// How far a command may run ahead of its belt (m/s); how fast the steering difference follows (m/s²).
constexpr double LEAD = 0.35, STEER_ACCEL = 3;
constexpr double PLOUGH_ALONG = 0.3, PLOUGH_ACROSS = 0.45, PLOUGH_V = 0.12;
constexpr double RUT_PRESSURE = 90000, RUT_DEPTH = 0.07, RUT_RATE = 0.12;
}  // namespace tracks_detail

/// beltTargets: commanded belt speeds [left, right] for the lever and steering.
inline std::array<double, 2>& belt_targets(const Input& in, double max_speed, double turn_speed, std::array<double, 2>& out) {
    const double diff = travel_steer(in) * turn_speed;
    const double room = three::jmax(0, max_speed - std::fabs(diff));
    const double base = three::jmax(-room, three::jmin(room, in.throttle * max_speed));
    out[0] = base + diff;
    out[1] = base - diff;
    return out;
}

/// rampBelts: the commands towards their targets, the travel at accel/decel, the steering at STEER_ACCEL,
/// never more than LEAD ahead of a belt held back.
inline void ramp_belts(const std::array<double, 2>& target, std::array<double, 2>& cmd, const std::array<double, 2>& belt, double accel,
                       double decel, double dt) {
    using namespace tracks_detail;
    using three::jmax;
    using three::jmin;
    for (int s = 0; s < 2; ++s) cmd[s] = jmax(belt[s] - LEAD, jmin(belt[s] + LEAD, cmd[s]));
    auto step = [dt](double v, double to, double up, double down) {
        const bool slowing = std::fabs(to) < std::fabs(v) || to * v < 0;
        const double r = (slowing ? down : up) * dt;
        return v + jmax(-r, jmin(r, to - v));
    };
    const double mean = step((cmd[0] + cmd[1]) / 2, (target[0] + target[1]) / 2, accel, decel);
    const double diff = step((cmd[0] - cmd[1]) / 2, (target[0] - target[1]) / 2, STEER_ACCEL, STEER_ACCEL);
    cmd[0] = mean + diff;
    cmd[1] = mean - diff;
    for (int s = 0; s < 2; ++s)
        if (target[s] * cmd[s] < 0 && target[s] * target[1 - s] >= 0) cmd[s] = 0;
}

/// plough: the grousers' resistance [along, across] when a shoe slides over the soil.
inline std::array<double, 2>& plough(double normal, double slip_along, double slip_across, std::array<double, 2>& out) {
    using namespace tracks_detail;
    out[0] = PLOUGH_ALONG * normal * js::tanh(slip_along / PLOUGH_V);
    out[1] = PLOUGH_ACROSS * normal * js::tanh(slip_across / PLOUGH_V);
    return out;
}

/// rutGround: a loaded shoe on native soil presses a rut as deep as its ground pressure allows.
template <class Terrain>
void rut_ground(Terrain& T, const Vec3& p, const Vec3& fwd, double shoe_w, double seg_len, double normal, double dt,
                double max_depth = tracks_detail::RUT_DEPTH) {
    using namespace tracks_detail;
    const double pressure = normal / (shoe_w * seg_len);
    const double depth = max_depth * three::jmin(1, pressure / RUT_PRESSURE);
    if (depth < 0.01) return;
    const double fl = js::hypot({fwd.x, fwd.z});
    if (fl < 1e-3) return;
    const double fx = fwd.x / fl, fz = fwd.z / fl;
    T.press(p.x, p.z, fx, fz, shoe_w / 2, seg_len / 2, depth, RUT_RATE * dt);
}

/// tracks.ts trackPrint: a crawler track's print; `key` names the track, (x, z) the middle of its bearing length.
template <class Terrain>
inline void track_print(Terrain& T, Traces* traces, uint64_t key, double x, double z, double shoe_w) {
    if (!traces || !Terrain::in_bounds(x, z, 1)) return;
    const size_t i = T.index(int(js::round(Terrain::to_grid(x))), int(js::round(Terrain::to_grid(z))));
    if (T.loose(i) + T.soil(i) < 0.03) return;
    traces->touch(key, TraceKind::Track, x, z, shoe_w);
}

}  // namespace machines
