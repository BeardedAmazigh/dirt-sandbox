// How the game's machines hold the ground (Machine::planted; not in the browser, nor in the parity tests). The tyres' and
// tracks' own forces, spread over springs and the soil's shear, let a machine of twenty tonnes sway after a turn, skate
// sideways and creep down a slope. After them this puts the body's speeds right, each within what friction can give for the
// load the wheels bear: no slip across the axle that does not steer (against the pull of the slope too), the turning that the
// steering or the belts ask for and none left over, a parked machine still, and its rocking on the springs eased.
// A machine in the air, on its side or up on its stabilisers is left alone, and one on a moving deck holds to the deck.
#pragma once

#include "machines/machine.hpp"

#include <algorithm>
#include <cmath>
#include <span>
#include <vector>

namespace machines {

inline void plant(dirt::Physics& phys, DirtBody body, const Bearing& b, const Stance& s, double dt) {
    constexpr double G = 9.81;
    // The world step adds gravity a quarter at a time and moves the body between: on the average of a step it takes this much
    // of its pull (all of it, put right beforehand, would have the machine creep uphill).
    constexpr double GIVES = 0.625;
    const double held = std::min(1.2, b.load / (s.mass * G));
    if (s.up.y < 0.55 || held < 0.15) return;
    float vel[6], c[3];
    if (!phys.read_velocities(std::span(&body, 1), vel) || !phys.read_world_com(std::span(&body, 1), c)) return;
    Vec3 v{vel[0], vel[1], vel[2]}, w{vel[3], vel[4], vel[5]};
    Vec3 under = b.under;
    under.multiply_scalar(1 / b.load);
    // The speed of the axle over the ground: the body's, and its turning about its centre of mass (level with it: the
    // rocking stays out of it).
    Vec3 r = s.axle;
    r.sub(Vec3{c[0], c[1], c[2]});
    r.add_scaled(s.up, -r.dot(s.up));
    const double yaw = w.dot(s.up);
    Vec3 spin;
    spin.cross_vectors(s.up, r);
    Vec3 p = v;
    p.add_scaled(spin, yaw).sub(under);
    const double u = p.dot(s.fwd), across = p.dot(s.right), fall = GIVES * G * dt;
    // Friction: a little over the soil's own, for the lugs' bite.
    const double mu = 1.25 * b.grip / b.load, hold = mu * held * G * dt;
    const double side = -std::clamp(across - fall * s.right.y, -hold, hold);
    const double along = s.walks ? std::clamp(s.pace - (u - fall * s.fwd.y), -hold, hold) : s.parked ? -std::clamp(u - fall * s.fwd.y, -0.9 * hold, 0.9 * hold) : 0;
    double want = s.turn;
    if (!s.tracks) {
        const double most = mu * G / std::max(0.5, std::fabs(u));  // the tightest turn the tyres can hold at this speed
        want = std::clamp(u * s.curve, -most, most);
    }
    const double step = s.turn_accel * std::min(1.0, held) * dt;
    const double turned = yaw + std::clamp(want - yaw, -step, step);
    // The axle keeps the speed it is given while the turning about it changes.
    v.add_scaled(spin, yaw - turned).add_scaled(s.right, side).add_scaled(s.fwd, along);
    Vec3 rocking = w;
    const double stays = std::exp(-dt * s.settle * std::min(1.0, held));
    rocking.add_scaled(s.up, -yaw).multiply_scalar(stays);
    if (s.walks) {
        Vec3 level;
        level.cross_vectors(s.up, Vec3{0, 1, 0}).multiply_scalar(2.5);
        rocking.add_scaled(level, 1 - stays);
    }
    w = rocking;
    w.add_scaled(s.up, turned);
    const float d[6] = {float(v.x), float(v.y), float(v.z), float(w.x), float(w.y), float(w.z)};
    (void)phys.set_velocities(std::span(&body, 1), d, true);
}

/// The machine held where it stands, once a step, after everything it did.
inline void hold_ground(dirt::Physics& phys, Machine& m, double dt) {
    if (m.planted && m.stands) plant(phys, m.body, m.stands->bearing, m.stands->stance, dt);
    m.stands.reset();
}

}  // namespace machines
