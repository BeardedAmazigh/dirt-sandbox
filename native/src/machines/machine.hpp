// What every driven machine is to the app and the world loop (Phase 6.5): a body, a step with the driver's
// controls (before the grains and the world step), a visual update after the physics, a rig drawn at
// `root`. Also the controls, the collision groups (src/groups.ts) and the register of machines pushed by
// another's tool (machineContact.ts), which all machines share.
#pragma once

#include "ffi/dirt.hpp"
#include "machines/rig.hpp"
#include "sim/three_math.hpp"

#include <array>
#include <cstdint>
#include <unordered_map>

namespace machines {

using three::Mat4;
using three::Quat;
using three::Vec3;

/// The driver's controls (ExcavatorInput): throttle W/S, steer A/D (+ right), boom I/K (a truck's tipping).
struct Input {
    double throttle = 0, steer = 0, swing = 0, boom = 0, stick = 0, bucket = 0, aux1 = 0, aux2 = 0;
};

/// Rapier collision groups (src/groups.ts): memberships << 16 | filter.
namespace groups {
constexpr uint32_t TERRAIN = 1, VEHICLE = 2, PARTICLE = 4, PROP = 8, TOOL = 16, DEBRIS = 32, DECK = 64;
constexpr uint32_t g(uint32_t member, uint32_t filter) { return (member << 16) | filter; }
constexpr uint32_t vehicle = g(VEHICLE, TERRAIN | PARTICLE | PROP | VEHICLE | DECK);
constexpr uint32_t vehicle_no_ground = g(VEHICLE, PROP | VEHICLE | DECK);
constexpr uint32_t tyre = g(VEHICLE, PROP | VEHICLE);
constexpr uint32_t ground_query = g(VEHICLE, TERRAIN | PROP | DECK);
constexpr uint32_t tool = g(TOOL, PARTICLE | PROP | DEBRIS);
constexpr uint32_t machine_query = g(VEHICLE, VEHICLE);
/// A crawler dozer's hull and track frames: they crush through dirt clods rather than riding on them.
constexpr uint32_t crawler = g(VEHICLE, TERRAIN | PROP | VEHICLE | DECK);
}  // namespace groups

/// Machines being pushed by another's tool just now (body -> steps left): a parked truck lets its brakes
/// off while it is pushed (machineContact.ts `pushed`, shared by every machine in the world).
class PushedRegistry {
public:
    /// beingPushed: whether a body is being pushed (counts down once per step it is asked).
    bool being_pushed(DirtBody b) {
        auto it = left_.find(b);
        if (it == left_.end() || it->second == 0) return false;
        if (it->second <= 1) left_.erase(it);
        else --it->second;
        return true;
    }
    void set(DirtBody b, int steps) { left_[b] = steps; }
    void clear() { left_.clear(); }

private:
    std::unordered_map<DirtBody, int> left_;
};

class Machine {
public:
    virtual ~Machine() = default;
    Machine() = default;
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;
    /// One fixed step with the driver's controls (before the grains and the world step).
    virtual void step(double dt, const Input& in) = 0;
    /// After the physics: the root and the rig's pose (and any drawn-only motion).
    virtual void update_visual() = 0;
    /// The machine's rig (drawn at `root`).
    virtual Rig& model() = 0;
    /// The body's translation as Rapier has it (f32).
    virtual std::array<double, 3> translation() const = 0;
    /// Ground speed (m/s), from the velocities read at the last step.
    virtual double speed() const = 0;

    DirtBody body = DIRT_NONE;
    Mat4 root;  // the machine's frame in the world (the browser's root group), from the body's pose
    /// The world's register of machines pushed by tools (machineContact.ts beingPushed); null: none.
    PushedRegistry* pushed = nullptr;
};

}  // namespace machines
