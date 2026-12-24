// The game's sound (src/audio.ts, the browser's SoundSystem), ported to a software mixer with no audio API of
// its own: the app hands it what the machines, the grains and the water are doing each frame, and pulls
// stereo samples from it to feed the device (SDL in the app; nothing in the tests).
//
// The browser builds a Web Audio graph; this builds the same one by hand:
//   per machine: idle + work loops -> low shelf ("lug") -> low-pass ("tone") -> out; the pump whine, the relief
//   squeal and the dig loop -> out; tyres (pour, low-passed at 900 Hz), the dump body's pump and the reversing
//   beeper -> out; one-shots (bites, stones, clanks, footfalls, air brakes) -> out; out -> panner -> machines.
//   The pour loop and the one-shots at a point (rubble, clods, splashes) -> their own panners -> machines.
//   machines -> compressor -> master; river and meadow -> ambience -> master; master -> limiter -> out.
// AudioParam.setTargetAtTime is a one-pole approach to the target per sample (time constant tc); panners are
// the Web Audio 'equalpower' panning model with the 'inverse' distance model; biquads are the Web Audio ones
// (Audio EQ Cookbook, lowpass Q in dB, lowshelf with S = 1). The two compressors follow the Web Audio
// DynamicsCompressor's settings with a simpler soft knee and envelope (documented in docs/NATIVE_PHASE6.md).
#pragma once

#include "audio/sound_bank.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <random>
#include <span>
#include <vector>

namespace audio {

struct V3 { double x = 0, y = 0, z = 0; };

/// How a machine sounds (main.ts voiceOf): which idle recording and its engine's firing rate at idle (Hz).
struct Voice {
    const char* idle = "truck_idle";
    double base = 45;
    bool tracks = false, wheels = false, legs = false, truck = false;
    double level = 1;
};
/// The voice main.ts gives the machine of this name (the app's Driven names).
Voice voice_of(const std::string& name);

/// What the sound needs from one machine this frame (AudibleMachine, and the controls if it is driven).
struct MachineState {
    bool active = false;
    // The driver's levers (ExcavatorInput): throttle, steer, swing, boom, stick, bucket, aux1, aux2.
    double throttle = 0, steer = 0, swing = 0, boom = 0, stick = 0, bucket = 0, aux1 = 0, aux2 = 0;
    V3 pos;             // root's world position
    V3 fwd{0, 0, 1};    // root's +z in the world
    V3 vel;             // body's linear velocity
    bool cutting = false;
    double relief = 0;
    double tip_vel = 0;
    std::array<double, 2> belts{0, 0};
    double shoe_pitch = 1;
    int blows = 0;                    // the rock breaker's, so far, and
    bool on_rock = false;             // whether they strike rock
    std::vector<uint8_t> feet_planted;  // a walking machine's feet
};

struct Splash { double x, y, z, size; };

/// The rest of the frame (SoundSystem.update's opts).
struct Frame {
    double dt = 0;
    V3 listener, forward{0, 0, -1};     // the camera
    std::span<const MachineState> machines;
    uint32_t grains = 0;
    const float* positions = nullptr;  // grains x 3
    const float* velocities = nullptr;
    std::function<double(double, double)> ground_at;   // -1e9 off the map
    double water_near = 1e9;           // distance from the focus to water (main.ts waterNear)
    std::span<const Splash> splashes;
};

class SoundSystem {
public:
    /// `machines` voices in the order the frames give their states.
    SoundSystem(std::shared_ptr<const Bank> bank, std::vector<Voice> machines, uint32_t seed = 1);
    ~SoundSystem();
    /// One more machine, after the others.
    void add(const Voice& v);

    void set_volumes(double master, double machines, double ambience);
    void set_muted(bool on);
    void set_paused(bool on);

    /// One frame's state (SoundSystem.update). Takes effect from the next samples rendered.
    void update(const Frame& f);
    /// Renders `frames` stereo frames (interleaved L, R) at RATE.
    void render(float* out, size_t frames);

    /// Loudest sample rendered so far, and whether any was not finite (for the smoke run's report).
    float peak() const { return peak_; }
    bool bad() const { return bad_; }
    /// One-shots playing now.
    size_t shots() const;

    struct Impl;

private:
    std::unique_ptr<Impl> m_;
    float peak_ = 0;
    bool bad_ = false;
};

/// Splashes where grains break the water's surface this frame (Water.plop's events: falling faster than
/// 1.2 m/s, within a band of the surface, one in two makes a splash, and of those 15 % a sound). surface_at:
/// the water surface at (x, z), or -infinity where there is none.
void grain_splashes(uint32_t count, const float* pos, const float* vel, const std::function<double(double, double)>& surface_at,
                    std::mt19937& rng, std::vector<Splash>& out);

}  // namespace audio
