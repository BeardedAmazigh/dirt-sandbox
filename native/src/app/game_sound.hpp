// The game's sound in the app (Phase 6.8c): the recordings in sounds/ beside the program, the browser's sound
// graph (audio::SoundSystem) fed each frame from the machines, the grains and the water, and an SDL audio
// stream it renders into on the main thread, a little ahead of what the device has played. Without a device
// (a smoke run, or none on the machine) it renders all the same, into nothing, so the run checks it.
#pragma once

#include "audio/sound_system.hpp"
#include "machines/driven.hpp"
#include "sim/world.hpp"

#include <memory>
#include <random>
#include <string>
#include <vector>

struct SDL_AudioStream;

namespace app {

class GameSound {
public:
    /// Loads sounds/ in `dir`; opens the default playback device when `device`. Null when no recording loads.
    static std::unique_ptr<GameSound> create(const std::string& dir, machines::Driven& driven, bool device, std::string& error);
    ~GameSound();

    void set_volumes(double master, double machines, double ambience) { sys_->set_volumes(master, machines, ambience); }
    void set_muted(bool on) { sys_->set_muted(on); }
    void set_paused(bool on) { sys_->set_paused(on); }

    struct Listen {
        double dt = 0;        // game time this frame (0 while the menu is open)
        double wall = 0;      // real time this frame
        double eye[3]{}, at[3]{};  // the camera and what it looks at
        bool driving = false;      // the player has the controls (not in the garage or loading)
        machines::Input controls;
    };
    /// One frame: what everything is doing, then the samples the device needs.
    void update(sim::World& world, const Listen& l);

    size_t sounds() const { return bank_->size(); }
    bool has_device() const { return stream_ != nullptr; }
    float peak() const { return sys_->peak(); }
    bool bad() const { return sys_->bad(); }
    double rendered_s() const { return rendered_ / audio::RATE; }

private:
    GameSound() = default;
    machines::Driven* driven_ = nullptr;
    std::shared_ptr<audio::Bank> bank_;
    std::unique_ptr<audio::SoundSystem> sys_;
    SDL_AudioStream* stream_ = nullptr;
    std::vector<audio::MachineState> states_;
    std::vector<std::array<double, 3>> prev_pos_;
    std::vector<audio::Splash> splashes_;
    std::vector<float> buf_;
    std::mt19937 rng_{7};
    double water_near_ = 1e9, water_age_ = 1e9, owed_ = 0;
    uint64_t rendered_ = 0;
};

}  // namespace app
