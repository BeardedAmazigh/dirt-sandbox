// How far the start has got (the loading screen). The loader thread says which stage it is on; the render thread
// reads it, without locks. The bar shows work that is done: a stage's share of the whole is about the share of
// the time it takes, and the stages that count something (the machines' pictures) say how much of it is done.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>

namespace app {

enum class LoadStage : int { map, world, water, ground, models, machines, land, shaders, nature, props, engines, sound, pictures, done };

struct LoadStep {
    const char* label;
    double share;  // of the whole; they add up to 1
};
inline constexpr std::array<LoadStep, size_t(LoadStage::done)> kLoadSteps{{
    {"Shaping the valley", 0.20},
    {"Laying down the soil", 0.10},
    {"Filling the river and the lake", 0.05},
    {"Painting the ground", 0.12},
    {"Planting the forest", 0.08},
    {"Parking the machines", 0.10},
    {"Raising the mountains", 0.06},
    {"Preparing the graphics", 0.06},
    {"Scattering the boulders", 0.05},
    {"Building the yard and the farm", 0.04},
    {"Starting the engines", 0.03},
    {"Tuning the sound", 0.05},
    {"Opening the garage", 0.06},
}};

class LoadProgress {
public:
    /// The loader is on this stage now: those before it are done.
    void begin(LoadStage s) {
        part_.store(0, std::memory_order_relaxed);
        stage_.store(int(s), std::memory_order_release);
    }
    /// How much of the stage is done, 0..1.
    void part(double f) { part_.store(std::clamp(f, 0.0, 1.0), std::memory_order_relaxed); }

    LoadStage stage() const { return LoadStage(stage_.load(std::memory_order_acquire)); }
    const char* label() const {
        const int s = stage_.load(std::memory_order_acquire);
        return s < int(LoadStage::done) ? kLoadSteps[size_t(s)].label : "Ready";
    }
    /// 0..1, never going back (while the stages are begun in order).
    double fraction() const {
        const int s = stage_.load(std::memory_order_acquire);
        if (s >= int(LoadStage::done)) return 1;
        double f = 0;
        for (int k = 0; k < s; ++k) f += kLoadSteps[size_t(k)].share;
        return std::min(1.0, f + kLoadSteps[size_t(s)].share * part_.load(std::memory_order_relaxed));
    }

    /// The player closed the window: the loader stops at the next stage.
    void cancel() { cancelled_.store(true); }
    bool cancelled() const { return cancelled_.load(); }

private:
    std::atomic<int> stage_{0};
    std::atomic<double> part_{0};
    std::atomic<bool> cancelled_{false};
};

/// The bar as drawn: it eases towards what is done, never past it and never back, and the screen fades: in from
/// black, then out over the game once everything is ready and the bar has filled.
class SplashFade {
public:
    double shown = 0;    // the bar, 0..1
    double age = 0;      // s since the screen appeared
    double out = 0;      // 0 covering the game, 1 gone
    void update(double dt, double done, bool ready) {
        dt = std::clamp(dt, 0.0, 0.1);  // a slow frame does not make the bar or the fade jump
        age += dt;
        const double gap = std::max(0.0, done - shown);
        shown = std::min(std::max(done, shown), shown + std::max(gap * std::min(1.0, dt * 6), std::min(gap, dt * 0.05)));
        if (ready && shown > 0.999) {
            shown = 1;
            hold_ += dt;
            if (hold_ > 0.35) out = std::min(1.0, out + dt / 0.9);
        }
    }
    /// From black at the start, 0..1.
    double fade_in() const { return smooth(age / 0.6); }
    /// What covers the game, 1..0.
    double cover() const { return 1 - smooth(out); }
    bool gone() const { return out >= 1; }

private:
    static double smooth(double t) {
        t = std::clamp(t, 0.0, 1.0);
        return t * t * (3 - 2 * t);
    }
    double hold_ = 0;
};

}  // namespace app
