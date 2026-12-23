// The GRAPHICS setting (Phase 7.3b): the browser's quality.ts presets, how AUTO picks one, and its automatic
// resolution, ported as they are. Portable: the app applies them, the tests check them on Linux.
//
// What the native renderer has no counterpart for: multisampling (the browser's `samples`). The native view
// draws without MSAA at every level (its outlines and composite work on the single-sample targets), so that
// field is kept for the report only.
#pragma once

#include <algorithm>
#include <cmath>
#include <string>

namespace app::quality {

/// What each graphics level draws (quality.ts Preset).
struct Preset {
    const char* name;
    int samples;            // browser multisampling (not used natively: no MSAA)
    bool outlines;          // ink outlines round machines, trees and rocks
    unsigned shadow_map;    // sun shadow map size (texels a side)
    double grass;           // share of grass tufts drawn
    double tree_shadows;    // trees cast shadows within this distance of the camera (m)
    double machine_shadows; // machines cast shadows within this distance of the camera (m)
    double max_scale;       // highest render resolution, as a share of the window's
    double min_scale;       // the lowest the automatic resolution may go
    // The native view's own (post.hlsl); not in quality.ts.
    int ao = 0;             // ambient obscurance: samples a pixel (0 off)
    bool glow = false;      // the glow round what is brighter than white
    bool smooth = true;     // edges smoothed (FXAA)
};

inline constexpr Preset kHigh{"high", 4, true, 2048, 1.0, 48, 90, 1, 1, 14, true};
inline constexpr Preset kMedium{"medium", 2, true, 2048, 0.65, 30, 50, 1, 1, 8, true};
inline constexpr Preset kLow{"low", 0, false, 1024, 0.4, 16, 30, 0.8, 0.8};

/// The setting's values, as menu.ts stores them.
inline bool valid(const std::string& q) { return q == "auto" || q == "low" || q == "medium" || q == "high"; }

/// main.ts applySettings: AUTO takes MEDIUM on integrated graphics, HIGH otherwise.
inline const Preset& level(const std::string& quality, bool integrated) {
    if (quality == "low") return kLow;
    if (quality == "medium") return kMedium;
    if (quality == "high") return kHigh;
    return integrated ? kMedium : kHigh;
}
/// The lowest AUTO's resolution goes: 0.6 on integrated graphics, 0.7 otherwise.
inline double auto_min(bool integrated) { return integrated ? 0.6 : 0.7; }

/// menu.autoLevel: "MEDIUM", or "MEDIUM 80%" while the resolution is lowered.
inline std::string auto_label(const Preset& p, double scale) {
    std::string s = p.name;
    for (auto& c : s) c = char(std::toupper(static_cast<unsigned char>(c)));
    if (scale < 1) s += " " + std::to_string(int(std::lround(scale * 100))) + "%";
    return s;
}

/// quality.ts AutoScale: frames slower than the target while the game's own code takes well under the frame
/// mean the graphics card holds them up, so the scene is drawn at a lower resolution (down to `min`). Back on
/// time for a while, it climbs back up. When the processor is what is slow, the resolution is left alone.
class AutoScale {
public:
    double scale = 1, min = 0.7, max = 1;
    AutoScale(double lo, double hi) : scale(hi), min(lo), max(hi) {}

    /// Once a frame: `dt` the frame's length (s), `cpu_ms` the game's own time in it. True if the scale changed.
    bool update(double dt, double cpu_ms) {
        ++frames_;
        frame_ms_ += dt * 1000;
        cpu_ms_ += cpu_ms;
        t_ += dt;
        hold_up_ = std::max(0.0, hold_up_ - dt);
        if (t_ < 1.5) return false;
        const double frame = frame_ms_ / frames_, own = cpu_ms_ / frames_;
        frames_ = 0;
        frame_ms_ = cpu_ms_ = 0;
        const double span = t_;
        t_ = 0;
        const double before = scale;
        if (frame > 1000.0 / 52 && own < frame * 0.7 && scale > min) {
            scale = std::max(min, scale - (frame > 1000.0 / 35 ? 0.15 : 0.08));
            calm_ = 0;
            hold_up_ = 12;
        } else if (frame < 1000.0 / 57) {
            calm_ += span;
            if (calm_ > 5 && hold_up_ <= 0 && scale < max) {
                scale = std::min(max, scale + 0.05);
                calm_ = 0;
            }
        } else
            calm_ = 0;
        return scale != before;
    }

private:
    int frames_ = 0;
    double frame_ms_ = 0, cpu_ms_ = 0, t_ = 0, calm_ = 0, hold_up_ = 0;
};

}  // namespace app::quality
