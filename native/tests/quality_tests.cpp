// The GRAPHICS presets (src/app/quality.hpp): the browser's quality.ts values, AUTO's choice and its automatic
// resolution, stepped through the cases quality.ts describes.
#include "app/quality.hpp"

#include <cstdio>
#include <string>

namespace {
int failures = 0;
void expect(bool ok, const std::string& what) {
    if (!ok) { std::printf("  FAIL %s\n", what.c_str()); ++failures; }
}
/// Feeds `seconds` of frames of `frame_ms`, of which `cpu_ms` the game's own; how many times the scale changed.
int run(app::quality::AutoScale& a, double seconds, double frame_ms, double cpu_ms) {
    int changes = 0;
    for (double t = 0; t < seconds; t += frame_ms / 1000) changes += a.update(frame_ms / 1000, cpu_ms);
    return changes;
}
}  // namespace

int main() {
    using namespace app::quality;
    // quality.ts PRESETS, field for field.
    expect(kHigh.samples == 4 && kHigh.outlines && kHigh.shadow_map == 2048 && kHigh.grass == 1 && kHigh.tree_shadows == 48 &&
               kHigh.machine_shadows == 90 && kHigh.max_scale == 1 && kHigh.min_scale == 1, "high as quality.ts");
    expect(kMedium.samples == 2 && kMedium.outlines && kMedium.shadow_map == 2048 && kMedium.grass == 0.65 && kMedium.tree_shadows == 30 &&
               kMedium.machine_shadows == 50 && kMedium.max_scale == 1, "medium as quality.ts");
    expect(kLow.samples == 0 && !kLow.outlines && kLow.shadow_map == 1024 && kLow.grass == 0.4 && kLow.tree_shadows == 16 &&
               kLow.machine_shadows == 30 && kLow.max_scale == 0.8 && kLow.min_scale == 0.8, "low as quality.ts");

    // main.ts applySettings: AUTO is MEDIUM on integrated graphics, HIGH otherwise; a named level is itself.
    expect(&level("auto", true) == &kMedium && &level("auto", false) == &kHigh, "auto: medium integrated, high discrete");
    expect(&level("low", false) == &kLow && &level("medium", false) == &kMedium && &level("high", true) == &kHigh, "named levels");
    expect(auto_min(true) == 0.6 && auto_min(false) == 0.7, "auto's lowest resolution");
    expect(valid("auto") && valid("low") && !valid("ultra") && !valid(""), "stored values");
    expect(auto_label(kMedium, 1) == "MEDIUM" && auto_label(kMedium, 0.85) == "MEDIUM 85%", "menu label");

    // AutoScale: GPU-bound slow frames (40 ms, 10 ms of it the game's) lower the resolution by 0.15 a check.
    {
        AutoScale a(0.6, 1);
        run(a, 1.4, 40, 10);
        expect(a.scale == 1, "nothing before 1.5 s of frames");
        run(a, 0.2, 40, 10);
        expect(std::abs(a.scale - 0.85) < 1e-9, "a slow GPU drops 0.15");
        run(a, 10, 40, 10);
        expect(a.scale == 0.6, "down to the minimum, no further");
        run(a, 120, 14, 5);
        expect(a.scale == 1, "back on time, it climbs back to the maximum");
    }
    // After a drop it holds for 12 s even when frames are back on time, then climbs 0.05 per 5 s of calm.
    {
        AutoScale a(0.6, 1);
        run(a, 1.55, 40, 10);  // one drop, to 0.85
        expect(std::abs(a.scale - 0.85) < 1e-9, "one drop");
        run(a, 11.5, 14, 5);
        expect(std::abs(a.scale - 0.85) < 1e-9, "held for 12 s after a drop");
        run(a, 6, 14, 5);
        expect(std::abs(a.scale - 0.90) < 1e-9, "then up 0.05");
    }
    // Mildly slow frames (25 ms, between 35 and 52 fps) step 0.08.
    {
        AutoScale a(0.7, 1);
        run(a, 1.55, 25, 5);
        expect(std::abs(a.scale - 0.92) < 1e-9, "mildly slow drops 0.08");
    }
    // A slow processor (the game's own code most of the frame) leaves the resolution alone.
    {
        AutoScale a(0.6, 1);
        run(a, 30, 40, 35);
        expect(a.scale == 1, "CPU-bound frames keep the resolution");
    }
    // LOW: max = min = 0.8, nothing to adjust.
    {
        AutoScale a(kLow.min_scale, kLow.max_scale);
        run(a, 30, 40, 10);
        expect(a.scale == 0.8, "low stays at 80%");
    }

    std::printf("quality: %s\n", failures ? "FAILED" : "all checks passed");
    return failures ? 1 : 0;
}
