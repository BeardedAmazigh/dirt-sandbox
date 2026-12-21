// What the game needs of a graphics card, and how to say what is missing (Phase 7.3, docs/NATIVE_PHASE7.md).
// Portable (no Direct3D types): the device code fills Caps in, the tests check the verdicts on Linux.
//
// The needs are measured, not guessed:
// - Direct3D 12 at feature level 12_0: every resource and pipeline the engine makes is within 12_0;
// - shader model 6.0: the shaders are compiled for cs/vs/ps_6_0 (DXIL), and use no wave intrinsics, no typed
//   UAV loads beyond 12_0's (the composite and diagnostic passes only write their RGBA8 outputs);
// - video memory: the CI runs allocate 437 MB of tracked GPU memory (water 177, view 179, ground 52, grains 28)
//   and peak at 476 MB used: below 512 MB of budget the game cannot run its world, below 1 GB it may page.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace gpu::req {

struct Caps {
    std::string name;
    uint32_t vendor_id = 0;
    bool software = false;            // a software rasteriser (WARP)
    bool uma = false;                 // memory shared with the processor (integrated graphics)
    bool device = false;              // a Direct3D 12 device at 12_0 could be made on it
    uint32_t feature_level = 0;       // D3D_FEATURE_LEVEL: 0xc000 = 12_0, 0xc100 = 12_1, 0xc200 = 12_2
    uint32_t shader_model = 0;        // D3D_SHADER_MODEL: 0x60 = 6.0
    uint64_t dedicated_vram = 0;      // DXGI_ADAPTER_DESC1
    uint64_t budget = 0;              // QueryVideoMemoryInfo(LOCAL).Budget: what the system lets the game use
};

inline constexpr uint32_t kFeatureLevel = 0xc000;          // 12_0
inline constexpr uint32_t kShaderModel = 0x60;             // 6.0
inline constexpr uint64_t kVramNeeded = 512ull << 20;      // below: cannot hold the world
inline constexpr uint64_t kVramComfortable = 1024ull << 20;  // below: may page, stutter

inline std::string vendor_name(uint32_t v) {
    switch (v) {
        case 0x10de: return "NVIDIA";
        case 0x1002: case 0x1022: return "AMD";
        case 0x8086: return "Intel";
        case 0x1414: return "Microsoft";
        case 0x5143: return "Qualcomm";
        default: return "unknown vendor";
    }
}

/// Where the driver comes from, in a sentence.
inline std::string driver_hint(uint32_t v) {
    switch (v) {
        case 0x10de: return "Update the graphics driver from nvidia.com/drivers (or the GeForce/NVIDIA app).";
        case 0x1002: case 0x1022: return "Update the graphics driver from amd.com/support (AMD Software: Adrenalin Edition).";
        case 0x8086: return "Update the graphics driver from intel.com (Intel Driver & Support Assistant).";
        default: return "Update the graphics driver from the maker of the graphics card, or through Windows Update.";
    }
}

inline std::string level_name(uint32_t fl) {
    return std::to_string((fl >> 12) & 0xf) + "_" + std::to_string((fl >> 8) & 0xf);
}
inline std::string model_name(uint32_t sm) { return std::to_string(sm >> 4) + "." + std::to_string(sm & 0xf); }

/// Integrated graphics (sharing the computer's memory): the device says so (UMA); else the name, as quality.ts
/// gpuInfo guesses it (Intel HD/UHD/Iris, AMD's Vega N and "Radeon Graphics" APUs, software renderers).
inline bool integrated(const Caps& c) {
    if (c.uma || c.software) return true;
    const std::string& n = c.name;
    auto has = [&](const char* s) { return n.find(s) != std::string::npos; };
    if (has("Intel") && !has("Arc")) return true;
    if (has("UHD") || has("Iris")) return true;
    if (has("Radeon(TM) Graphics") || has("Radeon Graphics")) return true;
    if (has("Vega") && has("Graphics") && !has("RX Vega")) return true;  // Ryzen APUs: "Radeon(TM) Vega 11 Graphics"
    return has("Basic Render");
}

struct Verdict {
    std::vector<std::string> blocking;  // the game cannot run on it
    std::vector<std::string> warnings;  // it can, with these caveats
    bool ok() const { return blocking.empty(); }
};

inline Verdict check(const Caps& c) {
    Verdict v;
    const std::string who = c.name.empty() ? "This graphics card" : c.name;
    if (!c.device) {
        v.blocking.push_back(who + " does not run Direct3D 12 at feature level 12_0, which the game needs. " +
                             (c.vendor_id == 0x8086 || c.vendor_id == 0x1002 || c.vendor_id == 0x10de
                                  ? driver_hint(c.vendor_id) + " Cards older than about 2015 may not support it at all."
                                  : driver_hint(c.vendor_id)));
        return v;
    }
    if (c.feature_level < kFeatureLevel)
        v.blocking.push_back(who + " supports Direct3D 12 feature level " + level_name(c.feature_level) + "; the game needs 12_0.");
    if (c.shader_model < kShaderModel)
        v.blocking.push_back(who + "'s driver compiles shader model " + model_name(c.shader_model) + "; the game's shaders need 6.0. " +
                             driver_hint(c.vendor_id));
    if (c.budget > 0 && c.budget < kVramNeeded)
        v.blocking.push_back(who + " lets the game use " + std::to_string(c.budget >> 20) + " MB of video memory; it needs about 512 MB." +
                             (c.uma ? " On integrated graphics, raise the memory given to graphics in the computer's BIOS (UMA frame buffer size)." : ""));
    else if (c.budget > 0 && c.budget < kVramComfortable)
        v.warnings.push_back(who + " lets the game use " + std::to_string(c.budget >> 20) +
                             " MB of video memory: enough, but with little to spare; close other programs, use GRAPHICS LOW.");
    if (c.software) v.warnings.push_back(who + " is a software renderer: it works, but slowly (it is meant for testing).");
    else if (integrated(c)) v.warnings.push_back(who + " is integrated graphics: GRAPHICS AUTO picks MEDIUM for it; use LOW if frames drop.");
    return v;
}

/// Why a device was removed, in words, from its HRESULT (GetDeviceRemovedReason); empty when it is fine (S_OK).
inline std::string removed_reason(uint32_t hr) {
    switch (hr) {
        case 0: return {};
        case 0x887A0006: return "the graphics card stopped responding (DXGI_ERROR_DEVICE_HUNG)";
        case 0x887A0007: return "the graphics driver was reset (DXGI_ERROR_DEVICE_RESET)";
        case 0x887A0020: return "the graphics driver failed (DXGI_ERROR_DRIVER_INTERNAL_ERROR)";
        case 0x887A0005: return "the graphics card was removed or its driver updated (DXGI_ERROR_DEVICE_REMOVED)";
        case 0x887A0001: return "the game made an invalid graphics call (DXGI_ERROR_INVALID_CALL): a bug to report";
        default: return "the graphics device was lost (reason 0x" + [&] {
            char b[9];
            for (int i = 7; i >= 0; --i, hr >>= 4) b[i] = "0123456789ABCDEF"[hr & 0xf];
            b[8] = 0;
            return std::string(b);
        }() + ")";
    }
}

/// What to tell the player when the device is lost mid-game.
inline std::string removed_message(uint32_t hr, uint32_t vendor) {
    return "The game stopped because " + removed_reason(hr) + ".\n\n" + driver_hint(vendor) +
           "\nIf it happens again, set GRAPHICS to LOW in the settings, and send dirt_native's report if you have one.";
}

}  // namespace gpu::req
