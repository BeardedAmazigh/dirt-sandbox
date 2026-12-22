// The graphics requirements (src/gpu/requirements.hpp): which cards pass, which are told what, and how a lost
// device is explained. Portable: the verdicts depend only on the capabilities reported.
#include "gpu/requirements.hpp"

#include <cstdio>
#include <string>

namespace {
int failures = 0;
void expect(bool ok, const std::string& what) {
    if (!ok) { std::printf("  FAIL %s\n", what.c_str()); ++failures; }
}
bool has(const std::vector<std::string>& v, const char* s) {
    for (const auto& x : v)
        if (x.find(s) != std::string::npos) return true;
    return false;
}
gpu::req::Caps card(const char* name, uint32_t vendor, uint64_t budget_mb, bool uma = false) {
    gpu::req::Caps c;
    c.name = name;
    c.vendor_id = vendor;
    c.device = true;
    c.feature_level = 0xc100;
    c.shader_model = 0x66;
    c.budget = budget_mb << 20;
    c.uma = uma;
    return c;
}
}  // namespace

int main() {
    using namespace gpu::req;
    // The audit's three vendors, discrete and integrated.
    const auto rtx = check(card("NVIDIA GeForce RTX 3060", 0x10de, 11800));
    expect(rtx.ok() && rtx.warnings.empty(), "a discrete NVIDIA card passes without warnings");
    const Caps apu = card("AMD Radeon(TM) Vega 11 Graphics", 0x1002, 2048, true);  // Ryzen 5 3400G
    const auto va = check(apu);
    expect(va.ok() && has(va.warnings, "integrated graphics") && integrated(apu), "the Ryzen 5 3400G's Vega 11 passes, as integrated graphics");
    Caps apu_by_name = apu;
    apu_by_name.uma = false;
    expect(integrated(apu_by_name), "Vega 11 Graphics is integrated by its name too");
    expect(integrated(card("Intel(R) UHD Graphics 630", 0x8086, 1024)), "Intel UHD is integrated");
    expect(!integrated(card("Intel(R) Arc(TM) A770 Graphics", 0x8086, 16000)), "Intel Arc is discrete");
    expect(!integrated(card("AMD Radeon RX Vega 64", 0x1002, 8000)), "RX Vega is discrete");
    expect(integrated(card("AMD Radeon(TM) Graphics", 0x1002, 512, true)), "a Ryzen 5000 APU is integrated");
    // Too little memory: blocking below 512 MB (with the BIOS hint on integrated), a warning below 1 GB.
    const auto small = check(card("AMD Radeon(TM) Vega 8 Graphics", 0x1002, 256, true));
    expect(!small.ok() && has(small.blocking, "BIOS"), "256 MB on an APU blocks, and says where to raise it");
    expect(has(check(card("NVIDIA GeForce GT 1030", 0x10de, 900)).warnings, "little to spare"), "900 MB warns");
    // Old drivers and old cards.
    Caps old_sm = card("Intel(R) HD Graphics 520", 0x8086, 1500, true);
    old_sm.shader_model = 0x51;
    const auto vs = check(old_sm);
    expect(!vs.ok() && has(vs.blocking, "shader model 5.1") && has(vs.blocking, "intel.com"), "shader model 5.1: update the Intel driver");
    Caps none = card("NVIDIA GeForce GTX 480", 0x10de, 1500);
    none.device = false;
    expect(!check(none).ok() && has(check(none).blocking, "12_0"), "no 12_0 device: blocked, with why");
    Caps low_fl = card("Some card", 0x1234, 4000);
    low_fl.feature_level = 0xb100;
    expect(has(check(low_fl).blocking, "11_1"), "feature level 11_1 named");
    Caps warp = card("Microsoft Basic Render Driver", 0x1414, 4000);
    warp.software = true;
    expect(check(warp).ok() && has(check(warp).warnings, "software renderer"), "WARP runs, with a warning");
    // A lost device, explained.
    expect(removed_reason(0).empty(), "S_OK is not a loss");
    expect(removed_reason(0x887A0006).find("stopped responding") != std::string::npos, "hung");
    expect(removed_reason(0x887A0001).find("bug") != std::string::npos, "invalid call is the game's bug");
    expect(removed_reason(0x80004005).find("0x80004005") != std::string::npos, "other reasons by number");
    expect(removed_message(0x887A0007, 0x1002).find("amd.com") != std::string::npos, "the message names the driver's source");
    std::printf("gpu requirements: %s\n", failures ? "FAILED" : "passed");
    return failures ? 1 : 0;
}
