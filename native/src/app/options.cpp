#include "app/options.hpp"

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <string_view>

namespace app {

static bool to_u32(std::string_view s, uint32_t& out) {
    auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && p == s.data() + s.size();
}

const char* usage() {
    return "dirt_native [--warp] [--debug] [--no-vsync] [--size W H] [--cpu-grains] [--diag [--grains N]] [--smoke FRAMES] [--report FILE] [--warmup FRAMES] [--trace FILE.csv] [--look X Z] [--drive] [--garage]";
}

std::optional<Options> parse(int argc, char** argv, std::string& error) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        std::string_view a = argv[i];
        auto next = [&](uint32_t& v) {
            if (i + 1 >= argc || !to_u32(argv[i + 1], v)) return false;
            ++i;
            return true;
        };
        bool ok = true;
        if (a == "--warp") o.warp = true;
        else if (a == "--debug") o.debug = true;
        else if (a == "--no-vsync") o.vsync = false;
        else if (a == "--diag") o.diag = true;
        else if (a == "--cpu-grains") o.cpu_grains = true;
        else if (a == "--drive") o.drive = true;
        else if (a == "--garage") o.garage = true;
        else if (a == "--size") ok = next(o.width) && next(o.height) && o.width > 0 && o.height > 0;
        else if (a == "--grains") ok = next(o.grains) && o.grains <= 200000;
        else if (a == "--smoke") ok = next(o.smoke_frames) && o.smoke_frames > 0;
        else if (a == "--warmup") ok = next(o.warmup);
        else if (a == "--look") {
            auto num = [&](double& v) {
                if (i + 1 >= argc) return false;
                char* end = nullptr;
                v = std::strtod(argv[i + 1], &end);
                if (end == argv[i + 1] || *end || !std::isfinite(v) || std::abs(v) > 1000) return false;
                ++i;
                return true;
            };
            double x = 0, z = 0;
            ok = num(x) && num(z);
            if (ok) o.look = std::pair{x, z};
        }
        else if (a == "--report" || a == "--trace") {
            ok = i + 1 < argc;
            if (ok) (a == "--report" ? o.report : o.trace) = argv[++i];
        } else ok = false;
        if (!ok) {
            error = "bad argument: " + std::string(a) + "\nusage: " + usage();
            return std::nullopt;
        }
    }
    return o;
}

}  // namespace app
