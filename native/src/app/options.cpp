#include "app/options.hpp"
#include "app/quality.hpp"

#include <algorithm>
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
    return "dirt_native [--warp] [--browser-map] [--debug] [--no-vsync] [--size W H] [--fullscreen | --windowed] [--cpu-grains] [--diag [--grains N]] [--smoke FRAMES] [--report FILE] [--warmup FRAMES] [--trace FILE.csv] [--look X Z [--look-dist D]] [--drive] [--garage] [--map] [--mission] [--load FILE] [--save-load FILE] [--host [CODE]] [--fleet NAME=N,...] [--room] [--join CODE] [--relay URL] [--name NAME] [--graphics auto|low|medium|high] [--ui-scale S] [--adapter N] [--gpu-info FILE] [--bench all|NAME,NAME...] [--bench-scale S] [--bench-out FILE]";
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
        else if (a == "--browser-map") o.browser_map = true;
        else if (a == "--map") o.map_open = true;
        else if (a == "--mission") o.mission = true;
        else if (a == "--debug") o.debug = true;
        else if (a == "--no-vsync") o.vsync = false;
        else if (a == "--fullscreen") o.fullscreen = true;
        else if (a == "--windowed") o.windowed = true;
        else if (a == "--diag") o.diag = true;
        else if (a == "--cpu-grains") o.cpu_grains = true;
        else if (a == "--drive") o.drive = true;
        else if (a == "--machine") {
            ok = i + 1 < argc;
            if (ok) o.machine = argv[++i];
        }
        else if (a == "--sorting") o.sorting = true;
        else if (a == "--garage") o.garage = true;
        else if (a == "--room") o.room = true;
        else if (a == "--fleet") {
            ok = i + 1 < argc;
            machines::Counts c{};
            for (std::string_view list = ok ? argv[++i] : ""; ok && !list.empty();) {
                const auto one = list.substr(0, list.find(','));
                list.remove_prefix(std::min(list.size(), one.size() + 1));
                const auto eq = one.find('=');
                const int k = machines::type_of(one.substr(0, eq));
                uint32_t n = 1;
                ok = k >= 0 && (eq == one.npos || to_u32(one.substr(eq + 1), n)) && n <= uint32_t(machines::MOST_OF_TYPE);
                if (ok) c[size_t(k)] = uint8_t(n);
            }
            ok = ok && machines::fits(c);
            if (ok) o.fleet = c;
        }
        else if (a == "--size") ok = next(o.width) && next(o.height) && o.width > 0 && o.height > 0;
        else if (a == "--grains") ok = next(o.grains) && o.grains <= 200000;
        else if (a == "--smoke") ok = next(o.smoke_frames) && o.smoke_frames > 0;
        else if (a == "--warmup") ok = next(o.warmup);
        else if (a == "--look-from" && i + 2 < argc) {  // the camera's bearing and height angle, degrees
            o.look_yaw = std::strtod(argv[++i], nullptr);
            o.look_pitch = std::strtod(argv[++i], nullptr);
            ok = std::isfinite(*o.look_yaw) && *o.look_pitch >= 3 && *o.look_pitch <= 77;
        }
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
        else if (a == "--fell" && i + 1 < argc) {
            o.fell = std::strtod(argv[++i], nullptr);
            ok = o.fell > 0 && o.fell <= 100;
        }
        else if (a == "--look-dist") {
            ok = i + 1 < argc;
            if (ok) {
                char* end = nullptr;
                o.look_dist = std::strtod(argv[i + 1], &end);
                ok = end != argv[i + 1] && !*end && o.look_dist >= 5 && o.look_dist <= 400;
                ++i;
            }
        }
        else if (a == "--host") {
            o.host = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') o.host_code = argv[++i];
        } else if (a == "--join" || a == "--relay" || a == "--name") {
            ok = i + 1 < argc;
            if (ok) (a == "--join" ? o.join : a == "--relay" ? o.relay : o.name) = argv[++i];
        }
        else if (a == "--load" || a == "--save-load") {
            ok = i + 1 < argc;
            if (ok) (a == "--load" ? o.load : o.save_load) = argv[++i];
        }
        else if (a == "--ui-scale") {
            ok = i + 1 < argc;
            if (ok) {
                char* end = nullptr;
                o.ui_scale = std::strtod(argv[i + 1], &end);
                ok = end != argv[i + 1] && !*end && o.ui_scale >= 0.75 && o.ui_scale <= 2.5;
                ++i;
            }
        } else if (a == "--graphics") {
            ok = i + 1 < argc && quality::valid(argv[i + 1]);
            if (ok) o.graphics = argv[++i];
        } else if (a == "--adapter") {
            uint32_t n = 0;
            ok = next(n) && n < 64;
            if (ok) o.adapter = int(n);
        } else if (a == "--gpu-info") {
            ok = i + 1 < argc;
            if (ok) o.gpu_info = argv[++i];
        }
        else if (a == "--bench") {
            ok = i + 1 < argc;
            if (ok) {
                const std::string list = argv[++i];
                size_t at = 0;
                while (at <= list.size()) {
                    const size_t c = std::min(list.find(',', at), list.size());
                    if (c > at) o.bench.push_back(list.substr(at, c - at));
                    at = c + 1;
                }
                ok = !o.bench.empty();
            }
        } else if (a == "--bench-scale") {
            ok = i + 1 < argc;
            if (ok) {
                char* end = nullptr;
                o.bench_scale = std::strtod(argv[i + 1], &end);
                ok = end != argv[i + 1] && !*end && o.bench_scale > 0 && o.bench_scale <= 1;
                ++i;
            }
        } else if (a == "--bench-out") {
            ok = i + 1 < argc;
            if (ok) o.bench_out = argv[++i];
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
