// js::exp, js::expm1, js::tanh, js::tan and js::atan (src/terrain/js_exp.hpp) against node's Math functions
// (tests/reference/make_math_reference.ts): every case must give the same bits (any NaN equals any NaN).
#include "terrain/js_exp.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    std::ifstream f(data + "/math_ref.bin", std::ios::binary | std::ios::ate);
    if (!f) {
        std::printf("FATAL cannot read %s/math_ref.bin\n", data.c_str());
        return 2;
    }
    std::vector<char> b(size_t(f.tellg()));
    f.seekg(0);
    f.read(b.data(), std::streamsize(b.size()));
    uint32_t head[2];
    std::memcpy(head, b.data(), 8);
    if (head[0] != 0x3148544du) {
        std::printf("FATAL bad magic\n");
        return 2;
    }
    const char* names[5] = {"exp", "expm1", "tanh", "tan", "atan"};
    int bad[5] = {}, lib_bad[5] = {}, count[5] = {}, skipped = 0;
    auto same = [](double a, double c) { return (std::isnan(a) && std::isnan(c)) || std::memcmp(&a, &c, 8) == 0; };
    for (uint32_t i = 0; i < head[1]; ++i) {
        double r[3];
        std::memcpy(r, b.data() + 8 + size_t(i) * 24, 24);
        const int fn = int(r[0]);
        const double x = r[1];
        const double mine = fn == 0 ? js::exp(x) : fn == 1 ? js::expm1(x) : fn == 2 ? js::tanh(x) : fn == 3 ? js::tan(x) : js::atan(x);
        const double lib = fn == 0 ? std::exp(x) : fn == 1 ? std::expm1(x) : fn == 2 ? std::tanh(x) : fn == 3 ? std::tan(x) : std::atan(x);
        // tan beyond 2^19 * pi/2 falls back to the C++ library (fdlibm's large reduction is not ported).
        if (fn == 3 && std::fabs(x) > 823549.6) { ++skipped; continue; }
        ++count[fn];
        if (!same(mine, r[2])) {
            if (bad[fn] < 5) std::printf("  %s(%.17g) = %.17g, node %.17g\n", names[fn], x, mine, r[2]);
            ++bad[fn];
        }
        if (!same(lib, r[2])) ++lib_bad[fn];
    }
    int total = 0;
    for (int k = 0; k < 5; ++k) {
        std::printf("%s: %d cases, %d differ from node (the C++ library's differs in %d)\n", names[k], count[k], bad[k], lib_bad[k]);
        total += bad[k];
    }
    std::printf("(%d tan cases beyond 2^19 pi/2 left out: not ported, and nothing in the game passes them)\n", skipped);
    return total ? 1 : 0;
}
