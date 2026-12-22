// js::pow (src/terrain/js_pow.hpp) against node's Math.pow (tests/reference/make_pow_reference.ts): every
// case must give the same bits (any NaN counts as equal to any NaN).
#include "terrain/js_pow.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    const std::string data = argc > 1 ? argv[1] : "tests/data";
    std::ifstream f(data + "/pow_ref.bin", std::ios::binary | std::ios::ate);
    if (!f) {
        std::printf("FATAL cannot read %s/pow_ref.bin\n", data.c_str());
        return 2;
    }
    std::vector<char> b(size_t(f.tellg()));
    f.seekg(0);
    f.read(b.data(), std::streamsize(b.size()));
    uint32_t head[2];
    std::memcpy(head, b.data(), 8);
    if (head[0] != 0x31574f50u) {
        std::printf("FATAL bad magic\n");
        return 2;
    }
    int bad = 0, std_bad = 0;
    for (uint32_t i = 0; i < head[1]; ++i) {
        double r[3];
        std::memcpy(r, b.data() + 8 + size_t(i) * 24, 24);
        const double mine = js::pow(r[0], r[1]), lib = std::pow(r[0], r[1]);
        auto same = [](double a, double c) { return (std::isnan(a) && std::isnan(c)) || std::memcmp(&a, &c, 8) == 0; };
        if (!same(mine, r[2])) {
            if (bad < 10) std::printf("  pow(%.17g, %.17g) = %.17g, node %.17g\n", r[0], r[1], mine, r[2]);
            ++bad;
        }
        if (!same(lib, r[2])) ++std_bad;
    }
    std::printf("pow: %u cases, %d differ from node (the C++ library's pow differs in %d)\n", head[1], bad, std_bad);
    return bad ? 1 : 0;
}
