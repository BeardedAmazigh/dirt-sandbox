// The tyre and track prints in the machine tests: the values reference/traces_ref.ts writes (per kind: count,
// next, check, and hashes of the positions, texture coordinates, birth times, ground and where), as native has them.
#pragma once

#include "machines/traces.hpp"

#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace traces_check {

inline uint32_t hash(const std::vector<float>& a) {
    uint32_t h = 0x811c9dc5u;
    for (const float f : a) {
        uint32_t u;
        static_assert(sizeof u == sizeof f);
        std::memcpy(&u, &f, sizeof u);
        h ^= u;
        h *= 0x01000193u;
    }
    return h;
}

inline std::vector<std::pair<std::string, double>> values(const machines::Traces& t) {
    std::vector<std::pair<std::string, double>> out;
    const char* kinds[2] = {"tyre", "track"};
    for (size_t k = 0; k < 2; ++k) {
        const auto& s = t.strips[k];
        const std::string n = std::string("prints ") + kinds[k] + " ";
        out.push_back({n + "count", s.count});
        out.push_back({n + "next", s.next});
        out.push_back({n + "check", s.check});
        out.push_back({n + "positions hash", hash(s.pos)});
        out.push_back({n + "uv hash", hash(s.uv)});
        out.push_back({n + "born hash", hash(s.born)});
        out.push_back({n + "ground hash", hash(s.ground)});
        out.push_back({n + "where hash", hash(s.where)});
    }
    return out;
}

/// The tread textures' texels: per kind, hashes of the colour and normal maps' bytes (each byte as one value).
inline std::vector<std::pair<std::string, double>> treads() {
    std::vector<std::pair<std::string, double>> out;
    const auto bytes = [](const std::vector<uint8_t>& b) {
        uint32_t h = 0x811c9dc5u;
        for (const uint8_t v : b) { h ^= v; h *= 0x01000193u; }
        return double(h);
    };
    for (const auto kind : {machines::TraceKind::Tyre, machines::TraceKind::Track}) {
        const auto t = machines::tread_texels(kind);
        const std::string n = kind == machines::TraceKind::Tyre ? "tyre tread " : "track tread ";
        out.push_back({n + "colour hash", bytes(t.colour)});
        out.push_back({n + "normal hash", bytes(t.normal)});
    }
    return out;
}

}  // namespace traces_check
