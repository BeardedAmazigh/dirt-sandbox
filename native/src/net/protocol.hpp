// The game's messages over the relay (docs/NATIVE_MULTIPLAYER.md). Every message is [kind u8][peer u8][body]:
// kind 0 is the relay's own (JSON), the rest are the game's, below. Bodies are little-endian binary.
#pragma once

#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace net {

/// Bumped whenever a message changes: a guest on another version is told to update.
constexpr uint8_t kVersion = 11;  // 2: the chain trencher joined the machines; 3: the heavy excavator; 4: the heavy bulldozer, the score board; 5: the hangar, the two older bulldozers gone; 6: the rock breaker, hard rock; 7: rock across the canal; 8: the loose things, rocks and trees shared, several machines of a type; 9: the rock handler; 10: the walker on four tracks; 11: the room's host chooses the vehicles
constexpr uint8_t kAll = 255;
constexpr uint8_t kNobody = 255;

enum Kind : uint8_t {
    relay = 0,      // the relay's own: JSON (welcome, join, leave, full, closed, error)
    hello = 1,      // guest -> host: version, map, name, whether its world is as new, how many of each vehicle it has
    game = 2,       // host -> guest: version, map (highland), who drives what, players' names
    select = 3,     // guest -> host: the machine it wants (kNobody: none)
    controls = 4,   // guest -> host: its machine's controls, gear and cruise
    poses = 5,      // host -> all: the machines' poses (machine_sync.hpp), after the host's time (ms)
    blocks = 6,     // host -> all: changed ground blocks (terrain_sync.hpp)
    telemetry = 7,  // host -> all: each machine's speed, load and earth moved (the HUD)
    mission = 8,    // host -> all: the mission's state and messages
    reset = 9,      // guest -> host: reset its machine (R)
    refused = 10,   // host -> guest: why it cannot play (another version)
    score = 11,     // host -> all: the earth each player has moved
    scene = 12,     // host -> all: the loose things, boulders, rocks and trees (scene_sync.hpp)
    fleet = 13,     // host -> guest: how many of each vehicle the room has: make the world again with those, and come back
};

class Writer {
public:
    std::vector<uint8_t> out;
    void u8(uint8_t v) { out.push_back(v); }
    void u16(uint16_t v) { u8(uint8_t(v)); u8(uint8_t(v >> 8)); }
    void u32(uint32_t v) { u16(uint16_t(v)); u16(uint16_t(v >> 16)); }
    void i16(int16_t v) { u16(uint16_t(v)); }
    void f32(float v) { u32(std::bit_cast<uint32_t>(v)); }
    void f64(double v) {
        const uint64_t b = std::bit_cast<uint64_t>(v);
        u32(uint32_t(b));
        u32(uint32_t(b >> 32));
    }
    void str(std::string_view s) {
        const size_t n = std::min<size_t>(s.size(), 255);
        u8(uint8_t(n));
        out.insert(out.end(), s.begin(), s.begin() + long(n));
    }
    /// Unsigned LEB128.
    void var(uint32_t v) {
        while (v >= 0x80) { u8(uint8_t(v | 0x80)); v >>= 7; }
        u8(uint8_t(v));
    }
    /// Signed, zigzag then LEB128 (small magnitudes take one byte).
    void svar(int32_t v) { var((uint32_t(v) << 1) ^ uint32_t(v >> 31)); }
    size_t size() const { return out.size(); }
};

class Reader {
public:
    explicit Reader(std::span<const uint8_t> d) : d_(d) {}
    bool ok() const { return ok_; }
    bool done() const { return p_ >= d_.size(); }
    uint8_t u8() {
        if (p_ >= d_.size()) { ok_ = false; return 0; }
        return d_[p_++];
    }
    uint16_t u16() { const uint16_t a = u8(); return uint16_t(a | uint16_t(u8()) << 8); }
    uint32_t u32() { const uint32_t a = u16(); return a | uint32_t(u16()) << 16; }
    int16_t i16() { return int16_t(u16()); }
    float f32() { return std::bit_cast<float>(u32()); }
    double f64() {
        const uint64_t a = u32();
        return std::bit_cast<double>(a | uint64_t(u32()) << 32);
    }
    std::span<const uint8_t> bytes(size_t n) {
        if (n > d_.size() - std::min(p_, d_.size())) { ok_ = false; return {}; }
        const auto s = d_.subspan(p_, n);
        p_ += n;
        return s;
    }
    std::string str() {
        const size_t n = u8();
        if (p_ + n > d_.size()) { ok_ = false; return {}; }
        std::string s(reinterpret_cast<const char*>(d_.data() + p_), n);
        p_ += n;
        return s;
    }
    uint32_t var() {
        uint32_t v = 0;
        for (int shift = 0; shift < 35; shift += 7) {
            const uint8_t b = u8();
            v |= uint32_t(b & 0x7f) << shift;
            if (!(b & 0x80)) return v;
        }
        ok_ = false;
        return 0;
    }
    int32_t svar() { const uint32_t z = var(); return int32_t(z >> 1) ^ -int32_t(z & 1); }

private:
    std::span<const uint8_t> d_;
    size_t p_ = 0;
    bool ok_ = true;
};

/// A control stick (-1..1) in one byte.
inline uint8_t stick(double v) { return uint8_t(int8_t(std::lround(std::fmax(-1.0, std::fmin(1.0, v)) * 127))); }
inline double unstick(uint8_t b) { return double(int8_t(b)) / 127.0; }

}  // namespace net
