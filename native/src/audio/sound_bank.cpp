#include "audio/sound_bank.hpp"

#define DR_MP3_IMPLEMENTATION
#define DR_MP3_NO_STDIO
#include "dr_mp3.h"

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace audio {

static bool read_file(const std::string& path, std::string& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::ostringstream s;
    s << f.rdbuf();
    out = s.str();
    return true;
}

std::vector<float> Bank::decode_mp3(const std::string& path, std::string* why) {
    std::string bytes;
    if (!read_file(path, bytes)) {
        if (why) *why = "cannot read " + path;
        return {};
    }
    drmp3_config cfg{};
    drmp3_uint64 frames = 0;
    float* p = drmp3_open_memory_and_read_pcm_frames_f32(bytes.data(), bytes.size(), &cfg, &frames, nullptr);
    if (!p || frames == 0 || cfg.channels == 0) {
        if (p) drmp3_free(p, nullptr);
        if (why) *why = "cannot decode " + path;
        return {};
    }
    if (cfg.sampleRate != drmp3_uint32(RATE)) {
        drmp3_free(p, nullptr);
        if (why) *why = path + ": not 44.1 kHz";
        return {};
    }
    std::vector<float> out(static_cast<size_t>(frames));
    const size_t ch = cfg.channels;
    for (size_t i = 0; i < out.size(); ++i) {
        float s = 0;
        for (size_t c = 0; c < ch; ++c) s += p[i * ch + c];
        out[i] = s / float(ch);
    }
    drmp3_free(p, nullptr);
    return out;
}

std::vector<Bank::Entry> Bank::parse_manifest(const std::string& js) {
    // A small reader for the manifest's one shape: an object of objects, each maybe with "loop": [a, b].
    std::vector<Entry> out;
    size_t i = 0;
    auto skip = [&] { while (i < js.size() && std::isspace(static_cast<unsigned char>(js[i]))) ++i; };
    auto str = [&](std::string& s) -> bool {
        skip();
        if (i >= js.size() || js[i] != '"') return false;
        const size_t e = js.find('"', i + 1);
        if (e == std::string::npos) return false;
        s = js.substr(i + 1, e - i - 1);
        i = e + 1;
        return true;
    };
    auto num = [&](double& v) -> bool {
        skip();
        char* end = nullptr;
        v = std::strtod(js.c_str() + i, &end);
        if (end == js.c_str() + i) return false;
        i = size_t(end - js.c_str());
        return true;
    };
    auto expect = [&](char c) -> bool { skip(); if (i < js.size() && js[i] == c) { ++i; return true; } return false; };
    if (!expect('{')) return {};
    while (true) {
        Entry e;
        if (!str(e.name)) break;
        if (!expect(':') || !expect('{')) return {};
        int depth = 1;
        while (depth > 0 && i < js.size()) {
            std::string key;
            skip();
            if (js[i] == '}') { ++i; --depth; break; }
            if (js[i] == ',') { ++i; continue; }
            if (!str(key) || !expect(':')) return {};
            if (key == "loop") {
                if (!expect('[') || !num(e.a) || !expect(',') || !num(e.b) || !expect(']')) return {};
                e.has_loop = true;
            } else {
                // Skip any other value (a number or string).
                skip();
                if (i < js.size() && js[i] == '"') { std::string tmp; str(tmp); }
                else { double tmp; num(tmp); }
            }
        }
        out.push_back(e);
        if (!expect(',')) break;
    }
    return out;
}

Bank Bank::load(const std::string& dir) {
    Bank b;
    std::string man;
    const std::string base = dir.empty() || dir.back() == '/' || dir.back() == '\\' ? dir : dir + "/";
    if (!read_file(base + "sounds.json", man)) {
        b.error = "cannot read " + base + "sounds.json";
        return b;
    }
    for (const auto& e : parse_manifest(man)) {
        std::string why;
        auto pcm = decode_mp3(base + e.name + ".mp3", &why);
        if (pcm.empty()) {
            if (b.error.empty()) b.error = why;
            continue;
        }
        Sound s;
        s.name = e.name;
        s.pcm = std::move(pcm);
        s.has_loop = e.has_loop;
        s.loop_a = e.a;
        s.loop_b = e.b;
        b.sounds_.push_back(std::move(s));
    }
    if (b.sounds_.empty() && b.error.empty()) b.error = "no sounds in " + base + "sounds.json";
    return b;
}

int Bank::find(const std::string& name) const {
    for (size_t i = 0; i < sounds_.size(); ++i)
        if (sounds_[i].name == name) return int(i);
    return -1;
}

}  // namespace audio
