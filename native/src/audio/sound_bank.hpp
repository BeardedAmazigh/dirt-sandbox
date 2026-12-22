// The recordings (public/sounds: mono MP3s at 44.1 kHz, all CC0, credited in CREDITS.txt), decoded once into
// floats, with the loop points sounds.json gives (the browser's Bank in audio.ts).
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace audio {

constexpr double RATE = 44100;  // the recordings' and the mixer's sample rate

struct Sound {
    std::string name;
    std::vector<float> pcm;   // mono samples at RATE
    double loop_a = 0, loop_b = 0;  // loop points (s); loop_b = 0: the whole recording
    bool has_loop = false;
    double duration() const { return double(pcm.size()) / RATE; }
};

class Bank {
public:
    /// Loads sounds.json from `dir` and every recording it names (`<name>.mp3`). A recording that fails to
    /// decode is left out (the game plays on without it); `error` says what went wrong first.
    static Bank load(const std::string& dir);

    /// The sound's index, or -1.
    int find(const std::string& name) const;
    const Sound& at(int i) const { return sounds_[size_t(i)]; }
    size_t size() const { return sounds_.size(); }
    bool empty() const { return sounds_.empty(); }
    std::string error;

    /// Decodes one MP3 (any rate or channel count is mixed down to mono and must be RATE). Empty on failure.
    static std::vector<float> decode_mp3(const std::string& path, std::string* why = nullptr);
    /// sounds.json: {"name": {"loop": [a, b]}, ...}, in file order.
    struct Entry { std::string name; bool has_loop = false; double a = 0, b = 0; };
    static std::vector<Entry> parse_manifest(const std::string& json);

private:
    std::vector<Sound> sounds_;
};

}  // namespace audio
