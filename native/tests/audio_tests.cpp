// The sound (src/audio): every recording decodes with its loop points, and the mixer, driven like a busy site
// for several seconds, makes sound that is finite and never clips, places it on the right side, falls silent
// when muted or paused, and keeps its one-shots bounded.
#include "audio/sound_system.hpp"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

static int fails = 0;
#define CHECK(c)                                                    \
    do {                                                            \
        if (!(c)) {                                                 \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
            ++fails;                                                \
        }                                                           \
    } while (0)

using namespace audio;

static const char* NAMES[] = {"excavator", "loader", "backhoe", "dozer BZ-24", "dozer CZ-7", "grader", "truck", "hauler",
                              "crane TC-16", "crane MC-60", "recovery", "transporter", "car", "wagon", "walker"};

struct Energy { double l = 0, r = 0; };

static Energy render(SoundSystem& s, double seconds, std::vector<float>& buf) {
    Energy e;
    const size_t n = size_t(seconds * RATE);
    buf.resize(2 * n);
    s.render(buf.data(), n);
    for (size_t i = 0; i < n; ++i) { e.l += double(buf[2 * i]) * buf[2 * i]; e.r += double(buf[2 * i + 1]) * buf[2 * i + 1]; }
    return e;
}

int main(int argc, char** argv) {
    const std::string dir = argc > 1 ? argv[1] : "../public/sounds";
    {
        const auto m = Bank::parse_manifest(R"({"a": {"loop": [0.05, 8.05]}, "b": {}, "c": {"loop": [1, 2.5], "x": 3}})");
        CHECK(m.size() == 3);
        if (m.size() == 3) {
            CHECK(m[0].name == "a" && m[0].has_loop && m[0].a == 0.05 && m[0].b == 8.05);
            CHECK(m[1].name == "b" && !m[1].has_loop);
            CHECK(m[2].name == "c" && m[2].has_loop && m[2].b == 2.5);
        }
    }
    auto bank = std::make_shared<Bank>(Bank::load(dir));
    std::printf("sounds: %zu loaded%s%s\n", bank->size(), bank->error.empty() ? "" : ", first error: ", bank->error.c_str());
    CHECK(bank->size() == 36);
    CHECK(bank->error.empty());
    for (size_t i = 0; i < bank->size(); ++i) {
        const auto& s = bank->at(int(i));
        CHECK(s.pcm.size() > 1000);
        if (s.has_loop) CHECK(s.loop_b > s.loop_a && s.loop_b <= s.duration() + 1e-6);
        float pk = 0;
        for (float x : s.pcm) pk = std::max(pk, std::fabs(x));
        CHECK(pk > 0.01f && pk <= 1.01f);
    }
    for (const char* n : {"idle", "idle_deep", "work", "truck_idle", "hyd", "dig", "pour", "river", "meadow", "clank5", "scoop6", "stone3", "splash2"})
        CHECK(bank->find(n) >= 0);

    std::vector<float> buf;
    // A busy site: every machine, the excavator driven hard and biting, the truck backing up and tipping, the
    // walker stepping, grains pouring and landing, splashes, the river near.
    {
        std::vector<Voice> voices;
        for (const char* n : NAMES) voices.push_back(voice_of(n));
        CHECK(voices[0].tracks && voices[6].truck && voices[14].legs && voices[8].wheels && voices[8].base == 45);
        SoundSystem s(bank, voices, 7);
        std::vector<MachineState> ms(voices.size());
        for (size_t i = 0; i < ms.size(); ++i) ms[i].pos = {double(i) * 6 - 40, 0, 10};
        std::vector<float> P, V;
        for (int i = 0; i < 300; ++i) {
            P.insert(P.end(), {float(i % 10) * 0.1f, 0.1f, 5.0f});
            V.insert(V.end(), {0.0f, -2.0f, 0.0f});
        }
        size_t most_shots = 0;
        for (int k = 0; k < 6 * 60; ++k) {
            const double t = k / 60.0;
            auto& ex = ms[0];
            ex.active = true;
            ex.boom = std::sin(t * 2); ex.stick = 1; ex.throttle = 0.5; ex.swing = 0.3;
            ex.cutting = std::fmod(t, 2.0) < 1.2;
            ex.relief = std::fmod(t, 3.0) < 0.5 ? 0.1 : 0;
            ex.belts = {1.2, -0.8};
            ex.shoe_pitch = 0.3;
            auto& tr = ms[6];
            tr.vel = {0, 0, -1.5}; tr.fwd = {0, 0, 1}; tr.tip_vel = 0.2;
            auto& wk = ms[14];
            wk.feet_planted = {uint8_t((k / 20) % 2), uint8_t((k / 20 + 1) % 2), 1, 0};
            auto& car = ms[12];
            car.vel = {t < 4 ? 5.0 : 0.0, 0, 0};
            std::vector<Splash> sp;
            if (k % 30 == 0) sp.push_back({2, 0, 3, 0.3});
            Frame f;
            f.dt = 1 / 60.0;
            f.listener = {0, 4, 20};
            f.forward = {0, -0.2, -1};
            f.machines = ms;
            f.grains = uint32_t(P.size() / 3);
            f.positions = P.data();
            f.velocities = V.data();
            f.ground_at = [](double, double) { return 0.0; };
            f.water_near = 8;
            f.splashes = sp;
            s.update(f);
            render(s, 1 / 60.0, buf);
            most_shots = std::max(most_shots, s.shots());
        }
        std::printf("busy site: peak %.3f, most one-shots %zu\n", double(s.peak()), most_shots);
        CHECK(!s.bad());
        CHECK(s.peak() > 0.05f && s.peak() <= 1.0f);
        CHECK(most_shots > 0 && most_shots <= 96);
        // Muted, it falls silent within a fraction of a second; unmuted, it comes back.
        const Energy loud = render(s, 0.2, buf);
        s.set_muted(true);
        render(s, 0.5, buf);
        Energy e = render(s, 0.2, buf);
        CHECK(e.l + e.r < 1e-6 * (loud.l + loud.r));
        s.set_muted(false);
        render(s, 0.5, buf);
        e = render(s, 0.2, buf);
        CHECK(e.l + e.r > 1e-3);
        s.set_paused(true);
        render(s, 0.5, buf);
        e = render(s, 0.2, buf);
        CHECK(e.l + e.r < 1e-6 * (loud.l + loud.r));
    }
    // One machine to the listener's right is louder in the right channel; to the left, in the left.
    for (int side : {1, -1}) {
        SoundSystem s(bank, {voice_of("excavator")}, 3);
        std::vector<MachineState> ms(1);
        ms[0].pos = {double(side) * 15, 0, 0};
        Frame f;
        f.dt = 1 / 60.0;
        f.listener = {0, 1.5, 0};
        f.forward = {0, 0, -1};
        f.machines = ms;
        f.water_near = 1e9;
        s.set_volumes(1, 1, 0);
        for (int k = 0; k < 30; ++k) { s.update(f); render(s, 1 / 60.0, buf); }
        const Energy e = render(s, 0.5, buf);
        std::printf("side %+d: L %.4f R %.4f\n", side, e.l, e.r);
        CHECK(side > 0 ? e.r > 4 * e.l : e.l > 4 * e.r);
    }
    // Grains breaking the water's surface make splashes (at most 24 a frame).
    {
        std::vector<float> P, V;
        for (int i = 0; i < 2000; ++i) { P.insert(P.end(), {0, 1.0f, 0}); V.insert(V.end(), {0, -3.0f, 0}); }
        std::mt19937 rng(1);
        std::vector<Splash> out;
        grain_splashes(2000, P.data(), V.data(), [](double, double) { return 1.05; }, rng, out);
        CHECK(!out.empty() && out.size() <= 24);
        out.clear();
        grain_splashes(2000, P.data(), V.data(), [](double, double) { return -INFINITY; }, rng, out);
        CHECK(out.empty());
    }
    std::printf(fails ? "audio: %d FAILED\n" : "audio: ok\n", fails);
    return fails ? 1 : 0;
}
