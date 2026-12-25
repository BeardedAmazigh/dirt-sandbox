#include "audio/sound_system.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace audio {

namespace {

constexpr double PI = std::numbers::pi;
constexpr double MASTER = 0.9;
constexpr size_t MAX_SHOTS = 96;  // one-shots playing at once at most (the browser has no cap; a busy site stays well under)
constexpr int BLOCK = 256;        // samples mixed at a time
constexpr int COEF_EVERY = 32;    // samples between a biquad's coefficient updates

double firing(const std::string& name) {
    // FIRING: the firing rate of each engine recording (measured from its spectrum).
    if (name == "idle") return 42.7;
    if (name == "idle_deep") return 28.3;
    if (name == "truck_idle") return 42.7;
    return 79.2;  // work
}

double smoothstep(double a, double b, double x) {
    const double t = std::clamp((x - a) / (b - a), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

/// An AudioParam driven by setTargetAtTime: a one-pole approach to the target, per sample.
struct Param {
    float v = 0, target = 0, k = 1;
    void set(double t, double tc) {
        target = float(t);
        k = tc <= 0 ? 1.0f : float(1 - std::exp(-1 / (RATE * tc)));
    }
    void jump(double x) { v = target = float(x); }
    float step() { v += (target - v) * k; return v; }
    /// Steps n samples at once (for a silent node that only has to keep its time).
    void skip(int n) {
        if (v == target) return;
        v = target + (v - target) * std::pow(1 - k, float(n));
        if (std::fabs(v - target) < 1e-7f) v = target;
    }
    bool quiet() const { return std::fabs(v) < 1e-5f && std::fabs(target) < 1e-5f; }
};

/// A looping AudioBufferSourceNode with its gain (the browser's Loop).
struct Loop {
    const Sound* s = nullptr;
    double pos = 0, a = 0, b = 0;  // samples
    Param gain, rate;
    void start(const Sound* snd, double offset01) {
        s = snd;
        rate.jump(1);
        if (!s || s->pcm.size() < 2) { s = nullptr; return; }
        const double n = double(s->pcm.size() - 1);
        a = s->has_loop ? std::clamp(s->loop_a * RATE, 0.0, n - 1) : 0;
        b = s->has_loop ? std::clamp(s->loop_b * RATE, a + 1, n) : n;
        pos = a + offset01 * (b - a);
    }
    void set(double level, double r, double tc = 0.06) { gain.set(level, tc); rate.set(r, tc); }
    void add(float* dst, int n) {
        if (!s) return;
        if (gain.quiet()) {
            // Silent: keep its place (at the rate it would play) and nothing else.
            rate.skip(n);
            gain.skip(n);
            pos += double(rate.v) * n;
            if (pos >= b) pos = a + std::fmod(pos - a, b - a);
            return;
        }
        const float* p = s->pcm.data();
        for (int i = 0; i < n; ++i) {
            const float g = gain.step(), r = rate.step();
            const size_t k = size_t(pos);
            const float f = float(pos - double(k));
            const size_t k1 = double(k + 1) >= b ? size_t(a) : k + 1;
            dst[i] += g * (p[k] + (p[k1] - p[k]) * f);
            pos += r;
            if (pos >= b) pos -= (b - a);
        }
    }
};

/// A BiquadFilterNode (lowpass or lowshelf), coefficients from the Audio EQ Cookbook as Web Audio has them.
struct Biquad {
    enum Type { LOWPASS, LOWSHELF } type = LOWPASS;
    double q_db = 1;  // Web Audio's lowpass Q is in dB
    Param freq, gain;
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    int until = 0;
    void init(Type t, double f, double q = 1, double g = 0) {
        type = t; q_db = q;
        freq.jump(f); gain.jump(g);
        coeffs();
    }
    void coeffs() {
        const double w0 = 2 * PI * std::clamp(double(freq.v), 10.0, RATE * 0.5 - 10) / RATE;
        const double cw = std::cos(w0), sw = std::sin(w0);
        double B0, B1, B2, A0, A1, A2;
        if (type == LOWPASS) {
            const double q = std::pow(10.0, q_db / 20), alpha = sw / (2 * q);
            B0 = (1 - cw) / 2; B1 = 1 - cw; B2 = B0;
            A0 = 1 + alpha; A1 = -2 * cw; A2 = 1 - alpha;
        } else {
            const double A = std::pow(10.0, double(gain.v) / 40), alpha = sw / 2 * std::sqrt(2.0), sa = 2 * std::sqrt(A) * alpha;
            B0 = A * ((A + 1) - (A - 1) * cw + sa);
            B1 = 2 * A * ((A - 1) - (A + 1) * cw);
            B2 = A * ((A + 1) - (A - 1) * cw - sa);
            A0 = (A + 1) + (A - 1) * cw + sa;
            A1 = -2 * ((A - 1) + (A + 1) * cw);
            A2 = (A + 1) + (A - 1) * cw - sa;
        }
        b0 = float(B0 / A0); b1 = float(B1 / A0); b2 = float(B2 / A0); a1 = float(A1 / A0); a2 = float(A2 / A0);
    }
    void process(float* x, int n) {
        for (int i = 0; i < n; ++i) {
            freq.step();
            gain.step();
            if (--until <= 0) { coeffs(); until = COEF_EVERY; }
            const float in = x[i], y = b0 * in + z1;
            z1 = b1 * in - a1 * y + z2;
            z2 = b2 * in - a2 * y;
            x[i] = y;
        }
        // Denormals and blow-ups never linger.
        if (!std::isfinite(z1) || !std::isfinite(z2)) z1 = z2 = 0;
        if (std::fabs(z1) < 1e-20f) z1 = 0;
        if (std::fabs(z2) < 1e-20f) z2 = 0;
    }
};

struct Basis { V3 pos, right{1, 0, 0}, fwd{0, 0, -1}, up{0, 1, 0}; };

V3 sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
V3 norm(V3 a) {
    const double l = std::sqrt(dot(a, a));
    return l > 1e-12 ? V3{a.x / l, a.y / l, a.z / l} : V3{0, 0, 0};
}

/// A PannerNode: 'equalpower' panning, 'inverse' distance (refDistance, rolloffFactor 0.9). Its position
/// moves to where it is placed with a 0.03 s time constant (the browser's place()); here the two channel
/// gains do.
struct Panner {
    double ref = 1;
    V3 at;
    bool placed = false;
    Param gl, gr;
    void gains(const Basis& L, double& l, double& r) const {
        const V3 d = sub(at, L.pos);
        const double dist = std::sqrt(dot(d, d));
        const double att = ref / (ref + 0.9 * (std::max(dist, ref) - ref));
        double az = 0;
        if (dist > 1e-9) {
            const V3 s = norm(d);
            const double up = dot(s, L.up);
            const V3 p = norm(V3{s.x - up * L.up.x, s.y - up * L.up.y, s.z - up * L.up.z});
            if (dot(p, p) > 0) {
                az = 180 * std::acos(std::clamp(dot(p, L.right), -1.0, 1.0)) / PI;
                if (dot(p, L.fwd) < 0) az = 360 - az;
                az = az <= 270 ? 90 - az : 450 - az;
            }
        }
        if (az < -90) az = -180 - az;
        else if (az > 90) az = 180 - az;
        const double x = (az + 90) / 180;
        l = std::cos(x * PI / 2) * att;
        r = std::sin(x * PI / 2) * att;
    }
    void place(const Basis& L, V3 p, bool jump = false) {
        at = p;
        double l, r;
        gains(L, l, r);
        if (!placed || jump) { gl.jump(l); gr.jump(r); placed = true; }
        else { gl.set(l, 0.03); gr.set(r, 0.03); }
    }
    void mix(const float* mono, float* L, float* R, int n) {
        for (int i = 0; i < n; ++i) {
            const float s = mono[i];
            L[i] += s * gl.step();
            R[i] += s * gr.step();
        }
    }
};

/// A DynamicsCompressorNode's settings, with a quadratic soft knee above the threshold, a peak envelope with
/// the attack and release times, Chromium's 6 ms look-ahead (the signal is delayed, the detector is not) and
/// its automatic make-up gain ((1 / gain at 0 dB)^0.6).
struct Compressor {
    static constexpr int AHEAD = int(0.006 * RATE);
    double thr, knee, ratio;
    float att, rel, env = 0, makeup = 0;
    std::array<float, 2 * AHEAD> line{};
    int at = 0;
    Compressor(double t, double k, double r, double attack, double release) : thr(t), knee(k), ratio(r) {
        att = float(1 - std::exp(-1 / (RATE * attack)));
        rel = float(1 - std::exp(-1 / (RATE * release)));
        makeup = float(-0.6 * reduction(0));
    }
    double reduction(double x) const {  // dB of gain change at input level x (dB), <= 0
        if (x <= thr) return 0;
        if (knee > 0 && x < thr + knee) return (1 / ratio - 1) * (x - thr) * (x - thr) / (2 * knee);
        const double top = knee > 0 ? thr + knee * (1 + 1 / ratio) / 2 : thr;
        return top + (x - thr - knee) / ratio - x;
    }
    void process(float* L, float* R, int n) {
        for (int i = 0; i < n; ++i) {
            const float lv = std::max(std::fabs(L[i]), std::fabs(R[i]));
            const float red = lv > 1e-6f ? float(reduction(20 * std::log10(double(lv)))) : 0.0f;
            env += (red - env) * (red < env ? att : rel);
            const float g = std::pow(10.0f, (env + makeup) / 20);
            const float dl = line[size_t(2 * at)], dr = line[size_t(2 * at + 1)];
            line[size_t(2 * at)] = L[i];
            line[size_t(2 * at + 1)] = R[i];
            at = (at + 1) % AHEAD;
            L[i] = dl * g;
            R[i] = dr * g;
        }
    }
};

}  // namespace

Voice voice_of(const std::string& n) {
    // main.ts voiceOf, by the app's machine names.
    if (n == "walker") return {"idle", 36, false, false, true, false, 1.15};
    if (n == "excavator") return {"idle", 43, true, false, false, false, 1};
    if (n == "loader") return {"idle_deep", 34, false, true, false, false, 1.1};
    if (n == "backhoe") return {"idle", 50, false, true, false, false, 0.85};
    if (n == "grader") return {"idle_deep", 31, false, true, false, false, 1};
    if (n == "dozer BZ-24") return {"idle_deep", 30, true, false, false, false, 1.15};
    if (n == "dozer BZ-72") return {"idle_deep", 25, true, false, false, false, 1.25};
    if (n == "dozer CZ-7") return {"idle", 38, true, false, false, false, 0.9};
    if (n == "excavator90") return {"idle_deep", 28, true, false, false, false, 1.2};
    if (n == "breaker") return {"idle", 38, true, false, false, false, 1.1};
    if (n == "rock handler") return {"idle_deep", 32, true, false, false, false, 1.1};
    if (n == "trencher") return {"idle_deep", 33, true, false, false, false, 1.1};
    if (n == "truck") return {"truck_idle", 40, false, false, false, true, 1.05};
    if (n == "hauler") return {"truck_idle", 34, false, false, false, true, 1.15};
    if (n == "crane MC-60") return {"idle_deep", 29, false, true, false, false, 1.1};
    if (n == "recovery") return {"idle_deep", 27, true, false, false, false, 1.2};
    if (n == "transporter") return {"truck_idle", 30, false, false, false, true, 1.25};
    if (n == "car") return {"truck_idle", 58, false, true, false, false, 0.7};
    if (n == "wagon") return {"truck_idle", 50, false, true, false, false, 0.75};
    return {"truck_idle", 45, false, true, false, false, 1};
}

/// A one-shot: into a machine's voice (voice >= 0) or at a point through its own panner.
struct Shot {
    const Sound* s = nullptr;
    double pos = 0;
    float rate = 1, gain = 1;
    bool lowpass = false;
    Biquad lp;
    int voice = -1;
    Panner pan;
    bool done() const { return !s || pos >= double(s->pcm.size() - 1); }
    void add(float* dst, int n) {
        if (!s) return;
        const float* p = s->pcm.data();
        const double end = double(s->pcm.size() - 1);
        int i = 0;
        for (; i < n && pos < end; ++i) {
            const size_t k = size_t(pos);
            const float f = float(pos - double(k));
            dst[i] += gain * (p[k] + (p[k + 1] - p[k]) * f);
            pos += rate;
        }
        if (lowpass) lp.process(dst, i);  // (dst is the shot's own scratch when it is filtered)
    }
};

struct MachineVoice {
    Voice v;
    Panner pan;
    Biquad lug, tone, roll_lp;
    Loop idle, work, hyd, relief, dig, roll, bed, beep;
    bool has_roll = false, has_truck = false;
    double rpm = 0, load = 0, dig_level = 0, next_bite = 0, moved_for = 0, speed_prev = 0;
    bool was_cutting = false;
    std::array<double, 2> clank{0, 0};
    int blows = -1;
    std::vector<int8_t> planted;  // -1: not seen yet
};

struct SoundSystem::Impl {
    std::shared_ptr<const Bank> bank;
    std::mt19937 rng;
    std::vector<MachineVoice> voices;
    std::vector<Shot> shots;
    Loop river, meadow, pour;
    Panner pour_pan;
    double next_land = 0;
    uint32_t falling_prev = 0;
    double clock = 0;  // seconds rendered (ctx.currentTime)
    Basis L;
    Param master, machines, ambience;
    double vol_master = 1, vol_machines = 1, vol_ambience = 1;
    bool muted = false, paused = false;
    Compressor comp{-16, 30, 4, 0.01, 0.25};
    Compressor limit{-3, 0, 20, 0.002, 0.1};
    std::vector<float> bl, br, mono, scratch, eng;

    double rnd() { return std::uniform_real_distribution<double>(0, 1)(rng); }
    int pick(int n) { return std::min(n - 1, int(rnd() * n)); }
    const Sound* sound(const std::string& name) const {
        const int i = bank->find(name);
        return i < 0 ? nullptr : &bank->at(i);
    }

    void apply_volumes() {
        master.set(muted || paused ? 0 : MASTER * vol_master, 0.05);
        machines.set(vol_machines, 0.05);
        ambience.set(vol_ambience, 0.05);
    }

    void shot(const std::string& name, int voice, const Panner* at, double level, double rate, double lowpass) {
        const Sound* s = sound(name);
        if (!s || level <= 0.002 || shots.size() >= MAX_SHOTS) return;
        Shot sh;
        sh.s = s;
        sh.rate = float(rate);
        sh.gain = float(level);
        sh.voice = voice;
        if (lowpass > 0) { sh.lowpass = true; sh.lp.init(Biquad::LOWPASS, lowpass); }
        if (at) sh.pan = *at;
        shots.push_back(sh);
    }
    void shot_at(const std::string& name, V3 p, double level, double rate) {
        Panner pn;
        pn.ref = 4;
        pn.place(L, p, true);
        shot(name, -1, &pn, level, rate, 0);
    }

    void update_voice(int vi, MachineVoice& mv, const MachineState& m, double dt) {
        const Voice& v = mv.v;
        const double t = clock;
        mv.pan.place(L, V3{m.pos.x, m.pos.y + 1.5, m.pos.z});
        const double speed = std::hypot(m.vel.x, m.vel.z);
        const bool active = m.active;
        // Demand on the engine: levers, travel, and the bucket fighting the ground.
        const double hyd = active ? std::max({std::fabs(m.boom), std::fabs(m.stick), std::fabs(m.bucket), std::fabs(m.swing), std::fabs(m.aux1), std::fabs(m.aux2)}) : 0;
        const double drive = active ? std::max(std::fabs(m.throttle), std::fabs(m.steer) * 0.7) : 0;
        const double strain = m.relief > 0 ? 1 : 0;
        const double load_target = std::min(1.0, (m.cutting ? 0.6 : 0) + strain * 0.5 + drive * 0.3);
        mv.load += (load_target - mv.load) * std::min(1.0, dt * 4);
        // Revs: the governor brings them up quickly and lets them fall back slowly; a heavy bite drags them down.
        const double target = active ? std::min(1.0, 0.12 + hyd * 0.65 + drive * 0.6) - mv.load * 0.12 : 0;
        mv.rpm += (target - mv.rpm) * std::min(1.0, dt * (target > mv.rpm ? 2.2 : 1.1));

        const double f = v.base * (1 + 0.85 * mv.rpm) * (1 - mv.load * 0.04);
        const double w = smoothstep(0.12, 0.8, mv.rpm);
        const double lvl = v.level * (active ? 0.5 + 0.9 * mv.rpm : 0.4) * 1.6;
        mv.idle.set(std::cos(w * PI / 2) * lvl, f / firing(v.idle));
        mv.work.set(std::sin(w * PI / 2) * lvl * (0.95 + mv.load * 0.35), f / firing("work"));
        mv.tone.freq.set(2600 + mv.rpm * 7000, 0.08);
        mv.lug.gain.set(mv.load * 7, 0.1);

        // Hydraulics: the pump sings with the flow; the relief valve squeals when nothing moves.
        const double flow = std::max(hyd, active && v.truck ? std::min(1.0, std::fabs(m.tip_vel) * 3) : 0.0);
        mv.hyd.set(flow * (0.4 + 0.3 * mv.rpm) * v.level, 0.85 + 0.2 * mv.rpm + 0.08 * flow, 0.08);
        mv.relief.set(strain * hyd * 0.45, 1.45 + mv.rpm * 0.2, 0.05);

        // Digging: earth grinding past the bucket, a bite as it goes in, and now and then a stone.
        mv.dig_level += ((m.cutting ? 1 : 0) - mv.dig_level) * std::min(1.0, dt * 6);
        mv.dig.set(mv.dig_level * 1.1, 0.9 + rnd() * 0.05, 0.1);
        if (m.cutting && (!mv.was_cutting || t > mv.next_bite)) {
            const bool stone = rnd() < 0.3;
            const std::string name = stone ? "stone" + std::to_string(pick(4)) : "scoop" + std::to_string(pick(7));
            const double level = 1.0 + rnd() * 0.4, rate = 0.85 + rnd() * 0.3;
            shot(name, vi, nullptr, level, rate, 0);
            mv.next_bite = t + 0.5 + rnd() * 0.9;
        }
        mv.was_cutting = m.cutting;
        // The rock breaker: a hard crack with each blow on rock, a dull knock otherwise.
        if (m.blows > mv.blows && mv.blows >= 0) {
            shot("clank" + std::to_string(pick(6)), vi, nullptr, m.on_rock ? 1.3 : 0.7, (m.on_rock ? 1.0 : 0.7) + rnd() * 0.12, m.on_rock ? 6000 : 1800);
            shot(m.on_rock ? "stone" + std::to_string(pick(4)) : "clod", vi, nullptr, 0.9, 0.7 + rnd() * 0.25, 0);
            shot("slam", vi, nullptr, 0.35, 1.15 + rnd() * 0.1, 1500);
        }
        mv.blows = m.blows;

        // Tracks: a shoe clanks each time one rolls over a sprocket.
        if (v.tracks)
            for (int s = 0; s < 2; ++s) {
                const double bs = m.belts[size_t(s)];
                mv.clank[size_t(s)] += (std::fabs(bs) / std::max(1e-3, m.shoe_pitch)) * dt;
                if (mv.clank[size_t(s)] >= 1) {
                    mv.clank[size_t(s)] = std::fmod(mv.clank[size_t(s)], 1.0);
                    const std::string name = "clank" + std::to_string(pick(6));
                    const double rate = 0.55 + rnd() * 0.2 + (s ? 0.05 : 0);
                    shot(name, vi, nullptr, 0.5 * std::min(1.0, std::fabs(bs) / 0.6), rate, 2600);
                }
            }
        // A walking machine: a thump as each foot comes down.
        if (v.legs) {
            if (mv.planted.size() < m.feet_planted.size()) mv.planted.resize(m.feet_planted.size(), -1);
            for (size_t k = 0; k < m.feet_planted.size(); ++k) {
                const bool on = m.feet_planted[k] != 0;
                if (on && mv.planted[k] == 0) {
                    shot("bodyfall", vi, nullptr, 0.7, 0.6 + rnd() * 0.1, 1800);
                    shot("slam", vi, nullptr, 0.18, 0.45 + rnd() * 0.1, 900);
                }
                mv.planted[k] = on ? 1 : 0;
            }
        }
        // Wheels: tyres crunching over dirt.
        if (mv.has_roll) mv.roll.set(std::min(1.0, speed / 6) * 0.22, 0.6 + std::min(0.5, speed / 12), 0.15);
        if (mv.has_truck) {
            mv.bed.set(std::min(1.0, std::fabs(m.tip_vel) * 4) * 0.35, 1, 0.1);
            // Reversing beeper, while it backs up.
            const bool back = active && (m.vel.x * m.fwd.x + m.vel.z * m.fwd.z) < -0.3 && m.throttle < 0;
            mv.beep.set(back ? 0.22 : 0, 1, 0.01);
        }
        // Brakes: a hiss of air when a truck that has been driving stops.
        if (v.truck || v.wheels) {
            if (speed > 2) mv.moved_for += dt;
            if (mv.speed_prev >= 0.3 && speed < 0.3 && mv.moved_for > 3) {
                shot("air", vi, nullptr, v.truck ? 0.35 : 0.2, 1, 0);
                mv.moved_for = 0;
            }
        }
        mv.speed_prev = speed;
    }

    void render_block(float* out, int n) {
        std::fill_n(bl.data(), n, 0.0f);
        std::fill_n(br.data(), n, 0.0f);
        for (size_t vi = 0; vi < voices.size(); ++vi) {
            auto& mv = voices[vi];
            float* o = mono.data();
            std::fill_n(o, n, 0.0f);
            // Engine: idle and working recordings through the lug shelf and the tone low-pass.
            std::fill_n(eng.data(), n, 0.0f);
            mv.idle.add(eng.data(), n);
            mv.work.add(eng.data(), n);
            mv.lug.process(eng.data(), n);
            mv.tone.process(eng.data(), n);
            for (int i = 0; i < n; ++i) o[i] += eng[size_t(i)];
            mv.hyd.add(o, n);
            mv.relief.add(o, n);
            mv.dig.add(o, n);
            if (mv.has_roll) {
                std::fill_n(scratch.data(), n, 0.0f);
                mv.roll.add(scratch.data(), n);
                mv.roll_lp.process(scratch.data(), n);
                for (int i = 0; i < n; ++i) o[i] += scratch[size_t(i)];
            }
            if (mv.has_truck) {
                mv.bed.add(o, n);
                mv.beep.add(o, n);
            }
            for (auto& s : shots) {
                if (s.voice != int(vi)) continue;
                if (s.lowpass) {
                    std::fill_n(scratch.data(), n, 0.0f);
                    s.add(scratch.data(), n);
                    for (int i = 0; i < n; ++i) o[i] += scratch[size_t(i)];
                } else {
                    s.add(o, n);
                }
            }
            mv.pan.mix(o, bl.data(), br.data(), n);
        }
        // Earth pouring, and the one-shots at points.
        std::fill_n(mono.data(), n, 0.0f);
        pour.add(mono.data(), n);
        pour_pan.mix(mono.data(), bl.data(), br.data(), n);
        for (auto& s : shots) {
            if (s.voice >= 0) continue;
            std::fill_n(mono.data(), n, 0.0f);
            s.add(mono.data(), n);
            s.pan.mix(mono.data(), bl.data(), br.data(), n);
        }
        std::erase_if(shots, [](const Shot& s) { return s.done(); });
        // Buses.
        for (int i = 0; i < n; ++i) {
            const float g = machines.step();
            bl[size_t(i)] *= g;
            br[size_t(i)] *= g;
        }
        comp.process(bl.data(), br.data(), n);
        std::fill_n(mono.data(), n, 0.0f);
        river.add(mono.data(), n);
        meadow.add(mono.data(), n);
        for (int i = 0; i < n; ++i) {
            const float a = mono[size_t(i)] * ambience.step(), g = master.step();
            bl[size_t(i)] = (bl[size_t(i)] + a) * g;
            br[size_t(i)] = (br[size_t(i)] + a) * g;
        }
        limit.process(bl.data(), br.data(), n);
        for (int i = 0; i < n; ++i) {
            out[2 * i] = std::clamp(bl[size_t(i)], -1.0f, 1.0f);
            out[2 * i + 1] = std::clamp(br[size_t(i)], -1.0f, 1.0f);
        }
        clock += n / RATE;
    }
};

SoundSystem::SoundSystem(std::shared_ptr<const Bank> bank, std::vector<Voice> machines, uint32_t seed) : m_(std::make_unique<Impl>()) {
    auto& m = *m_;
    m.bank = std::move(bank);
    m.rng.seed(seed);
    for (auto* b : {&m.bl, &m.br, &m.mono, &m.scratch, &m.eng}) b->assign(BLOCK, 0.0f);
    m.river.start(m.sound("river"), m.rnd());
    m.meadow.start(m.sound("meadow"), m.rnd());
    m.pour_pan.ref = 5;
    m.pour.start(m.sound("pour"), m.rnd());
    for (const Voice& v : machines) add(v);
    m.apply_volumes();
    m.master.v = m.master.target;
    m.machines.v = m.machines.target;
    m.ambience.v = m.ambience.target;
}

void SoundSystem::add(const Voice& v) {
    auto& m = *m_;
    auto& mv = m.voices.emplace_back();
    mv.v = v;
    mv.pan.ref = 12;
    mv.lug.init(Biquad::LOWSHELF, 160, 1, 0);
    mv.tone.init(Biquad::LOWPASS, 350, 0.5);  // a BiquadFilterNode starts at 350 Hz
    mv.idle.start(m.sound(mv.v.idle), m.rnd());
    mv.work.start(m.sound("work"), m.rnd());
    mv.hyd.start(m.sound("hyd"), m.rnd());
    mv.relief.start(m.sound("hyd"), m.rnd());
    mv.dig.start(m.sound("dig"), m.rnd());
    if (mv.v.wheels || mv.v.truck) {
        mv.has_roll = true;
        mv.roll_lp.init(Biquad::LOWPASS, 900);
        mv.roll.start(m.sound("pour"), m.rnd());
    }
    if (mv.v.truck) {
        mv.has_truck = true;
        mv.bed.start(m.sound("bedhyd"), m.rnd());
        mv.beep.start(m.sound("beep"), 0);
    }
}

SoundSystem::~SoundSystem() = default;

void SoundSystem::set_volumes(double master, double machines, double ambience) {
    m_->vol_master = master;
    m_->vol_machines = machines;
    m_->vol_ambience = ambience;
    m_->apply_volumes();
}
void SoundSystem::set_muted(bool on) { m_->muted = on; m_->apply_volumes(); }
void SoundSystem::set_paused(bool on) { m_->paused = on; m_->apply_volumes(); }
size_t SoundSystem::shots() const { return m_->shots.size(); }

void SoundSystem::update(const Frame& f) {
    auto& m = *m_;
    // The listener is the camera.
    m.L.pos = f.listener;
    m.L.fwd = norm(f.forward);
    if (dot(m.L.fwd, m.L.fwd) == 0) m.L.fwd = {0, 0, -1};
    m.L.right = norm(cross(m.L.fwd, V3{0, 1, 0}));
    if (dot(m.L.right, m.L.right) == 0) m.L.right = {1, 0, 0};
    m.L.up = cross(m.L.right, m.L.fwd);
    for (size_t i = 0; i < m.voices.size() && i < f.machines.size(); ++i) m.update_voice(int(i), m.voices[i], f.machines[i], f.dt);
    // The one-shots at points stay where they are while the listener moves.
    for (auto& s : m.shots)
        if (s.voice < 0) s.pan.place(m.L, s.pan.at);

    // Earth in the air: a pour where the grains fall, and the odd clod thumping down.
    const float* P = f.positions;
    const float* V = f.velocities;
    uint32_t falling = 0, landing = 0;
    double fx = 0, fy = 0, fz = 0;
    V3 land;
    if (P && V)
        for (uint32_t i = 0; i < f.grains; ++i) {
            const float vy = V[i * 3 + 1];
            if (vy > -0.8f) continue;
            ++falling;
            fx += P[i * 3]; fy += P[i * 3 + 1]; fz += P[i * 3 + 2];
            if (vy < -1.5f && f.ground_at && double(P[i * 3 + 1]) - f.ground_at(P[i * 3], P[i * 3 + 2]) < 0.25) {
                ++landing;
                land = {P[i * 3], P[i * 3 + 1], P[i * 3 + 2]};
            }
        }
    const V3 mean = falling ? V3{fx / falling, fy / falling, fz / falling} : V3{};
    if (falling) m.pour_pan.place(m.L, mean);
    else if (m.pour_pan.placed) m.pour_pan.place(m.L, m.pour_pan.at);
    // A bucketful let go all at once: the load breaking up as it drops.
    if (falling > 60 && m.falling_prev < 25) m.shot_at("rubble", mean, std::min(0.7, falling / 250.0), 0.8 + m.rnd() * 0.2);
    m.falling_prev = falling;
    m.pour.set(std::min(1.0, falling / 120.0) * 0.6, 0.85 + std::min(0.3, falling / 600.0), 0.12);
    if (landing && m.clock > m.next_land) {
        const bool clod = m.rnd() < 0.6;
        const double level = std::min(0.9, 0.25 + landing * 0.04), rate = 0.8 + m.rnd() * 0.4;
        m.shot_at(clod ? "clod" : "bodyfall", land, level, rate);
        m.next_land = m.clock + 0.12 + m.rnd() * 0.2;
    }
    // Splashes.
    for (const auto& s : f.splashes) {
        const std::string name = "splash" + std::to_string(m.pick(3));
        const double rate = 1.25 - s.size * 0.45 + m.rnd() * 0.1;
        m.shot_at(name, V3{s.x, s.y, s.z}, 0.15 + s.size * 0.6, rate);
    }
    // Surroundings: the river louder the nearer the water, the meadow always there.
    const double r = std::max(0.0, 1 - f.water_near / 45);
    m.river.set(r * r * 0.35, 1, 0.5);
    m.meadow.set(0.22, 1, 0.5);
}

void SoundSystem::render(float* out, size_t frames) {
    while (frames > 0) {
        const int n = int(std::min<size_t>(frames, BLOCK));
        m_->render_block(out, n);
        for (int i = 0; i < 2 * n; ++i) {
            const float s = out[i];
            if (!std::isfinite(s)) { bad_ = true; out[i] = 0; continue; }
            peak_ = std::max(peak_, std::fabs(s));
        }
        out += 2 * n;
        frames -= size_t(n);
    }
}

void grain_splashes(uint32_t count, const float* P, const float* V, const std::function<double(double, double)>& surface_at,
                    std::mt19937& rng, std::vector<Splash>& out) {
    if (!P || !V || !surface_at) return;
    std::uniform_real_distribution<double> u(0, 1);
    for (uint32_t i = 0; i < count && out.size() < 24; ++i) {
        const double vy = V[i * 3 + 1];
        if (vy > -1.2) continue;
        const double x = P[i * 3], y = P[i * 3 + 1], z = P[i * 3 + 2];
        const double ws = surface_at(x, z);
        if (!std::isfinite(ws) || y > ws + 0.02 || y < ws - 0.12 || u(rng) > 0.5) continue;
        (void)u(rng);  // the ring the browser draws one time in four
        if (u(rng) < 0.15) out.push_back({x, ws, z, std::min(0.5, -vy * 0.08)});
    }
}

}  // namespace audio
