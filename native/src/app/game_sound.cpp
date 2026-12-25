#include "app/game_sound.hpp"

#include "terrain/mapgen.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace app {

std::unique_ptr<GameSound> GameSound::create(const std::string& dir, machines::Driven& driven, bool device, std::string& error) {
    std::unique_ptr<GameSound> g(new GameSound());
    g->driven_ = &driven;
    g->bank_ = std::make_shared<audio::Bank>(audio::Bank::load(dir));
    error = g->bank_->error;
    if (g->bank_->empty()) return nullptr;
    std::vector<audio::Voice> voices;
    for (size_t i = 0; i < driven.size(); ++i) voices.push_back(audio::voice_of(driven.at(i).name));
    g->sys_ = std::make_unique<audio::SoundSystem>(g->bank_, std::move(voices), std::random_device{}());
    g->states_.resize(driven.size());
    g->prev_pos_.assign(driven.size(), {NAN, NAN, NAN});
    if (device) {
        if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
            if (error.empty()) error = std::string("no audio: ") + SDL_GetError();
        } else {
            const SDL_AudioSpec spec{SDL_AUDIO_F32, 2, int(audio::RATE)};
            g->stream_ = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, nullptr, nullptr);
            if (!g->stream_) {
                if (error.empty()) error = std::string("no audio device: ") + SDL_GetError();
            } else {
                SDL_ResumeAudioStreamDevice(g->stream_);
            }
        }
    }
    return g;
}

GameSound::~GameSound() {
    if (stream_) SDL_DestroyAudioStream(stream_);
}

void GameSound::update(sim::World& world, const Listen& l) {
    using T = sim::World::Terrain;
    auto& terrain = world.terrain();
    auto ground = [&terrain](double x, double z) {
        return std::abs(x) < T::HALF - T::CELL && std::abs(z) < T::HALF - T::CELL ? terrain.height_at(x, z) : -1e9;
    };
    // What each machine is doing (AudibleMachine): where it is, how it moves, and what it is up to.
    while (states_.size() < driven_->size()) {  // one more came out (multiplayer)
        sys_->add(audio::voice_of(driven_->at(states_.size()).name));
        states_.emplace_back();
        prev_pos_.push_back({NAN, NAN, NAN});
    }
    const size_t active = driven_->active_index();
    for (size_t i = 0; i < driven_->size() && i < states_.size(); ++i) {
        auto& e = driven_->at(i);
        auto& s = states_[i];
        const auto& m = e.machine->root.e;
        const std::array<double, 3> p{m[12], m[13], m[14]};
        s.pos = {p[0], p[1], p[2]};
        const double fl = std::hypot(m[8], m[9], m[10]);
        s.fwd = fl > 0 ? audio::V3{m[8] / fl, m[9] / fl, m[10] / fl} : audio::V3{0, 0, 1};
        // The body's velocity, as the frame moved it (a reset's jump counts as standing still).
        if (l.dt > 0 && !std::isnan(prev_pos_[i][0])) {
            s.vel = {(p[0] - prev_pos_[i][0]) / l.dt, (p[1] - prev_pos_[i][1]) / l.dt, (p[2] - prev_pos_[i][2]) / l.dt};
            if (std::hypot(s.vel.x, s.vel.y, s.vel.z) > 60) s.vel = {};
        }
        if (l.dt > 0 || std::isnan(prev_pos_[i][0])) prev_pos_[i] = p;
        s.active = i == active;
        const machines::Input c = s.active && l.driving ? l.controls : machines::Input{};
        s.throttle = c.throttle; s.steer = c.steer; s.swing = c.swing; s.boom = c.boom;
        s.stick = c.stick; s.bucket = c.bucket; s.aux1 = c.aux1; s.aux2 = c.aux2;
        s.cutting = false;
        s.relief = 0;
        s.tip_vel = 0;
        s.belts = {0, 0};
        s.shoe_pitch = 1;
        s.feet_planted.clear();
        if (auto* x = e.excavator) {
            s.cutting = x->cutting;
            s.relief = x->relief;
            if (x->spec.hammer) { s.cutting = false; s.blows = x->blows; s.on_rock = x->striking > 0; }
            if (x->grip) { s.blows = x->grip->grips; s.on_rock = x->grip->load() > 200; }
            if (x->legs) {
                // excavator.ts: on legs, the walking speed and the walker's shoe pitch (0.6 m at its 1.5 scale).
                s.belts = {x->legs->speed, 0};
                s.shoe_pitch = 0.6 * 1.5;
                for (const auto& f : x->legs->feet()) s.feet_planted.push_back(f.planted ? 1 : 0);
            } else {
                s.belts = x->belt;
                s.shoe_pitch = x->rig.pitch > 0 ? x->rig.pitch : 4.2 * 2.4 / 34;
            }
        } else if (auto* d = e.dozer) {
            s.cutting = d->cutting;
            s.relief = d->relief;
        } else if (auto* tr = e.trencher) {
            s.cutting = tr->cutting;
            s.relief = tr->relief;
        } else if (auto* ld = e.loader) {
            s.cutting = ld->cutting;
        } else if (auto* b = e.backhoe) {
            s.cutting = b->cutting();
        } else if (auto* gr = e.grader) {
            s.cutting = gr->cutting;
        } else if (auto* t = dynamic_cast<machines::DumpTruck*>(e.machine.get())) {
            s.tip_vel = t->tip_vel;
        }
        if (auto* cr = dynamic_cast<machines::Crawler*>(e.machine.get())) {
            s.belts = cr->belt;
            s.shoe_pitch = 0.27;  // crawler.ts shoePitch
        }
    }

    // Distance from the focus to the nearest water (main.ts waterNear: rings, refreshed twice a second).
    water_age_ += l.wall;
    if (water_age_ >= 0.5) {
        water_age_ = 0;
        water_near_ = 1e9;
        for (double r : {0.0, 4.0, 8.0, 14.0, 22.0, 32.0, 45.0}) {
            const int n = r > 0 ? 12 : 1;
            bool hit = false;
            for (int k = 0; k < n && !hit; ++k) {
                const double a = double(k) / n * std::numbers::pi * 2;
                hit = world.depth_at(l.at[0] + std::cos(a) * r, l.at[2] + std::sin(a) * r) > 0.15;
            }
            if (hit) { water_near_ = r; break; }
        }
    }

    // The waterfall roars as water close by does, from farther off.
    if (mapgen::highland())
        for (const auto& p : mapgen::waterfall())
            water_near_ = std::min(water_near_, 0.4 * std::hypot(p.x - l.at[0], p.z - l.at[2]));

    // Earth breaking the water's surface (water.ts plop), for the splashes.
    auto& grains = world.grains();
    const float* P = grains.positions().data();
    const float* V = grains.velocities().data();
    const uint32_t n = std::min<uint32_t>(grains.count(), uint32_t(std::min(grains.positions().size(), grains.velocities().size()) / 3));
    splashes_.clear();
    if (l.dt > 0)
        audio::grain_splashes(n, P, V, [&](double x, double z) {
            const double d = world.depth_at(x, z);
            return d < 0.004 ? -INFINITY : ground(x, z) + d;
        }, rng_, splashes_);

    audio::Frame f;
    f.dt = l.dt;
    f.listener = {l.eye[0], l.eye[1], l.eye[2]};
    f.forward = {l.at[0] - l.eye[0], l.at[1] - l.eye[1], l.at[2] - l.eye[2]};
    f.machines = states_;
    f.grains = n;
    f.positions = P;
    f.velocities = V;
    f.ground_at = ground;
    f.water_near = water_near_;
    f.splashes = splashes_;
    sys_->update(f);

    // The samples due: on a device, enough to keep it a little ahead (more when frames are slow); without one,
    // this frame's worth.
    size_t due = 0;
    if (stream_) {
        const int queued = SDL_GetAudioStreamQueued(stream_);
        const double ahead = std::clamp(2.5 * l.wall, 0.06, 0.2) * audio::RATE;
        due = queued < 0 ? 0 : size_t(std::max(0.0, ahead - double(queued) / 8));
    } else {
        owed_ += std::min(l.wall, 0.25) * audio::RATE;
        due = size_t(owed_);
        owed_ -= double(due);
    }
    if (due == 0) return;
    buf_.resize(due * 2);
    sys_->render(buf_.data(), due);
    rendered_ += due;
    if (stream_) SDL_PutAudioStreamData(stream_, buf_.data(), int(buf_.size() * sizeof(float)));
}

}  // namespace app
