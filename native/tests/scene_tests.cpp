// A multiplayer game's scene without a network (docs/NATIVE_MULTIPLAYER.md): a host's world and a guest's, side by side.
//   scene:  props broken and moved, a container carried through the air as a crane does, boulders cut by the chisel, bedded
//           rocks broken, trees felled, before the guest joins and after; the messages arrive unevenly. The guest must show
//           what the host has, where the host had it a moment ago, without jumps, and hold the same rocks to the last cut.
//   copies: a further machine of every type comes out: before its door if that is free, in front of what stands there
//           if not; it stands still, drives, and a guest that adds the same ones draws them where they are.
//   full:   rooms with as many vehicles as there may be.
// Usage: dirt_scene_tests <scene|copies|full> <browser models dir> <own models dir>
#include "game_world.hpp"
#include "net/machine_sync.hpp"
#include "net/scene_sync.hpp"

#include <deque>
#include <random>
#include <set>

namespace {
int failures = 0;
void expect(bool ok, const std::string& what, double v) {
    std::printf("  %-4s %-84s %10.4f\n", ok ? "ok" : "FAIL", what.c_str(), v);
    failures += !ok;
}
net::SceneParts scene_of(Game& g) { return {&g.world->physics(), g.boulders.get(), g.rocks.get(), g.props.get(), g.forest.get()}; }
/// A guest's world: nothing in it moves by itself (App::init_world).
void as_guest(Game& g) {
    g.world->before_step = nullptr;
    g.world->before_physics = nullptr;
    g.world->after_physics = [&g](sim::World&) {
        static const std::vector<scenery::TreeHitter> nobody;
        g.forest->step(sim::World::STEP, nobody);
    };
}
std::map<uint32_t, net::things::Pose> now_of(Game& g) {
    std::map<uint32_t, net::things::Pose> out;
    std::vector<uint32_t> keys;
    std::vector<DirtBody> bodies;
    net::things::each(scene_of(g), [&](uint32_t k, DirtBody b) { keys.push_back(k); bodies.push_back(b); });
    const auto p = g.poses(bodies);
    for (size_t i = 0; i < keys.size(); ++i) std::copy_n(&p[i * 7], 7, out[keys[i]].v);
    return out;
}
double gap(const net::things::Pose& a, const net::things::Pose& b) { return std::hypot(double(a.v[0]) - b.v[0], double(a.v[1]) - b.v[1], double(a.v[2]) - b.v[2]); }

struct Wire {
    struct Sent { double due; int kind; std::vector<uint8_t> body; };
    std::deque<Sent> way;
    std::mt19937 dice{7};
    double last = 0;
    /// 30 to 110 ms on the way, in order.
    void send(double t, int kind, std::vector<uint8_t> body) {
        last = std::max(last, t + 0.03 + 0.08 * std::uniform_real_distribution<>(0, 1)(dice));
        way.push_back({last, kind, std::move(body)});
    }
};

int scene(core::Jobs& jobs, const std::string& models, const std::string& own) {
    Game host(jobs, models, own), guest(jobs, models, own);
    as_guest(guest);
    scenery::Breaking chisel(host.world->physics(), *host.boulders, host.rocks.get());
    host.forest->linger = guest.forest->linger = 6;
    host.run(0.5);
    auto strike = [&](const three::Vec3& at, int blows) { for (int i = 0; i < blows; ++i) (void)chisel.strike(host.world->terrain(), at, {0, -1, 0}); };
    /// The top of the nth biggest of the map's boulders still whole.
    auto boulder = [&](size_t n) {
        std::vector<std::pair<double, uint32_t>> by;
        for (const auto& it : host.boulders->items) if (it.placed >= 0) by.push_back({-host.boulders->volume(it), it.id});
        std::sort(by.begin(), by.end());
        return by.at(n).second;
    };
    auto top_of = [&](uint32_t id) {
        for (const auto& it : host.boulders->items)
            if (it.id == id) {
                const auto p = host.poses({it.body});
                DirtQueryShape q{};
                (void)q;
                for (double y = p[1] + 4; y > p[1] - 1; y -= 0.05) {
                    const three::Vec3 at{p[0], y, p[2]};
                    const size_t before = host.boulders->items.size();
                    if (chisel.strike(host.world->terrain(), at, {0, -1, 0}) || host.boulders->items.size() != before) return at;
                }
            }
        return three::Vec3{};
    };
    std::vector<int> standing;
    for (size_t i = 0; i < host.forest->state.size(); ++i) if (host.forest->state[i].collider != DIRT_NONE) standing.push_back(int(i));
    // Before anyone joins.
    strike(top_of(boulder(0)), 24);
    (void)host.props->restore_broken(3);
    (void)host.props->restore_broken(1);
    (void)host.rocks->remove(host.world->physics(), 5);
    host.forest->topple(standing[0], 1, 0);
    host.run(2);
    const size_t cut_before = host.boulders->items.size();

    net::SceneSender tx;
    net::PoseSender ptx;
    net::SceneReceiver rx;
    net::PoseReceiver prx;
    net::Playback play;
    Wire wire;
    double t = 0, clock = 0;
    size_t bytes = 0, most = 0;
    auto ms = [&] { return uint32_t(t * 1000); };
    (void)tx.delta(scene_of(host), ms());
    (void)ptx.delta(host.fleet->placed);
    size_t join = 0;
    wire.send(t, 1, ptx.full());
    for (auto& m : tx.whole(scene_of(host), ms())) { join += m.size(); most = std::max(most, m.size()); wire.send(t, 0, std::move(m)); }

    // A container goes up, along and down, as on a crane's hook; another is pushed along the ground.
    const uint32_t carried = net::things::key(net::things::mover, 0);
    const DirtBody load = host.props->movers[0].body, pushed = host.props->movers[1].body;
    host.world->before_physics = [&](sim::World&) {
        host.forest->before_step(host.hitters);
        float v[6] = {0, 0, 0, 0, 0, 0};
        if (t < 8) {
            v[1] = t < 2 ? 1.5f : t < 6 ? 0.f : -1.4f;
            v[0] = t > 2 && t < 6 ? 2.f : 0.f;
            v[4] = t > 2 && t < 6 ? 0.3f : 0.f;
            (void)host.world->physics().set_velocities(std::span(&load, 1), v, true);
        }
        if (t > 1 && t < 5) {
            float w[6];
            (void)host.world->physics().read_velocities(std::span(&pushed, 1), w);
            w[2] = 1.2f;
            (void)host.world->physics().set_velocities(std::span(&pushed, 1), w, true);
        }
    };
    std::map<int, net::things::Pose> track;  // the load's, by step
    double worst = 0, jump = 0, before = -1, slowest = 0;
    net::things::Pose last{};
    const double frame = 1.0 / 60;
    for (int f = 0; f < int(14 / frame); ++f) {
        host.run(frame + 1e-9);
        t += frame;
        if (f == 60) strike(top_of(boulder(1)), 30);
        if (f == 90) strike(top_of(boulder(0)), 12);
        if (f == 120) for (int k = 30; k < 34; ++k) (void)host.rocks->remove(host.world->physics(), size_t(k));
        if (f == 150) (void)host.props->restore_broken(6);
        if (f == 200) host.forest->topple(standing[5], 0, 1);
        track[f] = now_of(host)[carried];
        clock += frame;
        if (clock >= 1.0 / 15) {
            clock -= 1.0 / 15;
            if (auto m = tx.delta(scene_of(host), ms()); !m.empty()) { bytes += m.size(); most = std::max(most, m.size()); wire.send(t, 0, std::move(m)); }
            if (auto m = ptx.delta(host.fleet->placed); !m.empty()) {
                net::Writer w;
                w.u32(ms());
                w.out.insert(w.out.end(), m.begin(), m.end());
                wire.send(t, 2, std::move(w.out));
            }
        }
        // The guest's frame.
        for (; !wire.way.empty() && wire.way.front().due <= t; wire.way.pop_front()) {
            auto& m = wire.way.front();
            if (m.kind == 0) { if (const double at = rx.push(std::move(m.body)); at >= 0) play.heard(at); }
            else if (m.kind == 1) prx.push(0, std::move(m.body));
            else {
                net::Reader r{std::span<const uint8_t>(m.body)};
                const double at = r.u32() / 1000.0;
                play.heard(at);
                prx.push(at, {m.body.begin() + 4, m.body.end()});
            }
        }
        auto g = guest.world->frame(frame);
        if (!g) throw std::runtime_error(g.error().message);
        play.advance(frame);
        const auto t0 = std::chrono::steady_clock::now();
        prx.play(guest.fleet->placed, play.now());
        rx.play(scene_of(guest), play.now());
        slowest = std::max(slowest, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const auto p = now_of(guest)[carried];
        // Where the host had it then: the track's two nearest frames.
        const double at = play.now() / frame - 1;
        if (t > 1 && at >= 1) {
            const auto a = track[int(at)], b = track[std::min(int(at) + 1, f)];
            const double k = at - std::floor(at);
            net::things::Pose want = a;
            for (int c = 0; c < 3; ++c) want.v[c] = float(a.v[c] + (b.v[c] - a.v[c]) * k);
            worst = std::max(worst, gap(p, want));
            if (before >= 0) jump = std::max(jump, gap(p, last));
            before = t;
        }
        last = p;
    }
    std::printf("  joining %.1f kB (%zu parts of rock), then %.1f kB/s; the largest message %.1f kB; a guest's frame %.2f ms at most\n", double(join) / 1000, cut_before, double(bytes) / 14 / 1000,
                double(most) / 1000, slowest);
    expect(worst < 0.06, "the carried container is where the host had it then (m, worst)", worst);
    expect(jump < 0.08, "it moves evenly: 2 m/s is 0.033 m a frame (m, the longest step)", jump);
    // The last of it reaches the guest.
    for (; !wire.way.empty(); wire.way.pop_front())
        if (wire.way.front().kind == 0) (void)rx.push(std::move(wire.way.front().body));
    if (auto m = tx.delta(scene_of(host), ms()); !m.empty()) (void)rx.push(std::move(m));
    for (int f = 0; f < 30; ++f) { (void)guest.world->frame(frame); play.advance(frame); rx.play(scene_of(guest), play.now()); }
    const auto a = now_of(host), b = now_of(guest);
    double off = 0;
    size_t missing = 0;
    for (const auto& [k, p] : a) {
        const auto it = b.find(k);
        if (it == b.end()) ++missing;
        else {
            const double d = gap(p, it->second);
            if (d > 0.02) std::printf("       %u of kind %u: %.3f m off\n", k >> 2, k & 3, d);
            off = std::max(off, d);
        }
    }
    expect(missing == 0 && a.size() == b.size(), "the guest has every loose thing and boulder, and no others (missing)", double(missing));
    expect(off < 0.02, "each lies where the host's does (m, worst)", off);
    std::map<uint32_t, const scenery::Boulders::Item*> mine;
    for (const auto& it : guest.boulders->items) mine[it.id] = &it;
    double vol = 0, sum = 0;
    size_t cut = 0;
    for (const auto& it : host.boulders->items) {
        sum += host.boulders->volume(it);
        if (mine.count(it.id)) vol = std::max(vol, std::fabs(guest.boulders->volume(*mine[it.id]) - host.boulders->volume(it)));
        cut += it.solid != nullptr;
    }
    expect(cut > 6, "pieces of rock cut", double(cut));
    expect(vol < 1e-6 * sum + 1e-5, "each of the same size (m3, worst)", vol);
    expect(guest.rocks->gone == host.rocks->gone && std::count(host.rocks->gone.begin(), host.rocks->gone.end(), 1) >= 5, "the same bedded rocks are broken", double(std::count(guest.rocks->gone.begin(), guest.rocks->gone.end(), 1)));
    size_t fell = 0, unlike = 0;
    for (size_t i = 0; i < host.forest->state.size(); ++i) { fell += host.forest->state[i].fallen; unlike += host.forest->state[i].fallen != guest.forest->state[i].fallen; }
    expect(fell >= 2 && unlike == 0, "the same trees are down", double(fell));
    expect(guest.props->debris.size() == host.props->debris.size() && host.props->debris.size() >= 3, "the same props are broken (pieces)", double(guest.props->debris.size()));
    // The guest pushes something of its own accord (its copy of a machine passes): it goes back.
    const DirtBody theirs = guest.props->movers[2].body;
    float p0[7], p1[7];
    (void)guest.world->physics().read_poses(std::span(&theirs, 1), p0);
    const float v[6] = {3, 0, 0, 0, 0, 0};
    (void)guest.world->physics().set_velocities(std::span(&theirs, 1), v, true);
    for (int f = 0; f < 20; ++f) { (void)guest.world->frame(frame); play.advance(frame); rx.play(scene_of(guest), play.now()); }
    (void)guest.world->physics().read_poses(std::span(&theirs, 1), p1);
    expect(std::hypot(p1[0] - p0[0], p1[2] - p0[2]) < 0.01, "what is knocked on the guest's side alone stays where the host has it (m)", std::hypot(p1[0] - p0[0], p1[2] - p0[2]));
    return failures;
}

int copies(core::Jobs& jobs, const std::string& models, const std::string& own) {
    struct Level { double height_at(double, double) const { return 0; } };
    Game host(jobs, models, own);
    host.run(1);
    auto& D = *host.driven;
    const size_t n = D.originals();
    double slowest = 0, added = 0;
    auto ms = [](auto t) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count(); };
    // The truck has driven off: a second one takes its spot. The others are at home: theirs stand in front.
    const std::vector<std::string> away = {"truck", "excavator"};
    std::map<std::string, three::Vec3> home;
    for (size_t i = 0; i < n; ++i) home[D.at(i).name] = D.at(i).home;
    host.put("truck", 60, 70, 0);
    host.put("excavator", 40, 70, 0);
    host.run(0.5);
    std::vector<std::string> made;
    std::vector<std::string> names = away;  // (they take the free doors)
    for (size_t i = 0; i < n; ++i)
        if (!std::count(away.begin(), away.end(), D.at(i).name)) names.push_back(D.at(i).name);
    for (const auto& name : names) {
        auto t0 = std::chrono::steady_clock::now();
        auto one = machines::build_fleet(Level{}, models, own, name);
        slowest = std::max(slowest, ms(t0));
        if (one->machines != 1) { expect(false, name + ": built alone (machines)", one->machines); continue; }
        t0 = std::chrono::steady_clock::now();
        const auto k = D.add_copy(*host.world, std::move(one));
        added = std::max(added, ms(t0));
        if (!k || *k != n + made.size()) { expect(false, name + ": added", k ? double(*k) : -1); continue; }
        made.push_back(name);
        const auto p = D.at(*k).machine->translation();
        const double dx = p[0] - home[name].x, dz = p[2] - home[name].z;
        const bool gone = std::count(away.begin(), away.end(), name);
        const bool ok = std::fabs(dx) < 0.1 && (gone ? std::fabs(dz) < 0.1 : dz > 5 && dz < 36.1);
        expect(ok, name + (gone ? ": in the spot its first one left (m from it)" : ": in front of the first one (m from it)"), std::hypot(dx, dz));
    }
    std::printf("  a model read in %.0f ms at most (on its own thread), a machine added in %.0f ms\n", slowest, added);
    std::vector<std::array<double, 3>> at;
    host.run(0.5);
    for (size_t i = 0; i < D.size(); ++i) at.push_back(D.at(i).machine->translation());
    host.run(3);  // (they come down on their springs)
    for (size_t i = 0; i < D.size(); ++i) at[i] = D.at(i).machine->translation();
    host.run(3);
    double moved = 0;
    for (size_t i = 0; i < D.size(); ++i) {
        const auto p = D.at(i).machine->translation();
        const double d = std::hypot(p[0] - at[i][0], p[1] - at[i][1], p[2] - at[i][2]);
        if (d > 0.05) std::printf("       %s (%zu) moved %.3f m by itself (%.3f up)\n", D.at(i).name.c_str(), i, d, p[1] - at[i][1]);
        moved = std::max(moved, d);
    }
    expect(moved < 0.08, "all of them stand still, none thrown out of another (m, worst)", moved);
    // A guest adds the same ones in the same order, and takes the host's poses.
    auto theirs = machines::build_fleet(host.world->terrain(), models, own);
    net::PoseSender tx;
    net::PoseReceiver rx;
    (void)tx.delta(host.fleet->placed);
    rx.push(0, tx.full());
    for (const auto& m : made) (void)theirs->adopt(machines::build_fleet(Level{}, models, own, m));
    expect(theirs->placed.size() == host.fleet->placed.size(), "the guest's fleet has as many placements", double(theirs->placed.size()));
    // Two of a type drive at once, each its own way.
    std::map<std::string, size_t> second;
    for (size_t i = n; i < D.size(); ++i) second[D.at(i).name] = i;
    machines::Input go, back;
    go.throttle = 1;
    back.throttle = 0.7;
    size_t a = 0;
    while (D.at(a).name != "truck") ++a;
    const size_t b = second["truck"], x = second["excavator"];
    const auto a0 = D.at(a).machine->translation(), b0 = D.at(b).machine->translation(), x0 = D.at(x).machine->translation();
    D.select(a);
    host.in = go;
    double t = 0;
    for (int f = 0; f < 300; ++f) {
        D.drive_remote(b, back);
        machines::Input arm;
        arm.swing = 0.6;
        arm.boom = 0.4;
        D.drive_remote(x, arm);
        host.run(1.0 / 60 + 1e-9);
        t += 1.0 / 60;
        if (f % 4 == 0) if (auto m = tx.delta(host.fleet->placed); !m.empty()) rx.push(t, std::move(m));
        rx.play(theirs->placed, t - 0.1);
    }
    auto gone = [&](size_t i, const std::array<double, 3>& from) { const auto p = D.at(i).machine->translation(); return std::hypot(p[0] - from[0], p[2] - from[2]); };
    expect(gone(a, a0) > 5, "the first truck drives (m)", gone(a, a0));
    expect(gone(b, b0) > 4, "the second truck drives, by another player (m)", gone(b, b0));
    expect(std::fabs(D.at(x).excavator->swing.angle) > 0.3 && gone(x, x0) < 0.5, "the second excavator swings where it stands (rad)", D.at(x).excavator->swing.angle);
    if (auto m = tx.delta(host.fleet->placed); !m.empty()) rx.push(t, std::move(m));
    rx.play(theirs->placed, t + 1);
    double off = 0;
    for (size_t i = 0; i < host.fleet->placed.size(); ++i)
        for (int k = 12; k < 15; ++k) off = std::max(off, std::fabs(host.fleet->placed[i].root.e[size_t(k)] - theirs->placed[i].root.e[size_t(k)]));
    expect(off < 0.01, "the guest draws every one where it is (m, worst)", off);
    // The hard reset: the spot is free (the first excavator is away), then taken by the second.
    size_t e0 = 0;
    while (D.at(e0).name != "excavator") ++e0;
    host.in = {};
    (void)D.to_hangar(x, host.world->terrain());
    const auto xh = D.at(x).machine->translation();
    host.run(0.5);
    (void)D.to_hangar(e0, host.world->terrain());
    const auto eh = D.at(e0).machine->translation();
    const auto h = home["excavator"];
    expect(std::hypot(xh[0] - h.x, xh[2] - h.z) < 0.1, "the added excavator reset takes the free spot (m from it)", std::hypot(xh[0] - h.x, xh[2] - h.z));
    expect(std::fabs(eh[0] - h.x) < 0.1 && eh[2] - h.z > 5, "and the first one then stands in front of it (m)", eh[2] - h.z);
    return failures;
}

/// Rooms with as many vehicles as there may be: all come out, clear of each other, and stand still.
int full(core::Jobs& jobs, const std::string& models, const std::string& own) {
    auto room = [&](const std::string& what, const std::map<std::string, int>& want) {
        machines::Counts c{};
        for (const auto& [name, n] : want) c[size_t(machines::type_of(name))] = uint8_t(n);
        Game g(jobs, models, own, c);
        auto& D = *g.driven;
        expect(machines::fits(c) && D.counts() == c && int(D.size()) == machines::in_all(c), what + ": all of them", double(D.size()));
        g.run(3);  // (they come down on their springs)
        std::vector<std::array<double, 3>> at;
        for (size_t i = 0; i < D.size(); ++i) at.push_back(D.at(i).machine->translation());
        g.run(3);
        double moved = 0, near_ = 1e9, tilt = 1;
        for (size_t i = 0; i < D.size(); ++i) {
            const auto p = D.at(i).machine->translation();
            const double d = std::hypot(p[0] - at[i][0], p[1] - at[i][1], p[2] - at[i][2]);
            if (d > 0.08) std::printf("       %s (%zu) at %.1f %.1f moved %.3f m by itself\n", D.at(i).name.c_str(), i, p[0], p[2], d);
            moved = std::max(moved, d);
            tilt = std::min(tilt, three::Vec3{0, 1, 0}.apply_quaternion(machines::world_quat(D.at(i).machine->root)).y);
            for (size_t k = 0; k < i; ++k) near_ = std::min(near_, std::hypot(p[0] - at[k][0], p[2] - at[k][2]));
        }
        expect(moved < 0.08, what + ": none thrown out of another (m, worst)", moved);
        expect(tilt > 0.97, what + ": upright", tilt);
        expect(near_ > 3.5, what + ": the closest two (m)", near_);
    };
    room("a yard of the biggest", {{"dozer BZ-72", 7}, {"walker", 7}, {"transporter", 7}, {"crane MC-60", 3}});
    room("one of each and more", [] {
        std::map<std::string, int> m;
        for (const auto& p : machines::HANGAR_LINE) m[std::string(p.name)] = 1;
        m["dozer BZ-72"] = 7;
        return m;
    }());
    room("seven of one", {{"excavator", 7}});
    return failures;
}
}  // namespace

int main(int argc, char** argv) try {
    const std::string part = argc > 1 ? argv[1] : "scene", models = argc > 2 ? argv[2] : "../public/models", own = argc > 3 ? argv[3] : "assets/models";
    core::Jobs jobs;
    mapgen::use_highland(true);
    const int bad = part == "copies" ? copies(jobs, models, own) : part == "full" ? full(jobs, models, own) : scene(jobs, models, own);
    std::printf("%s: %s\n", part.c_str(), bad ? "FAILED" : "ok");
    return bad ? 1 : 0;
} catch (const std::exception& e) {
    std::printf("FATAL %s\n", e.what());
    return 2;
}
