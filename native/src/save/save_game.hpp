// Saved games, single player (docs/NATIVE_SAVES.md): the world as it stands in one file, and that file back into a world
// just made. A new world is always built the same way from the map (its trees, boulders and props are placed on the ground
// as it was at the start), so a save holds only what play changed: the ground's 8 m blocks that differ (net/terrain_sync.hpp),
// the water's depths, where every loose thing lies, the fallen trees and broken props, each machine's body and joints, the
// earth in the truck beds, the loose grains and the mission.
//
// Everything starts again at rest. Not saved: the prints drawn on the ground (their ruts are), chips and dust in the air,
// and what hung on a crane's hook, which is let go.
//
// The file: "DSAV", version, length and checksum of the rest, the header (Info: what the menu shows), the world. A file cut
// short or damaged is told by its checksum before anything of it is used, and one made on another map by the map's own.
#pragma once

#include "machines/driven.hpp"
#include "net/protocol.hpp"
#include "net/terrain_sync.hpp"
#include "scenery/boulders.hpp"
#include "scenery/props.hpp"
#include "scenery/trees.hpp"
#include "sim/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <expected>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace save {

constexpr uint16_t kFileVersion = 5;  // 2: rock broken up, the rock breaker; 3: rock across the canal; 4: rocks cut to shapes of their own; 5: the rock handler
constexpr int kSlots = 6;

/// What the menu shows of a save, and what goes back into the app's own hands.
struct Info {
    int64_t when = 0;     // seconds since 1970
    double played = 0;    // seconds
    std::string machine;  // the one being driven (Driven's name)
    float yaw = 0, pitch = 0, dist = 15;
    bool mission = false;
    float progress = 0, best = 0, held = 0, elapsed = 0, front_x = 0, front_z = 0;
    bool canal = false, joined = false, won = false;
    std::vector<uint8_t> gears;
};

/// The world's parts; any but the first may be missing.
struct Parts {
    sim::World& world;
    machines::Driven* driven = nullptr;
    scenery::Boulders* boulders = nullptr;
    scenery::Forest* forest = nullptr;
    scenery::Props* props = nullptr;
    scenery::Rocks* rocks = nullptr;
};

using Bytes = std::vector<uint8_t>;
using Result = std::expected<void, std::string>;

inline uint32_t checksum(const uint8_t* p, size_t n) {  // FNV-1a
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 16777619u;
    return h;
}

namespace detail {
inline void need(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}
inline void must(const dirt::Result<>& r) {
    if (!r) throw std::runtime_error(r.error().message);
}

/// The map as generated (the old bedrock layer, which play never changes): a save fits no other.
inline uint32_t map_mark(const sim::World::Terrain& t) {
    uint32_t h = 2166136261u;
    for (int iz = 0; iz < sim::World::Terrain::V; iz += 4)
        for (int ix = 0; ix < sim::World::Terrain::V; ix += 4)
            h = (h ^ uint32_t(int32_t(std::lround(double(t.bed(t.index(ix, iz))) * 16)))) * 16777619u;
    return h;
}

inline void write_info(net::Writer& w, const Info& i) {
    w.u32(uint32_t(uint64_t(i.when)));
    w.u32(uint32_t(uint64_t(i.when) >> 32));
    w.f64(i.played);
    w.str(i.machine);
    for (float v : {i.yaw, i.pitch, i.dist, i.progress, i.best, i.held, i.elapsed, i.front_x, i.front_z}) w.f32(v);
    w.u8(uint8_t(int(i.mission) | int(i.canal) << 1 | int(i.joined) << 2 | int(i.won) << 3));
    w.u8(uint8_t(i.gears.size()));
    for (uint8_t g : i.gears) w.u8(g);
}
inline Info read_info(net::Reader& r) {
    Info i;
    const uint64_t lo = r.u32();
    i.when = int64_t(lo | uint64_t(r.u32()) << 32);
    i.played = r.f64();
    i.machine = r.str();
    for (float* v : {&i.yaw, &i.pitch, &i.dist, &i.progress, &i.best, &i.held, &i.elapsed, &i.front_x, &i.front_z}) *v = r.f32();
    const uint8_t f = r.u8();
    i.mission = (f & 1) != 0;
    i.canal = (f & 2) != 0;
    i.joined = (f & 4) != 0;
    i.won = (f & 8) != 0;
    i.gears.resize(r.u8());
    for (uint8_t& g : i.gears) g = r.u8();
    return i;
}

/// Bodies' poses and whether each sleeps.
inline void write_bodies(net::Writer& w, dirt::Physics& phys, const std::vector<DirtBody>& b) {
    std::vector<float> p(b.size() * 7);
    std::vector<uint8_t> s(b.size());
    if (!b.empty()) {
        must(phys.read_poses(b, p));
        must(phys.read_sleeping(b, s));
    }
    w.u32(uint32_t(b.size()));
    for (size_t i = 0; i < b.size(); ++i) {
        for (size_t k = 0; k < 7; ++k) w.f32(p[i * 7 + k]);
        w.u8(s[i]);
    }
}
/// Every body as the save has it: where, still, and asleep if it slept.
struct Laid {
    std::vector<DirtBody> bodies, asleep;
    std::vector<float> poses;
    void lay(dirt::Physics& phys) const {
        if (bodies.empty()) return;
        const std::vector<float> still(bodies.size() * 6, 0.f);
        must(phys.set_poses(bodies, poses, true));
        must(phys.set_velocities(bodies, still, true));
    }
};
inline void read_bodies(net::Reader& r, dirt::Physics& phys, const std::vector<DirtBody>& b, Laid& all, bool keep_awake = false) {
    need(r.u32() == b.size(), "it holds other things than this version of the game");
    Laid l;
    l.bodies = b;
    for (DirtBody x : b) {
        for (size_t k = 0; k < 7; ++k) {
            l.poses.push_back(r.f32());
            need(std::isfinite(l.poses.back()), "a place in it makes no sense");
        }
        if (r.u8() && !keep_awake) l.asleep.push_back(x);
    }
    need(r.ok(), "it is cut short");
    l.lay(phys);
    all.bodies.insert(all.bodies.end(), l.bodies.begin(), l.bodies.end());
    all.asleep.insert(all.asleep.end(), l.asleep.begin(), l.asleep.end());
    all.poses.insert(all.poses.end(), l.poses.begin(), l.poses.end());
}
}  // namespace detail

// ------------------------------------------------------------------------------------------------- saving

/// The world as it stands, as a file's bytes.
inline Bytes capture(Parts& P, const Info& info) {
    using namespace detail;
    using Terrain = sim::World::Terrain;
    sim::World& W = P.world;
    dirt::Physics& phys = W.physics();
    net::Writer b;
    b.u32(map_mark(W.terrain()));
    // The ground: every block that has changed since the map was made.
    {
        const auto blocks = net::BlockSender<Terrain>().for_newcomer(W.terrain());
        b.u32(uint32_t(blocks.size()));
        for (const auto& m : blocks) {
            b.u32(uint32_t(m.size()));
            b.out.insert(b.out.end(), m.begin(), m.end());
        }
    }
    // The water's depths (millimetres), runs of dry cells packed.
    {
        std::vector<int32_t> mm(W.depths().size());
        for (size_t i = 0; i < mm.size(); ++i) mm[i] = int32_t(std::lround(double(std::max(0.f, W.depths()[i])) * 1000));
        for (size_t i = mm.size(); i-- > 1;) mm[i] -= mm[i - 1];
        net::write_residuals(b, mm);
    }
    // The grains.
    {
        const auto& G = W.grains();
        b.u32(G.count());
        for (size_t i = 0; i < size_t(G.count()) * 3; ++i) b.f32(G.positions()[i]);
        for (size_t i = 0; i < size_t(G.count()) * 3; ++i) b.f32(G.velocities()[i]);
    }
    // The boulders: the placed ones, then those dug up.
    b.u8(P.boulders != nullptr);
    if (P.boulders) {
        std::vector<DirtBody> bodies;
        uint32_t dug = 0;
        for (const auto& it : P.boulders->items) {
            bodies.push_back(it.body);
            dug += it.placed < 0;
        }
        b.u32(dug);
        for (const auto& it : P.boulders->items) {
            if (it.placed >= 0) continue;
            b.u8(uint8_t(it.solid ? it.fixed ? 2 : 1 : 0));
            b.u8(uint8_t(it.variant));
            if (it.solid) it.solid->write(b);
            else b.f64(it.size);
            for (float c : it.colour) b.f32(c);
        }
        b.u32(uint32_t(P.boulders->unearthed));
        b.u32(uint32_t(P.boulders->gone.size()));
        for (int k : P.boulders->gone) b.u32(uint32_t(k));
        write_bodies(b, phys, bodies);
    }
    // The bedded rocks broken up.
    b.u8(P.rocks != nullptr);
    if (P.rocks) {
        b.u32(uint32_t(P.rocks->gone.size()));
        for (uint8_t g : P.rocks->gone) b.u8(g);
    }
    // The trees that are down, and their pieces.
    b.u8(P.forest != nullptr);
    if (P.forest) {
        auto& F = *P.forest;
        b.u32(uint32_t(F.trees.size()));
        uint32_t down = 0;
        for (const auto& s : F.state) down += s.fallen;
        b.u32(down);
        for (size_t i = 0; i < F.state.size(); ++i)
            if (F.state[i].fallen) b.u32(uint32_t(i));
        const auto poses = F.read_piece_poses();
        b.u32(uint32_t(F.pieces.size()));
        std::vector<DirtBody> bodies;
        for (size_t i = 0; i < F.pieces.size(); ++i) {
            const auto& pc = F.pieces[i];
            b.u32(uint32_t(pc.tree));
            b.f64(pc.y0);
            b.f64(pc.y1);
            b.u8(uint8_t(int(pc.cap_low) | int(pc.cap_high) << 1 | int(pc.body == DIRT_NONE) << 2));
            for (size_t k = 0; k < 7; ++k) b.f32(poses[i * 7 + k]);
            if (pc.body != DIRT_NONE) bodies.push_back(pc.body);
        }
        write_bodies(b, phys, bodies);
        b.u32(uint32_t(F.knocked));
        b.u32(uint32_t(F.broken));
    }
    // The props: what stands loose, and what is broken, in the order it broke.
    b.u8(P.props != nullptr);
    if (P.props) {
        auto& R = *P.props;
        std::vector<int> order;
        std::vector<DirtBody> bodies;
        for (const auto& m : R.movers) bodies.push_back(m.body);
        for (const auto& l : R.loose) bodies.push_back(l.body);
        for (const auto& d : R.debris) {
            if (order.empty() || order.back() != d.breakable) order.push_back(d.breakable);
            bodies.push_back(d.body);
        }
        b.u32(uint32_t(order.size()));
        for (int i : order) b.u32(uint32_t(i));
        write_bodies(b, phys, bodies);
    }
    // The machines, by name.
    b.u8(uint8_t(P.driven ? P.driven->originals() : 0));  // (without a multiplayer game's further ones)
    if (P.driven)
        for (size_t i = 0; i < P.driven->originals(); ++i) {
            const auto& e = P.driven->entries()[i];
            b.str(e.name);
            machines::StateIo io;
            e.machine->state(io);
            b.u32(uint32_t(io.v.size()));
            for (double v : io.v) b.f64(v);
            write_bodies(b, phys, e.machine->moving_bodies());
        }

    net::Writer head;
    write_info(head, info);
    net::Writer f;
    for (char c : {'D', 'S', 'A', 'V'}) f.u8(uint8_t(c));
    f.u16(kFileVersion);
    f.u32(uint32_t(head.size() + b.size()));
    head.out.insert(head.out.end(), b.out.begin(), b.out.end());
    f.u32(checksum(head.out.data(), head.out.size()));
    f.out.insert(f.out.end(), head.out.begin(), head.out.end());
    return std::move(f.out);
}

// ------------------------------------------------------------------------------------------------- loading

/// A file's bytes, whole and undamaged: the header, and where the world begins.
struct Opened {
    Info info;
    std::span<const uint8_t> body;
};
inline std::expected<Opened, std::string> open(std::span<const uint8_t> file) {
    constexpr size_t kHead = 14;
    if (file.size() < kHead || std::memcmp(file.data(), "DSAV", 4) != 0) return std::unexpected("this is not a saved game");
    net::Reader r(file.subspan(4));
    if (const auto v = r.u16(); v != kFileVersion) return std::unexpected("it was saved by another version of the game");
    const size_t n = r.u32();
    const uint32_t sum = r.u32();
    if (file.size() != kHead + n || checksum(file.data() + kHead, n) != sum) return std::unexpected("the file is damaged");
    net::Reader b(file.subspan(kHead));
    Opened o;
    o.info = detail::read_info(b);
    if (!b.ok()) return std::unexpected("the file is damaged");
    net::Writer again;  // the header's length, as written
    detail::write_info(again, o.info);
    o.body = file.subspan(kHead + again.size());
    return o;
}

/// Whether the save was made on this map.
inline bool fits(const Opened& o, const sim::World& W) {
    net::Reader r(o.body);
    return r.u32() == detail::map_mark(const_cast<sim::World&>(W).terrain());
}

/// The save's world into one just made, before its first step and before its water simulation is made. On an error the
/// world is left half changed: make another.
inline Result apply(const Opened& o, Parts& P) {
    using namespace detail;
    using Terrain = sim::World::Terrain;
    sim::World& W = P.world;
    dirt::Physics& phys = W.physics();
    Laid laid;
    try {
        if (!fits(o, W)) return std::unexpected("it was saved on another version of the map");
        net::Reader r(o.body);
        (void)r.u32();
        {
            net::BlockReceiver<Terrain> rx;
            const uint32_t n = r.u32();
            for (uint32_t i = 0; i < n; ++i) {
                const auto m = r.bytes(r.u32());
                need(r.ok() && rx.read(m, W.terrain()) >= 0, "its ground makes no sense");
            }
            std::vector<int32_t> mm(W.depths().size());
            need(net::read_residuals(r, mm), "its water makes no sense");
            std::vector<float> d(mm.size());
            int64_t at = 0;
            for (size_t i = 0; i < mm.size(); ++i) d[i] = float(double(at += mm[i]) / 1000);
            must(W.restore_ground(d));
        }
        {
            auto& G = W.grains();
            const uint32_t n = r.u32();
            need(r.ok() && n <= uint32_t(sim::grain::MAX), "its earth makes no sense");
            std::vector<float> x(size_t(n) * 3), v(size_t(n) * 3);
            for (float& f : x) f = r.f32();
            for (float& f : v) f = r.f32();
            need(r.ok(), "it is cut short");
            for (size_t i = 0; i < x.size(); i += 3) {
                need(std::isfinite(x[i] + x[i + 1] + x[i + 2] + v[i] + v[i + 1] + v[i + 2]), "its earth makes no sense");
                // More than this game's limit (saved on the graphics card's, say): laid on the ground.
                if (!G.restore(x[i], x[i + 1], x[i + 2], v[i], v[i + 1], v[i + 2])) W.terrain().deposit_at(x[i], x[i + 2], sim::grain::VOL);
            }
        }
        need((r.u8() != 0) == (P.boulders != nullptr), "it holds other things than this version of the game");
        if (P.boulders) {
            const uint32_t dug = r.u32();
            for (uint32_t i = 0; i < dug && r.ok(); ++i) {
                const int cut = r.u8();
                const uint32_t variant = r.u8();
                need(cut < 3 && variant < P.boulders->variants(), "its rocks make no sense");
                const auto solid = cut ? scenery::RockSolid::read(r) : nullptr;
                const double size = cut ? 0 : r.f64();
                std::array<float, 3> c{};
                for (float& f : c) f = r.f32();
                constexpr float anywhere[7] = {0, 0, 0, 0, 0, 0, 1};  // (its pose comes below)
                need(cut ? solid && P.boulders->add_cut(solid, variant, c, cut == 2, anywhere) : P.boulders->restore_dug(variant, size, c), "its rocks make no sense");
            }
            P.boulders->unearthed = int(r.u32());
            const uint32_t gone = r.u32();
            for (uint32_t i = 0; i < gone; ++i) need(r.ok() && P.boulders->restore_gone(int(r.u32())), "its rocks make no sense");
            std::vector<DirtBody> bodies;
            for (const auto& it : P.boulders->items) bodies.push_back(it.body);
            read_bodies(r, phys, bodies, laid);
        }
        need((r.u8() != 0) == (P.rocks != nullptr), "it holds other things than this version of the game");
        if (P.rocks) {
            need(r.u32() == P.rocks->gone.size(), "its rocks are not this map's");
            for (size_t i = 0; i < P.rocks->gone.size(); ++i)
                if (r.u8()) need(P.rocks->remove(phys, i), "its rocks make no sense");
        }
        need((r.u8() != 0) == (P.forest != nullptr), "it holds other things than this version of the game");
        if (P.forest) {
            auto& F = *P.forest;
            need(r.u32() == F.trees.size(), "its trees are not this map's");
            const uint32_t down = r.u32();
            for (uint32_t i = 0; i < down; ++i) need(F.restore_fallen(int(r.u32())) && r.ok(), "its trees make no sense");
            const uint32_t n = r.u32();
            for (uint32_t i = 0; i < n; ++i) {
                scenery::Forest::Piece pc;
                pc.tree = int(r.u32());
                pc.y0 = r.f64();
                pc.y1 = r.f64();
                const uint8_t f = r.u8();
                pc.cap_low = (f & 1) != 0;
                pc.cap_high = (f & 2) != 0;
                float p[7];
                for (float& k : p) k = r.f32();
                pc.pos = {p[0], p[1], p[2]};
                pc.rot = {p[3], p[4], p[5], p[6]};
                need(r.ok() && F.restore_piece(pc, (f & 4) != 0), "its trees make no sense");
            }
            std::vector<DirtBody> bodies;
            for (const auto& pc : F.pieces)
                if (pc.body != DIRT_NONE) bodies.push_back(pc.body);
            read_bodies(r, phys, bodies, laid);
            F.knocked = int(r.u32());
            F.broken = int(r.u32());
        }
        need((r.u8() != 0) == (P.props != nullptr), "it holds other things than this version of the game");
        if (P.props) {
            auto& R = *P.props;
            const uint32_t n = r.u32();
            for (uint32_t i = 0; i < n; ++i) need(R.restore_broken(int(r.u32())) && r.ok(), "its props make no sense");
            std::vector<DirtBody> bodies;
            for (const auto& m : R.movers) bodies.push_back(m.body);
            for (const auto& l : R.loose) bodies.push_back(l.body);
            for (const auto& d : R.debris) bodies.push_back(d.body);
            read_bodies(r, phys, bodies, laid);
        }
        const size_t n = r.u8();
        need(n == (P.driven ? P.driven->originals() : 0), "it has other machines than this version of the game");
        for (size_t i = 0; i < n; ++i) {
            auto& e = P.driven->at(i);
            need(r.str() == e.name, "it has other machines than this version of the game");
            machines::StateIo io;
            io.loading = true;
            const uint32_t k = r.u32();
            need(r.ok() && k < 100000, "a machine in it makes no sense");
            for (uint32_t j = 0; j < k; ++j) {
                io.v.push_back(r.f64());
                need(std::isfinite(io.v.back()), "a machine in it makes no sense");
            }
            e.machine->state(io);
            need(io.done(), "a machine in it is not this version's");
            read_bodies(r, phys, e.machine->moving_bodies(), laid, true);
            e.machine->restored();
            const auto t = e.machine->translation();
            e.start = {t[0], t[1], t[2]};
        }
        need(r.ok() && r.done(), "it is not what this version of the game writes");
        if (P.driven) {
            P.driven->sync();
            for (size_t i = 0; i < P.driven->size(); ++i)
                if (P.driven->at(i).name == o.info.machine) P.driven->select(i);
        }
        // One step for the bodies to meet what they lie on, and back where they were: one put to sleep before its first step
        // is woken by its new contacts, and falls some centimetres before it finds the ground (a thin board, through it).
        must(phys.step());
        laid.lay(phys);
        if (!laid.asleep.empty()) must(phys.sleep(laid.asleep));
        W.grains().resync();
    } catch (const std::exception& e) {
        return std::unexpected(e.what());
    }
    return {};
}

// ------------------------------------------------------------------------------------------------- files

inline std::filesystem::path file_path(const std::string& utf8) { return std::filesystem::path(std::u8string(utf8.begin(), utf8.end())); }

inline std::expected<Bytes, std::string> read_file(const std::string& file) {
    std::ifstream f(file_path(file), std::ios::binary);
    if (!f) return std::unexpected("it cannot be read");
    Bytes b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (f.bad()) return std::unexpected("it cannot be read");
    return b;
}
/// Written beside and then put in place, so a full disk or a crash leaves the save that was there.
inline Result write_file(const std::string& file, const Bytes& b) {
    const auto to = file_path(file), part = file_path(file + ".part");
    std::error_code ec;
    {
        std::ofstream f(part, std::ios::binary | std::ios::trunc);
        f.write(reinterpret_cast<const char*>(b.data()), std::streamsize(b.size()));
        f.close();
        if (!f) {
            std::filesystem::remove(part, ec);
            return std::unexpected("the file cannot be written (is the disk full?)");
        }
    }
    std::filesystem::rename(part, to, ec);
    if (ec) {
        const std::string why = ec.message();
        std::filesystem::remove(part, ec);
        return std::unexpected(why);
    }
    return {};
}
/// The save in `file`, for the menu; nothing when there is none or it does not open.
struct Slot {
    bool used = false;
    std::string error;  // used, but it cannot be loaded: why
    Info info;
};
inline Slot look(const std::string& file) {
    Slot s;
    std::error_code ec;
    if (!std::filesystem::exists(file_path(file), ec)) return s;
    s.used = true;
    const auto b = read_file(file);
    if (!b) { s.error = b.error(); return s; }
    if (const auto o = open(*b)) s.info = o->info;
    else s.error = o.error();
    return s;
}

}  // namespace save
