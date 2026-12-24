// The loose things of the scene from the host to the guests (docs/NATIVE_MULTIPLAYER.md): the yard's cabins, containers,
// pipes and pallets, blocks, cones, barriers and bales, the boards and posts of what was broken, the boulders, the rocks dug
// up or cut by the rock breaker; and what happens to them: rocks broken and made, props broken, trees felled.
//
// The host's game moves them. It sends what moved, 15 times a second, and each event once, in order; a guest who joins is
// sent everything that is not as the map has it. A guest does not simulate them: its bodies are put where the host's were a
// moment ago, on the same clock as the machines (Playback), so a crane's load stays on its hook and nothing jumps.
#pragma once

#include "net/protocol.hpp"
#include "scenery/boulders.hpp"
#include "scenery/props.hpp"
#include "scenery/trees.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace net {

/// When a guest shows what the host sent: the host's clock, as the messages tell it, a little behind the newest, so that
/// there is always a next place to go to however unevenly they come.
class Playback {
public:
    static constexpr double DELAY = 0.12;
    /// A message of the host's time `t` (s) has come.
    void heard(double t) {
        const double ahead = t - local_;
        if (!any_ || std::fabs(ahead - offset_) > 1) offset_ = ahead;
        else offset_ += (ahead - offset_) * (ahead > offset_ ? 0.2 : 0.02);  // the quickest messages tell the time best
        any_ = true;
    }
    /// The next frame. Time never runs back.
    void advance(double dt) {
        local_ += dt;
        now_ = std::max(now_, local_ + offset_ - DELAY);
    }
    double now() const { return now_; }

private:
    double local_ = 0, offset_ = 0, now_ = -1e9;
    bool any_ = false;
};

/// What the messages are about; any may be missing.
struct SceneParts {
    dirt::Physics* phys = nullptr;
    scenery::Boulders* boulders = nullptr;
    scenery::Rocks* rocks = nullptr;
    scenery::Props* props = nullptr;
    scenery::Forest* forest = nullptr;
};

namespace things {
/// A thing's name in the messages: its kind, and which of them.
enum Thing : uint32_t { mover = 0, loose = 1, debris = 2, boulder = 3 };
inline uint32_t key(Thing t, uint32_t i) { return i << 2 | t; }

struct Pose { float v[7] = {0, 0, 0, 0, 0, 0, 1}; };
inline void write_pose(Writer& w, const Pose& p) {
    for (int c = 0; c < 3; ++c) w.f32(p.v[c]);
    for (int c = 3; c < 7; ++c) w.i16(int16_t(std::lround(std::clamp(p.v[c], -1.f, 1.f) * 32767)));
}
inline Pose read_pose(Reader& r) {
    Pose p;
    double l = 0;
    for (int c = 0; c < 3; ++c) p.v[c] = r.f32();
    for (int c = 3; c < 7; ++c) { p.v[c] = float(r.i16() / 32767.0); l += p.v[c] * p.v[c]; }
    if (!(l > 0.5) || !std::isfinite(p.v[0] + p.v[1] + p.v[2])) return Pose{};
    for (int c = 3; c < 7; ++c) p.v[c] = float(p.v[c] / std::sqrt(l));
    return p;
}
inline bool apart(const Pose& a, const Pose& b) {
    for (int c = 0; c < 3; ++c) if (std::fabs(a.v[c] - b.v[c]) > 0.002f) return true;
    double turn = 0;
    for (int c = 3; c < 7; ++c) turn += a.v[c] * b.v[c];
    return std::fabs(turn) < 0.9999985;  // (0.2 degrees)
}
/// Every loose thing's name and body.
template <class F>
void each(const SceneParts& P, F&& f) {
    if (P.props) {
        for (size_t i = 0; i < P.props->movers.size(); ++i) f(key(mover, uint32_t(i)), P.props->movers[i].body);
        for (size_t i = 0; i < P.props->loose.size(); ++i) f(key(loose, uint32_t(i)), P.props->loose[i].body);
        for (const auto& d : P.props->debris) f(key(debris, uint32_t(d.breakable) * 32 + uint32_t(d.part)), d.body);
    }
    if (P.boulders)
        for (const auto& it : P.boulders->items) f(key(boulder, it.id), it.body);
}
inline void write_item(Writer& w, const scenery::Boulders::Item& it, const Pose& p) {
    w.var(it.id);
    w.u8(uint8_t(it.solid ? it.fixed ? 2 : 1 : 0));
    w.u8(uint8_t(it.variant));
    if (it.solid) it.solid->write(w);
    else w.f64(it.size);
    for (float c : it.colour) w.f32(c);
    write_pose(w, p);
}
}  // namespace things

/// The host's side. A message: time (ms), whole or not; the boulders gone, those made; the props broken; the bedded rocks
/// broken; the trees felled; the poses changed.
class SceneSender {
public:
    static constexpr size_t MOST = 400;     // poses in a message: the rest go in the next
    static constexpr size_t BYTES = 200000;  // about a message's most, for a newcomer

    /// What changed since the last call; empty when nothing did.
    std::vector<uint8_t> delta(const SceneParts& P, uint32_t ms) {
        const bool first = !began_;
        read(P);
        Writer w;
        w.u32(ms);
        w.u8(0);
        // Boulders gone and made.
        std::unordered_set<uint32_t> there;
        std::vector<const scenery::Boulders::Item*> made;
        if (P.boulders)
            for (const auto& it : P.boulders->items) {
                there.insert(it.id);
                if (!known_.count(it.id)) made.push_back(&it);
            }
        std::vector<uint32_t> gone;
        for (uint32_t id : known_) if (!there.count(id)) gone.push_back(id);
        bool any = !gone.empty() || !made.empty();
        w.var(uint32_t(gone.size()));
        for (uint32_t id : gone) { w.var(id); sent_.erase(things::key(things::boulder, id)); }
        w.var(uint32_t(made.size()));
        for (const auto* it : made) {
            const uint32_t k = things::key(things::boulder, it->id);
            things::write_item(w, *it, now_[k]);
            sent_[k] = now_[k];
        }
        known_ = std::move(there);
        any |= write_broken(w, P, broken_);
        any |= write_gone(w, P, false);
        any |= write_trees(w, P);
        // What moved.
        std::vector<uint32_t> moved;
        for (uint32_t k : order_) {
            const auto s = sent_.find(k);
            if (s == sent_.end() || things::apart(s->second, now_[k])) moved.push_back(k);
        }
        if (moved.size() > MOST) {  // turn by turn
            turn_ %= moved.size();
            std::rotate(moved.begin(), moved.begin() + std::ptrdiff_t(turn_), moved.end());
            turn_ += MOST;
            moved.resize(MOST);
        }
        w.var(uint32_t(moved.size()));
        for (uint32_t k : moved) {
            w.var(k);
            things::write_pose(w, now_[k]);
            sent_[k] = now_[k];
        }
        any |= !moved.empty();
        began_ = true;
        if (first || !any) return {};  // (nobody had anything before the first: a newcomer is sent it whole)
        return std::move(w.out);
    }
    /// For a guest who joins now: everything as last sent. Call after delta().
    std::vector<std::vector<uint8_t>> whole(const SceneParts& P, uint32_t ms) const {
        std::vector<std::vector<uint8_t>> out;
        Writer w;
        w.u32(ms);
        w.u8(1);
        const auto* B = P.boulders;
        w.var(B ? uint32_t(B->gone.size()) : 0);
        if (B) for (int p : B->gone) w.var(uint32_t(p));
        w.var(0);
        size_t none = 0;
        write_broken(w, P, none);
        const_cast<SceneSender*>(this)->write_gone(w, P, true);
        std::vector<uint32_t> down;
        if (P.forest) for (size_t i = 0; i < P.forest->state.size(); ++i) if (P.forest->state[i].fallen) down.push_back(uint32_t(i));
        w.var(uint32_t(down.size()));
        for (uint32_t i : down) { w.var(i); w.u8(1); }
        std::vector<uint32_t> keys;
        for (uint32_t k : order_) if (sent_.count(k)) keys.push_back(k);
        w.var(uint32_t(keys.size()));
        // (A pose of a rock not made yet waits for it below.)
        for (uint32_t k : keys) { w.var(k); things::write_pose(w, sent_.at(k)); }
        out.push_back(std::move(w.out));
        // The rocks dug up and cut, some at a time.
        std::vector<const scenery::Boulders::Item*> items;
        if (B) for (const auto& it : B->items) if (it.placed < 0 && known_.count(it.id)) items.push_back(&it);
        for (size_t i = 0; i < items.size();) {
            Writer body;
            uint32_t n = 0;
            for (; i < items.size() && body.size() < BYTES; ++i, ++n) things::write_item(body, *items[i], sent_.at(things::key(things::boulder, items[i]->id)));
            Writer m;
            m.u32(ms);
            m.u8(0);
            m.var(0);
            m.var(n);
            m.out.insert(m.out.end(), body.out.begin(), body.out.end());
            for (int k = 0; k < 4; ++k) m.var(0);
            out.push_back(std::move(m.out));
        }
        return out;
    }

private:
    void read(const SceneParts& P) {
        order_.clear();
        bodies_.clear();
        things::each(P, [&](uint32_t k, DirtBody b) { order_.push_back(k); bodies_.push_back(b); });
        poses_.resize(bodies_.size() * 7);
        if (!bodies_.empty() && !P.phys->read_poses(bodies_, poses_)) return;
        now_.clear();
        for (size_t i = 0; i < order_.size(); ++i) std::copy_n(&poses_[i * 7], 7, now_[order_[i]].v);
    }
    /// The props broken since the `from`th, in their order.
    static bool write_broken(Writer& w, const SceneParts& P, size_t& from) {
        std::vector<uint32_t> list;
        if (P.props)
            for (const auto& d : P.props->debris)
                if (list.empty() || list.back() != uint32_t(d.breakable)) list.push_back(uint32_t(d.breakable));
        const size_t at = std::min(from, list.size());
        w.var(uint32_t(list.size() - at));
        for (size_t i = at; i < list.size(); ++i) w.var(list[i]);
        const bool any = at < list.size();
        from = list.size();
        return any;
    }
    bool write_gone(Writer& w, const SceneParts& P, bool all) {
        std::vector<uint32_t> list;
        if (P.rocks) {
            if (rocks_.size() != P.rocks->gone.size()) rocks_.assign(P.rocks->gone.size(), 0);
            for (size_t i = 0; i < rocks_.size(); ++i)
                if (P.rocks->gone[i] && (all || !rocks_[i])) { list.push_back(uint32_t(i)); if (!all) rocks_[i] = 1; }
        }
        w.var(uint32_t(list.size()));
        for (uint32_t i : list) w.var(i);
        return !list.empty();
    }
    bool write_trees(Writer& w, const SceneParts& P) {
        const size_t n = P.forest ? P.forest->felled.size() : 0, at = std::min(trees_, n);
        w.var(uint32_t(n - at));
        for (size_t i = at; i < n; ++i) {
            const auto& f = P.forest->felled[i];
            w.var(uint32_t(f.tree));
            w.u8(f.uproot ? 2 : 0);
            w.f32(float(f.dx));
            w.f32(float(f.dz));
        }
        trees_ = n;
        return n > at;
    }

    std::unordered_set<uint32_t> known_;                 // boulders told of
    std::unordered_map<uint32_t, things::Pose> now_, sent_;
    std::vector<uint32_t> order_;
    std::vector<DirtBody> bodies_;
    std::vector<float> poses_;
    std::vector<uint8_t> rocks_;
    size_t broken_ = 0, trees_ = 0, turn_ = 0;
    bool began_ = false;
};

/// A guest's side.
class SceneReceiver {
public:
    /// A message has come: its time (s), below 0 when it is none.
    double push(std::vector<uint8_t> body) {
        if (body.size() < 5) return -1;
        Reader r{std::span<const uint8_t>(body)};
        const double t = r.u32() / 1000.0;
        const bool whole = r.u8() != 0;
        if (whole) queue_.clear();
        else if (!begun_) return t;  // of before this guest was told how things stand
        begun_ = true;
        queue_.push_back({t, std::move(body)});
        return t;
    }
    bool begun() const { return begun_; }

    /// Every frame, after the physics steps: the events up to time `now` happen, and the bodies go where the host's were then.
    void play(const SceneParts& P, double now) {
        while (!queue_.empty() && (queue_.front().at <= now + 1.0 / 15 || queue_.size() > 90)) {
            take(P, queue_.front());
            queue_.pop_front();
        }
        if (!placed_) return;
        keys_.clear();
        bodies_.clear();
        things::each(P, [&](uint32_t k, DirtBody b) {
            if (tracks_.count(k)) { keys_.push_back(k); bodies_.push_back(b); }
        });
        asleep_.resize(bodies_.size());
        if (bodies_.empty() || !P.phys->read_sleeping(bodies_, asleep_)) return;
        set_.clear();
        poses_.clear();
        for (size_t i = 0; i < keys_.size(); ++i) {
            Track& t = tracks_.at(keys_[i]);
            // Those at rest where they belong are left alone; this game's physics moves none of them.
            if (t.shown && (asleep_[i] || t.fixed)) continue;
            const double f = t.to_at > t.from_at ? std::clamp((now - t.from_at) / (t.to_at - t.from_at), 0.0, 1.0) : 1;
            const things::Pose p = between(t.from, t.to, f);
            t.shown = f >= 1;
            t.last = p;
            set_.push_back(bodies_[i]);
            poses_.insert(poses_.end(), p.v, p.v + 7);
        }
        if (set_.empty()) return;
        still_.assign(set_.size() * 6, 0.f);
        (void)P.phys->set_poses(set_, poses_, false);
        (void)P.phys->set_velocities(set_, still_, false);
    }
    uint64_t events() const { return events_; }

private:
    struct Message { double at; std::vector<uint8_t> body; };
    struct Track { things::Pose from, to, last; double from_at = 0, to_at = 0; bool shown = false, fixed = false; };

    static things::Pose between(const things::Pose& a, const things::Pose& b, double f) {
        if (f >= 1) return b;
        double dot = 0, far2 = 0;
        for (int c = 0; c < 3; ++c) far2 += (b.v[c] - a.v[c]) * (b.v[c] - a.v[c]);
        if (far2 > 25) return b;
        for (int c = 3; c < 7; ++c) dot += a.v[c] * b.v[c];
        things::Pose p;
        double l = 0;
        for (int c = 0; c < 7; ++c) {
            const double to = c > 2 && dot < 0 ? -b.v[c] : b.v[c];
            p.v[c] = float(a.v[c] + (to - a.v[c]) * f);
            if (c > 2) l += p.v[c] * p.v[c];
        }
        for (int c = 3; c < 7; ++c) p.v[c] = float(p.v[c] / std::sqrt(l));
        return p;
    }
    void aim(uint32_t k, const things::Pose& p, double at, bool new_one) {
        auto [it, made] = tracks_.try_emplace(k);
        Track& t = it->second;
        if (made || new_one) {
            t = {p, p, p, at, at, false};
            return;
        }
        // From where it is shown, or was to be, over the time between two messages.
        t.from = t.last;
        t.to = p;
        t.from_at = std::max(at - 1.0 / 15, std::min(t.to_at, at));
        t.to_at = at;
        t.shown = false;
    }
    void take(const SceneParts& P, const Message& m) {
        Reader r{std::span<const uint8_t>(m.body)};
        (void)r.u32();
        const bool whole = r.u8() != 0;
        auto* B = P.boulders;
        auto drop = [&](uint32_t id) {
            if (!B) return;
            for (size_t i = 0; i < B->items.size(); ++i)
                if (B->items[i].id == id) { B->remove(i); break; }
            tracks_.erase(things::key(things::boulder, id));
            ++events_;
        };
        if (whole) {
            tracks_.clear();
            if (B) {  // its own finds are not the host's
                std::vector<uint32_t> mine;
                for (const auto& it : B->items) if (it.placed < 0) mine.push_back(it.id);
                for (uint32_t id : mine) drop(id);
            }
        }
        for (uint32_t n = r.var(); n > 0 && r.ok(); --n) drop(r.var());
        for (uint32_t n = r.var(); n > 0 && r.ok(); --n) {
            const uint32_t id = r.var();
            const int cut = r.u8();
            const uint32_t variant = r.u8();
            const auto solid = cut ? scenery::RockSolid::read(r) : nullptr;
            const double size = cut ? 0 : r.f64();
            std::array<float, 3> colour{};
            for (float& c : colour) c = r.f32();
            const things::Pose p = things::read_pose(r);
            if (!r.ok() || !B || variant >= B->variants() || (cut && !solid)) return;
            drop(id);
            bool there;
            if (cut) there = B->add_cut(solid, variant, colour, cut == 2, p.v, nullptr, id) != nullptr;
            else {
                there = B->restore_dug(variant, size, colour, id);
                if (there) (void)P.phys->set_poses(std::span(&B->items.back().body, 1), p.v, false);
            }
            if (there) {
                aim(things::key(things::boulder, id), p, m.at, true);
                tracks_.at(things::key(things::boulder, id)).fixed = cut == 2;
            }
        }
        for (uint32_t n = r.var(); n > 0 && r.ok(); --n) {
            const int bi = int(r.var());
            if (P.props && r.ok()) { (void)P.props->restore_broken(bi); ++events_; }
        }
        for (uint32_t n = r.var(); n > 0 && r.ok(); --n) {
            const uint32_t k = r.var();
            if (P.rocks && r.ok()) { (void)P.rocks->remove(*P.phys, k); ++events_; }
        }
        for (uint32_t n = r.var(); n > 0 && r.ok(); --n) {
            const int ti = int(r.var());
            const int how = r.u8();
            const bool long_ago = how == 1;
            const double dx = long_ago ? 0 : r.f32(), dz = long_ago ? 0 : r.f32();
            if (!P.forest || !r.ok() || ti < 0 || size_t(ti) >= P.forest->trees.size()) continue;
            if (long_ago) (void)P.forest->restore_fallen(ti);
            else P.forest->topple(ti, dx, dz, how == 2);
            ++events_;
        }
        for (uint32_t n = r.var(); n > 0 && r.ok(); --n) {
            const uint32_t k = r.var();
            const things::Pose p = things::read_pose(r);
            if (r.ok()) aim(k, p, m.at, whole);
        }
        placed_ = true;
    }

    std::deque<Message> queue_;
    std::unordered_map<uint32_t, Track> tracks_;
    std::vector<uint32_t> keys_;
    std::vector<DirtBody> bodies_, set_;
    std::vector<uint8_t> asleep_;
    std::vector<float> poses_, still_;
    bool begun_ = false, placed_ = false;
    uint64_t events_ = 0;
};

}  // namespace net
