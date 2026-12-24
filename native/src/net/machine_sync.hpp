// The machines' poses from the host to the guests (docs/NATIVE_MULTIPLAYER.md).
//
// A machine is drawn from its placements: each a root matrix and a rig of nodes (position, rotation, scale,
// shown) under it (machines/rig.hpp, Fleet::draws). The host sends what changed since its last send; WebSocket
// messages arrive whole and in order, so a guest that has applied every message so far holds exactly what the
// host sent. A guest joining late is sent the whole of that last-sent state first.
//
// On a guest the machines are not simulated: they are shown a little behind the host's clock (scene_sync.hpp Playback), on
// the straight way between the two places the messages tell for that moment, so they move as evenly as they did there.
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>
#include <vector>

#include "machines/rig.hpp"
#include "net/protocol.hpp"

namespace net {

struct NodePose {
    float p[3] = {0, 0, 0};
    int16_t q[4] = {0, 0, 0, 32767};  // quaternion x, y, z, w x 32767
    float s[3] = {1, 1, 1};
    uint8_t shown = 1;
};
struct RootPose {
    float m[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0};  // columns 0-2 (rotation and scale) then the translation
};

inline int16_t q16(double v) { return int16_t(std::lround(std::clamp(v, -1.0, 1.0) * 32767)); }
inline NodePose pose_of(const machines::Node& n) {
    NodePose o;
    for (int k = 0; k < 3; ++k) o.p[k] = float(k == 0 ? n.position.x : k == 1 ? n.position.y : n.position.z);
    o.q[0] = q16(n.quaternion.x); o.q[1] = q16(n.quaternion.y); o.q[2] = q16(n.quaternion.z); o.q[3] = q16(n.quaternion.w);
    o.s[0] = float(n.scale.x); o.s[1] = float(n.scale.y); o.s[2] = float(n.scale.z);
    o.shown = n.visible ? 1 : 0;
    return o;
}
inline RootPose root_of(const machines::Mat4& m) {
    RootPose r;
    for (int c = 0; c < 3; ++c)
        for (int k = 0; k < 3; ++k) r.m[c * 3 + k] = float(m.e[size_t(c * 4 + k)]);
    for (int k = 0; k < 3; ++k) r.m[9 + k] = float(m.e[size_t(12 + k)]);
    return r;
}

/// The parts of a node's pose that differ (bits: 1 position, 2 rotation, 4 scale, 8 shown).
inline uint8_t differ(const NodePose& a, const NodePose& b) {
    uint8_t m = 0;
    for (int k = 0; k < 3; ++k) if (std::fabs(a.p[k] - b.p[k]) > 5e-4f) m |= 1;
    for (int k = 0; k < 4; ++k) if (std::abs(a.q[k] - b.q[k]) > 1) m |= 2;
    for (int k = 0; k < 3; ++k) if (std::fabs(a.s[k] - b.s[k]) > 1e-4f) m |= 4;
    if (a.shown != b.shown) m |= 8;
    return m;
}
inline bool differ(const RootPose& a, const RootPose& b) {
    for (int k = 0; k < 9; ++k) if (std::fabs(a.m[k] - b.m[k]) > 2e-4f) return true;
    for (int k = 9; k < 12; ++k) if (std::fabs(a.m[k] - b.m[k]) > 5e-4f) return true;
    return false;
}

/// What the host last sent for every placement (and so what every guest that has kept up holds).
struct PoseState {
    std::vector<RootPose> roots;
    std::vector<std::vector<NodePose>> nodes;
};

/// The host's side. `Placed` has `Rig* rig` and `Mat4 root` (machines::Fleet::Placed).
class PoseSender {
public:
    /// The changes since the last call, as a `poses` body; empty when nothing moved.
    template <class Placed>
    std::vector<uint8_t> delta(const std::vector<Placed>& placed) { return encode(placed, false); }
    /// Everything as last sent (for a guest who joins now); call after delta() so it matches what was broadcast.
    std::vector<uint8_t> full() const {
        Writer w;
        w.u8(1);
        w.u16(uint16_t(state_.roots.size()));
        for (size_t i = 0; i < state_.roots.size(); ++i) {
            w.u16(uint16_t(i));
            write_root(w, state_.roots[i]);
            w.u16(uint16_t(state_.nodes[i].size()));
            for (size_t n = 0; n < state_.nodes[i].size(); ++n) write_node(w, uint16_t(n), 0x0f, state_.nodes[i][n]);
        }
        return std::move(w.out);
    }
    const PoseState& state() const { return state_; }

private:
    template <class Placed>
    std::vector<uint8_t> encode(const std::vector<Placed>& placed, bool all) {
        const bool fresh = state_.roots.empty();
        state_.roots.resize(placed.size());  // (machines added since go whole: their nodes are not known yet)
        state_.nodes.resize(placed.size());
        Writer w;
        w.u8(fresh || all ? 1 : 0);
        const size_t count_at = w.size();
        w.u16(0);
        uint16_t entries = 0;
        for (size_t i = 0; i < placed.size(); ++i) {
            const auto& p = placed[i];
            const RootPose r = root_of(p.root);
            auto& known = state_.nodes[i];
            const auto& nodes = p.rig->nodes;
            const bool resized = known.size() != nodes.size();
            if (resized) known.assign(nodes.size(), NodePose{});
            std::vector<std::pair<uint16_t, uint8_t>> changed;
            for (size_t n = 0; n < nodes.size(); ++n) {
                const NodePose now = pose_of(nodes[n]);
                const uint8_t m = fresh || resized || all ? uint8_t(0x0f) : differ(now, known[n]);
                if (m) { changed.push_back({uint16_t(n), m}); known[n] = now; }
            }
            const bool root_moved = fresh || resized || all || differ(r, state_.roots[i]);
            if (!root_moved && changed.empty()) continue;
            ++entries;
            w.u16(uint16_t(i | (root_moved ? 0x8000 : 0)));
            if (root_moved) { state_.roots[i] = r; write_root(w, r); }
            w.u16(uint16_t(changed.size()));
            for (const auto& [n, m] : changed) write_node(w, n, m, known[n]);
        }
        if (entries == 0) return {};
        w.out[count_at] = uint8_t(entries);
        w.out[count_at + 1] = uint8_t(entries >> 8);
        return std::move(w.out);
    }
    static void write_root(Writer& w, const RootPose& r) { for (float v : r.m) w.f32(v); }
    static void write_node(Writer& w, uint16_t n, uint8_t m, const NodePose& p) {
        w.u16(n);
        w.u8(m);
        if (m & 1) for (float v : p.p) w.f32(v);
        if (m & 2) for (int16_t v : p.q) w.i16(v);
        if (m & 4) for (float v : p.s) w.f32(v);
        if (m & 8) w.u8(p.shown);
    }
    PoseState state_;
};

/// A guest's side: the latest values received, and the eased values drawn.
class PoseReceiver {
public:
    /// Applies a `poses` body to the targets. False if it does not fit (a broken or foreign message).
    bool read(std::span<const uint8_t> body) {
        Reader r(body);
        const bool full = r.u8() == 1;
        const uint16_t entries = full ? r.u16() : r.u16();
        for (uint16_t e = 0; e < entries && r.ok(); ++e) {
            uint16_t i = r.u16();
            const bool root = full || (i & 0x8000);
            i &= 0x7fff;
            if (i >= 4096) return false;
            if (i >= target_.roots.size()) {
                target_.roots.resize(i + 1);
                target_.nodes.resize(i + 1);
                have_.resize(i + 1, 0);
            }
            if (root) {
                for (float& v : target_.roots[i].m) v = r.f32();
                have_[i] = 1;
            }
            const uint16_t n = r.u16();
            for (uint16_t k = 0; k < n && r.ok(); ++k) {
                const uint16_t node = r.u16();
                const uint8_t m = r.u8();
                if (node >= 4096) return false;
                auto& list = target_.nodes[i];
                if (node >= list.size()) list.resize(node + 1);
                NodePose& p = list[node];
                if (m & 1) for (float& v : p.p) v = r.f32();
                if (m & 2) for (int16_t& v : p.q) v = r.i16();
                if (m & 4) for (float& v : p.s) v = r.f32();
                if (m & 8) p.shown = r.u8();
            }
        }
        if (r.ok()) ++received_;
        return r.ok();
    }

    /// Eases every placement's root and nodes towards the targets (time constant `tau` seconds; snaps when a
    /// root jumped more than 5 m, or on the first values).
    template <class Placed>
    void apply(std::vector<Placed>& placed, double dt, double tau = 0.05) {
        const double a = tau <= 0 ? 1.0 : 1.0 - std::exp(-dt / tau);
        for (size_t i = 0; i < placed.size() && i < target_.roots.size(); ++i) {
            if (!have_[i]) continue;
            auto& p = placed[i];
            const RootPose& t = target_.roots[i];
            const double dx = t.m[9] - p.root.e[12], dy = t.m[10] - p.root.e[13], dz = t.m[11] - p.root.e[14];
            const bool snap = !shown_once_ || dx * dx + dy * dy + dz * dz > 25;
            const double k = snap ? 1.0 : a;
            for (int c = 0; c < 3; ++c)
                for (int j = 0; j < 3; ++j) {
                    double& e = p.root.e[size_t(c * 4 + j)];
                    e += (t.m[c * 3 + j] - e) * k;
                }
            for (int j = 0; j < 3; ++j) p.root.e[size_t(12 + j)] += (t.m[9 + j] - p.root.e[size_t(12 + j)]) * k;
            auto& nodes = p.rig->nodes;
            const auto& tn = target_.nodes[i];
            for (size_t n = 0; n < nodes.size() && n < tn.size(); ++n) {
                auto& node = nodes[n];
                const NodePose& q = tn[n];
                node.position.x += (q.p[0] - node.position.x) * k;
                node.position.y += (q.p[1] - node.position.y) * k;
                node.position.z += (q.p[2] - node.position.z) * k;
                node.scale.x += (q.s[0] - node.scale.x) * k;
                node.scale.y += (q.s[1] - node.scale.y) * k;
                node.scale.z += (q.s[2] - node.scale.z) * k;
                machines::Quat to{q.q[0] / 32767.0, q.q[1] / 32767.0, q.q[2] / 32767.0, q.q[3] / 32767.0};
                auto& from = node.quaternion;
                if (from.dot(to) < 0) { to.x = -to.x; to.y = -to.y; to.z = -to.z; to.w = -to.w; }  // the short way
                from.x += (to.x - from.x) * k;
                from.y += (to.y - from.y) * k;
                from.z += (to.z - from.z) * k;
                from.w += (to.w - from.w) * k;
                from.normalize();
                node.visible = q.shown != 0;
            }
        }
        shown_once_ = shown_once_ || !have_.empty();
    }
    /// A `poses` body of the host's time `at` (s), to be shown in its turn.
    void push(double at, std::vector<uint8_t> body) { queue_.push_back({at, std::move(body)}); }
    /// Every placement where it was at time `now`.
    template <class Placed>
    void play(std::vector<Placed>& placed, double now) {
        while (!queue_.empty() && (queue_.front().first <= now + EVERY || queue_.size() > 90)) {
            const double at = queue_.front().first;
            from_ = target_;
            from_at_ = std::max(at - EVERY, std::min(to_at_, at));
            to_at_ = at;
            (void)read(std::span<const uint8_t>(queue_.front().second));
            queue_.pop_front();
        }
        const double f = to_at_ > from_at_ ? std::clamp((now - from_at_) / (to_at_ - from_at_), 0.0, 1.0) : 1;
        for (size_t i = 0; i < placed.size() && i < target_.roots.size(); ++i) {
            if (!have_[i]) continue;
            auto& p = placed[i];
            const RootPose& b = target_.roots[i];
            const bool had = i < from_.roots.size() && i < had_.size() && had_[i];
            const RootPose& a = had ? from_.roots[i] : b;
            const double dx = b.m[9] - a.m[9], dy = b.m[10] - a.m[10], dz = b.m[11] - a.m[11];
            const double k = dx * dx + dy * dy + dz * dz > 25 ? 1 : f;  // (put somewhere else)
            auto mix = [k](float x, float y) { return x + (double(y) - x) * k; };
            for (int c = 0; c < 4; ++c)
                for (int j = 0; j < 3; ++j) p.root.e[size_t(c * 4 + j)] = mix(a.m[c * 3 + j], b.m[c * 3 + j]);
            auto& nodes = p.rig->nodes;
            const auto& bn = target_.nodes[i];
            const auto& an = had && from_.nodes[i].size() == bn.size() ? from_.nodes[i] : bn;
            for (size_t n = 0; n < nodes.size() && n < bn.size(); ++n) {
                auto& node = nodes[n];
                const NodePose &x = an[n], &y = bn[n];
                node.position.x = mix(x.p[0], y.p[0]);
                node.position.y = mix(x.p[1], y.p[1]);
                node.position.z = mix(x.p[2], y.p[2]);
                node.scale.x = mix(x.s[0], y.s[0]);
                node.scale.y = mix(x.s[1], y.s[1]);
                node.scale.z = mix(x.s[2], y.s[2]);
                double dot = 0;
                for (int c = 0; c < 4; ++c) dot += double(x.q[c]) * y.q[c];
                const double sign = dot < 0 ? -1 : 1;  // the short way
                auto turn = [&](int c) { return (x.q[c] + (y.q[c] * sign - x.q[c]) * k) / 32767.0; };
                node.quaternion.x = turn(0);
                node.quaternion.y = turn(1);
                node.quaternion.z = turn(2);
                node.quaternion.w = turn(3);
                node.quaternion.normalize();
                node.visible = y.shown != 0;
            }
        }
        had_ = have_;
        shown_once_ = true;
    }
    uint64_t received() const { return received_; }
    const PoseState& target() const { return target_; }

private:
    PoseState target_;
    std::vector<uint8_t> have_, had_;
    static constexpr double EVERY = 1.0 / 15;  // between two of the host's messages (s)
    std::deque<std::pair<double, std::vector<uint8_t>>> queue_;
    PoseState from_;
    double from_at_ = 0, to_at_ = 0;
    uint64_t received_ = 0;
    bool shown_once_ = false;
};

}  // namespace net
