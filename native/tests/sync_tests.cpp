// The multiplayer sync (src/net/machine_sync.hpp, terrain_sync.hpp, docs/NATIVE_MULTIPLAYER.md): what the host
// sends brings a guest's machines and ground to the host's.
#include <cstdio>
#include <format>
#include <string>

#include "core/jobs.hpp"
#include "net/machine_sync.hpp"
#include "net/score.hpp"
#include "net/terrain_sync.hpp"
#include "terrain/mapgen.hpp"
#include "terrain/terrain.hpp"

namespace {
int checks = 0, failures = 0;
void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what.c_str());
}
struct Placed {
    machines::Rig* rig = nullptr;
    machines::Mat4 root;
};
machines::Rig make_rig(int nodes) {
    machines::Rig r;
    for (int i = 1; i < nodes; ++i) r.group(i / 2);
    return r;
}
double worst(const std::vector<Placed>& a, const std::vector<Placed>& b) {
    double w = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        for (int k = 0; k < 16; ++k) w = std::max(w, std::fabs(a[i].root.e[size_t(k)] - b[i].root.e[size_t(k)]));
        for (size_t n = 0; n < a[i].rig->nodes.size(); ++n) {
            const auto &x = a[i].rig->nodes[n], &y = b[i].rig->nodes[n];
            w = std::max({w, std::fabs(x.position.x - y.position.x), std::fabs(x.position.y - y.position.y), std::fabs(x.position.z - y.position.z),
                          std::fabs(x.quaternion.x - y.quaternion.x), std::fabs(x.quaternion.w - y.quaternion.w), std::fabs(x.scale.y - y.scale.y),
                          x.visible == y.visible ? 0.0 : 1.0});
        }
    }
    return w;
}
}  // namespace

int main() {
    // ---- Machines: three placements of 40, 12 and 60 nodes.
    std::vector<machines::Rig> hr{make_rig(40), make_rig(12), make_rig(60)}, gr = hr, lr = hr;
    std::vector<Placed> host, guest, late;
    for (size_t i = 0; i < hr.size(); ++i) { host.push_back({&hr[i], {}}); guest.push_back({&gr[i], {}}); late.push_back({&lr[i], {}}); }
    net::PoseSender tx;
    net::PoseReceiver rx;
    auto first = tx.delta(host);
    check(!first.empty() && rx.read(first), std::format("the first message carries everything ({} bytes)", first.size()));
    check(tx.delta(host).empty(), "nothing moved: nothing sent");
    // The host drives: the root moves and turns, an arm swings, a rope stretches, a part hides.
    host[0].root.make_rotation_y(0.4);
    host[0].root.e[12] = 12.5; host[0].root.e[14] = -3.25;
    hr[0].nodes[5].quaternion.set_from_axis_angle({1, 0, 0}, 0.7);
    hr[0].nodes[6].position = {0.5, 1.25, -2};
    hr[2].nodes[30].scale = {1, 3.5, 1};
    hr[1].nodes[3].visible = false;
    auto d = tx.delta(host);
    check(!d.empty() && d.size() < 200, std::format("a few parts moved: a small message ({} bytes)", d.size()));
    check(rx.read(d), "the guest reads it");
    rx.apply(guest, 1.0 / 60, 0);  // no easing: straight to the values
    check(worst(host, guest) < 2e-4, std::format("the guest's machines match the host's (worst difference {:.6f})", worst(host, guest)));
    // Easing: a step of 1 m is taken in part over one frame, and nearly all of it over 0.3 s.
    host[0].root.e[12] += 1;
    rx.read(tx.delta(host));
    rx.apply(guest, 1.0 / 60, 0.05);
    const double part = guest[0].root.e[12] - 12.5;
    for (int f = 0; f < 18; ++f) rx.apply(guest, 1.0 / 60, 0.05);
    check(part > 0.1 && part < 0.6 && std::fabs(guest[0].root.e[12] - 13.5) < 0.01, std::format("motion is eased ({:.2f} m in a frame, there in 0.3 s)", part));
    // A guest who joins late gets the whole last-sent state.
    net::PoseReceiver lrx;
    check(lrx.read(tx.full()), std::format("a late guest reads the whole state ({} bytes)", tx.full().size()));
    lrx.apply(late, 0, 0);
    check(worst(host, late) < 2e-4, "and matches the host");
    check(!rx.read(std::vector<uint8_t>{0, 5, 0, 1}), "a broken message is refused");

    // ---- Ground: the host digs and dumps; the guest's ground follows.
    core::Jobs jobs;
    using T = terrain::CompactTerrain;
    T th{terrain::CompactStore(mapgen::build_map(&jobs))};
    T tg{terrain::CompactStore(mapgen::build_map(&jobs))};
    T tl{terrain::CompactStore(mapgen::build_map(&jobs))};
    net::BlockSender<T> bs;
    net::BlockReceiver<T> grx, lrx2;
    check(bs.changed(th).empty(), "an untouched map: no blocks to send");
    th.deposit(-40, 20, 30);
    th.deposit(10, 60, 12);
    for (int k = 0; k < 20; ++k) th.trample(-30 + k * 0.3, 22);
    th.relax(3);
    size_t bytes = 0;
    int blocks = 0, msgs = 0;
    for (int k = 0; k < 40; ++k) {
        auto body = bs.changed(th, 8, 1);
        if (body.empty()) break;
        bytes += body.size();
        ++msgs;
        const int n = grx.read(body, tg);
        blocks += std::max(0, n);
    }
    double diff = 0;
    for (size_t i = 0; i < size_t(T::V) * T::V; ++i) diff = std::max(diff, std::fabs(th.height(i) - tg.height(i)));
    std::printf("  (%d blocks in %d messages, %zu bytes: %.0f bytes a block)\n", blocks, msgs, bytes, blocks ? double(bytes) / blocks : 0.0);
    check(blocks > 0 && diff < 0.002, std::format("the guest's ground matches the host's to {:.4f} m", diff));
    check(blocks > 0 && bytes / size_t(blocks) < 4000, "a block takes under 4 kB");
    size_t fresh_diff = 0;
    for (size_t i = 0; i < size_t(T::V) * T::V; ++i) fresh_diff += (th.fresh(i) != 0) != (tg.fresh(i) != 0) || th.disturbed(i) != tg.disturbed(i);
    check(fresh_diff == 0, "and its disturbed and fresh marks");
    check(!tg.take_dirty_tiles().empty(), "the guest's ground is marked changed (drawn and collided again)");
    // More work on the same place: only the differences go.
    th.deposit(-40, 20, 2);
    size_t bytes2 = 0;
    int blocks2 = 0;
    for (int k = 0; k < 40; ++k) {
        auto body = bs.changed(th, 8, 1);
        if (body.empty()) break;
        bytes2 += body.size();
        blocks2 += std::max(0, grx.read(body, tg));
    }
    diff = 0;
    for (size_t i = 0; i < size_t(T::V) * T::V; ++i) diff = std::max(diff, std::fabs(th.height(i) - tg.height(i)));
    std::printf("  (again: %d blocks, %zu bytes)\n", blocks2, bytes2);
    check(blocks2 > 0 && diff < 0.002, std::format("a second change, sent as differences, matches too ({:.4f} m)", diff));
    int late_blocks = 0;
    for (const auto& body : bs.for_newcomer(th)) late_blocks += std::max(0, lrx2.read(body, tl));
    diff = 0;
    for (size_t i = 0; i < size_t(T::V) * T::V; ++i) diff = std::max(diff, std::fabs(th.height(i) - tl.height(i)));
    check(late_blocks > 0 && diff < 0.002, std::format("a guest who joins late gets every changed block ({}), and matches", late_blocks));
    // The score board's count.
    {
        net::EarthCount c;
        double sum = c.take(3, 12.5);
        check(sum == 0, "what a machine moved before the count started is nobody's");
        sum = c.take(3, 14) + c.take(3, 14) + c.take(3, 17.5);
        check(std::fabs(sum - 5) < 1e-12, "a digger's score is what its total rose by");
        check(c.take(3, 0) == 0 && c.take(3, 2) == 2, "a machine put back to zero takes nothing away");
        sum = c.take(0, 0, 0) + c.take(0, 0, 8) + c.take(0, 0, 7.5);
        check(sum == 0, "loading a truck, or losing some on the way, scores nothing");
        sum = c.take(0, 0, 4, true) + c.take(0, 0, 0, true) + c.take(0, 0, 0, false);
        check(sum == 7.5, "a truck's score is what it tips out");
        c.left("Ana", 41);
        check(c.back("Ana") == 41 && c.back("Ana") == 0 && c.back("Bo") == 0, "a player who comes back finds their score");
    }
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
