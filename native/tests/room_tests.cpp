// Multiplayer rooms as players use them (docs/NATIVE_MULTIPLAYER.md): the game's own session (src/app/net_session.cpp), a host
// and guests with a world each, through the local relay. The room's vehicles are the host's choice; a guest with others is sent
// to make its world again; two players take the same type; every one of a type is taken; more players than vehicles; someone
// leaves; the host closes the room. Every player must agree on who drives what, throughout.
// Skipped (exit 77) when Node or the relay's packages are missing.
#include "app/net_session.hpp"
#include "game_world.hpp"
#include "relay_process.hpp"

#include <filesystem>
#include <set>
#include <thread>

namespace {
int failures = 0;
void expect(bool ok, const std::string& what) {
    std::printf("  %-4s %s\n", ok ? "ok" : "FAIL", what.c_str());
    failures += !ok;
}
using app::NetSession;
using Phase = NetSession::Phase;

struct Seat {
    std::string name;
    Game game;
    std::vector<app::hud::Gear> gears;
    std::unique_ptr<NetSession> net;
    std::vector<std::string> told;
    Seat(std::string n, core::Jobs& jobs, const std::string& models, const std::string& own, const machines::Counts& c)
        : name(std::move(n)), game(jobs, models, own, c), gears(game.driven->size()) {}
    void open(NetSession::Role role, const std::string& relay, const std::string& code, bool fresh = true) {
        NetSession::World w{*game.world, *game.driven, *game.fleet, nullptr, &gears, true};
        w.fresh = fresh;
        w.scene = {&game.world->physics(), game.boulders.get(), game.rocks.get(), game.props.get(), game.forest.get()};
        if (role == NetSession::Role::guest) game.world->before_step = nullptr, game.world->before_physics = nullptr;
        else game.world->before_step = [this](sim::World&) { if (net) net->drive(); game.driven->step(sim::World::STEP, game.in); };
        net = std::make_unique<NetSession>(role, relay, code, name, w);
    }
    int mine() const {
        for (const auto& p : net->players()) if (p.id == net->me()) return p.machine;
        return -2;
    }
};

struct Table {
    std::vector<Seat*> seats;
    void frame() {
        for (auto* s : seats) {
            if (!s->net) continue;
            s->net->receive(1.0 / 60);
            for (auto& t : s->net->take_notices()) { std::printf("       [%s] %s\n", s->name.c_str(), t.c_str()); s->told.push_back(t); }
            if (s->net->host()) s->game.run(1.0 / 60 + 1e-9);
            s->net->send(1.0 / 60);
        }
    }
    template <class P>
    bool until(P pred, double limit = 20) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(limit);
        while (!pred()) {
            if (std::chrono::steady_clock::now() > end) return false;
            const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(16);
            frame();
            std::this_thread::sleep_until(next);
        }
        return true;
    }
    /// Nobody shares a machine, and everyone in the game has the same list.
    bool agree() const {
        const NetSession* h = seats[0]->net.get();
        std::set<int> taken;
        for (const auto& p : h->players())
            if (p.machine >= 0 && !taken.insert(p.machine).second) return false;
        for (const auto* s : seats) {
            if (!s->net || s->net->phase() != Phase::playing) continue;
            if (s->net->players().size() != h->players().size()) return false;
            for (size_t i = 0; i < h->players().size(); ++i)
                if (s->net->players()[i].id != h->players()[i].id || s->net->players()[i].machine != h->players()[i].machine) return false;
        }
        return true;
    }
};
}  // namespace

int main(int argc, char** argv) try {
    namespace fs = std::filesystem;
    const fs::path dir = argc > 1 ? fs::path(argv[1]) : fs::path("../relay");
    const std::string models = argc > 2 ? argv[2] : "../public/models", own = argc > 3 ? argv[3] : "assets/models";
    if (!fs::exists(dir / "local.js") || !fs::exists(dir / "node_modules" / "ws")) {
        std::printf("skipped: %s has no relay with its packages (npm ci in relay/)\n", dir.string().c_str());
        return 77;
    }
    const int port = 20000 + int(std::chrono::steady_clock::now().time_since_epoch().count() % 20000);
    Relay relay;
    if (!relay.start(fs::absolute(dir).string(), port)) {
        std::printf("skipped: cannot start node\n");
        return 77;
    }
    std::this_thread::sleep_for(std::chrono::seconds(2));
    const std::string url = "http://127.0.0.1:" + std::to_string(port), code = "RMTEST";
    core::Jobs jobs;
    mapgen::use_highland(true);

    machines::Counts room{};
    room[size_t(machines::type_of("excavator"))] = 1;
    room[size_t(machines::type_of("truck"))] = 1;
    room[size_t(machines::type_of("dozer BZ-72"))] = 2;
    Seat host("Host", jobs, models, own, room);
    auto& D = *host.game.driven;
    size_t dozer1 = 0, exc = 0;
    while (D.at(dozer1).name != "dozer BZ-72") ++dozer1;
    while (D.at(exc).name != "excavator") ++exc;
    expect(D.size() == 4 && D.originals() == 3 && D.at(3).name == "dozer BZ-72", "the room: an excavator, a truck and two bulldozers, nothing else");
    Table T{{&host}};
    host.open(NetSession::Role::host, url, code);
    expect(T.until([&] { return host.net->phase() == Phase::playing; }), "the host's room opens");
    (void)host.net->request(dozer1);
    expect(host.mine() == int(dozer1), "the host takes a bulldozer");

    {   // A game as it starts: one of each. Not in the room's list yet, only told what it needs.
        Seat other("Ann", jobs, models, own, machines::one_of_each());
        T.seats.push_back(&other);
        other.open(NetSession::Role::guest, url, code);
        expect(T.until([&] { return other.net->phase() == Phase::refit; }) && other.net->wanted() == room, "a guest with the usual vehicles is told the room's");
        (void)T.until([&] { return false; }, 0.5);
        expect(host.net->players().size() == 1 && host.told.size() <= 1, "and nobody was said to have joined or left");
        T.seats.pop_back();
    }
    Seat ann("Ann", jobs, models, own, room), bob("Bob", jobs, models, own, room), cat("Cat", jobs, models, own, room), dan("Dan", jobs, models, own, room);
    for (auto* s : {&ann, &bob, &cat, &dan}) T.seats.push_back(s);
    ann.open(NetSession::Role::guest, url, code, false);
    expect(T.until([&] { return ann.net->phase() == Phase::refit; }), "one who has played in their world is told to make it again, even with the same vehicles");
    ann.open(NetSession::Role::guest, url, code);
    expect(T.until([&] { return ann.mine() >= 0; }) && ann.mine() != int(dozer1) && T.agree(), "Ann comes in, and has a vehicle that is free");
    // What stopped the game before: she picks the one the host drives.
    expect(ann.net->request(dozer1), "Ann picks the bulldozer the host drives");
    expect(T.until([&] { return T.agree() && ann.mine() == 3; }), "she gets the second bulldozer, the host keeps the first");
    bob.open(NetSession::Role::guest, url, code);
    expect(T.until([&] { return bob.mine() >= 0 && T.agree(); }), "Bob comes in");
    const int had = bob.mine();
    expect(!bob.net->request(dozer1) && !bob.net->request(3), "Bob picks a bulldozer: both are taken, and he is told so");
    (void)T.until([&] { return false; }, 0.5);
    expect(bob.mine() == had && T.agree(), "he keeps the vehicle he has");
    // Two at once for the same one: the host decides.
    const size_t free_one = size_t(0 + 1 + 2 + 3) - size_t(dozer1) - 3 - size_t(had);
    const bool a = ann.net->request(free_one), b = bob.net->request(free_one);
    expect(a && b && T.until([&] { return T.agree() && (host.net->driver(free_one) != nullptr); }), "Ann and Bob take the same free one at once");
    (void)T.until([&] { return false; }, 0.7);
    expect(T.agree() && ann.mine() >= 0 && bob.mine() >= 0 && ann.mine() != bob.mine(), "one of them has it, the other another");
    expect(int(ann.game.driven->active_index()) == ann.mine() && int(bob.game.driven->active_index()) == bob.mine(), "and each sits in the one the host says");
    // Four vehicles, five players.
    cat.open(NetSession::Role::guest, url, code);
    expect(T.until([&] { return cat.mine() >= 0 && T.agree(); }), "Cat has the last one");
    dan.open(NetSession::Role::guest, url, code);
    expect(T.until([&] { return dan.net->phase() == Phase::playing && dan.mine() == -1 && T.agree(); }), "Dan comes in and looks on: every vehicle is taken");
    const int cats = cat.mine();
    cat.net.reset();
    expect(T.until([&] { return dan.mine() == cats && T.agree(); }), "Cat leaves: Dan has hers");
    // Someone else's vehicle, driven from another computer, moves for all.
    const size_t m = size_t(ann.mine());
    const auto from = D.at(m).machine->translation();
    machines::Input go;
    go.throttle = 1;
    expect(T.until([&] {
        ann.net->set_controls(go, app::hud::Gear{4, false});
        const auto p = D.at(m).machine->translation();
        return std::hypot(p[0] - from[0], p[2] - from[2]) > 3;
    }, 40), "Ann drives hers 3 m");
    ann.net->set_controls({}, app::hud::Gear{4, false});
    (void)T.until([&] { return false; }, 1.5);
    // (A guest draws from the placements, in the same order as the host's.)
    const size_t at = D.at(m).placed;
    const auto &h = host.game.fleet->placed[at].root, &g = bob.game.fleet->placed[bob.game.driven->at(m).placed].root;
    expect(std::hypot(h.e[12] - g.e[12], h.e[14] - g.e[14]) < 0.5, "and Bob sees it there");
    // The host closes the room.
    host.net.reset();
    T.seats.erase(T.seats.begin());
    T.seats.erase(std::find(T.seats.begin(), T.seats.end(), &cat));
    expect(T.until([&] { return std::all_of(T.seats.begin(), T.seats.end(), [](Seat* s) { return s->net->phase() == Phase::ended; }); }), "the host closes the room: everyone is told");
    std::printf("       \"%s\"\n", bob.net->status().c_str());
    std::printf("room: %s\n", failures ? "FAILED" : "ok");
    return failures ? 1 : 0;
} catch (const std::exception& e) {
    std::printf("FATAL %s\n", e.what());
    return 2;
}
