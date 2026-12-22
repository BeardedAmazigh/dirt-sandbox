// The game's connection (src/net/link.hpp) against the local relay (relay/local.js, started here with Node):
// a host and six guests in one room, messages both ways, an eighth player refused, the host leaving.
// Skipped (exit 77) when Node or the relay's packages are missing.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <thread>

#include "net/link.hpp"

#ifdef _WIN32
#include <windows.h>
#else
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {
int checks = 0, failures = 0;
void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) ++failures;
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what.c_str());
}
using namespace std::chrono_literals;

// The relay as a child process.
struct Relay {
#ifdef _WIN32
    PROCESS_INFORMATION pi{};
    bool start(const std::string& dir, int port) {
        STARTUPINFOA si{};
        si.cb = sizeof si;
        std::string cmd = "node local.js " + std::to_string(port);
        return CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, dir.c_str(), &si, &pi);
    }
    ~Relay() {
        if (pi.hProcess) { TerminateProcess(pi.hProcess, 0); CloseHandle(pi.hProcess); CloseHandle(pi.hThread); }
    }
#else
    pid_t pid = -1;
    bool start(const std::string& dir, int port) {
        pid = fork();
        if (pid == 0) {
            if (chdir(dir.c_str()) != 0) _exit(127);
            const std::string p = std::to_string(port);
            execlp("node", "node", "local.js", p.c_str(), static_cast<char*>(nullptr));
            _exit(127);
        }
        return pid > 0;
    }
    ~Relay() {
        if (pid > 0) { kill(pid, SIGTERM); waitpid(pid, nullptr, 0); }
    }
#endif
};

// Waits until `pred` holds (polling `links`' messages into their inboxes), up to `limit`.
template <class P>
bool until(P pred, std::chrono::milliseconds limit = 3000ms) {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < end) {
        if (pred()) return true;
        std::this_thread::sleep_for(10ms);
    }
    return pred();
}

struct Player {
    net::Link link;
    std::vector<net::Message> got;
    void pump() { for (auto& m : link.poll()) got.push_back(std::move(m)); }
    std::string sys_text(size_t k) const {  // the k-th relay message's JSON
        size_t n = 0;
        for (const auto& m : got)
            if (m.kind == 0 && n++ == k) return std::string(m.body.begin(), m.body.end());
        return {};
    }
    int id() const {  // from the welcome: "id":N
        const std::string w = sys_text(0);
        const size_t k = w.find("\"id\":");
        return k == std::string::npos ? -1 : std::atoi(w.c_str() + k + 5);
    }
    size_t data() const {
        size_t n = 0;
        for (const auto& m : got) n += m.kind != 0;
        return n;
    }
};
}  // namespace

int main(int argc, char** argv) {
    namespace fs = std::filesystem;
    fs::path dir = argc > 1 ? fs::path(argv[1]) : fs::path("../relay");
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
    const std::string base = "ws://127.0.0.1:" + std::to_string(port) + "/room/TESTAB";

    // The relay takes a moment to start: retry the host until it connects.
    Player host;
    bool up = false;
    for (int tries = 0; tries < 50 && !up; ++tries) {
        host.link.start(base + "?host=1&name=Host");
        up = until([&] { return host.link.state() != net::Link::State::connecting; }, 2000ms) && host.link.state() == net::Link::State::open;
        if (!up) std::this_thread::sleep_for(100ms);
    }
    check(up, "the host connects to the relay");
    if (!up) { std::printf("(%s)\n", host.link.error().c_str()); return 1; }
    check(until([&] { host.pump(); return host.sys_text(0).find("\"welcome\"") != std::string::npos; }) && host.id() == 0, "and is welcomed as player 0");

    std::vector<std::unique_ptr<Player>> guests;
    for (int i = 1; i <= 6; ++i) {
        guests.push_back(std::make_unique<Player>());
        guests.back()->link.start(base + "?name=G" + std::to_string(i));
    }
    const bool all_in = until([&] {
        for (auto& g : guests) { g->pump(); if (g->sys_text(0).find("\"welcome\"") == std::string::npos) return false; }
        return true;
    });
    check(all_in, "six guests join the room");
    {
        int mask = 0;
        for (auto& g : guests) if (g->id() >= 1 && g->id() <= 6) mask |= 1 << g->id();
        check(mask == 0x7e, "they are players 1 to 6");
    }

    // Guest 3 to the host; the host to everyone; the host to guest 5.
    const uint8_t hello[] = {1, 2, 3};
    check(guests[2]->link.send(7, 0, hello), "a guest sends");
    check(until([&] { host.pump(); return host.data() == 1; }), "the host receives it");
    const net::Message* m = nullptr;
    for (const auto& x : host.got) if (x.kind == 7) m = &x;
    check(m && m->peer == guests[2]->id() && m->body.size() == 3 && m->body[2] == 3, "marked with the sender's id, intact");
    std::vector<uint8_t> big(20000);
    for (size_t i = 0; i < big.size(); ++i) big[i] = uint8_t(i * 7);
    check(host.link.send(9, 255, big), "the host sends 20 kB to everyone");
    check(until([&] { for (auto& g : guests) { g->pump(); if (g->data() < 1) return false; } return true; }), "every guest receives it");
    bool intact = true;
    for (auto& g : guests) for (const auto& x : g->got) if (x.kind == 9) intact = intact && x.body == big;
    check(intact, "intact (a frame over 16 kB)");
    const uint8_t one[] = {42};
    host.link.send(10, uint8_t(guests[4]->id()), one);
    check(until([&] { guests[4]->pump(); return guests[4]->data() == 2; }), "a message for one guest reaches it");
    std::this_thread::sleep_for(150ms);
    size_t others = 0;
    for (size_t i = 0; i < guests.size(); ++i) { guests[i]->pump(); if (i != 4) others += guests[i]->data() > 1; }
    check(others == 0, "and no one else");

    Player eighth;
    eighth.link.start(base + "?name=G7");
    check(until([&] { eighth.pump(); return eighth.link.state() == net::Link::State::closed; }), "an eighth player's connection is closed");
    check(eighth.sys_text(0).find("\"full\"") != std::string::npos, "because the room is full: " + eighth.sys_text(0));

    host.link.stop();
    check(until([&] { for (auto& g : guests) { g->pump(); if (g->link.state() != net::Link::State::closed) return false; } return true; }),
          "the host leaving closes every guest's connection");
    std::printf("%d checks, %d failed (in %llu bytes, out %llu bytes at the host)\n", checks, failures,
                (unsigned long long)host.link.bytes_in(), (unsigned long long)host.link.bytes_out());
    return failures ? 1 : 0;
}
