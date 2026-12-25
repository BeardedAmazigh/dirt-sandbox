// A multiplayer game (docs/NATIVE_MULTIPLAYER.md): up to 7 players, a machine each (several may take the same type: a
// further one comes out of the hangar for them), through the relay.
//
// The host's game is the one that runs: it steps every machine (a guest's with that guest's controls), digs, and
// decides the mission. It sends the guests what moved (net/machine_sync.hpp), the ground that changed
// (net/terrain_sync.hpp), each machine's body, speed and load, and the mission's state and messages. A guest
// does not step the machines: it poses them from what it receives, takes the ground blocks into its own terrain
// (its water then runs on them), and sends its controls.
#pragma once

#include "app/hud.hpp"
#include "app/mission.hpp"
#include "machines/driven.hpp"
#include "net/link.hpp"
#include "net/machine_sync.hpp"
#include "net/protocol.hpp"
#include "net/scene_sync.hpp"
#include "net/score.hpp"
#include "net/terrain_sync.hpp"
#include "sim/world.hpp"

#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <vector>

namespace app {

class NetSession {
public:
    enum class Role { host, guest };
    enum class Phase { connecting, joining, playing, ended };
    struct Player {
        uint8_t id = 0;
        std::string name;
        int machine = -1;  // index into Driven, -1: none yet
        // The host's copy of a guest's controls (raw sticks, its gear and cruise), and when they came.
        machines::Input input{};
        int gear = 4;
        bool cruise = false;
        double heard = 0;
        double moved = 0;   // earth this player has moved, m3 (the host counts and sends it)
    };
    /// What the session works on: the app's, alive while it runs.
    struct World {
        sim::World& sim;
        machines::Driven& driven;
        machines::Fleet& fleet;
        mission::Mission* mission = nullptr;
        std::vector<hud::Gear>* gears = nullptr;
        bool highland = true;
        net::SceneParts scene{};
        /// Reads a machine's model for one more of it (Fleet of that one); called on a thread of its own.
        std::function<std::unique_ptr<machines::Fleet>(const std::string& name)> build;
        /// Machine i has been added: the picture, the sound and the rest take it in. False: they cannot.
        std::function<bool(size_t i)> added;
    };
    /// So many further machines at the most.
    static constexpr size_t kCopies = 16;
    /// What a guest learns of each machine (the HUD's figures; the body, posed where the host has it).
    struct Telemetry {
        float pose[7] = {0, 0, 0, 0, 0, 0, 1};
        float speed = 0, load = 0, moved = 0, capacity = 0;
        bool have = false;
    };

    /// A fresh room code (six of the relay's letters).
    static std::string new_code();
    /// The default relay (relay/, deployed on Cloudflare's free plan).
    static constexpr const char* kRelay = "https://dirt-sandbox-relay.farhi1991.workers.dev";

    NetSession(Role role, std::string relay, std::string code, std::string name, World w);
    ~NetSession();

    /// Messages in: before the frame's steps (the host takes the guests' controls into the machines).
    void receive(double dt);
    /// The guests' controls into their machines: before every fixed step (the host).
    void drive();
    /// Messages out, and on a guest the machines posed: after the frame.
    void send(double dt);

    /// A guest: the machine it drives and its controls (raw), gear and cruise.
    void set_controls(const machines::Input& in, const hud::Gear& g);
    /// This player wants machine i, or another of its type where someone drives it: one standing idle, else a further one,
    /// which takes a moment. A guest asks the host. True: it is this player's now (a guest: it will be, if still free).
    bool request(size_t i);
    /// A guest: reset its machine (R), or send it back to the hangar (Shift+R).
    void reset_mine(bool hangar = false);

    Role role() const { return role_; }
    bool host() const { return role_ == Role::host; }
    bool guest() const { return role_ == Role::guest; }
    Phase phase() const { return phase_; }
    const std::string& code() const { return code_; }
    const std::string& status() const { return status_; }
    const std::vector<Player>& players() const { return players_; }
    uint8_t me() const { return me_; }
    /// Who drives machine i (nullptr: nobody, or this player).
    const Player* driver(size_t i) const;
    /// Whether this player may take machine i (nobody else drives it).
    bool free_for_me(size_t i) const;
    /// What a guest knows of machine i.
    const Telemetry& telemetry(size_t i) const;
    /// Things to tell the player (someone joined, left; the host left), oldest first; taken once.
    std::vector<std::string> take_notices();
    /// Mission messages from the host (a guest), taken once.
    std::vector<mission::Event> take_events();
    uint64_t bytes_in() const { return link_.bytes_in(); }
    uint64_t bytes_out() const { return link_.bytes_out(); }
    /// Each player's name and the earth they have moved (m3), most first.
    std::vector<std::pair<std::string, double>> team() const;
    uint64_t poses_received() const { return pose_rx_.received(); }
    uint64_t blocks_received() const { return blocks_in_; }
    /// What a guest has been told of the scene: whether it knows how things stand, and the things that happened since.
    bool scene_begun() const { return scene_rx_.begun(); }
    uint64_t scene_events() const { return scene_rx_.events(); }

private:
    void on_relay(const net::Message& m);
    void on_host_message(const net::Message& m);
    void on_guest_message(const net::Message& m);
    void broadcast_game();
    void count_earth();
    std::vector<uint8_t> game_body() const;
    void welcome_guest(uint8_t id);
    Player* player(uint8_t id);
    void notice(std::string s);
    void assign(uint8_t id, int machine);
    int resolve(uint8_t id, int want);
    void update_copies();
    void take_mine();
    void send_scene();
    uint32_t ms() const { return uint32_t(clock_ * 1000); }

    Role role_;
    Phase phase_ = Phase::connecting;
    std::string relay_, code_, name_, status_;
    World w_;
    net::Link link_;
    uint8_t me_ = 0;
    std::vector<Player> players_;
    std::deque<std::string> notices_;
    std::vector<mission::Event> events_;
    // The further machines: the model being read, who asked the host for one, and the list a guest was sent.
    std::future<std::unique_ptr<machines::Fleet>> reading_;
    std::vector<std::pair<uint8_t, std::string>> asked_;
    std::vector<std::string> copies_;
    // The host's.
    double clock_ = 0;
    net::SceneSender scene_tx_;
    net::PoseSender poses_;
    std::unique_ptr<net::BlockSender<terrain::CompactTerrain>> blocks_;
    std::vector<mission::Event> pending_events_;
    double pose_clock_ = 0, block_clock_ = 0, tele_clock_ = 0, mission_clock_ = 0, count_clock_ = 0, score_clock_ = 0;
    // A guest's.
    net::PoseReceiver pose_rx_;
    net::SceneReceiver scene_rx_;
    net::Playback play_;
    std::unique_ptr<net::BlockReceiver<terrain::CompactTerrain>> block_rx_;
    std::vector<Telemetry> tele_;
    machines::Input controls_{};
    hud::Gear gear_{};
    double controls_clock_ = 0;
    std::vector<uint8_t> last_controls_;
    uint64_t blocks_in_ = 0;
    net::EarthCount earth_;               // the host's
    std::vector<uint8_t> last_score_;     // as last sent
    int retries_ = 0;

public:
    /// Mission messages the host's game raised this frame, to send to the guests.
    void mission_events(const std::vector<mission::Event>& ev) {
        if (host()) pending_events_.insert(pending_events_.end(), ev.begin(), ev.end());
    }
};

}  // namespace app
