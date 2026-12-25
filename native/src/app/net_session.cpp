#include "app/net_session.hpp"

#include <algorithm>
#include <cstdio>
#include <chrono>
#include <random>

namespace app {

namespace {

using net::Reader;
using net::Writer;

// The relay's JSON (relay/src/room.js): flat objects; enough to read a string or a number by key.
std::string json_str(const std::string& j, const std::string& key) {
    const std::string k = "\"" + key + "\":\"";
    size_t p = j.find(k);
    if (p == std::string::npos) return {};
    p += k.size();
    std::string out;
    for (; p < j.size() && j[p] != '"'; ++p) {
        if (j[p] == '\\' && p + 1 < j.size()) {
            ++p;
            if (j[p] == 'u' && p + 4 < j.size()) { out += '?'; p += 4; continue; }
        }
        out += j[p];
    }
    return out;
}
int json_int(const std::string& j, const std::string& key, int fallback = -1) {
    const std::string k = "\"" + key + "\":";
    const size_t p = j.find(k);
    if (p == std::string::npos) return fallback;
    try {
        return std::stoi(j.substr(p + k.size(), 12));
    } catch (...) {
        return fallback;
    }
}
std::string url_encode(const std::string& s) {
    static const char* hex = "0123456789ABCDEF";
    std::string out;
    for (unsigned char c : s) {
        if (std::isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') out += char(c);
        else { out += '%'; out += hex[c >> 4]; out += hex[c & 15]; }
    }
    return out;
}
std::string room_url(const std::string& relay, const std::string& code, const std::string& name, bool host) {
    std::string base = relay;
    while (!base.empty() && base.back() == '/') base.pop_back();
    return base + "/room/" + code + "?name=" + url_encode(name) + (host ? "&host=1" : "");
}
std::span<const uint8_t> span_of(const std::vector<uint8_t>& v) { return {v.data(), v.size()}; }

/// A `poses` message: the host's time before the body.
std::vector<uint8_t> stamped(uint32_t ms, const std::vector<uint8_t>& body) {
    Writer w;
    w.u32(ms);
    w.out.insert(w.out.end(), body.begin(), body.end());
    return std::move(w.out);
}

}  // namespace

std::string NetSession::new_code() {
    static const char* A = "ABCDEFGHJKMNPQRSTUVWXYZ23456789";
    std::random_device rd;
    std::mt19937 g(rd());
    std::string s;
    for (int i = 0; i < 6; ++i) s += A[g() % 31];
    return s;
}

NetSession::NetSession(Role role, std::string relay, std::string code, std::string name, World w)
    : role_(role), relay_(std::move(relay)), code_(std::move(code)), name_(std::move(name)), w_(w) {
    if (name_.empty()) name_ = role == Role::host ? "Host" : "Guest";
    if (name_.size() > 24) name_.resize(24);
    if (host()) {
        if (code_.empty()) code_ = new_code();
        blocks_ = std::make_unique<net::BlockSender<terrain::CompactTerrain>>();
    } else {
        block_rx_ = std::make_unique<net::BlockReceiver<terrain::CompactTerrain>>();
    }
    tele_.assign(w_.driven.size(), {});
    status_ = host() ? "Opening room " + code_ + "..." : "Joining " + code_ + "...";
    link_.start(room_url(relay_, code_, name_, host()));
}

NetSession::~NetSession() {
    link_.stop();
    if (reading_.valid()) reading_.wait();
}

NetSession::Player* NetSession::player(uint8_t id) {
    for (auto& p : players_)
        if (p.id == id) return &p;
    return nullptr;
}
const NetSession::Player* NetSession::driver(size_t i) const {
    for (const auto& p : players_)
        if (p.id != me_ && p.machine == int(i)) return &p;
    return nullptr;
}
bool NetSession::free_for_me(size_t i) const { return driver(i) == nullptr; }
const NetSession::Telemetry& NetSession::telemetry(size_t i) const {
    static const Telemetry none{};
    return i < tele_.size() ? tele_[i] : none;
}
void NetSession::notice(std::string s) {
    notices_.push_back(std::move(s));
    while (notices_.size() > 8) notices_.pop_front();
}
std::vector<std::string> NetSession::take_notices() {
    std::vector<std::string> out(notices_.begin(), notices_.end());
    notices_.clear();
    return out;
}
std::vector<mission::Event> NetSession::take_events() { return std::exchange(events_, {}); }

std::vector<std::pair<std::string, double>> NetSession::team() const {
    std::vector<std::pair<std::string, double>> out;
    for (const auto& p : players_) out.push_back({p.name, p.moved});
    std::stable_sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    return out;
}

// ---- In.

void NetSession::receive(double dt) {
    (void)dt;
    for (const auto& m : link_.poll()) {
        if (m.kind == net::relay) on_relay(m);
        else if (host()) on_host_message(m);
        else on_guest_message(m);
    }
    update_copies();
    if (phase_ != Phase::ended && link_.state() == net::Link::State::closed) {
        const std::string why = link_.error();
        phase_ = Phase::ended;
        if (status_.find("left") == std::string::npos && status_.find("full") == std::string::npos)
            status_ = "Connection lost" + (why.empty() ? std::string() : ": " + why);
        notice(status_);
    }
}

void NetSession::on_relay(const net::Message& m) {
    const std::string j(m.body.begin(), m.body.end());
    const std::string t = json_str(j, "t");
    if (t == "welcome") {
        me_ = uint8_t(json_int(j, "id", 0));
        players_.clear();
        if (host()) {
            players_.push_back({0, name_, int(w_.driven.active_index())});
            phase_ = Phase::playing;
            status_ = "Room " + code_ + " open";
            notice("Your game is open: friends join with the code " + code_);
        } else {
            phase_ = Phase::joining;
            status_ = "Connected, waiting for the host...";
            Writer w;
            w.u8(net::kVersion);
            w.u8(w_.highland ? 1 : 0);
            w.str(name_);
            link_.send(net::hello, 0, span_of(w.out));
        }
    } else if (t == "join") {
        if (host()) {
            const uint8_t id = uint8_t(json_int(j, "id", 1));
            if (!player(id)) players_.push_back({id, json_str(j, "name"), -1});
        }
    } else if (t == "leave") {
        const uint8_t id = uint8_t(json_int(j, "id", 1));
        if (Player* p = player(id)) {
            notice(p->name + " left the game");
            if (host()) earth_.left(p->name, p->moved);
            if (host() && p->machine >= 0) w_.driven.release(size_t(p->machine));
            std::erase_if(asked_, [&](const auto& a) { return a.first == id; });
            std::erase_if(players_, [&](const Player& q) { return q.id == id; });
            if (host()) broadcast_game();
        }
    } else if (t == "error" || t == "full" || t == "closed") {
        const std::string reason = json_str(j, "reason");
        if (host() && reason.find("already has a host") != std::string::npos && retries_ < 4) {
            // Someone holds this code: another one.
            ++retries_;
            link_.stop();
            code_ = new_code();
            status_ = "Opening room " + code_ + "...";
            link_.start(room_url(relay_, code_, name_, true));
            return;
        }
        phase_ = Phase::ended;
        status_ = reason.empty() ? "The room closed" : reason;
        if (!status_.empty()) status_[0] = char(std::toupper(static_cast<unsigned char>(status_[0])));
        notice(status_);
    }
}

void NetSession::on_host_message(const net::Message& m) {
    Player* p = player(m.peer);
    if (!p || m.peer == 0) return;
    Reader r(span_of(m.body));
    switch (m.kind) {
        case net::hello: {
            const uint8_t version = r.u8();
            const bool highland = r.u8() != 0;
            const std::string name = r.str();
            if (!name.empty()) p->name = name;
            std::string why;
            if (version != net::kVersion) why = "the host has another version of the game: both need the same download";
            else if (highland != w_.highland) why = w_.highland ? "the host plays the lake map: start without --browser-map" : "the host plays the browser's map (--browser-map)";
            if (!why.empty()) {
                Writer w;
                w.str(why);
                link_.send(net::refused, m.peer, span_of(w.out));
                return;
            }
            notice(p->name + " joined the game");
            p->moved += earth_.back(p->name);  // they were here before
            welcome_guest(m.peer);
            break;
        }
        case net::select: {
            const int want = r.i16();
            if (!r.ok()) return;
            if (want >= 0) {
                if (const int i = resolve(m.peer, want); i >= 0) assign(m.peer, i);
            } else assign(m.peer, want);
            broadcast_game();
            break;
        }
        case net::controls: {
            const int machine = r.i16();
            machines::Input in;
            double* f[9] = {&in.throttle, &in.steer, &in.swing, &in.boom, &in.stick, &in.bucket, &in.aux1, &in.aux2, &in.aux3};
            for (double* v : f) *v = net::unstick(r.u8());
            const int gear = std::clamp(int(r.u8()), 1, 4);
            const bool cruise = r.u8() != 0;
            if (!r.ok() || machine != p->machine) return;
            p->input = in;
            p->gear = gear;
            p->cruise = cruise;
            p->heard = 0;
            break;
        }
        case net::reset:
            if (p->machine >= 0 && size_t(p->machine) < w_.driven.size()) {
                if (r.u8() != 0) (void)w_.driven.to_hangar(size_t(p->machine), w_.sim.terrain());
                else hud::reset_machine(w_.sim, w_.driven.at(size_t(p->machine)));
            }
            break;
        default: break;
    }
}

void NetSession::assign(uint8_t id, int machine) {
    Player* p = player(id);
    if (!p) return;
    if (machine >= int(w_.driven.size())) return;
    if (machine >= 0) {
        // Taken by someone else (the host drives its active machine).
        for (const auto& q : players_)
            if (q.id != id && q.machine == machine) return;
    }
    if (p->machine >= 0 && id != 0) w_.driven.release(size_t(p->machine));
    p->machine = machine;
    p->input = {};
    if (machine >= 0 && id != 0) w_.driven.drive_remote(size_t(machine), {});
}

/// The machine a player who wants `want` gets: that one, or where someone else drives it another of its type. -1: a further
/// one is coming (or there are too many).
int NetSession::resolve(uint8_t id, int want) {
    if (want < 0 || size_t(want) >= w_.driven.size()) return -1;
    auto taken = [&](int i) {
        for (const auto& q : players_)
            if (q.id != id && q.machine == i) return true;
        return false;
    };
    std::erase_if(asked_, [&](const auto& a) { return a.first == id; });
    if (!taken(want)) return want;
    const std::string name = w_.driven.at(size_t(want)).name;
    if (const Player* p = player(id); p && p->machine >= 0 && size_t(p->machine) < w_.driven.size() && !taken(p->machine) &&
                                      w_.driven.at(size_t(p->machine)).name == name)
        return p->machine;  // already in one
    for (size_t i = 0; i < w_.driven.size(); ++i)
        if (w_.driven.at(i).name == name && !taken(int(i))) return int(i);
    if (w_.driven.size() - w_.driven.originals() + asked_.size() >= kCopies || !w_.build) {
        if (id == me_) notice("There are too many machines out: take one that is free");
        return -1;
    }
    asked_.push_back({id, name});
    return -1;
}

/// Further machines: the host makes those its players asked for, one after another; a guest those the host has. The model is
/// read on another thread, so the game does not stop meanwhile.
void NetSession::update_copies() {
    if (phase_ == Phase::ended) return;
    const size_t extra = w_.driven.size() - w_.driven.originals();
    if (!reading_.valid()) {
        std::string name;
        if (host() && !asked_.empty()) name = asked_.front().second;
        if (guest() && copies_.size() > extra) name = copies_[extra];
        if (!name.empty() && w_.build) reading_ = std::async(std::launch::async, w_.build, name);
        return;
    }
    if (reading_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    std::optional<size_t> i;
    std::string name;
    try {
        auto one = reading_.get();
        if (one && !one->placed.empty()) name = one->placed[0].name;
        i = w_.driven.add_copy(w_.sim, std::move(one));
        if (i && w_.added && !w_.added(*i)) i.reset();
    } catch (const std::exception& e) {
        i.reset();
        notice(std::string("Another machine could not be made: ") + e.what());
    }
    if (guest()) {
        if (!i) {  // it would not know the host's machines from each other any more
            phase_ = Phase::ended;
            status_ = "A machine of the host's could not be made here";
            notice(status_);
            link_.stop();
        }
        take_mine();
        return;
    }
    const auto ask = asked_;
    std::erase_if(asked_, [&](const auto& a) { return !i || a.second == name; });
    if (!i) return;
    broadcast_game();  // the guests make theirs before anyone drives it
    for (const auto& [id, what] : ask) {
        if (what != name) continue;
        const int got = resolve(id, int(*i));
        if (got < 0) continue;  // two asked: the next one is coming
        assign(id, got);
        if (id == me_) w_.driven.select(size_t(got));
    }
    broadcast_game();
}

/// A guest: at the controls of the machine the host gave it, once that is here.
void NetSession::take_mine() {
    if (const Player* mine = player(me_); mine && mine->machine >= 0 && size_t(mine->machine) < w_.driven.size())
        w_.driven.select(size_t(mine->machine));
}

std::vector<uint8_t> NetSession::game_body() const {
    Writer w;
    w.u8(net::kVersion);
    w.u8(w_.highland ? 1 : 0);
    w.u8(uint8_t(players_.size()));
    for (const auto& p : players_) {
        w.u8(p.id);
        w.str(p.name);
        w.i16(int16_t(p.machine));
    }
    w.u8(uint8_t(w_.driven.size() - w_.driven.originals()));
    for (size_t i = w_.driven.originals(); i < w_.driven.size(); ++i) w.str(w_.driven.at(i).name);
    return std::move(w.out);
}
void NetSession::broadcast_game() {
    if (players_.size() > 1) link_.send(net::game, net::kAll, span_of(game_body()));
}

void NetSession::welcome_guest(uint8_t id) {
    // Who drives what, first a free machine for the newcomer (the next after the host's).
    if (Player* p = player(id); p && p->machine < 0) {
        const size_t n = w_.driven.size();
        for (size_t k = 1; k <= n; ++k) {
            const size_t i = (w_.driven.active_index() + k) % n;
            if (!driver(i) && int(i) != players_[0].machine) {
                bool taken = false;
                for (const auto& q : players_) taken |= q.machine == int(i);
                if (!taken) { assign(id, int(i)); break; }
            }
        }
    }
    broadcast_game();
    // The machines as everyone holds them now, then whole, for the newcomer.
    send_scene();
    link_.send(net::poses, id, span_of(stamped(ms(), poses_.full())));
    for (const auto& m : scene_tx_.whole(w_.scene, ms())) link_.send(net::scene, id, span_of(m));
    // The ground as dug so far.
    for (const auto& b : blocks_->for_newcomer(w_.sim.terrain())) link_.send(net::blocks, id, span_of(b));
    mission_clock_ = 1e9;  // the mission's state at the next send
    tele_clock_ = 1e9;
    score_clock_ = 1e9;
    last_score_.clear();
}

void NetSession::on_guest_message(const net::Message& m) {
    Reader r(span_of(m.body));
    switch (m.kind) {
        case net::game: {
            const uint8_t version = r.u8();
            (void)r.u8();
            const int n = r.u8();
            if (version != net::kVersion) return;
            std::vector<Player> list;
            for (int k = 0; k < n && r.ok(); ++k) {
                Player p;
                p.id = r.u8();
                p.name = r.str();
                p.machine = r.i16();
                if (const Player* had = player(p.id)) p.moved = had->moved;
                list.push_back(std::move(p));
            }
            std::vector<std::string> copies;
            for (int k = r.u8(); k > 0 && r.ok(); --k) copies.push_back(r.str());
            if (!r.ok() || copies.size() > kCopies) return;
            copies_ = std::move(copies);
            for (const auto& p : list)
                if (p.id != me_ && !player(p.id) && phase_ == Phase::playing) notice(p.name + " joined the game");
            players_ = std::move(list);
            if (phase_ == Phase::joining) {
                phase_ = Phase::playing;
                status_ = "In room " + code_;
                notice("You joined the game in room " + code_);
            }
            take_mine();
            break;
        }
        case net::refused:
            phase_ = Phase::ended;
            status_ = "Refused: " + r.str();
            notice(status_);
            link_.stop();
            break;
        case net::poses: {
            const double at = r.u32() / 1000.0;
            if (!r.ok()) return;
            play_.heard(at);
            pose_rx_.push(at, {m.body.begin() + 4, m.body.end()});
            break;
        }
        case net::scene:
            if (const double at = scene_rx_.push(m.body); at >= 0) play_.heard(at);
            break;
        case net::blocks:
            if (const int n = block_rx_->read(span_of(m.body), w_.sim.terrain()); n > 0) blocks_in_ += uint64_t(n);
            break;
        case net::telemetry: {
            const int n = r.u16();
            if (tele_.size() < size_t(n)) tele_.resize(size_t(n));
            for (int i = 0; i < n && r.ok(); ++i) {
                Telemetry& t = tele_[size_t(i)];
                for (float& v : t.pose) v = r.f32();
                t.speed = r.f32();
                t.load = r.f32();
                t.moved = r.f32();
                t.capacity = r.f32();
                t.have = r.ok();
            }
            break;
        }
        case net::mission: {
            mission::Mission::State s;
            s.progress = r.f32(); s.best = r.f32(); s.held = r.f32(); s.elapsed = r.f32(); s.front_x = r.f32(); s.front_z = r.f32();
            const uint8_t flags = r.u8();
            s.canal = flags & 1; s.joined = flags & 2; s.won = flags & 4;
            const int n = r.u8();
            for (int k = 0; k < n && r.ok(); ++k) {
                mission::Event e{mission::Event::Kind(std::min<int>(r.u8(), mission::Event::won)), 0, {}};
                e.value = r.u8();
                e.text = r.str();
                if (r.ok()) events_.push_back(std::move(e));
            }
            if (r.ok() && w_.mission) w_.mission->adopt(s);
            break;
        }
        case net::score: {
            const int n = r.u8();
            for (int k = 0; k < n && r.ok(); ++k) {
                const uint8_t id = r.u8();
                const float moved = r.f32();
                if (Player* p = player(id); p && r.ok()) p->moved = moved;
            }
            break;
        }
        default: break;
    }
}

// ---- The guests' machines (the host), before every fixed step.

void NetSession::drive() {
    if (!host()) return;
    for (auto& p : players_) {
        if (p.id == 0 || p.machine < 0 || size_t(p.machine) >= w_.driven.size()) continue;
        machines::Input in = p.heard < 2.0 ? p.input : machines::Input{};  // silent for 2 s: it stands still
        hud::Gear g{p.gear, p.cruise};
        hud::apply_gear(w_.driven.at(size_t(p.machine)), g, in);
        p.cruise = g.cruise;
        w_.driven.drive_remote(size_t(p.machine), in);
    }
}

/// What each machine moved since the last count goes to whoever drives it: earth dug, loaded or pushed, and what a
/// dump truck tips out. The cranes' and the transporter's figures are tonnes of cargo: not earth.
void NetSession::count_earth() {
    for (size_t i = 0; i < w_.driven.size(); ++i) {
        auto& e = w_.driven.at(i);
        const hud::Info in = hud::info_of(e);
        const bool digs = in.moved_unit == "m\xC2\xB3";
        const auto* truck = dynamic_cast<const machines::DumpTruck*>(e.machine.get());
        const double d = earth_.take(i, digs ? in.moved : 0, truck ? truck->load() : 0, truck && truck->tip > 0.09);
        if (d <= 0) continue;
        for (auto& p : players_)
            if (p.machine == int(i)) p.moved += d;
    }
}

// ---- Out.

void NetSession::set_controls(const machines::Input& in, const hud::Gear& g) {
    controls_ = in;
    gear_ = g;
}

bool NetSession::request(size_t i) {
    if (host()) {
        if (players_.empty()) {  // (the room is not open yet)
            w_.driven.select(i);
            return true;
        }
        const int got = resolve(me_, int(i));
        if (got < 0) return false;
        players_[0].machine = got;
        w_.driven.select(size_t(got));
        broadcast_game();
        return true;
    }
    const bool now = free_for_me(i) && i < w_.driven.size();
    if (now) w_.driven.select(i);
    Writer w;
    w.i16(int16_t(i));
    link_.send(net::select, 0, span_of(w.out));
    return now;
}

void NetSession::reset_mine(bool hangar) {
    if (!guest()) return;
    Writer w;
    w.u8(hangar ? 1 : 0);
    link_.send(net::reset, 0, span_of(w.out));
}

/// The machines and the loose things as they are now, what changed of them.
void NetSession::send_scene() {
    if (auto d = poses_.delta(w_.fleet.placed); !d.empty()) link_.send(net::poses, net::kAll, span_of(stamped(ms(), d)));
    if (auto d = scene_tx_.delta(w_.scene, ms()); !d.empty()) link_.send(net::scene, net::kAll, span_of(d));
}

void NetSession::send(double dt) {
    if (phase_ != Phase::playing) return;
    if (host()) {
        clock_ += dt;
        for (auto& p : players_) p.heard += dt;
        if (!players_.empty() && players_[0].machine != int(w_.driven.active_index()) && free_for_me(w_.driven.active_index())) {
            players_[0].machine = int(w_.driven.active_index());
            broadcast_game();
        }
        count_clock_ += dt;
        if (count_clock_ >= 0.2) {
            count_clock_ = 0;
            count_earth();
        }
        if (players_.size() < 2) return;  // nobody to tell
        score_clock_ += dt;
        if (score_clock_ >= 1) {  // once a second, when someone's changed
            score_clock_ = 0;
            Writer w;
            w.u8(uint8_t(players_.size()));
            for (const auto& p : players_) {
                w.u8(p.id);
                w.f32(float(p.moved));
            }
            if (w.out != last_score_) {
                link_.send(net::score, net::kAll, span_of(w.out));
                last_score_ = std::move(w.out);
            }
        }
        pose_clock_ += dt;
        block_clock_ += dt;
        tele_clock_ += dt;
        mission_clock_ += dt;
        if (pose_clock_ >= 1.0 / 15) {
            pose_clock_ = std::min(pose_clock_ - 1.0 / 15, 1.0 / 15);
            send_scene();
        }
        if (block_clock_ >= 0.2) {
            block_clock_ = 0;
            if (auto b = blocks_->changed(w_.sim.terrain(), 16, 2); !b.empty()) link_.send(net::blocks, net::kAll, span_of(b));
        }
        if (tele_clock_ >= 0.2) {
            tele_clock_ = 0;
            Writer w;
            const auto& list = w_.driven.entries();
            w.u16(uint16_t(list.size()));
            for (size_t i = 0; i < list.size(); ++i) {
                auto& e = w_.driven.at(i);
                float pose[7] = {0, 0, 0, 0, 0, 0, 1};
                (void)w_.sim.physics().read_poses(std::span(&e.machine->body, 1), pose);
                for (float v : pose) w.f32(v);
                const hud::Info in = hud::info_of(e);
                w.f32(float(in.speed));
                w.f32(float(in.load));
                w.f32(float(in.moved));
                w.f32(float(in.capacity));
            }
            link_.send(net::telemetry, net::kAll, span_of(w.out));
        }
        if (w_.mission && (mission_clock_ >= 0.5 || !pending_events_.empty())) {
            mission_clock_ = 0;
            const auto s = w_.mission->state();
            Writer w;
            for (float v : {s.progress, s.best, s.held, s.elapsed, s.front_x, s.front_z}) w.f32(v);
            w.u8(uint8_t((s.canal ? 1 : 0) | (s.joined ? 2 : 0) | (s.won ? 4 : 0)));
            const size_t n = std::min<size_t>(pending_events_.size(), 255);
            w.u8(uint8_t(n));
            for (size_t k = 0; k < n; ++k) {
                w.u8(uint8_t(pending_events_[k].kind));
                w.u8(uint8_t(std::clamp(pending_events_[k].value, 0, 255)));
                w.str(pending_events_[k].text);
            }
            pending_events_.clear();
            link_.send(net::mission, net::kAll, span_of(w.out));
        }
        return;
    }
    // A guest: the machines posed as the host has them, their bodies where the host's are.
    play_.advance(dt);
    pose_rx_.play(w_.fleet.placed, play_.now());
    scene_rx_.play(w_.scene, play_.now());
    {
        const float zero[6] = {0, 0, 0, 0, 0, 0};
        for (size_t i = 0; i < w_.driven.size() && i < tele_.size(); ++i) {
            if (!tele_[i].have) continue;
            auto& e = w_.driven.at(i);
            (void)w_.sim.physics().set_poses(std::span(&e.machine->body, 1), tele_[i].pose, false);
            (void)w_.sim.physics().set_velocities(std::span(&e.machine->body, 1), zero, false);
        }
    }
    // The controls, 15 times a second while they change, twice a second when they do not (the relay's free plan
    // counts the messages that reach it).
    controls_clock_ += dt;
    const Player* mine = player(me_);
    if (!mine || mine->machine < 0) return;
    Writer w;
    w.i16(int16_t(mine->machine));
    for (double v : {controls_.throttle, controls_.steer, controls_.swing, controls_.boom, controls_.stick, controls_.bucket, controls_.aux1, controls_.aux2, controls_.aux3})
        w.u8(net::stick(v));
    w.u8(uint8_t(gear_.gear));
    w.u8(gear_.cruise ? 1 : 0);
    if ((w.out != last_controls_ && controls_clock_ >= 1.0 / 15) || controls_clock_ >= 0.5) {
        controls_clock_ = 0;
        link_.send(net::controls, 0, span_of(w.out));
        last_controls_ = std::move(w.out);
    }
}

}  // namespace app
