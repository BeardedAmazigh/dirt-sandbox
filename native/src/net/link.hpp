// The game's connection to the relay (docs/NATIVE_MULTIPLAYER.md): one WebSocket, binary messages
// [kind u8][peer u8][payload]. connect() runs on a background thread, as does reading; the game polls the
// messages that arrived once a frame and sends without blocking on the network for long.
//
// Windows: WinHTTP (part of Windows; ws:// and wss://, TLS by the system). Elsewhere: plain ws:// over sockets,
// enough for the tests against the local relay (relay/local.js).
#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace net {

struct Url {
    bool tls = false;
    std::string host;
    uint16_t port = 0;
    std::string path = "/";
};
/// ws://host[:port]/path or wss://... (also http:// and https://, taken as ws:// and wss://).
std::optional<Url> parse_url(std::string_view s);

/// A connected WebSocket (blocking calls; one reader thread, any one sender at a time).
class Socket {
public:
    virtual ~Socket() = default;
    /// Sends one binary message.
    virtual bool send(std::span<const uint8_t> data) = 0;
    /// Waits for the next binary message (text messages are skipped). False once closed.
    virtual bool receive(std::vector<uint8_t>& out) = 0;
    /// Closes; a receive() waiting in another thread returns false.
    virtual void close() = 0;
};
/// Opens a WebSocket (the HTTP upgrade included); nullptr and `error` set on failure.
std::unique_ptr<Socket> open_socket(const Url& url, std::string& error);

struct Message {
    uint8_t kind = 0, peer = 0;
    std::vector<uint8_t> body;
};

class Link {
public:
    enum class State { idle, connecting, open, closed };
    ~Link() { stop(); }
    /// Starts connecting to `url` in the background.
    void start(const std::string& url);
    /// Stops and joins the thread.
    void stop();
    State state() const { return state_.load(); }
    /// Why it closed (empty while it has not).
    std::string error() const;
    /// Every message that arrived since the last call.
    std::vector<Message> poll();
    /// Sends [kind][peer][body]; false if not open.
    bool send(uint8_t kind, uint8_t peer, std::span<const uint8_t> body);
    uint64_t bytes_in() const { return in_.load(); }
    uint64_t bytes_out() const { return out_.load(); }

private:
    void run(std::string url);
    std::atomic<State> state_{State::idle};
    std::thread thread_;
    mutable std::mutex m_;
    std::deque<Message> inbox_;
    std::string error_;
    std::unique_ptr<Socket> socket_;
    std::mutex send_m_;
    std::atomic<bool> stop_{false};
    std::atomic<uint64_t> in_{0}, out_{0};
};

}  // namespace net
