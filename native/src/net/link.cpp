#include "net/link.hpp"

#include <algorithm>
#include <charconv>
#include <cstring>
#include <random>

#ifdef _WIN32
#include <windows.h>
#include <winhttp.h>
#else
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace net {

std::optional<Url> parse_url(std::string_view s) {
    Url u;
    auto take = [&](std::string_view p) {
        if (s.substr(0, p.size()) != p) return false;
        s.remove_prefix(p.size());
        return true;
    };
    if (take("wss://") || take("https://")) u.tls = true;
    else if (!(take("ws://") || take("http://"))) return std::nullopt;
    const size_t slash = s.find('/');
    std::string_view hostport = s.substr(0, slash);
    u.path = slash == std::string_view::npos ? "/" : std::string(s.substr(slash));
    const size_t colon = hostport.rfind(':');
    if (colon != std::string_view::npos) {
        unsigned p = 0;
        const auto r = std::from_chars(hostport.data() + colon + 1, hostport.data() + hostport.size(), p);
        if (r.ec != std::errc() || p == 0 || p > 65535) return std::nullopt;
        u.port = uint16_t(p);
        hostport = hostport.substr(0, colon);
    } else {
        u.port = u.tls ? 443 : 80;
    }
    if (hostport.empty()) return std::nullopt;
    u.host = std::string(hostport);
    return u;
}

#ifdef _WIN32
// ---- WinHTTP (Windows 8 and later have its WebSocket calls).
namespace {
std::wstring widen(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), int(s.size()), nullptr, 0);
    std::wstring w(size_t(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), int(s.size()), w.data(), n);
    return w;
}
std::string last_error(const std::string& what) { return what + " failed (WinHTTP error " + std::to_string(GetLastError()) + ")"; }

class WinSocket final : public Socket {
public:
    HINTERNET session = nullptr, connection = nullptr, ws = nullptr;
    ~WinSocket() override {
        close();
        if (connection) WinHttpCloseHandle(connection);
        if (session) WinHttpCloseHandle(session);
    }
    bool send(std::span<const uint8_t> d) override {
        return ws && WinHttpWebSocketSend(ws, WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE, const_cast<uint8_t*>(d.data()), DWORD(d.size())) == NO_ERROR;
    }
    bool receive(std::vector<uint8_t>& out) override {
        out.clear();
        uint8_t buf[16384];
        for (;;) {
            if (!ws) return false;
            DWORD got = 0;
            WINHTTP_WEB_SOCKET_BUFFER_TYPE type{};
            if (WinHttpWebSocketReceive(ws, buf, sizeof buf, &got, &type) != NO_ERROR) return false;
            if (type == WINHTTP_WEB_SOCKET_CLOSE_BUFFER_TYPE) return false;
            const bool text = type == WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE || type == WINHTTP_WEB_SOCKET_UTF8_FRAGMENT_BUFFER_TYPE;
            if (!text) out.insert(out.end(), buf, buf + got);
            if (type == WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE) return true;
            if (type == WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE) out.clear();  // a whole text message: skipped
        }
    }
    void close() override {
        if (!ws) return;
        HINTERNET h = ws;
        ws = nullptr;
        WinHttpWebSocketClose(h, WINHTTP_WEB_SOCKET_SUCCESS_CLOSE_STATUS, nullptr, 0);
        WinHttpCloseHandle(h);
    }
};
}  // namespace

std::unique_ptr<Socket> open_socket(const Url& url, std::string& error) {
    auto s = std::make_unique<WinSocket>();
    s->session = WinHttpOpen(L"DirtSandbox/1", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!s->session) s->session = WinHttpOpen(L"DirtSandbox/1", WINHTTP_ACCESS_TYPE_DEFAULT_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!s->session) return error = last_error("WinHttpOpen"), nullptr;
    WinHttpSetTimeouts(s->session, 10000, 10000, 10000, 0);  // resolve, connect, send; no receive timeout
    s->connection = WinHttpConnect(s->session, widen(url.host).c_str(), url.port, 0);
    if (!s->connection) return error = last_error("connecting to " + url.host), nullptr;
    HINTERNET req = WinHttpOpenRequest(s->connection, L"GET", widen(url.path).c_str(), nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES,
                                       url.tls ? WINHTTP_FLAG_SECURE : 0);
    if (!req) return error = last_error("WinHttpOpenRequest"), nullptr;
    bool ok = WinHttpSetOption(req, WINHTTP_OPTION_UPGRADE_TO_WEB_SOCKET, nullptr, 0) &&
              WinHttpSendRequest(req, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) && WinHttpReceiveResponse(req, nullptr);
    if (!ok) {
        error = last_error("the connection to " + url.host);
        WinHttpCloseHandle(req);
        return nullptr;
    }
    DWORD status = 0, size = sizeof status;
    WinHttpQueryHeaders(req, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &status, &size, WINHTTP_NO_HEADER_INDEX);
    if (status != 101) {
        error = "the relay answered HTTP " + std::to_string(status) + " (expected a WebSocket)";
        WinHttpCloseHandle(req);
        return nullptr;
    }
    s->ws = WinHttpWebSocketCompleteUpgrade(req, 0);
    WinHttpCloseHandle(req);
    if (!s->ws) return error = last_error("WinHttpWebSocketCompleteUpgrade"), nullptr;
    return s;
}

#else
// ---- Plain ws:// over a socket (RFC 6455, client side), for tests.
namespace {
class PosixSocket final : public Socket {
public:
    int fd = -1;
    std::vector<uint8_t> buf;  // bytes read past the last frame
    std::mt19937 rng{std::random_device{}()};
    ~PosixSocket() override {
        close();
        if (fd >= 0) ::close(fd);
    }
    bool write_all(const uint8_t* p, size_t n) {
        while (n > 0) {
            const ssize_t w = ::send(fd, p, n, MSG_NOSIGNAL);
            if (w <= 0) return false;
            p += w;
            n -= size_t(w);
        }
        return true;
    }
    bool read_more() {
        uint8_t tmp[16384];
        const ssize_t r = ::recv(fd, tmp, sizeof tmp, 0);
        if (r <= 0) return false;
        buf.insert(buf.end(), tmp, tmp + r);
        return true;
    }
    bool frame(uint8_t op, std::span<const uint8_t> d) {
        std::vector<uint8_t> f;
        f.push_back(uint8_t(0x80 | op));
        if (d.size() < 126) f.push_back(uint8_t(0x80 | d.size()));
        else if (d.size() < 65536) { f.push_back(0x80 | 126); f.push_back(uint8_t(d.size() >> 8)); f.push_back(uint8_t(d.size())); }
        else { f.push_back(0x80 | 127); for (int k = 7; k >= 0; --k) f.push_back(uint8_t(uint64_t(d.size()) >> (8 * k))); }
        uint8_t mask[4];
        for (auto& b : mask) b = uint8_t(rng());
        f.insert(f.end(), mask, mask + 4);
        for (size_t i = 0; i < d.size(); ++i) f.push_back(d[i] ^ mask[i & 3]);
        return write_all(f.data(), f.size());
    }
    bool send(std::span<const uint8_t> d) override { return fd >= 0 && frame(0x2, d); }
    bool receive(std::vector<uint8_t>& out) override {
        out.clear();
        for (;;) {
            if (fd < 0) return false;
            while (buf.size() < 2) if (!read_more()) return false;
            size_t len = buf[1] & 0x7f, head = 2;
            if (len == 126) { while (buf.size() < 4) if (!read_more()) return false; len = size_t(buf[2]) << 8 | buf[3]; head = 4; }
            else if (len == 127) {
                while (buf.size() < 10) if (!read_more()) return false;
                len = 0;
                for (int k = 0; k < 8; ++k) len = len << 8 | buf[size_t(2 + k)];
                head = 10;
            }
            while (buf.size() < head + len) if (!read_more()) return false;
            const uint8_t op = buf[0] & 0x0f;
            const bool fin = buf[0] & 0x80;
            std::vector<uint8_t> payload(buf.begin() + long(head), buf.begin() + long(head + len));
            buf.erase(buf.begin(), buf.begin() + long(head + len));
            if (op == 0x8) return false;                    // close
            if (op == 0x9) { frame(0xA, payload); continue; }  // ping: pong
            if (op == 0x2 || op == 0x0) {
                out.insert(out.end(), payload.begin(), payload.end());
                if (fin) return true;
            }
        }
    }
    void close() override {
        if (fd < 0) return;
        frame(0x8, {});
        ::shutdown(fd, SHUT_RDWR);
    }
};
}  // namespace

std::unique_ptr<Socket> open_socket(const Url& url, std::string& error) {
    if (url.tls) return error = "wss:// needs the Windows build (WinHTTP)", nullptr;
    addrinfo hints{}, *res = nullptr;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(url.host.c_str(), std::to_string(url.port).c_str(), &hints, &res) != 0 || !res) return error = "cannot resolve " + url.host, nullptr;
    auto s = std::make_unique<PosixSocket>();
    for (addrinfo* a = res; a; a = a->ai_next) {
        s->fd = ::socket(a->ai_family, a->ai_socktype, a->ai_protocol);
        if (s->fd >= 0 && ::connect(s->fd, a->ai_addr, a->ai_addrlen) == 0) break;
        if (s->fd >= 0) ::close(s->fd);
        s->fd = -1;
    }
    freeaddrinfo(res);
    if (s->fd < 0) return error = "cannot connect to " + url.host + ":" + std::to_string(url.port), nullptr;
    static const char* b64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string key;
    for (int i = 0; i < 22; ++i) key += b64[s->rng() % 64];
    key += "==";
    const std::string req = "GET " + url.path + " HTTP/1.1\r\nHost: " + url.host + ":" + std::to_string(url.port) +
                            "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: " + key + "\r\nSec-WebSocket-Version: 13\r\n\r\n";
    if (!s->write_all(reinterpret_cast<const uint8_t*>(req.data()), req.size())) return error = "the upgrade request failed", nullptr;
    std::string head;
    for (;;) {
        const auto end = std::search(s->buf.begin(), s->buf.end(), "\r\n\r\n", "\r\n\r\n" + 4);
        if (end != s->buf.end()) {
            head.assign(s->buf.begin(), end);
            s->buf.erase(s->buf.begin(), end + 4);
            break;
        }
        if (!s->read_more()) return error = "the relay closed during the upgrade", nullptr;
    }
    if (head.rfind("HTTP/1.1 101", 0) != 0) return error = "the relay answered: " + head.substr(0, head.find('\r')), nullptr;
    return s;
}
#endif

// ---- The link: a socket on a background thread.
void Link::start(const std::string& url) {
    stop();
    stop_ = false;
    {
        std::lock_guard l(m_);
        error_.clear();
        inbox_.clear();
    }
    state_ = State::connecting;
    thread_ = std::thread([this, url] { run(url); });
}

void Link::run(std::string url_text) {
    auto fail = [&](std::string why) {
        std::lock_guard l(m_);
        if (error_.empty()) error_ = std::move(why);
        state_ = State::closed;
    };
    const auto url = parse_url(url_text);
    if (!url) return fail("not a ws:// or wss:// address: " + url_text);
    std::string err;
    auto s = open_socket(*url, err);
    if (!s) return fail(err);
    {
        std::lock_guard l(send_m_);
        socket_ = std::move(s);
    }
    if (stop_) return fail("stopped");
    state_ = State::open;
    std::vector<uint8_t> data;
    for (;;) {
        Socket* sock;
        {
            std::lock_guard l(send_m_);
            sock = socket_.get();
        }
        if (!sock || !sock->receive(data)) break;
        in_ += data.size();
        if (data.size() < 2) continue;
        Message msg{data[0], data[1], std::vector<uint8_t>(data.begin() + 2, data.end())};
        std::lock_guard l(m_);
        inbox_.push_back(std::move(msg));
    }
    fail(stop_ ? "stopped" : "the connection closed");
}

void Link::stop() {
    stop_ = true;
    {
        std::lock_guard l(send_m_);
        if (socket_) socket_->close();
    }
    if (thread_.joinable()) thread_.join();
    std::lock_guard l(send_m_);
    socket_.reset();
    if (state_ != State::idle) state_ = State::closed;
}

std::string Link::error() const {
    std::lock_guard l(m_);
    return error_;
}

std::vector<Message> Link::poll() {
    std::lock_guard l(m_);
    std::vector<Message> out(std::make_move_iterator(inbox_.begin()), std::make_move_iterator(inbox_.end()));
    inbox_.clear();
    return out;
}

bool Link::send(uint8_t kind, uint8_t peer, std::span<const uint8_t> body) {
    if (state_ != State::open) return false;
    std::vector<uint8_t> d;
    d.reserve(body.size() + 2);
    d.push_back(kind);
    d.push_back(peer);
    d.insert(d.end(), body.begin(), body.end());
    std::lock_guard l(send_m_);
    if (!socket_ || !socket_->send(d)) return false;
    out_ += d.size();
    return true;
}

}  // namespace net
