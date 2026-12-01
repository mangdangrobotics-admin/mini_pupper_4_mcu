#include "network/marketplace_proxy.h"
#include "network/wifi_sta.h"

#include <cstdio>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <strings.h>
#include <string>
#include <utility>
#include <cerrno>
#include <fcntl.h>

#include "esp_log.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"

static const char *TAG = "marketplace_proxy";

#ifndef LWIP_SOCKET_OFFSET
#define LWIP_SOCKET_OFFSET 0
#endif

namespace network {

// ── Socket census — logs every open socket fd and its peer ─────────
// Called when socket() fails so we can see EXACTLY what is holding the pool
// (PWA clients on :80, proxy/upstream links to the gateway:8080, etc.).
static void log_open_sockets(const char *why)
{
    int count = 0;
    ESP_LOGE(TAG, "==== SOCKET CENSUS (%s) ====", why);
    for (int fd = LWIP_SOCKET_OFFSET;
         fd < LWIP_SOCKET_OFFSET + CONFIG_LWIP_MAX_SOCKETS; ++fd) {
        int type = 0;
        socklen_t tlen = sizeof(type);
        if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &tlen) != 0) {
            continue;   // fd not an open socket
        }
        count++;
        struct sockaddr_in local {};
        struct sockaddr_in peer  {};
        socklen_t llen = sizeof(local), plen = sizeof(peer);
        char lbuf[16] = "-", pbuf[16] = "-";
        int lport = 0, pport = 0;
        if (getsockname(fd, (struct sockaddr *)&local, &llen) == 0) {
            inet_ntoa_r(local.sin_addr, lbuf, sizeof(lbuf));
            lport = ntohs(local.sin_port);
        }
        if (getpeername(fd, (struct sockaddr *)&peer, &plen) == 0) {
            inet_ntoa_r(peer.sin_addr, pbuf, sizeof(pbuf));
            pport = ntohs(peer.sin_port);
        }
        ESP_LOGE(TAG, "  fd=%d local=%s:%d peer=%s:%d", fd, lbuf, lport, pbuf, pport);
    }
    ESP_LOGE(TAG, "==== OPEN SOCKETS = %d / %d ====", count, CONFIG_LWIP_MAX_SOCKETS);
}

/* ── Configuration from Kconfig ────────────────────────────── */
static constexpr const char *GATEWAY_HOST = CONFIG_APP_CHAT_SERVER_IP;
static constexpr int         GATEWAY_PORT = CONFIG_APP_CHAT_SERVER_PORT;

/* ── Buffer sizes ───────────────────────────────────────────── */
static constexpr size_t HTTP_HEADER_BUF = 2048;
/* A reply the robot holds whole (catalog JSON) never grows past this: a std::string that cannot grow aborts the
 * firmware (C++ exceptions off), which rebooted the robot on an RL artifact download. Downloads stream instead
 * (GatewaySink), holding at most one network read. */
static constexpr size_t MAX_BUFFERED_RESPONSE = 256 * 1024;
static constexpr size_t MAX_HEAD_BYTES = 8 * 1024;
static constexpr size_t MAX_ERROR_BODY = 4 * 1024;
static constexpr size_t HTTP_BODY_BUF   = 16384;

/* ── Concurrency cap ────────────────────────────────────────────
 * The PWA can fire several marketplace requests at once (skills list +
 * robot skills + details).  Without a limit, each grabs a socket at the
 * same instant and — combined with the WS clients and upstream link —
 * exhausts the 16-socket LWIP pool ("Failed to create socket").  Cap the
 * number of simultaneous gateway requests; excess callers wait (or shed).
 */
static constexpr int MAX_INFLIGHT_GATEWAY = 3;

static SemaphoreHandle_t inflight_sem()
{
    // C++11 guarantees thread-safe one-time init of function-local statics.
    static SemaphoreHandle_t s =
        xSemaphoreCreateCounting(MAX_INFLIGHT_GATEWAY, MAX_INFLIGHT_GATEWAY);
    return s;
}

/* The value of response header @p name (case-insensitive), "" when absent. @p head: the status line and headers. */
static std::string header_value(const std::string &head, const char *name)
{
    const size_t n = std::strlen(name);
    size_t pos = head.find("\r\n");
    while (pos != std::string::npos && pos + 2 < head.size()) {
        const size_t line = pos + 2;
        const size_t end = head.find("\r\n", line);
        const size_t len = (end == std::string::npos ? head.size() : end) - line;
        if (len > n && head[line + n] == ':' && strncasecmp(head.c_str() + line, name, n) == 0) {
            size_t v = line + n + 1;
            while (v < line + len && (head[v] == ' ' || head[v] == '\t')) ++v;
            return head.substr(v, line + len - v);
        }
        pos = end;
    }
    return {};
}

/* A "Transfer-Encoding: chunked" body decoded: <hex size>[;ext]\r\n<data>\r\n ... 0\r\n\r\n. A malformed
 * one gives what decoded so far. */
static std::string dechunk(const std::string &in)
{
    std::string out;
    out.reserve(in.size());
    size_t pos = 0;
    while (pos < in.size()) {
        const size_t eol = in.find("\r\n", pos);
        if (eol == std::string::npos) break;
        const unsigned long size = std::strtoul(in.c_str() + pos, nullptr, 16);
        if (size == 0) break;
        const size_t data = eol + 2;
        if (data + size > in.size()) {
            out.append(in, data, std::string::npos);
            break;
        }
        out.append(in, data, size);
        pos = data + size + 2;
    }
    return out;
}

/* The streaming side of gateway_request(): the head kept until its blank line, then the body handed to the sink
 * as it arrives, a chunked one decoded on the way. */
struct Streamer {
    GatewaySink *sink;
    std::string head;
    bool in_body = false, accepted = false, chunked = false, stop = false;
    int status = 0;
    std::string error_body;           // a refusal's body (not handed to the sink)
    // chunked decoding
    enum { SIZE, DATA, DATA_CRLF, DONE } cs = SIZE;
    std::string size_line;
    size_t chunk_left = 0;
    size_t delivered = 0;

    void body(const char *p, size_t n)
    {
        if (!accepted) {
            const size_t room = MAX_ERROR_BODY - std::min(error_body.size(), MAX_ERROR_BODY);
            error_body.append(p, std::min(n, room));
            return;
        }
        if (!chunked) {
            deliver(p, n);
            return;
        }
        while (n && !stop && cs != DONE) {
            if (cs == SIZE) {
                const char c = *p++;
                --n;
                if (c == '\n') {
                    chunk_left = std::strtoul(size_line.c_str(), nullptr, 16);
                    size_line.clear();
                    cs = chunk_left ? DATA : DONE;
                } else if (c != '\r' && size_line.size() < 32) {
                    size_line += c;
                }
            } else if (cs == DATA) {
                const size_t k = std::min(n, chunk_left);
                deliver(p, k);
                p += k;
                n -= k;
                chunk_left -= k;
                if (!chunk_left) { cs = DATA_CRLF; chunk_left = 2; }
            } else {   // DATA_CRLF: the \r\n after a chunk
                const size_t k = std::min(n, chunk_left);
                p += k;
                n -= k;
                chunk_left -= k;
                if (!chunk_left) cs = SIZE;
            }
        }
    }

    void deliver(const char *p, size_t n)
    {
        if (!n || stop) return;
        if (!sink->on_data(sink->ctx, p, n)) stop = true;
        delivered += n;
    }

    void feed(const char *p, size_t n)
    {
        if (in_body) { body(p, n); return; }
        head.append(p, n);
        const size_t end = head.find("\r\n\r\n");
        if (end == std::string::npos) {
            if (head.size() > MAX_HEAD_BYTES) stop = true;   // not HTTP
            return;
        }
        in_body = true;
        const char *sp = std::strchr(head.c_str(), ' ');
        status = sp ? std::atoi(sp + 1) : 0;
        const std::string headers = head.substr(0, end);
        chunked = strncasecmp(header_value(headers, "Transfer-Encoding").c_str(), "chunked", 7) == 0;
        const std::string ctype = header_value(headers, "Content-Type");
        const long length = std::atol(header_value(headers, "Content-Length").c_str());
        accepted = status >= 200 && status < 300 && sink->on_head(sink->ctx, status, ctype.c_str(), length);
        const std::string rest = head.substr(end + 4);
        head.clear();
        if (!rest.empty()) body(rest.data(), rest.size());
    }
};

std::string gateway_request(const char *method,
                            const char *path,
                            const std::string &body,
                            bool &ok,
                            std::string *content_type,
                            GatewaySink *sink)
{
    ok = false;
    if (content_type) content_type->clear();

    // ── Echo mode check ───────────────────────────────────────
    if (std::strcmp(GATEWAY_HOST, "echo") == 0) {
        ESP_LOGW(TAG, "Gateway is in echo mode — cannot proxy request");
        return {};
    }

    // ── Check STA connectivity ────────────────────────────────
    if (wifi_sta_get_state() != StaState::Connected) {
        ESP_LOGW(TAG, "STA not connected — cannot reach gateway");
        return {};
    }

    // ── Limit concurrent gateway requests (socket-pool guard) ──
    SemaphoreHandle_t sem = inflight_sem();
    if (!sem || xSemaphoreTake(sem, pdMS_TO_TICKS(8000)) != pdTRUE) {
        ESP_LOGW(TAG, "Too many in-flight gateway requests — shedding %s %s",
                 method, path);
        return {};
    }
    // RAII: release the slot on every return path below.
    struct SemGuard {
        SemaphoreHandle_t s;
        ~SemGuard() { if (s) xSemaphoreGive(s); }
    } sem_guard{ sem };

    // ── Resolve hostname ──────────────────────────────────────
    struct addrinfo hints = {};
    struct addrinfo *res = nullptr;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    char port_str[8];
    std::snprintf(port_str, sizeof(port_str), "%d", GATEWAY_PORT);

    int err = getaddrinfo(GATEWAY_HOST, port_str, &hints, &res);
    if (err != 0 || !res) {
        ESP_LOGE(TAG, "DNS resolution failed for %s: %d", GATEWAY_HOST, err);
        return {};
    }

    // ── Create TCP socket ─────────────────────────────────────
    int sock = socket(res->ai_family, res->ai_socktype, 0);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create socket (errno=%d)", errno);
        log_open_sockets("socket() failed");
        freeaddrinfo(res);
        return {};
    }

    // ── Set timeouts ──────────────────────────────────────────
    // One flat 10 s budget was too small.  The gateway answers the very same
    // GET in 0.03 s when warm, but 10-153 s after an idle period (measured:
    // GET /v1/skills took 153 s cold, twice in a row hit ~10 s exactly).  With
    // a 10 s read timeout those legitimate answers were torn down mid-flight,
    // every POST /deploy ended as "Empty response from gateway" and the PWA
    // showed the skill download as failed while the gateway was still working.
    // So: a generous read budget, and a longer one for deploy, which is the
    // call that actually does the work.
    const bool is_deploy = (std::strstr(path, "/deploy") != nullptr);
    const int read_sec = is_deploy ? CONFIG_APP_MARKETPLACE_DEPLOY_TIMEOUT_S
                                   : CONFIG_APP_MARKETPLACE_READ_TIMEOUT_S;
    struct timeval tv = { .tv_sec = read_sec, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct timeval stv = { .tv_sec = 30, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));

    // ── Force immediate close (no TIME_WAIT) ──────────────────
    // These proxy connections are short-lived and very frequent (the PWA
    // polls the marketplace).  Without this, each closed socket sits in
    // TIME_WAIT and the pool drains.  SO_LINGER{1,0} makes close() send a
    // RST and free the socket at once.
    struct linger lg = { .l_onoff = 1, .l_linger = 0 };
    setsockopt(sock, SOL_SOCKET, SO_LINGER, &lg, sizeof(lg));

    // ── Connect (bounded, non-blocking) ───────────────────────
    // Use a non-blocking connect with a 4 s select() timeout so a dead or
    // unreachable gateway fails fast instead of tying up a socket for the
    // full TCP connect timeout (tens of seconds).  Under repeated polling
    // that hang was a major contributor to socket-pool exhaustion.
    ESP_LOGI(TAG, "Connecting to gateway %s:%d ...", GATEWAY_HOST, GATEWAY_PORT);
    int fl = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, fl | O_NONBLOCK);

    int cres = connect(sock, res->ai_addr, res->ai_addrlen);
    bool connected = (cres == 0);
    if (cres != 0 && errno == EINPROGRESS) {
        fd_set wset;
        FD_ZERO(&wset);
        FD_SET(sock, &wset);
        struct timeval ctv = { .tv_sec = 4, .tv_usec = 0 };
        if (select(sock + 1, nullptr, &wset, nullptr, &ctv) > 0) {
            int soerr = 0;
            socklen_t slen = sizeof(soerr);
            getsockopt(sock, SOL_SOCKET, SO_ERROR, &soerr, &slen);
            connected = (soerr == 0);
        }
    }
    fcntl(sock, F_SETFL, fl);   // restore blocking mode for send/recv

    if (!connected) {
        ESP_LOGE(TAG, "TCP connect to gateway failed (timeout/unreachable)");
        close(sock);
        freeaddrinfo(res);
        return {};
    }
    freeaddrinfo(res);

    // ── Build HTTP request ────────────────────────────────────
    std::string request;
    request.reserve(512 + body.size());

    bool has_body = !body.empty() &&
                    (std::strcmp(method, "POST") == 0 ||
                     std::strcmp(method, "PATCH") == 0 ||
                     std::strcmp(method, "PUT") == 0);

    request += std::string(method) + " " + path + " HTTP/1.1\r\n";
    request += "Host: " + std::string(GATEWAY_HOST) + ":" + port_str + "\r\n";
    request += "Connection: close\r\n";
    // A policy artifact (GET /v1/skills/{id}/versions/{v}/artifact) is binary; everything else is JSON
    request += std::strstr(path, "/artifact") ? "Accept: application/octet-stream, application/json\r\n"
                                              : "Accept: application/json\r\n";
    if (has_body) {
        request += "Content-Type: application/json\r\n";
        request += "Content-Length: " + std::to_string(body.size()) + "\r\n";
    }
    request += "\r\n";
    if (has_body) {
        request += body;
    }

    // ── Send request ──────────────────────────────────────────
    size_t total_sent = 0;
    while (total_sent < request.size()) {
        int n = send(sock, request.data() + total_sent,
                     request.size() - total_sent, 0);
        if (n <= 0) {
            ESP_LOGE(TAG, "Send failed");
            close(sock);
            return {};
        }
        total_sent += n;
    }

    // ── Read response ─────────────────────────────────────────
    std::string response;
    char buf[1460];
    int n;
    int read_errno = 0;
    bool too_big = false;
    size_t received = 0;
    Streamer streamer{ sink };

    if (!sink) response.reserve(HTTP_BODY_BUF);
    while ((n = recv(sock, buf, sizeof(buf), 0)) > 0) {
        received += static_cast<size_t>(n);
        if (sink) {
            streamer.feed(buf, static_cast<size_t>(n));
            if (streamer.stop || streamer.cs == Streamer::DONE) break;
            continue;
        }
        if (response.size() + static_cast<size_t>(n) > MAX_BUFFERED_RESPONSE) {
            too_big = true;
            break;
        }
        response.append(buf, n);
    }
    if (n < 0) read_errno = errno;

    close(sock);

    if (sink) {
        if (!streamer.in_body) {
            ESP_LOGW(TAG, "Gateway gave no complete answer for %s %s (%u bytes, errno %d)", method, path,
                     static_cast<unsigned>(received), read_errno);
            return {};
        }
        ok = streamer.accepted;
        ESP_LOGI(TAG, "Gateway HTTP status: %d for %s %s, %u bytes streamed%s", streamer.status, method, path,
                 static_cast<unsigned>(streamer.delivered), streamer.stop ? " (stopped)" : "");
        if (!ok) return std::move(streamer.error_body);
        return {};
    }
    if (too_big) {
        ESP_LOGE(TAG, "Gateway reply over %u KB for %s %s: refused (not held in RAM)",
                 static_cast<unsigned>(MAX_BUFFERED_RESPONSE / 1024), method, path);
        return {};
    }

    if (response.empty()) {
        // Tell a timeout apart from a peer close: "timeout" means the gateway
        // is slow (raise the budget), "closed" means it dropped us (auth or
        // protocol problem).  Lumping both into one message cost a debugging
        // session chasing the robot token.
        if (read_errno == EAGAIN || read_errno == EWOULDBLOCK) {
            ESP_LOGW(TAG, "Gateway read timeout: %d s budget (%s) for %s %s",
                     read_sec, is_deploy ? "deploy" : "default", method, path);
        } else if (read_errno != 0) {
            ESP_LOGW(TAG, "Gateway read failed (errno=%d) for %s %s",
                     read_errno, method, path);
        } else {
            ESP_LOGW(TAG, "Gateway closed the connection without a response for %s %s",
                     method, path);
        }
        return {};
    }

    // ── Parse HTTP status line ────────────────────────────────
    // Look for "HTTP/1.1 200" or similar
    if (response.size() >= 12) {
        // Find the status code after the first space
        const char *start = response.data();
        const char *space1 = std::strchr(start, ' ');
        if (space1) {
            int status_code = std::atoi(space1 + 1);
            ok = (status_code >= 200 && status_code < 300);
            ESP_LOGI(TAG, "Gateway HTTP status: %d for %s %s",
                     status_code, method, path);
        } else {
            ESP_LOGW(TAG, "Could not find HTTP status in response: %.*s",
                     (int)std::min(response.size(), size_t(128)),
                     response.c_str());
        }
    } else {
        ESP_LOGW(TAG, "Response too short for HTTP status: %zu bytes",
                 response.size());
    }

    // ── Extract body (after "\r\n\r\n") ───────────────────────
    // Binary-safe: a .mpxp artifact has zero bytes, which a C-string copy would cut at the first one.
    const size_t header_end = response.find("\r\n\r\n");
    if (header_end != std::string::npos) {
        const std::string head = response.substr(0, header_end);
        std::string body_str = std::move(response);   // in place: an artifact of up to 2 MB is not copied
        body_str.erase(0, header_end + 4);
        if (strncasecmp(header_value(head, "Transfer-Encoding").c_str(), "chunked", 7) == 0) {
            body_str = dechunk(body_str);
        }
        if (content_type) *content_type = header_value(head, "Content-Type");
        ESP_LOGI(TAG, "Gateway response: %zu bytes (ok=%d)", body_str.size(), ok);
        return body_str;
    }

    // No header/body split — return whole response
    ESP_LOGI(TAG, "Gateway response: %zu bytes (no header split, ok=%d)",
             response.size(), ok);
    return response;
}

}  // namespace network
