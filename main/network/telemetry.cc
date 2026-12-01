#include "network/telemetry.h"

#include <climits>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "robot/battery.h"
#include "robot/imu.h"
#include "robot/robot.h"

/* Read-only telemetry: see telemetry.h for the frame.
 *
 * The push task wakes every TICK_MS, builds one snapshot for every subscriber
 * that is due, and hands each copy to the HTTP server's task
 * (httpd_queue_work), which owns the sockets. A subscriber with a frame still
 * queued is skipped: a slow phone gets fewer frames, never a backlog. The task
 * is created on the first subscriber and sleeps when there is none. */

namespace network::telemetry {
namespace {

const char *TAG = "telemetry";

constexpr int MAX_SUBSCRIBERS = 4;
constexpr int DEFAULT_RATE_HZ = 10;
constexpr int MAX_RATE_HZ     = 50;
constexpr int TICK_MS         = 20;      // the push task's resolution: 50 Hz
constexpr int IDLE_MS         = 200;     // nobody listening
constexpr std::size_t FRAME_MAX = 1024;

struct Subscriber {
    int fd = -1;
    int rate_hz = 0;
    int64_t next_us = 0;
    bool in_flight = false;
};

struct Pending {
    int fd;
    std::size_t len;
    char payload[1];                     // len bytes follow
};

Subscriber s_subs[MAX_SUBSCRIBERS];
SemaphoreHandle_t s_mutex = nullptr;     // guards s_subs
httpd_handle_t s_server = nullptr;
bool s_task_started = false;

void lock()   { xSemaphoreTake(s_mutex, portMAX_DELAY); }
void unlock() { xSemaphoreGive(s_mutex); }

/* Runs on the HTTP server's task, the only place that sends on its sockets. */
void send_work(void *arg)
{
    Pending *p = static_cast<Pending *>(arg);

    bool current = false;
    lock();
    for (const Subscriber &s : s_subs) {
        if (s.fd == p->fd) current = true;
    }
    unlock();

    esp_err_t err = ESP_OK;
    if (current) {
        if (httpd_ws_get_fd_info(s_server, p->fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            err = ESP_ERR_INVALID_STATE;
        } else {
            httpd_ws_frame_t pkt{};
            pkt.type = HTTPD_WS_TYPE_TEXT;
            pkt.payload = reinterpret_cast<uint8_t *>(p->payload);
            pkt.len = p->len;
            err = httpd_ws_send_frame_async(s_server, p->fd, &pkt);
        }
    }

    lock();
    for (Subscriber &s : s_subs) {
        if (s.fd != p->fd) continue;
        s.in_flight = false;
        if (err != ESP_OK) s.fd = -1;
    }
    unlock();

    if (current && err != ESP_OK) {
        ESP_LOGW(TAG, "client %d: send failed (%s), dropped", p->fd, esp_err_to_name(err));
        httpd_sess_trigger_close(s_server, p->fd);
    }
    std::free(p);
}

void push_task(void *)
{
    char *frame = static_cast<char *>(heap_caps_malloc(FRAME_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!frame) frame = static_cast<char *>(std::malloc(FRAME_MAX));

    for (;;) {
        int due[MAX_SUBSCRIBERS];
        int n_due = 0, n_subs = 0;
        const int64_t now = esp_timer_get_time();

        lock();
        for (Subscriber &s : s_subs) {
            if (s.fd < 0) continue;
            ++n_subs;
            if (s.rate_hz <= 0 || s.in_flight || now < s.next_us) continue;
            s.next_us = now + 1000000 / s.rate_hz;
            s.in_flight = true;
            due[n_due++] = s.fd;
        }
        unlock();

        if (n_due > 0) {
            const int len = frame ? snapshot_json(frame, FRAME_MAX) : -1;
            for (int i = 0; i < n_due; ++i) {
                Pending *p = nullptr;
                if (len > 0) {
                    p = static_cast<Pending *>(std::malloc(sizeof(Pending) + static_cast<std::size_t>(len)));
                }
                if (p) {
                    p->fd = due[i];
                    p->len = static_cast<std::size_t>(len);
                    std::memcpy(p->payload, frame, static_cast<std::size_t>(len));
                    if (httpd_queue_work(s_server, send_work, p) == ESP_OK) continue;
                    std::free(p);
                }
                lock();                    // not sent: the next tick tries again
                for (Subscriber &s : s_subs) {
                    if (s.fd == due[i]) s.in_flight = false;
                }
                unlock();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(n_subs > 0 ? TICK_MS : IDLE_MS));
    }
}

/* First use, on the HTTP server's task. */
void ensure_init(httpd_handle_t server)
{
    if (!s_mutex) s_mutex = xSemaphoreCreateMutex();
    if (!s_server) s_server = server;
}

void start_task()
{
    if (s_task_started) return;
    /* PSRAM stack, like the other network workers. It never returns, so it
     * never has to delete itself (a WithCaps task must not). */
    if (xTaskCreatePinnedToCoreWithCaps(push_task, "telemetry", 4096, nullptr, 3, nullptr, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) == pdPASS) {
        s_task_started = true;
    } else {
        ESP_LOGE(TAG, "could not start the telemetry task");
    }
}

bool appendf(char *buf, std::size_t len, std::size_t &n, const char *fmt, ...)
{
    if (n >= len) return false;
    va_list ap;
    va_start(ap, fmt);
    const int w = std::vsnprintf(buf + n, len - n, fmt, ap);
    va_end(ap);
    if (w < 0 || static_cast<std::size_t>(w) >= len - n) {
        n = len;
        return false;
    }
    n += static_cast<std::size_t>(w);
    return true;
}

}  // namespace

int snapshot_json(char *buf, std::size_t len)
{
    std::size_t n = 0;
    const int64_t now = esp_timer_get_time();

    appendf(buf, len, n, "{\"t_ms\":%lld", static_cast<long long>(now / 1000));

    const robot::ImuData imu = robot::imu_read();
    if (imu.seq == 0) {
        appendf(buf, len, n, ",\"imu\":null");
    } else {
        appendf(buf, len, n,
                ",\"imu\":{\"seq\":%lu,\"age_ms\":%lld,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
                "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f}",
                static_cast<unsigned long>(imu.seq), static_cast<long long>((now - imu.t_us) / 1000),
                imu.ax, imu.ay, imu.az, imu.gx, imu.gy, imu.gz);
    }

    appendf(buf, len, n, ",\"joints_deg\":[");
    for (int id = 1; id <= 12; ++id) {
        const int cdeg = robot::read_angle_cdeg(id);
        const char *sep = id > 1 ? "," : "";
        if (cdeg == INT32_MIN) appendf(buf, len, n, "%snull", sep);
        else                   appendf(buf, len, n, "%s%.2f", sep, cdeg / 100.0);
    }
    appendf(buf, len, n, "]");

    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    bool holding = false;
    robot::get_body_attitude(&roll, &pitch, &yaw, &holding);
    appendf(buf, len, n, ",\"attitude\":{\"holding\":%s,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f}",
            holding ? "true" : "false", roll, pitch, yaw);

    appendf(buf, len, n, ",\"power\":\"%s\",\"resting\":%s,\"pi_in_control\":%s",
            robot::power_state_name(), robot::servos_resting() ? "true" : "false",
            robot::master_active() ? "true" : "false");

    mpx_battery_t bat{};
    if (mpx_battery_get(&bat) && bat.valid) {
        appendf(buf, len, n, ",\"battery\":{\"valid\":true,\"volts\":%.2f,\"percent\":%d}",
                bat.volts, bat.percent);
    } else {
        appendf(buf, len, n, ",\"battery\":{\"valid\":false,\"volts\":null,\"percent\":null}");
    }

    if (!appendf(buf, len, n, "}")) return -1;
    return static_cast<int>(n);
}

esp_err_t ws_handler(httpd_req_t *req)
{
    ensure_init(req->handle);
    const int fd = httpd_req_to_sockfd(req);

    if (req->method == HTTP_GET) {                 // the handshake: subscribe
        bool added = false;
        lock();
        for (Subscriber &s : s_subs) {
            if (s.fd == fd || s.fd < 0) {
                s = Subscriber{};
                s.fd = fd;
                s.rate_hz = DEFAULT_RATE_HZ;
                added = true;
                break;
            }
        }
        unlock();
        if (added) {
            start_task();
            ESP_LOGI(TAG, "client %d subscribed (%d Hz)", fd, DEFAULT_RATE_HZ);
        } else {
            ESP_LOGW(TAG, "client %d: already %d subscribers, it gets no frames", fd, MAX_SUBSCRIBERS);
        }
        return ESP_OK;
    }

    /* A frame from the client: {"rate_hz":N} sets its rate. Anything else is
     * ignored (this endpoint used to echo; it is read-only now). */
    uint8_t text[64] = {};
    httpd_ws_frame_t pkt{};
    pkt.payload = text;
    const esp_err_t ret = httpd_ws_recv_frame(req, &pkt, sizeof(text) - 1);
    if (ret != ESP_OK) return ret;
    if (pkt.type == HTTPD_WS_TYPE_TEXT) {
        text[pkt.len] = '\0';
        const char *key = std::strstr(reinterpret_cast<const char *>(text), "\"rate_hz\"");
        const char *colon = key ? std::strchr(key, ':') : nullptr;
        if (colon) {
            int hz = std::atoi(colon + 1);
            if (hz < 0) hz = 0;
            if (hz > MAX_RATE_HZ) hz = MAX_RATE_HZ;
            lock();
            for (Subscriber &s : s_subs) {
                if (s.fd == fd) { s.rate_hz = hz; s.next_us = 0; }
            }
            unlock();
            ESP_LOGI(TAG, "client %d: %d Hz", fd, hz);
        }
    } else if (pkt.type == HTTPD_WS_TYPE_CLOSE) {
        release_fd(fd);
    }
    return ESP_OK;
}

esp_err_t snapshot_handler(httpd_req_t *req)
{
    char *buf = static_cast<char *>(std::malloc(FRAME_MAX));
    if (!buf) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_send(req, "out of memory", -1);
        return ESP_OK;
    }
    const int len = snapshot_json(buf, FRAME_MAX);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (len > 0) {
        httpd_resp_send(req, buf, len);
    } else {
        httpd_resp_set_status(req, "500 Internal Server Error");
        httpd_resp_send(req, R"({"ok":false,"error":"telemetry frame too long"})", -1);
    }
    std::free(buf);
    return ESP_OK;
}

void release_fd(int fd)
{
    if (!s_mutex) return;
    lock();
    for (Subscriber &s : s_subs) {
        if (s.fd == fd) s = Subscriber{};
    }
    unlock();
}

}  // namespace network::telemetry
