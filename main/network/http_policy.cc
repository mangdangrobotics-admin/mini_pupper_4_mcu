/*
 * SPDX-FileCopyrightText: 2026 MangDang
 * SPDX-License-Identifier: Apache-2.0
 *
 * The /v1/policy routes -- the app's RL Walk page: an RL walk policy running
 * on the ESP32-S3 itself (main/rl/), no Raspberry Pi.
 *
 *   GET  /v1/policy       state, the built-in policy, the last run's numbers
 *   GET  /v1/policy/log   the last logged run, one CSV line per 20 ms step
 *   GET  /v1/policy/bench the size test: how long bigger networks take here
 *   POST /v1/policy       {"action":"run","seconds":10,"vx":0.05,"vy":0,"wz":0,
 *                          "hold":2,"dry":false,"force":false,"log":true,
 *                          "own_calibration":true,"getup_auto":true,"offline":false}
 *                         {"action":"getup","force":false}
 *                         {"action":"climb","force":false,"log":true}   (onto a box: rl/policies/climb.mpxp)
 *                         {"action":"cmd","vx":..,"vy":..,"wz":..}   (also a keepalive)
 *                         {"action":"keepalive"} | {"action":"stop"} | {"action":"test"}
 *                         {"action":"bench","bits":16,"offline":false}   (starts the size test; read it on
 *                          /v1/policy/bench; "offline": with Wi-Fi off, back on when it is done)
 *                         {"action":"weights","bits":16}  (32, 16 or 8: how the robot runs the network)
 *                         {"action":"policy","name":"terrain"}  (switch built-in walk: "walk" or "terrain")
 *   POST /v1/policy/upload  a walk policy file (.mpxp) as the raw body (the SDK's `mpx rl upload`): saved to
 *                         flash, then selected and self-tested as the walk "custom" (idle only)
 *
 * A run started here has a dead-man (DEADMAN_MS): the app sends "cmd" every
 * quarter second while it runs; without it the robot ramps to its stand and
 * stops, so a locked phone or lost Wi-Fi cannot leave it walking.
 *
 * "offline":true runs without Wi-Fi: the reply goes out, the radio is switched
 * off for the whole run (no dead-man then: the run's own seconds, the tilt
 * limit and the tracking checks end it), the log is summarised on the serial
 * port and saved to flash, and the radio comes back on (AP, and the router
 * again if one is saved). The app waits, reconnects and reads the log. For
 * measuring what Wi-Fi costs the loop, and for runs away from any network.
 *
 * Ported from mpv2-uros (components/http_server/http_server_mpx_robot_api.c);
 * same JSON, so the same page works on both. Nothing is registered when the
 * policy is compiled out: the app treats a 404 on GET /v1/policy as "no RL".
 */

#include "network/http_policy.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <cerrno>

#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "http_policy";

#if CONFIG_APP_POLICY_ENABLE

#include "fs/littlefs_manager.h"
#include "mbedtls/sha256.h"
#include "mpx_identity.h"
#include "network/marketplace_proxy.h"
#include "util/health.h"
#include "network/wifi_sta.h"
#include "rl/mpx_policy.h"

namespace {

constexpr uint32_t DEADMAN_MS = 2000;
constexpr float OFFLINE_MAX_S = 120.0f;   // the longest run without Wi-Fi

// A run without Wi-Fi (offline_task). s_offline: the radio is off (or about
// to be) for a run; s_last_offline: the last run was one.
volatile bool s_offline = false;
volatile bool s_last_offline = false;

/* Wait (up to `ms`) for the router, asking again if it does not come. */
void reconnect_sta()
{
    if (network::wifi_sta_get_ssid().empty()) return;
    for (int attempt = 0; attempt < 3; ++attempt) {
        esp_err_t e = esp_wifi_connect();
        ESP_LOGI(TAG, "reconnecting to '%s' (%s)", network::wifi_sta_get_ssid().c_str(), esp_err_to_name(e));
        for (int i = 0; i < 100; ++i) {          // 10 s
            if (network::wifi_sta_get_state() == network::StaState::Connected) return;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        (void)esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGW(TAG, "router not back; the robot's own Wi-Fi (AP) is on");
}

bool bench_running()
{
    mpx_policy_bench_t b;
    mpx_policy_bench_get(&b);
    return b.running;
}

/* arg: the time limit in ms, with OFFLINE_BENCH set for the size test (its
 * weight bits in bits 24..31): Wi-Fi off first, then the test, so every size
 * is timed without the radio. */
constexpr uint32_t OFFLINE_BENCH = 1u << 23;

void offline_task(void *arg)
{
    const uint32_t a = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    const bool bench = (a & OFFLINE_BENCH) != 0;
    const int bits = static_cast<int>(a >> 24);
    const int64_t limit_us = static_cast<int64_t>(a & (OFFLINE_BENCH - 1)) * 1000;
    vTaskDelay(pdMS_TO_TICKS(600));              // the reply (and its socket) on the way out
    const int64_t t0 = esp_timer_get_time();
    if (bench || mpx_policy_active()) {
        esp_err_t e = esp_wifi_stop();
        ESP_LOGW(TAG, "Wi-Fi off for the %s (%s)", bench ? "size test" : "run", esp_err_to_name(e));
        if (bench) {
            vTaskDelay(pdMS_TO_TICKS(500));      // the radio's last interrupts
            char why[64] = "";
            if (mpx_policy_bench_start(bits, why, sizeof(why)) != ESP_OK) {
                ESP_LOGW(TAG, "size test refused: %s", why);
            }
            while (bench_running() && esp_timer_get_time() - t0 < limit_us) vTaskDelay(pdMS_TO_TICKS(100));
        } else {
            while ((mpx_policy_active() || mpx_policy_log_saving()) && esp_timer_get_time() - t0 < limit_us) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            if (mpx_policy_active()) {
                mpx_policy_stop("time limit of a run without Wi-Fi");
                for (int i = 0; i < 100 && (mpx_policy_active() || mpx_policy_log_saving()); ++i) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
            }
        }
        e = esp_wifi_start();
        (void)esp_wifi_set_ps(WIFI_PS_NONE);     // as wifi_ap.cc: no lag on the AP
        ESP_LOGW(TAG, "Wi-Fi back on after %.1f s (%s)", (esp_timer_get_time() - t0) / 1e6, esp_err_to_name(e));
        reconnect_sta();
    }
    s_offline = false;
    vTaskDelete(nullptr);
}

/* Switch Wi-Fi off for a run or the size test (offline_task); false if it cannot. */
bool go_offline(uint32_t arg)
{
    s_offline = true;
    if (xTaskCreatePinnedToCore(offline_task, "pol_offline", 3072, reinterpret_cast<void *>(
            static_cast<uintptr_t>(arg)), 4, nullptr, 0) != pdPASS) {
        s_offline = false;
        return false;
    }
    return true;
}

// The last size test ran without Wi-Fi.
volatile bool s_bench_offline = false;

void num_or_null(cJSON *o, const char *key, float v)
{
    if (std::isfinite(v)) {
        cJSON_AddNumberToObject(o, key, v);
    } else {
        cJSON_AddNullToObject(o, key);
    }
}

const char *phase_name(mpx_policy_state_t s)
{
    switch (s) {
    case MPX_POLICY_IDLE:     return "idle";
    case MPX_POLICY_PREP:     return "prep";
    case MPX_POLICY_RAMP_IN:  return "ramp_in";
    case MPX_POLICY_HOLD_IN:  return "hold_in";
    case MPX_POLICY_RUN:      return "run";
    case MPX_POLICY_RAMP_OUT: return "ramp_out";
    case MPX_POLICY_HOLD_OUT: return "hold_out";
    case MPX_POLICY_GETUP:    return "getup";
    case MPX_POLICY_CLIMB:    return "climb";
    }
    return "idle";
}

esp_err_t send_json(httpd_req_t *req, const char *status, cJSON *o)
{
    char *text = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    if (!text) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t err = httpd_resp_sendstr(req, text);
    cJSON_free(text);
    return err;
}

#if CONFIG_APP_STALL_PROBE
/* Diagnostic (APP_STALL_PROBE): where a status reply spends its time, from the request's arrival. */
int64_t s_req_t0 = 0;
#endif

esp_err_t status_reply(httpd_req_t *req, const char *status, const char *error)
{
#if CONFIG_APP_STALL_PROBE
    const int64_t t0 = esp_timer_get_time();
#endif
    cJSON *o = cJSON_CreateObject();
    if (!o) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    mpx_policy_status_t st;
    float m[3] = { 0, 0, 0 };
    mpx_policy_get_status(&st);
#if CONFIG_APP_STALL_PROBE
    const int64_t t_st = esp_timer_get_time();
#endif
    const bool loaded = mpx_policy_cmd_max(m);
    cJSON_AddBoolToObject(o, "available", true);
    cJSON_AddBoolToObject(o, "ok", error == nullptr);
    if (error) cJSON_AddStringToObject(o, "error", error);
    cJSON_AddStringToObject(o, "state", mpx_policy_state_name(st.state));
    cJSON_AddStringToObject(o, "phase", phase_name(st.state));
    cJSON_AddBoolToObject(o, "active", st.state != MPX_POLICY_IDLE);
    cJSON_AddBoolToObject(o, "loaded", loaded);
    cJSON_AddStringToObject(o, "name", st.name);
    cJSON_AddStringToObject(o, "robot", st.robot);
    cJSON_AddStringToObject(o, "this_robot", CONFIG_APP_POLICY_ROBOT);
    cJSON_AddBoolToObject(o, "omni", st.omni);
    cJSON_AddBoolToObject(o, "own_calibration", st.robot_offsets);
    cJSON_AddBoolToObject(o, "dry", st.dry);
    cJSON *cmd = cJSON_AddArrayToObject(o, "cmd");
    cJSON *max = cJSON_AddArrayToObject(o, "cmd_max");
    for (int i = 0; i < 3; ++i) {
        if (cmd) cJSON_AddItemToArray(cmd, cJSON_CreateNumber(st.cmd[i]));
        if (max) cJSON_AddItemToArray(max, cJSON_CreateNumber(m[i]));
    }
    cJSON_AddNumberToObject(o, "steps", st.steps);
    cJSON_AddNumberToObject(o, "late_steps", st.late_steps);
    cJSON_AddNumberToObject(o, "forward_us_max", st.forward_us_max);
    cJSON_AddNumberToObject(o, "tick_us_max", st.tick_us_max);
    cJSON_AddNumberToObject(o, "exchange_us_max", st.exchange_us_max);
    num_or_null(o, "tilt_deg", st.state != MPX_POLICY_IDLE ? st.tilt_deg : NAN);
    num_or_null(o, "temp_max_c", st.state != MPX_POLICY_IDLE ? st.temp_max_c : NAN);
    cJSON_AddStringToObject(o, "last_stop", st.last_stop);
    cJSON_AddBoolToObject(o, "getup_ready", st.getup_ready);
    cJSON_AddStringToObject(o, "getup_name", st.getup_name);
    cJSON_AddStringToObject(o, "getup_error", st.getup_error);
    cJSON_AddBoolToObject(o, "getup_auto", st.auto_getup);
    cJSON_AddBoolToObject(o, "auto_right", st.auto_right);
    cJSON_AddBoolToObject(o, "keep_up", st.keep_up);
    cJSON_AddBoolToObject(o, "stairs", st.stairs);
    cJSON_AddNumberToObject(o, "getups", st.getups);
    cJSON_AddNumberToObject(o, "getups_ok", st.getups_ok);
    cJSON_AddBoolToObject(o, "climb_ready", st.climb_ready);
    cJSON_AddStringToObject(o, "climb_name", st.climb_name);
    cJSON_AddNumberToObject(o, "climb_s", st.climb_s);
    cJSON_AddNumberToObject(o, "climb_phase", st.climb_phase);
    cJSON_AddStringToObject(o, "builtin", mpx_policy_builtin_current());
    cJSON *bl = cJSON_AddArrayToObject(o, "builtins");
    for (int i = 0; bl && i < mpx_policy_builtin_count(); ++i)
        cJSON_AddItemToArray(bl, cJSON_CreateString(mpx_policy_builtin_id(i)));
    cJSON_AddNumberToObject(o, "weight_bits", st.weight_bits);
    cJSON_AddNumberToObject(o, "weights_bytes", st.weights_bytes);
    cJSON_AddNumberToObject(o, "weights_internal", st.weights_internal);
    cJSON_AddNumberToObject(o, "weights_worst_deg", st.weights_worst_deg);
    cJSON_AddNumberToObject(o, "weights_mean_deg", st.weights_mean_deg);
    cJSON_AddNumberToObject(o, "ram_free", st.ram_free);
    cJSON_AddNumberToObject(o, "ram_min_free", st.ram_min_free);
    cJSON_AddNumberToObject(o, "ram_largest", st.ram_largest);
    size_t dropped = 0;
    cJSON_AddNumberToObject(o, "log_steps", static_cast<double>(mpx_policy_log_count(&dropped)));
    cJSON_AddNumberToObject(o, "log_dropped", static_cast<double>(dropped));
    cJSON_AddBoolToObject(o, "log_saving", mpx_policy_log_saving());
    cJSON_AddBoolToObject(o, "log_file", mpx_policy_log_file() != nullptr);
    cJSON_AddStringToObject(o, "log_error", mpx_policy_log_error());
    /* The robot's health (util/health.h, its last 10 s sample): `mpx rl status` warns from it */
    {
        const util::Health h = util::health_get();
        cJSON *hj = cJSON_AddObjectToObject(o, "health");
        if (hj && h.valid) {
            cJSON_AddNumberToObject(hj, "storage_free", h.storage_free);
            cJSON_AddNumberToObject(hj, "storage_total", h.storage_total);
            cJSON_AddNumberToObject(hj, "storage_used_pct", h.storage_used_pct);
            cJSON_AddNumberToObject(hj, "ram_free", h.ram_free);
            cJSON_AddNumberToObject(hj, "ram_min_free", h.ram_min_free);
            cJSON *w = cJSON_AddArrayToObject(hj, "warnings");
            if (w && h.storage_full) cJSON_AddItemToArray(w, cJSON_CreateString("storage_full"));
            else if (w && h.storage_low) cJSON_AddItemToArray(w, cJSON_CreateString("storage_low"));
            if (w && h.ram_low) cJSON_AddItemToArray(w, cJSON_CreateString("ram_low"));
        }
    }
    cJSON_AddBoolToObject(o, "offline", s_offline);
    cJSON_AddBoolToObject(o, "last_offline", s_last_offline);
    cJSON_AddNumberToObject(o, "offline_max_s", OFFLINE_MAX_S);
    cJSON_AddBoolToObject(o, "getup_custom", st.getup_custom);
    /* The selected skill (docs/RL_SKILL_CONTRACT.md): what the app's sheet shows and `mpx rl run` accepts. */
    if (st.skill_known) {
        static const char *const MODES[] = { "continuous", "oneshot", "after_fall" };
        static const char *const CMDS[] = { "none", "velocity", "heading" };
        static const char *const UIS[] = { "stick", "forward", "start_stop" };
        cJSON *sk = cJSON_AddObjectToObject(o, "skill");
        if (sk) {
            cJSON_AddNumberToObject(sk, "version", st.skill_version);
            cJSON_AddStringToObject(sk, "title", st.skill_title);
            cJSON_AddStringToObject(sk, "summary", st.skill_summary);
            cJSON_AddStringToObject(sk, "mode", st.skill_mode < 3 ? MODES[st.skill_mode] : "?");
            cJSON_AddStringToObject(sk, "command", st.skill_command < 3 ? CMDS[st.skill_command] : "?");
            cJSON_AddStringToObject(sk, "controls", st.skill_controls < 3 ? UIS[st.skill_controls] : "?");
            cJSON_AddBoolToObject(sk, "on_stand", st.skill_on_stand);
            cJSON_AddNumberToObject(sk, "length_s", st.skill_length_s);
            cJSON_AddNumberToObject(sk, "settle_s", st.skill_settle_s);
            cJSON_AddNumberToObject(sk, "max_s", st.skill_max_s);
            cJSON_AddNumberToObject(sk, "phase", st.skill_phase);
            cJSON *ins = cJSON_AddArrayToObject(sk, "inputs");
            for (const char *a = st.skill_inputs; ins && *a;) {
                const char *b = strchr(a, ',');
                const size_t n = b ? static_cast<size_t>(b - a) : strlen(a);
                char name[24];
                snprintf(name, sizeof(name), "%.*s", static_cast<int>(n < sizeof(name) ? n : sizeof(name) - 1), a);
                cJSON_AddItemToArray(ins, cJSON_CreateString(name));
                a += n + (b ? 1 : 0);
            }
        }
    } else {
        cJSON_AddNullToObject(o, "skill");
    }
#if CONFIG_APP_STALL_PROBE
    const int64_t t_built = esp_timer_get_time();
    char *text = cJSON_PrintUnformatted(o);
    const int64_t t_print = esp_timer_get_time();
    cJSON_Delete(o);
    const int64_t t_del = esp_timer_get_time();
    if (!text) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    const size_t n_text = strlen(text);
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t err = httpd_resp_sendstr(req, text);
    cJSON_free(text);
    const int64_t t_sent = esp_timer_get_time();
    const int64_t before = s_req_t0 > 0 && s_req_t0 <= t0 ? t0 - s_req_t0 : 0;
    s_req_t0 = 0;
    if (t_sent - t0 + before > 3000) {
        ESP_LOGW(TAG, "status reply %.1f ms: request %.1f, status %.1f, json %.1f, print %.1f (%u B), free %.1f, send %.1f",
                 (t_sent - t0 + before) / 1000.0, before / 1000.0, (t_st - t0) / 1000.0, (t_built - t_st) / 1000.0,
                 (t_print - t_built) / 1000.0, static_cast<unsigned>(n_text), (t_del - t_print) / 1000.0,
                 (t_sent - t_del) / 1000.0);
    }
    return err;
#else
    return send_json(req, status, o);
#endif
}

/* `in` as the inside of a JSON string (quotes, backslashes and control characters escaped), cut to fit. */
void json_str(char *out, size_t len, const char *in)
{
    size_t o = 0;
    for (const unsigned char *c = reinterpret_cast<const unsigned char *>(in); *c && o + 7 < len; ++c) {
        if (*c == '"' || *c == '\\') { out[o++] = '\\'; out[o++] = static_cast<char>(*c); }
        else if (*c < 0x20) o += static_cast<size_t>(snprintf(out + o, len - o, "\\u%04x", *c));
        else out[o++] = static_cast<char>(*c);
    }
    out[o] = '\0';
}

/* The reply to the run's keepalives ("cmd", "keepalive": 3 a second from the app and `mpx rl run`): only what changes
 * during a run, written into one buffer, with "live": true; clients merge it into the full status (GET /v1/policy).
 * The full status (status_reply: ~80 cJSON nodes, 1.4 KB) took ~6 ms on core 0 per reply, during which the RL tick
 * came up to 5 ms late (found with APP_STALL_PROBE); this one is a few hundred bytes and no allocation. */
esp_err_t live_reply(httpd_req_t *req)
{
    mpx_policy_status_t st;
    mpx_policy_get_status(&st);
    float m[3] = { 0, 0, 0 };
    const bool loaded = mpx_policy_cmd_max(m);
    char name[64], stop[96], tilt[16], temp[16];
    json_str(name, sizeof(name), st.name);
    json_str(stop, sizeof(stop), st.last_stop);
    const bool on = st.state != MPX_POLICY_IDLE;
    if (on && std::isfinite(st.tilt_deg)) snprintf(tilt, sizeof(tilt), "%.1f", static_cast<double>(st.tilt_deg));
    else snprintf(tilt, sizeof(tilt), "null");
    if (on && std::isfinite(st.temp_max_c)) snprintf(temp, sizeof(temp), "%.1f", static_cast<double>(st.temp_max_c));
    else snprintf(temp, sizeof(temp), "null");
    char buf[640];
    const int n = snprintf(buf, sizeof(buf),
        "{\"ok\":true,\"live\":true,\"state\":\"%s\",\"phase\":\"%s\",\"active\":%s,\"loaded\":%s,\"name\":\"%s\","
        "\"cmd\":[%.3f,%.3f,%.3f],\"steps\":%lu,\"late_steps\":%lu,\"tilt_deg\":%s,\"temp_max_c\":%s,"
        "\"getups\":%lu,\"getups_ok\":%lu,\"climb_phase\":%.3f,\"skill_phase\":%.3f,\"keep_up\":%s,\"stairs\":%s,"
        "\"dry\":%s,\"log_saving\":%s,\"last_stop\":\"%s\"}",
        mpx_policy_state_name(st.state), phase_name(st.state), on ? "true" : "false", loaded ? "true" : "false", name,
        static_cast<double>(st.cmd[0]), static_cast<double>(st.cmd[1]), static_cast<double>(st.cmd[2]),
        static_cast<unsigned long>(st.steps), static_cast<unsigned long>(st.late_steps), tilt, temp,
        static_cast<unsigned long>(st.getups), static_cast<unsigned long>(st.getups_ok),
        static_cast<double>(st.climb_phase), static_cast<double>(st.skill_phase), st.keep_up ? "true" : "false",
        st.stairs ? "true" : "false", st.dry ? "true" : "false", mpx_policy_log_saving() ? "true" : "false", stop);
    if (n <= 0 || n >= static_cast<int>(sizeof(buf))) return status_reply(req, "200 OK", nullptr);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, n);
}

/* The whole body, NUL-terminated, malloc'd; nullptr if empty or too big. */
char *read_body(httpd_req_t *req, int max_len)
{
    const int len = req->content_len;
    if (len <= 0 || len > max_len) {
        return nullptr;
    }
    char *buf = static_cast<char *>(malloc(static_cast<size_t>(len) + 1));
    if (!buf) {
        return nullptr;
    }
    int total = 0;
    while (total < len) {
        const int got = httpd_req_recv(req, buf + total, static_cast<size_t>(len - total));
        if (got == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (got <= 0) {
            free(buf);
            return nullptr;
        }
        total += got;
    }
    buf[total] = '\0';
    return buf;
}

float num(const cJSON *o, const char *key, float dflt)
{
    const cJSON *v = cJSON_GetObjectItem(o, key);
    return cJSON_IsNumber(v) ? static_cast<float>(v->valuedouble) : dflt;
}

esp_err_t policy_get_handler(httpd_req_t *req)
{
    return status_reply(req, "200 OK", nullptr);
}

/* The last logged run as saved on flash (mpx_policy_log_file). */
esp_err_t policy_log_file(httpd_req_t *req)
{
    const char *path = mpx_policy_log_file();
    FILE *f = path ? fopen(path, "r") : nullptr;
    if (!f) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no logged run");
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"rl_walk_log.csv\"");
    static char buf[2048];
    size_t got;
    esp_err_t r = ESP_OK;
    while (r == ESP_OK && (got = fread(buf, 1, sizeof(buf), f)) > 0) r = httpd_resp_send_chunk(req, buf, got);
    fclose(f);
    if (r != ESP_OK) return ESP_FAIL;
    return httpd_resp_send_chunk(req, nullptr, 0);
}

/* GET /v1/policy/getup_log: the last get-up's per-servo log (targets, positions, currents), CSV from flash. */
esp_err_t policy_getup_log_handler(httpd_req_t *req)
{
    if (mpx_policy_active() || mpx_policy_log_saving()) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "the run is still on");
    }
    const char *path = mpx_policy_getup_log_file();
    FILE *f = path ? fopen(path, "r") : nullptr;
    if (!f) return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no get-up logged yet");
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"getup_log.csv\"");
    static char buf[2048];
    size_t got;
    esp_err_t r = ESP_OK;
    while (r == ESP_OK && (got = fread(buf, 1, sizeof(buf), f)) > 0) r = httpd_resp_send_chunk(req, buf, got);
    fclose(f);
    if (r != ESP_OK) return ESP_FAIL;
    return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t policy_log_handler(httpd_req_t *req)
{
    if (mpx_policy_active() || mpx_policy_log_saving()) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "the run is still on");
    }
    size_t dropped = 0;
    const size_t n = mpx_policy_log_count(&dropped);
    if (n == 0) return policy_log_file(req);   // after a reboot: the copy on flash
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"rl_walk_log.csv\"");
    if (httpd_resp_sendstr_chunk(req, mpx_policy_log_header()) != ESP_OK) return ESP_FAIL;
    if (httpd_resp_sendstr_chunk(req, "\n") != ESP_OK) return ESP_FAIL;
    /* About 80 bytes a line, sent in 2 KB pieces. */
    static char chunk[2048];
    char line[200];
    size_t used = 0;
    for (size_t i = 0; i < n; ++i) {
        if (!mpx_policy_log_row(i, line, sizeof(line))) break;
        const size_t l = strlen(line);
        if (used + l + 2 > sizeof(chunk)) {
            if (httpd_resp_send_chunk(req, chunk, used) != ESP_OK) return ESP_FAIL;
            used = 0;
        }
        memcpy(chunk + used, line, l);
        used += l;
        chunk[used++] = '\n';
    }
    if (used && httpd_resp_send_chunk(req, chunk, used) != ESP_OK) return ESP_FAIL;
    return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t policy_bench_handler(httpd_req_t *req)
{
    mpx_policy_bench_t b;
    mpx_policy_bench_get(&b);
    cJSON *o = cJSON_CreateObject();
    if (!o) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    mpx_policy_status_t st;
    mpx_policy_get_status(&st);
    cJSON_AddBoolToObject(o, "running", b.running);
    cJSON_AddBoolToObject(o, "done", b.done);
    cJSON_AddNumberToObject(o, "bits", b.bits);
    cJSON_AddNumberToObject(o, "n_rows", b.n_rows);
    cJSON_AddNumberToObject(o, "n_total", b.n_total);
    cJSON_AddNumberToObject(o, "internal_free", b.internal_free);
    cJSON_AddNumberToObject(o, "internal_reserve", b.internal_reserve);
    cJSON_AddNumberToObject(o, "internal_largest", b.internal_largest);
    cJSON_AddNumberToObject(o, "psram_free", b.psram_free);
    cJSON_AddNumberToObject(o, "psram_largest", b.psram_largest);
    /* The servo exchange shares the tick with the network: the last run's worst (0 before any run). */
    cJSON_AddNumberToObject(o, "exchange_us_max", st.exchange_us_max);
    if (b.error[0]) cJSON_AddStringToObject(o, "error", b.error);
    cJSON_AddBoolToObject(o, "offline", s_bench_offline);
    cJSON *rows = cJSON_AddArrayToObject(o, "rows");
    for (int i = 0; rows && i < b.n_rows && i < MPX_POLICY_BENCH_MAX; ++i) {
        const mpx_policy_bench_row_t &r = b.rows[i];
        cJSON *x = cJSON_CreateObject();
        if (!x) break;
        cJSON_AddNumberToObject(x, "hidden", r.hidden);
        cJSON_AddNumberToObject(x, "params", r.params);
        cJSON_AddNumberToObject(x, "bytes", r.bytes);
        cJSON_AddNumberToObject(x, "bytes_internal", r.bytes_internal);
        cJSON_AddBoolToObject(x, "ok", r.ok);
        if (r.ok) {
            cJSON_AddNumberToObject(x, "us_avg", r.us_avg);
            cJSON_AddNumberToObject(x, "us_max", r.us_max);
            cJSON_AddBoolToObject(x, "flushed", r.flushed);
        } else {
            cJSON_AddNumberToObject(x, "fail_bytes", r.fail_bytes);
        }
        cJSON_AddItemToArray(rows, x);
    }
    return send_json(req, "200 OK", o);
}

static bool store_install_busy();   // the Store install job (below)

esp_err_t policy_post_handler(httpd_req_t *req)
{
#if CONFIG_APP_STALL_PROBE
    s_req_t0 = esp_timer_get_time();
#endif
    char *raw = read_body(req, 1024);
    cJSON *body = raw ? cJSON_Parse(raw) : nullptr;
    free(raw);
    if (!body) {
        ESP_LOGW(TAG, "POST /v1/policy: invalid JSON body (%d bytes)", req->content_len);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid JSON body");
    }
    char action[16] = "";
    const cJSON *a = cJSON_GetObjectItem(body, "action");
    if (cJSON_IsString(a)) snprintf(action, sizeof(action), "%s", a->valuestring);
    char pname[48] = "";   /* a built-in policy id ("sku1v2_405_stairs": 17 characters) */
    const cJSON *pn = cJSON_GetObjectItem(body, "name");
    if (cJSON_IsString(pn)) snprintf(pname, sizeof(pname), "%s", pn->valuestring);
    const float vx = num(body, "vx", 0.0f);
    const float vy = num(body, "vy", 0.0f);
    const float wz = num(body, "wz", 0.0f);
    const float seconds = num(body, "seconds", 10.0f);
    const float hold = num(body, "hold", 2.0f);
    const int bits = static_cast<int>(num(body, "bits", 0.0f));
    const bool dry = cJSON_IsTrue(cJSON_GetObjectItem(body, "dry"));
    const bool force = cJSON_IsTrue(cJSON_GetObjectItem(body, "force"));
    const bool offline = cJSON_IsTrue(cJSON_GetObjectItem(body, "offline"));
    const bool log = offline || cJSON_IsTrue(cJSON_GetObjectItem(body, "log"));
    const cJSON *own = cJSON_GetObjectItem(body, "own_calibration");
    const bool set_own = cJSON_IsBool(own);
    const bool own_cal = cJSON_IsTrue(own);
    const cJSON *gauto = cJSON_GetObjectItem(body, "getup_auto");
    const bool set_gauto = cJSON_IsBool(gauto);
    const bool getup_auto = cJSON_IsTrue(gauto);
    /* Balance + get up: gets up after every fall, ends only on Stop or a get-up that fails 3 tries */
    const bool keep_up = cJSON_IsTrue(cJSON_GetObjectItem(body, "keep_up"));
    /* Stairs: no get-up, stops only when it lies over */
    const bool stairs = cJSON_IsTrue(cJSON_GetObjectItem(body, "stairs"));
    const cJSON *aright = cJSON_GetObjectItem(body, "auto_right");
    const bool set_aright = cJSON_IsBool(aright);
    const bool auto_right = cJSON_IsTrue(aright);
    cJSON_Delete(body);
    /* Model selection can itself be the first request. Load the requested
     * model/format before starting workers so a broken or oversized default
     * cannot prevent selecting a working alternative. */
    if (strcmp(action, "policy") == 0 || strcmp(action, "weights") == 0) {
        char why[96] = "";
        const esp_err_t e = strcmp(action, "policy") == 0
                                ? mpx_policy_select(pname, why, sizeof(why))
                                : mpx_policy_set_weight_bits(bits, why, sizeof(why));
        if (e != ESP_OK) return status_reply(req, "409 Conflict", why);
        const esp_err_t ie = mpx_policy_init();
        if (ie != ESP_OK) {
            snprintf(why, sizeof(why), "policy initialization failed: %s", esp_err_to_name(ie));
            ESP_LOGW(TAG, "%s", why);
            return status_reply(req, "503 Service Unavailable", why);
        }
        return status_reply(req, "200 OK", nullptr);
    }
    /* "always gets back up": with any action, or alone ({"action":"settings","auto_right":true}) */
    /* Boot and GET status stay idle. The first real policy command pays the
     * load/self-test cost and starts the workers; steering an already active
     * run, keepalive and stop must not trigger initialization. Enabling
     * unattended auto-right is also a real request: its timer must exist. */
    const bool needs_init = strcmp(action, "run") == 0 || strcmp(action, "getup") == 0 ||
                            strcmp(action, "climb") == 0 || strcmp(action, "test") == 0 ||
                            strcmp(action, "bench") == 0 || (set_aright && auto_right);
    if (needs_init) {
        const esp_err_t e = mpx_policy_init();
        if (e != ESP_OK) {
            char why[96];
            snprintf(why, sizeof(why), "policy initialization failed: %s", esp_err_to_name(e));
            ESP_LOGW(TAG, "%s", why);
            return status_reply(req, "503 Service Unavailable", why);
        }
    }
    if (set_aright) mpx_policy_set_auto_right(auto_right);
    if (strcmp(action, "settings") == 0) {
        if (set_aright && !auto_right && !mpx_policy_active()) mpx_policy_stop("auto-right disabled");
        return status_reply(req, "200 OK", nullptr);
    }
    if (strcmp(action, "cmd") != 0 && strcmp(action, "keepalive") != 0) {
        ESP_LOGI(TAG, "POST /v1/policy %s", action);
    }

    if (strcmp(action, "run") == 0) {
        char why[96] = "";
        if (set_own && !mpx_policy_active()) mpx_policy_set_own_calibration(own_cal);
        mpx_policy_set_log(log);
        if (offline && (s_offline || !(seconds > 0.0f) || seconds > OFFLINE_MAX_S)) {
            if (s_offline) {
                snprintf(why, sizeof(why), "Wi-Fi is still off from the last run");
            } else {
                snprintf(why, sizeof(why), "a run without Wi-Fi needs a time (up to %.0f s)", OFFLINE_MAX_S);
            }
            ESP_LOGW(TAG, "run refused: %s", why);
            mpx_policy_stop("offline run refused");
            return status_reply(req, "409 Conflict", why);
        }
        if (set_gauto && !mpx_policy_active()) (void)mpx_policy_set_auto_getup(getup_auto);
        if (!mpx_policy_active()) mpx_policy_set_keep_up(keep_up);
        if (!mpx_policy_active()) mpx_policy_set_stairs(stairs);
        mpx_policy_set_deadman_ms(offline ? 0 : DEADMAN_MS);
        if (mpx_policy_start(seconds, hold, force, dry, why, sizeof(why)) != ESP_OK) {
            ESP_LOGW(TAG, "run refused: %s", why);
            mpx_policy_set_deadman_ms(DEADMAN_MS);
            mpx_policy_stop("policy start refused");
            return status_reply(req, "409 Conflict", why);
        }
        mpx_policy_set_cmd(vx, vy, wz);   /* only once accepted */
        ESP_LOGI(TAG, "run %.1f s, cmd %.3f %.3f %.2f%s%s", seconds, vx, vy, wz, dry ? " (dry)" : "",
                 offline ? ", without Wi-Fi" : "");
        s_last_offline = offline;
        if (offline) {
            /* The whole run (hold, ramps, a get-up or three), then up to 30 s more. */
            const uint32_t limit_ms = static_cast<uint32_t>((seconds + hold + 30.0f) * 1000.0f);
            if (!go_offline(limit_ms)) {
                mpx_policy_stop("could not switch Wi-Fi off");
                return status_reply(req, "500 Internal Server Error", "could not switch Wi-Fi off");
            }
        }
        return status_reply(req, "200 OK", nullptr);
    }
    if (strcmp(action, "getup") == 0) {
        char why[96] = "";
        mpx_policy_set_log(log);
        mpx_policy_set_deadman_ms(DEADMAN_MS);
        if (mpx_policy_getup(force, why, sizeof(why)) != ESP_OK) {
            ESP_LOGW(TAG, "getup refused: %s", why);
            mpx_policy_stop("get-up start refused");
            return status_reply(req, "409 Conflict", why);
        }
        ESP_LOGI(TAG, "getup");
        return status_reply(req, "200 OK", nullptr);
    }
    if (strcmp(action, "climb") == 0) {
        char why[128] = "";
        mpx_policy_set_log(log);
        mpx_policy_set_deadman_ms(DEADMAN_MS);
        if (mpx_policy_climb(force, why, sizeof(why)) != ESP_OK) {
            ESP_LOGW(TAG, "climb refused: %s", why);
            mpx_policy_stop("climb start refused");
            return status_reply(req, "409 Conflict", why);
        }
        ESP_LOGI(TAG, "climb");
        return status_reply(req, "200 OK", nullptr);
    }
    if (strcmp(action, "cmd") == 0) {
        mpx_policy_keepalive();
        if (mpx_policy_active()) mpx_policy_set_cmd(vx, vy, wz);
        return live_reply(req);
    }
    if (strcmp(action, "keepalive") == 0) {
        mpx_policy_keepalive();
        return live_reply(req);
    }
    if (strcmp(action, "stop") == 0) {
        mpx_policy_stop("stopped from the app");
        return status_reply(req, "200 OK", nullptr);
    }
    if (strcmp(action, "test") == 0) {
        float e = 0, deg = 0, avg = 0, worst = 0;
        int wbits = 32;
        bool ok = false;
        if (!mpx_policy_selftest_full(&e, &deg, &wbits, &ok, &avg, &worst)) {
            return status_reply(req, "409 Conflict", "not while a run is on (or no policy loaded)");
        }
        cJSON *o = cJSON_CreateObject();
        if (!o) {
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        }
        /* Judged as at load, for the weights as they run: 16-bit weights are
         * rounded on purpose, so their raw outputs are never within 1e-4. */
        cJSON_AddBoolToObject(o, "ok", ok);
        cJSON_AddNumberToObject(o, "max_err", e);
        cJSON_AddNumberToObject(o, "worst_deg", deg);
        cJSON_AddNumberToObject(o, "bits", wbits);
        cJSON_AddNumberToObject(o, "us_avg", avg);
        cJSON_AddNumberToObject(o, "us_max", worst);
        return send_json(req, "200 OK", o);
    }
    if (strcmp(action, "bench") == 0) {
        char why[64] = "";
        const int b = bits ? bits : 32;
        if (offline) {
            /* Started by offline_task once the radio is off; checked here first. */
            if (b != 32 && b != 16 && b != 8) return status_reply(req, "409 Conflict", "bits: 32, 16 or 8");
            if (s_offline || mpx_policy_active() || bench_running()) {
                return status_reply(req, "409 Conflict", "a run or a test is on");
            }
            s_bench_offline = true;
            if (!go_offline(60000u | OFFLINE_BENCH | (static_cast<uint32_t>(b) << 24))) {
                return status_reply(req, "500 Internal Server Error", "could not switch Wi-Fi off");
            }
            ESP_LOGI(TAG, "size test (%d-bit) without Wi-Fi", b);
            return status_reply(req, "200 OK", nullptr);
        }
        if (mpx_policy_bench_start(b, why, sizeof(why)) != ESP_OK) {
            return status_reply(req, "409 Conflict", why);
        }
        s_bench_offline = false;
        return status_reply(req, "200 OK", nullptr);
    }
    if (strcmp(action, "getup_builtin") == 0) {
        /* back to the built-in get-up: the uploaded one removed */
        char why[96] = "";
        if (mpx_policy_forget_getup(why, sizeof(why)) != ESP_OK) return status_reply(req, "409 Conflict", why);
        return status_reply(req, "200 OK", nullptr);
    }
    if (strcmp(action, "custom_remove") == 0) {
        /* The uploaded or Store skill ("custom") removed from the robot: a built-in walk loaded in its place when
         * it was the one loaded (which frees its memory), then the file deleted. Idle only. */
        if (s_offline || mpx_policy_active() || bench_running() || store_install_busy()) {
            return status_reply(req, "409 Conflict", "a run, a test or an install is on");
        }
        char why[96] = "";
        const char *cur = mpx_policy_builtin_current();
        if (cur && strcmp(cur, MPX_POLICY_CUSTOM_ID) == 0) {
            esp_err_t e = mpx_policy_select("walk", why, sizeof(why));
            for (int i = 0; e != ESP_OK && i < mpx_policy_builtin_count(); ++i) {
                const char *id = mpx_policy_builtin_id(i);
                if (id && strcmp(id, MPX_POLICY_CUSTOM_ID) != 0 && strcmp(id, "walk") != 0) {
                    e = mpx_policy_select(id, why, sizeof(why));
                }
            }
            if (e != ESP_OK) return status_reply(req, "409 Conflict", why);
        }
        remove(MPX_POLICY_CUSTOM_FILE);
        remove(MPX_POLICY_CUSTOM_FILE ".bak");
        mpx_policy_custom_changed();
        ESP_LOGI(TAG, "custom RL skill removed (%s now)", mpx_policy_builtin_current() ? mpx_policy_builtin_current() : "-");
        const esp_err_t ie = mpx_policy_init();
        if (ie != ESP_OK) {
            snprintf(why, sizeof(why), "policy initialization failed: %s", esp_err_to_name(ie));
            return status_reply(req, "503 Service Unavailable", why);
        }
        return status_reply(req, "200 OK", nullptr);
    }
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                               "action: run | getup | climb | cmd | keepalive | stop | test | bench | weights | policy"
                               " | getup_builtin | custom_remove");
}

/* POST /v1/policy/upload: a policy (.mpxp, `mpx rl upload`), the raw file as the body. A walk or any skill that is
 * not a get-up becomes "custom" (the walk slot, the Skills sheet); a get-up (its header's GETUP flag: a version 2
 * after_fall skill, or a version 1 get-up) becomes the robot's get-up (MPX_POLICY_CUSTOM_GETUP_FILE).
 *
 * Streamed to a temporary file in 4 KB pieces (a walk is ~400 KB), checked for the MPXP magic, moved over
 * MPX_POLICY_CUSTOM_FILE, then selected as "custom": the same checks, placement and self-test as a built-in, and
 * the reply is the policy state with the uploaded policy's name and robot. On a refusal the reason comes back and
 * the policy that was loaded stays. Idle only: never while a run, a get-up or a test is on. */
static constexpr const char *PART = "/fs/rl_upload.part";

/* The part file, complete and checked, put in place and loaded: a get-up becomes the robot's get-up, anything else
 * "custom". NULL when installed; else the HTTP status for the refusal, with the reason in why. The previous file
 * stays loaded on a refusal. Shared by the upload (POST /v1/policy/upload) and the Store install. */
static const char *install_part_file(bool getup, size_t total, char *why, size_t why_len)
{
    const char *dest = getup ? MPX_POLICY_CUSTOM_GETUP_FILE : MPX_POLICY_CUSTOM_FILE;
    /* The previous file is kept aside until the new one has loaded: a refused file is removed and the previous one
     * put back, so "your previous skill is still there" holds after a restart too. (Renames only: no extra room.) */
    char bak[64];
    snprintf(bak, sizeof(bak), "%s.bak", dest);
    remove(bak);
    const bool had_old = rename(dest, bak) == 0;
    bool stored = rename(PART, dest) == 0;
    if (!getup) mpx_policy_custom_changed();   // written or gone: the status must not answer from memory
    auto restore = [&]() {
        remove(dest);
        if (had_old) rename(bak, dest);
        if (!getup) mpx_policy_custom_changed();
    };
    if (!stored) {
        remove(PART);
        restore();
        snprintf(why, why_len, "cannot store the policy file");
        return "500 Internal Server Error";
    }
    ESP_LOGI(TAG, "uploaded %s saved: %s (%u bytes)", getup ? "get-up" : "policy", dest, static_cast<unsigned>(total));
    if (getup) {
        /* the robot's get-up from now on: loaded and self-tested now; refused, the previous one stays */
        if (mpx_policy_reload_getup(why, why_len) != ESP_OK) {
            ESP_LOGW(TAG, "uploaded get-up refused: %s", why);
            restore();
            if (had_old) {
                char ignore[64];
                mpx_policy_reload_getup(ignore, sizeof(ignore));   // the previous uploaded get-up, loaded again
            }
            return "422 Unprocessable Entity";
        }
        remove(bak);
        return nullptr;
    }
    if (mpx_policy_select(MPX_POLICY_CUSTOM_ID, why, why_len) != ESP_OK) {
        ESP_LOGW(TAG, "uploaded policy refused: %s", why);
        restore();
        return "422 Unprocessable Entity";
    }
    remove(bak);
    const esp_err_t ie = mpx_policy_init();
    if (ie != ESP_OK) {
        snprintf(why, why_len, "policy initialization failed: %s", esp_err_to_name(ie));
        return "503 Service Unavailable";
    }
    return nullptr;
}

esp_err_t policy_upload_handler(httpd_req_t *req)
{
    const size_t len = req->content_len;
    if (len < 64 || len > MPX_POLICY_CUSTOM_MAX) {
        char why[80];
        snprintf(why, sizeof(why), "a policy file of 64 B to %u KB, not %u bytes",
                 static_cast<unsigned>(MPX_POLICY_CUSTOM_MAX / 1024), static_cast<unsigned>(len));
        return status_reply(req, "400 Bad Request", why);
    }
    if (s_offline || mpx_policy_active() || bench_running()) {
        return status_reply(req, "409 Conflict", "a run or a test is on");
    }
    if (store_install_busy()) {
        return status_reply(req, "409 Conflict", "an install from the Store is on");
    }
    remove(PART);   // a part file left by an upload cut off before a reboot
    /* Room for the new file next to the loaded one (it replaces it only once complete): refused up front, with the
     * free space, rather than after writing what fits. */
    if (!fs::has_room(len)) {
        char why[96];
        snprintf(why, sizeof(why), "storage full: the policy needs %u KB, %u KB free (delete files on the robot)",
                 static_cast<unsigned>((len + fs::RESERVE_BYTES + 1023) / 1024),
                 static_cast<unsigned>(fs::free_bytes() / 1024));
        ESP_LOGW(TAG, "upload refused: %s", why);
        return status_reply(req, "507 Insufficient Storage", why);
    }
    FILE *f = fopen(PART, "wb");
    char *buf = static_cast<char *>(malloc(4096));
    if (!f || !buf) {
        if (f) fclose(f);
        free(buf);
        ESP_LOGE(TAG, "upload: cannot open %s (errno %d)", PART, errno);
        return status_reply(req, "500 Internal Server Error", "cannot write the policy file");
    }
    size_t total = 0;
    int timeouts = 0;
    const char *fail = nullptr;
    bool getup = false;   // decided from the header (the first piece holds it)
    while (total < len && !fail) {
        const size_t want = (len - total) < 4096 ? (len - total) : 4096;
        const int got = httpd_req_recv(req, buf, want);
        if (got == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 5) continue;
        if (got <= 0) { fail = "the upload was cut off"; break; }
        if (total == 0 && (got < 4 || memcmp(buf, "MPXP", 4) != 0)) { fail = "not a .mpxp policy file"; break; }
        if (total == 0) getup = mpx_policy_file_is_getup(buf, static_cast<size_t>(got));
        if (fwrite(buf, 1, static_cast<size_t>(got), f) != static_cast<size_t>(got)) {
            fail = "storage full: the policy file could not be written";
            break;
        }
        total += static_cast<size_t>(got);
    }
    /* LittleFS writes its last block at the close: a full storage can show only here */
    if (fclose(f) != 0 && !fail) fail = "storage full: the policy file could not be written";
    free(buf);
    if (fail) {
        remove(PART);
        ESP_LOGW(TAG, "upload refused after %u of %u bytes: %s", static_cast<unsigned>(total),
                 static_cast<unsigned>(len), fail);
        return status_reply(req, strncmp(fail, "storage full", 12) == 0 ? "507 Insufficient Storage"
                                                                         : "400 Bad Request", fail);
    }
    char why[96] = "";
    const char *refused = install_part_file(getup, total, why, sizeof(why));
    return status_reply(req, refused ? refused : "200 OK", refused ? why : nullptr);
}

/* ── Install from the Store: the robot downloads the policy itself ──────────────────────────────────────────
 *
 * POST /v1/policy/store_install {"skill_id":"user~slug","version":"1.0.0","sha256":"<64 hex>","size":n}
 *   -> 202 with the job's status; 409 busy, 507 no room, 400 bad request.
 * GET  /v1/policy/store_install -> {"state":"idle|downloading|verifying|installing|done|failed","received":n,
 *   "size":n,"skill_id":"...","code":"","error":""} (code on a failure: network, store, not_owned, gone,
 *   bad_file, no_room, busy, refused, install).
 *
 * A task streams GET /v1/skills/{id}/versions/{v}/artifact?robot_uuid=<this robot> from the gateway straight into
 * the part file (and SHA-256), checks the size and the digest the app took from the Store's listing, then installs
 * it as an upload would (install_part_file: self-tested, the old policy kept on a refusal). The file crosses the
 * robot's Wi-Fi once, and the app only polls: a phone that sleeps or reloads does not stop it. (Relayed through the
 * phone, it crossed three times, and a Wi-Fi stall left the download at 30 %.) */
enum StoreState { ST_IDLE, ST_DOWNLOADING, ST_VERIFYING, ST_INSTALLING, ST_DONE, ST_FAILED };
const char *const STORE_STATE[] = { "idle", "downloading", "verifying", "installing", "done", "failed" };
constexpr size_t STORE_HEAD_BYTES = 640;          // the MPXP header: what mpx_policy_file_is_getup() reads

struct StoreJob {
    StoreState state = ST_IDLE;
    size_t received = 0, size = 0;
    char skill_id[96] = "", version[32] = "", sha256[65] = "";
    char code[16] = "", error[128] = "";
    // the download (the task only)
    FILE *f = nullptr;
    mbedtls_sha256_context sha;
    uint8_t head[STORE_HEAD_BYTES];
    size_t head_n = 0;
    bool write_failed = false, too_big = false;
};
StoreJob s_job;
portMUX_TYPE s_job_mux = portMUX_INITIALIZER_UNLOCKED;

bool store_install_busy()
{
    taskENTER_CRITICAL(&s_job_mux);
    const bool busy = s_job.state == ST_DOWNLOADING || s_job.state == ST_VERIFYING || s_job.state == ST_INSTALLING;
    taskEXIT_CRITICAL(&s_job_mux);
    return busy;
}

void job_set(StoreState st, const char *code = nullptr, const char *error = nullptr)
{
    taskENTER_CRITICAL(&s_job_mux);
    s_job.state = st;
    if (code) snprintf(s_job.code, sizeof(s_job.code), "%s", code);
    if (error) snprintf(s_job.error, sizeof(s_job.error), "%s", error);
    taskEXIT_CRITICAL(&s_job_mux);
    if (st == ST_FAILED) {
        ESP_LOGW(TAG, "store install of %s failed (%s): %s", s_job.skill_id, code ? code : "", error ? error : "");
    }
}

bool job_head(void *, int, const char *, long) { return true; }

bool job_data(void *, const char *data, size_t len)
{
    StoreJob &j = s_job;
    if (j.received + len > j.size) {
        j.too_big = true;
        return false;
    }
    if (j.head_n < sizeof(j.head)) {
        const size_t k = std::min(len, sizeof(j.head) - j.head_n);
        memcpy(j.head + j.head_n, data, k);
        j.head_n += k;
    }
    if (fwrite(data, 1, len, j.f) != len) {
        j.write_failed = true;
        return false;
    }
    mbedtls_sha256_update(&j.sha, reinterpret_cast<const unsigned char *>(data), len);
    taskENTER_CRITICAL(&s_job_mux);
    j.received += len;
    taskEXIT_CRITICAL(&s_job_mux);
    return true;
}

void store_install_fail(const char *code, const char *error)
{
    remove(PART);
    job_set(ST_FAILED, code, error);
}

void store_install_task(void *)
{
    StoreJob &j = s_job;
    const char *robot = mpx_identity_robot_id();
    const std::string path = std::string("/v1/skills/") + j.skill_id + "/versions/" + j.version +
                             "/artifact?robot_uuid=" + (robot ? robot : "");
    network::GatewaySink sink{ nullptr, job_head, job_data };
    bool ok = false;
    std::string refusal;
    unsigned char digest[32];
    /* A Wi-Fi stall cuts a download off (the read timeout): it starts again, up to 3 tries, before the app hears of
     * it. A refusal from the Store, a full storage or a too-long file is final. */
    for (int attempt = 1; attempt <= 3; ++attempt) {
        if (attempt > 1) {
            ESP_LOGW(TAG, "store install of %s: download cut off at %u of %u bytes, try %d of 3", j.skill_id,
                     static_cast<unsigned>(j.received), static_cast<unsigned>(j.size), attempt);
            vTaskDelay(pdMS_TO_TICKS(2000 * (attempt - 1)));
        }
        remove(PART);
        j.f = fopen(PART, "wb");
        if (!j.f) {
            store_install_fail("no_room", "the robot cannot write the policy file (storage full?)");
            vTaskDelete(nullptr);
            return;
        }
        taskENTER_CRITICAL(&s_job_mux);
        j.received = 0;
        taskEXIT_CRITICAL(&s_job_mux);
        j.head_n = 0;
        j.write_failed = j.too_big = false;
        mbedtls_sha256_init(&j.sha);
        mbedtls_sha256_starts(&j.sha, 0);
        ok = false;
        refusal = network::gateway_request("GET", path.c_str(), "", ok, nullptr, &sink);
        if (fclose(j.f) != 0) j.write_failed = true;
        j.f = nullptr;
        mbedtls_sha256_finish(&j.sha, digest);
        mbedtls_sha256_free(&j.sha);
        const bool cut_off = !j.write_failed && !j.too_big && refusal.empty() && (!ok || j.received != j.size);
        if (!cut_off) break;
    }

    if (j.write_failed) {
        store_install_fail("no_room", "storage full: the policy could not be written (delete files on the robot)");
    } else if (j.too_big) {
        store_install_fail("bad_file", "the download is larger than the Store's listing says");
    } else if (!ok && !refusal.empty()) {
        const char *r = refusal.c_str();
        if (strstr(r, "nauthori") || strstr(r, "orbidden") || strstr(r, "assignment") || strstr(r, "not owned")) {
            store_install_fail("not_owned", "the Store won't hand this skill to the robot yet (get it first)");
        } else if (strstr(r, "ot found")) {
            store_install_fail("gone", "this version of the skill is no longer in the Store");
        } else {
            store_install_fail("store", "the Store refused the download");
        }
    } else if (!ok || j.received != j.size) {
        store_install_fail("network", "the download stopped (the robot's Wi-Fi or the Store); try again");
    } else {
        job_set(ST_VERIFYING);
        char hex[65];
        for (int i = 0; i < 32; ++i) snprintf(hex + 2 * i, 3, "%02x", digest[i]);
        if (strcmp(hex, j.sha256) != 0) {
            store_install_fail("bad_file", "the download was damaged (its SHA-256 does not match the Store's); try again");
        } else if (j.head_n < 4 || memcmp(j.head, "MPXP", 4) != 0) {
            store_install_fail("bad_file", "not an RL policy file");
        } else if (s_offline || mpx_policy_active() || bench_running()) {
            store_install_fail("busy", "a run or a test started meanwhile; stop it and install again");
        } else {
            job_set(ST_INSTALLING);
            const bool getup = mpx_policy_file_is_getup(j.head, j.head_n);
            char why[96] = "";
            const char *refused = install_part_file(getup, j.received, why, sizeof(why));
            if (refused) {
                job_set(ST_FAILED, strncmp(refused, "422", 3) == 0 ? "refused" : "install", why);
            } else {
                ESP_LOGI(TAG, "store install of %s %s done (%u bytes, %s)", j.skill_id, j.version,
                         static_cast<unsigned>(j.received), getup ? "the get-up" : "custom");
                job_set(ST_DONE);
            }
        }
    }
    vTaskDelete(nullptr);
}

bool id_ok(const char *s, size_t max, const char *extra)
{
    const size_t n = strlen(s);
    if (n == 0 || n >= max) return false;
    for (size_t i = 0; i < n; ++i) {
        const char c = s[i];
        if (!(isalnum(static_cast<unsigned char>(c)) || strchr(extra, c))) return false;
    }
    return strstr(s, "..") == nullptr;
}

esp_err_t store_install_get(httpd_req_t *req)
{
    StoreState state;
    size_t received, size;
    char id[96], code[16], error[128];
    taskENTER_CRITICAL(&s_job_mux);
    state = s_job.state;
    received = s_job.received;
    size = s_job.size;
    memcpy(id, s_job.skill_id, sizeof(id));
    memcpy(code, s_job.code, sizeof(code));
    memcpy(error, s_job.error, sizeof(error));
    taskEXIT_CRITICAL(&s_job_mux);
    cJSON *o = cJSON_CreateObject();
    if (!o) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddStringToObject(o, "state", STORE_STATE[state]);
    cJSON_AddNumberToObject(o, "received", static_cast<double>(received));
    cJSON_AddNumberToObject(o, "size", static_cast<double>(size));
    cJSON_AddStringToObject(o, "skill_id", id);
    cJSON_AddStringToObject(o, "code", code);
    cJSON_AddStringToObject(o, "error", error);
    char out[480];
    const bool printed = cJSON_PrintPreallocated(o, out, sizeof(out), false);
    cJSON_Delete(o);
    if (!printed) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "status too long");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, out);
}

esp_err_t store_install_post(httpd_req_t *req)
{
    char buf[400] = "";
    if (req->content_len <= 0 || req->content_len >= sizeof(buf)) {
        return status_reply(req, "400 Bad Request", "expected {skill_id, version, sha256, size}");
    }
    int got = 0;
    while (got < static_cast<int>(req->content_len)) {
        const int r = httpd_req_recv(req, buf + got, req->content_len - got);
        if (r <= 0) break;
        got += r;
    }
    buf[got] = 0;
    cJSON *in = cJSON_Parse(buf);
    const cJSON *id = in ? cJSON_GetObjectItem(in, "skill_id") : nullptr;
    const cJSON *ver = in ? cJSON_GetObjectItem(in, "version") : nullptr;
    const cJSON *sha = in ? cJSON_GetObjectItem(in, "sha256") : nullptr;
    const cJSON *size = in ? cJSON_GetObjectItem(in, "size") : nullptr;
    const char *bad = nullptr;
    if (!cJSON_IsString(id) || !id_ok(id->valuestring, sizeof(s_job.skill_id), "_~.-")) {
        bad = "skill_id: user~slug";
    } else if (!cJSON_IsString(ver) || !id_ok(ver->valuestring, sizeof(s_job.version), ".+-_")) {
        bad = "version: 1.0.0";
    } else if (!cJSON_IsString(sha) || strlen(sha->valuestring) != 64 ||
               strspn(sha->valuestring, "0123456789abcdef") != 64) {
        bad = "sha256: 64 lowercase hex characters";
    } else if (!cJSON_IsNumber(size) || size->valuedouble < 64 || size->valuedouble > MPX_POLICY_CUSTOM_MAX) {
        bad = "size: 64 B to 2 MB";
    }
    if (bad) {
        cJSON_Delete(in);
        return status_reply(req, "400 Bad Request", bad);
    }
    const size_t want = static_cast<size_t>(size->valuedouble);
    const char *busy = (s_offline || mpx_policy_active() || bench_running()) ? "a run or a test is on"
                     : store_install_busy() ? "an install from the Store is on" : nullptr;
    if (busy) {
        cJSON_Delete(in);
        return status_reply(req, "409 Conflict", busy);
    }
    if (!fs::has_room(want)) {
        cJSON_Delete(in);
        char why[96];
        snprintf(why, sizeof(why), "storage full: the policy needs %u KB, %u KB free (delete files on the robot)",
                 static_cast<unsigned>((want + fs::RESERVE_BYTES + 1023) / 1024),
                 static_cast<unsigned>(fs::free_bytes() / 1024));
        return status_reply(req, "507 Insufficient Storage", why);
    }
    taskENTER_CRITICAL(&s_job_mux);
    s_job.state = ST_DOWNLOADING;
    s_job.received = 0;
    s_job.size = want;
    s_job.head_n = 0;
    s_job.write_failed = s_job.too_big = false;
    s_job.code[0] = s_job.error[0] = '\0';
    snprintf(s_job.skill_id, sizeof(s_job.skill_id), "%s", id->valuestring);
    snprintf(s_job.version, sizeof(s_job.version), "%s", ver->valuestring);
    snprintf(s_job.sha256, sizeof(s_job.sha256), "%s", sha->valuestring);
    taskEXIT_CRITICAL(&s_job_mux);
    cJSON_Delete(in);
    /* Internal-RAM stack: the task writes flash (a PSRAM stack is unreadable while the cache is off), and the
     * install loads and self-tests the network as the upload handler does on the HTTP server's 8 KB stack. */
    if (xTaskCreatePinnedToCore(store_install_task, "rl_store", 8192, nullptr, 4, nullptr, 1) != pdPASS) {
        job_set(ST_FAILED, "install", "out of memory for the install task");
        return status_reply(req, "503 Service Unavailable", "out of memory for the install task; try again");
    }
    ESP_LOGI(TAG, "store install of %s %s started (%u bytes); PSRAM free %u KB, largest block %u KB", s_job.skill_id,
             s_job.version, static_cast<unsigned>(want),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
    httpd_resp_set_status(req, "202 Accepted");
    return store_install_get(req);
}

}  // namespace

int network::register_policy_routes(httpd_handle_t server,
                                    bool (*reg)(httpd_handle_t, const httpd_uri_t *, const char *))
{
    const struct { const char *uri; httpd_method_t method; const char *name;
                   esp_err_t (*handler)(httpd_req_t *); } table[] = {
        { "/v1/policy",     HTTP_GET,  "GET",  policy_get_handler  },
        { "/v1/policy",     HTTP_POST, "POST", policy_post_handler },
        { "/v1/policy/log", HTTP_GET,  "GET",  policy_log_handler  },
        { "/v1/policy/bench", HTTP_GET, "GET", policy_bench_handler },
        { "/v1/policy/getup_log", HTTP_GET, "GET", policy_getup_log_handler },
        { "/v1/policy/upload", HTTP_POST, "POST", policy_upload_handler },
        { "/v1/policy/store_install", HTTP_POST, "POST", store_install_post },
        { "/v1/policy/store_install", HTTP_GET, "GET", store_install_get },
    };
    int ok = 0;
    for (const auto &t : table) {
        httpd_uri_t h = {};
        h.uri = t.uri;
        h.method = t.method;
        h.handler = t.handler;
        if (reg(server, &h, t.name)) {
            ESP_LOGI(TAG, "  API: %s %s", t.name, t.uri);
            ok++;
        }
    }
    return ok;
}

#else /* !CONFIG_APP_POLICY_ENABLE */

int network::register_policy_routes(httpd_handle_t,
                                    bool (*)(httpd_handle_t, const httpd_uri_t *, const char *))
{
    ESP_LOGI(TAG, "RL policy compiled out; /v1/policy not registered");
    return 0;
}

#endif /* CONFIG_APP_POLICY_ENABLE */
