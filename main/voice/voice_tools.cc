/*
 * SPDX-FileCopyrightText: 2026 MangDang
 * SPDX-License-Identifier: Apache-2.0
 *
 * See voice_tools.h. Wire format and paging follow mpv2-claw's mpx_mcp_ws.c.
 * The tools themselves (bodies, descriptions, schemas) are in
 * main/agent/robot_tools.cc since Phase 5, shared with the on-device agent.
 */

#include "voice_tools.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "sdkconfig.h"

#include "agent/intent_cache.h"
#include "agent/robot_tools.h"
#include "mpx_voice_link.h"
#include "network/chat_ws.h"
#include "network/http_server.h"

static const char *TAG = "voice_tools";

namespace {

using robot_tools::Reply;
using robot_tools::Tool;

/* MCP activity belongs in the live voice transcript, not in local history.
 * The PWA keeps these events in memory and drops them on reload. */
void broadcast_tool_activity(const char *phase, const char *name,
                             const cJSON *arguments, const Reply *reply)
{
    cJSON *root = cJSON_CreateObject();
    if (!root) return;
    cJSON_AddStringToObject(root, "type", "voice_tool");
    cJSON_AddStringToObject(root, "phase", phase);
    cJSON_AddStringToObject(root, "name", name);
    if (arguments) cJSON_AddItemToObject(root, "arguments", cJSON_Duplicate(arguments, true));
    if (reply) {
        cJSON_AddStringToObject(root, "text", reply->text.c_str());
        cJSON_AddBoolToObject(root, "isError", reply->error);
    }
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (json) {
        network::broadcast_voice_to_pwa(json);
        cJSON_free(json);
    }
}

/* Smaller than xiaozhi's own 8000 -- see mpx_mcp_ws.c: a tools/list page is
 * the largest message this device sends, on a freshly opened TLS socket. */
constexpr size_t kListPageBytes = 4000;
constexpr int    kInboxDepth    = 8;
constexpr int    kTaskStack     = 8192;    /* PSRAM: NVS writes are safe from it with XIP on */
constexpr int    kTaskPrio      = 4;
constexpr const char *kProtocolVersion = "2024-11-05";

const char *str(const cJSON *obj, const char *key);

/* The MCP gateway does not expose the transcript to the device. Correlate a
 * confirmed discovery with its exact next execution so the same cache used
 * by the on-device brain can still learn remote voice usage. */
std::string s_discovery_phrase;
std::string s_discovery_tool;
cJSON *s_discovery_args = nullptr;
std::string s_running_alias_phrase;
std::string s_running_alias_tool;
std::string s_running_alias_skill;
cJSON *s_running_alias_args = nullptr;
SemaphoreHandle_t s_learning_lock = xSemaphoreCreateMutex();
struct LearningLock {
    bool held = s_learning_lock && xSemaphoreTake(s_learning_lock, portMAX_DELAY) == pdTRUE;
    ~LearningLock() { if (held) xSemaphoreGive(s_learning_lock); }
};

void clear_discovery()
{
    LearningLock lock;
    s_discovery_phrase.clear();
    s_discovery_tool.clear();
    cJSON_Delete(s_discovery_args);
    s_discovery_args = nullptr;
}

void note_discovery(const cJSON *arguments, const Reply &reply)
{
    clear_discovery();
    cJSON *result = cJSON_Parse(reply.text.c_str());
    if (!result || !cJSON_IsTrue(cJSON_GetObjectItem(result, "available"))) {
        cJSON_Delete(result);
        return;
    }
    const cJSON *match = nullptr;
    cJSON_ArrayForEach(match, cJSON_GetObjectItem(result, "matches")) {
        if (cJSON_IsTrue(cJSON_GetObjectItem(match, "selected"))) break;
    }
    const cJSON *invoke = match ? cJSON_GetObjectItem(match, "invoke") : nullptr;
    const char *tool = str(invoke, "tool");
    const char *query = str(arguments, "query");
    if (query && invoke && tool &&
        (std::strcmp(tool, "robot_move") == 0 || std::strcmp(tool, "mpx_run_skill") == 0)) {
        LearningLock lock;
        s_discovery_args = cJSON_Duplicate(invoke, true);
        cJSON_DeleteItemFromObject(s_discovery_args, "tool");
        s_discovery_phrase = query;
        s_discovery_tool = tool;
    }
    cJSON_Delete(result);
}

void learn_discovery(const Tool &tool, const cJSON *arguments, const Reply &reply)
{
    cJSON *result = cJSON_Parse(reply.text.c_str());
    const bool ok = cJSON_IsTrue(cJSON_GetObjectItem(result, "ok"));
    const bool asynchronous = ok && cJSON_IsFalse(cJSON_GetObjectItem(result, "finished"));
    const char *status = str(result, "status");
    const char *resolved_skill = str(result, "skill");
    std::string immediate_phrase;
    cJSON *immediate_args = nullptr;
    {
        LearningLock lock;
        if (s_discovery_phrase.empty()) {
            cJSON_Delete(result);
            return;
        }
        const bool expected = std::strcmp(tool.name, s_discovery_tool.c_str()) == 0 &&
                              cJSON_Compare(s_discovery_args, arguments, true);
        if (expected && asynchronous && status && std::strcmp(status, "running") == 0 &&
            resolved_skill) {
            cJSON_Delete(s_running_alias_args);
            s_running_alias_args = cJSON_Duplicate(arguments, true);
            s_running_alias_phrase = s_discovery_phrase;
            s_running_alias_tool = tool.name;
            s_running_alias_skill = resolved_skill;
        } else if (expected && !asynchronous) {
            immediate_phrase = s_discovery_phrase;
            immediate_args = cJSON_Duplicate(arguments, true);
        }
        s_discovery_phrase.clear();
        s_discovery_tool.clear();
        cJSON_Delete(s_discovery_args);
        s_discovery_args = nullptr;
    }
    cJSON_Delete(result);
    /* Filesystem learning never runs while the cross-task state lock is held. */
    if (!immediate_phrase.empty()) {
        intent_cache::learn_direct(immediate_phrase.c_str(), tool.name, immediate_args,
                                   reply.text.c_str());
    }
    cJSON_Delete(immediate_args);
}

const char *str(const cJSON *obj, const char *key)
{
    const cJSON *v = obj ? cJSON_GetObjectItem(obj, key) : nullptr;
    return (cJSON_IsString(v) && v->valuestring[0]) ? v->valuestring : nullptr;
}

std::string print_and_free(cJSON *obj)
{
    char *s = cJSON_PrintUnformatted(obj);
    std::string out = s ? s : "{}";
    cJSON_free(s);
    cJSON_Delete(obj);
    return out;
}

/* ── JSON-RPC ────────────────────────────────────────────────────────── */

cJSON *rpc_reply(const cJSON *id)
{
    cJSON *resp = cJSON_CreateObject();
    cJSON_AddStringToObject(resp, "jsonrpc", "2.0");
    if (id) {
        cJSON_AddItemToObject(resp, "id", cJSON_Duplicate(id, true));
    } else {
        cJSON_AddNullToObject(resp, "id");
    }
    return resp;
}

cJSON *rpc_error(const cJSON *id, int code, const char *message)
{
    cJSON *resp = rpc_reply(id);
    cJSON *err = cJSON_AddObjectToObject(resp, "error");
    cJSON_AddNumberToObject(err, "code", code);
    cJSON_AddStringToObject(err, "message", message);
    return resp;
}

cJSON *handle_initialize(const cJSON *id, const cJSON *params)
{
    /* Echo the client's protocol version when it gives one -- the reference
     * engine does, and a mismatch here is what makes some servers drop the
     * MCP session silently. */
    const char *proto = str(params, "protocolVersion");
    const esp_app_desc_t *app = esp_app_get_description();
    cJSON *resp = rpc_reply(id);
    cJSON *result = cJSON_AddObjectToObject(resp, "result");
    cJSON_AddStringToObject(result, "protocolVersion", proto ? proto : kProtocolVersion);
    cJSON *caps = cJSON_AddObjectToObject(result, "capabilities");
    cJSON_AddObjectToObject(caps, "tools");
    cJSON *info = cJSON_AddObjectToObject(result, "serverInfo");
    cJSON_AddStringToObject(info, "name", "mpx-dog");
    cJSON_AddStringToObject(info, "version", app ? app->version : "0");
    return resp;
}

cJSON *handle_tools_list(const cJSON *id, const cJSON *params)
{
    const char *start = str(params, "cursor");
    if (start && std::strncmp(start, "self.", 5) == 0) start += 5;

    cJSON *resp = rpc_reply(id);
    cJSON *result = cJSON_AddObjectToObject(resp, "result");
    cJSON *tools = cJSON_AddArrayToObject(result, "tools");

    size_t count = 0;
    const Tool *table = robot_tools::all(&count);
    size_t bytes = 0;
    bool started = (start == nullptr);
    for (size_t k = 0; k < count; k++) {
        const Tool &t = table[k];
        if (!started) {
            started = std::strcmp(t.name, start) == 0;
            if (!started) continue;
        }
        cJSON *tool = robot_tools::descriptor(t, true);
        char *one = cJSON_PrintUnformatted(tool);
        const size_t len = one ? std::strlen(one) + 1 : 0;
        cJSON_free(one);
        /* Always at least one tool per page, or a giant schema would stall
         * the server's walk forever on the same cursor. */
        if (bytes > 0 && bytes + len > kListPageBytes) {
            cJSON_Delete(tool);
            cJSON_AddStringToObject(result, "nextCursor", t.name);
            break;
        }
        cJSON_AddItemToArray(tools, tool);
        bytes += len;
    }
    ESP_LOGI(TAG, "tools/list: %d tool(s)%s%s", cJSON_GetArraySize(tools),
             start ? " from " : "", start ? start : "");
    return resp;
}

cJSON *handle_tools_call(const cJSON *id, const cJSON *params)
{
    const char *name = str(params, "name");
    if (!name) return rpc_error(id, -32602, "params.name is required");
    const Tool *tool = robot_tools::find(name);
    if (!tool) return rpc_error(id, -32602, "unknown tool");

    const cJSON *arguments = params ? cJSON_GetObjectItem(params, "arguments") : nullptr;
    ESP_LOGI(TAG, "tools/call %s", tool->name);
    broadcast_tool_activity("start", tool->name, arguments, nullptr);
    const Reply r = robot_tools::run(*tool, arguments);
    if (std::strcmp(tool->name, "robot_discover_motion") == 0) {
        note_discovery(arguments, r);
    } else if (std::strcmp(tool->name, "robot_move") == 0 ||
               std::strcmp(tool->name, "mpx_run_skill") == 0) {
        learn_discovery(*tool, arguments, r);
    } else {
        /* Discovery must be followed immediately by its exact execution. */
        clear_discovery();
    }
    broadcast_tool_activity("finish", tool->name, nullptr, &r);

    cJSON *resp = rpc_reply(id);
    cJSON *result = cJSON_AddObjectToObject(resp, "result");
    cJSON *content = cJSON_AddArrayToObject(result, "content");
    cJSON *text = cJSON_CreateObject();
    cJSON_AddStringToObject(text, "type", "text");
    cJSON_AddStringToObject(text, "text", r.text.c_str());
    cJSON_AddItemToArray(content, text);
    cJSON_AddBoolToObject(result, "isError", r.error);
    return resp;
}

/* One JSON-RPC message in, the reply (heap, caller frees) or nullptr out --
 * nullptr for notifications, which get no answer. */
char *dispatch(const char *msg)
{
    cJSON *root = cJSON_Parse(msg);
    if (!root) {
        ESP_LOGW(TAG, "unparseable JSON-RPC (%u bytes)", (unsigned)std::strlen(msg));
        return nullptr;
    }
    const cJSON *method = cJSON_GetObjectItem(root, "method");
    const cJSON *id = cJSON_GetObjectItem(root, "id");
    const cJSON *params = cJSON_GetObjectItem(root, "params");
    cJSON *resp = nullptr;

    if (!cJSON_IsString(method)) {
        /* A response to something we sent? We send nothing, so: ignore. */
        if (!id) resp = rpc_error(nullptr, -32600, "invalid request");
    } else if (std::strncmp(method->valuestring, "notifications/", 14) == 0) {
        resp = nullptr;
    } else if (std::strcmp(method->valuestring, "initialize") == 0) {
        resp = handle_initialize(id, params);
    } else if (std::strcmp(method->valuestring, "ping") == 0) {
        resp = rpc_reply(id);
        cJSON_AddObjectToObject(resp, "result");
    } else if (std::strcmp(method->valuestring, "tools/list") == 0) {
        resp = handle_tools_list(id, params);
    } else if (std::strcmp(method->valuestring, "tools/call") == 0) {
        resp = handle_tools_call(id, params);
    } else {
        ESP_LOGW(TAG, "method not supported: %s", method->valuestring);
        resp = rpc_error(id, -32601, "method not found");
    }
    cJSON_Delete(root);

    char *out = resp ? cJSON_PrintUnformatted(resp) : nullptr;
    cJSON_Delete(resp);
    return out;
}

esp_err_t send_envelope(const char *jsonrpc)
{
    const char *sid = mpx_voice_session_id();
    const size_t need = std::strlen(jsonrpc) + (sid ? std::strlen(sid) : 0) + 48;
    char *buf = (char *)malloc(need);
    if (!buf) return ESP_ERR_NO_MEM;
    std::snprintf(buf, need, "{\"session_id\":\"%s\",\"type\":\"mcp\",\"payload\":%s}",
                  sid ? sid : "", jsonrpc);
    const esp_err_t err = mpx_voice_send_json(buf);
    free(buf);
    return err;
}

/* ── the task ────────────────────────────────────────────────────────── */

QueueHandle_t s_inbox;

void tools_task(void *)
{
    for (;;) {
        char *msg = nullptr;
        if (xQueueReceive(s_inbox, &msg, portMAX_DELAY) != pdTRUE || !msg) continue;
        char *reply = dispatch(msg);
        if (reply) {
            if (send_envelope(reply) != ESP_OK) {
                ESP_LOGW(TAG, "could not send MCP reply -- socket down?");
            }
            cJSON_free(reply);
        }
        free(msg);
    }
}

/* mpx_voice_link's sink: runs on the websocket task, so only queue. The
 * string is ours to free -- by the task, or here if the queue is full. */
void mcp_incoming(const char *jsonrpc_owned)
{
    if (!jsonrpc_owned) return;
    if (!s_inbox || xQueueSend(s_inbox, &jsonrpc_owned, 0) != pdTRUE) {
        ESP_LOGW(TAG, "MCP inbox full -- dropping message");
        free((void *)jsonrpc_owned);
    }
}

}  // namespace

namespace voice_tools {

esp_err_t start()
{
    if (s_inbox) return ESP_OK;
    s_inbox = xQueueCreate(kInboxDepth, sizeof(char *));
    if (!s_inbox) return ESP_ERR_NO_MEM;
    if (xTaskCreateWithCaps(tools_task, "voice_tools", kTaskStack, nullptr, kTaskPrio, nullptr,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        vQueueDelete(s_inbox);
        s_inbox = nullptr;
        return ESP_ERR_NO_MEM;
    }
    mpx_voice_set_mcp_sink(mcp_incoming);
    size_t count = 0;
    (void)robot_tools::all(&count);
    ESP_LOGI(TAG, "%u tools offered to the voice server", (unsigned)count);
    return ESP_OK;
}

std::string list_json()
{
    cJSON *arr = cJSON_CreateArray();
    size_t count = 0;
    const Tool *table = robot_tools::all(&count);
    for (size_t k = 0; k < count; k++) {
        cJSON_AddItemToArray(arr, robot_tools::descriptor(table[k], true));
    }
    return print_and_free(arr);
}

void notify_skill_result(const char *skill, int result_code)
{
    if (!skill || !skill[0]) return;
    const bool stopped = network::skill_stop_requested();
    std::string learned_phrase;
    std::string learned_tool;
    cJSON *learned_args = nullptr;
    {
        LearningLock lock;
        if (s_running_alias_skill == skill) {
            learned_phrase = std::move(s_running_alias_phrase);
            learned_tool = std::move(s_running_alias_tool);
            learned_args = s_running_alias_args;
            s_running_alias_args = nullptr;
            s_running_alias_skill.clear();
            s_running_alias_phrase.clear();
            s_running_alias_tool.clear();
        }
    }
    if (!learned_phrase.empty()) {
        if (result_code == 0 && !stopped) {
            intent_cache::learn_direct(learned_phrase.c_str(), learned_tool.c_str(),
                                       learned_args,
                                       "{\"ok\":true,\"status\":\"succeeded\",\"finished\":true}");
        }
        cJSON_Delete(learned_args);
    }
    /* Cancellation is an expected terminal state, not a failure to announce. */
    if (result_code == 0 || stopped) return;
    const std::string text = result_code == 2
        ? std::string("The ") + skill + " skill could not start."
        : std::string("The ") + skill + " skill stopped with an error.";

    cJSON *live = cJSON_CreateObject();
    if (live) {
        cJSON_AddStringToObject(live, "type", "voice_live");
        cJSON_AddStringToObject(live, "role", "assistant");
        cJSON_AddStringToObject(live, "text", text.c_str());
        char *json = cJSON_PrintUnformatted(live);
        if (json) {
            network::broadcast_voice_to_pwa(json);
            cJSON_free(json);
        }
        cJSON_Delete(live);
    }

    /* MCP notification for the server-owned model loop. It must turn this
     * into a short user-facing correction; firmware cannot force remote TTS. */
    cJSON *notice = cJSON_CreateObject();
    if (!notice) return;
    cJSON_AddStringToObject(notice, "jsonrpc", "2.0");
    cJSON_AddStringToObject(notice, "method", "notifications/robot/skill_finished");
    cJSON *params = cJSON_AddObjectToObject(notice, "params");
    cJSON_AddStringToObject(params, "skill", skill);
    cJSON_AddStringToObject(params, "status", "failed");
    cJSON_AddNumberToObject(params, "result_code", result_code);
    cJSON_AddBoolToObject(params, "requires_user_response", true);
    cJSON_AddStringToObject(params, "user_response", text.c_str());
    char *json = cJSON_PrintUnformatted(notice);
    if (json) {
        const esp_err_t err = send_envelope(json);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "skill failure notification failed: %s", esp_err_to_name(err));
        }
        cJSON_free(json);
    }
    cJSON_Delete(notice);
}

std::string call(const char *name, const char *arguments_json, bool *is_error)
{
    const Reply r = robot_tools::call(name, arguments_json);
    if (is_error) *is_error = r.error;
    return r.text;
}

}  // namespace voice_tools
