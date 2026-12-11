/*
 * SPDX-FileCopyrightText: 2026 MangDang
 * SPDX-License-Identifier: Apache-2.0
 *
 * See robot_tools.h. These bodies were voice_tools.cc's until Phase 5 made
 * the on-device agent a second caller.
 */

#include "agent/robot_tools.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <optional>
#include <vector>

#include "esp_log.h"
#include "sdkconfig.h"

#include "mpx_robot.h"
#include "robot/battery.h"
#include "agent/intent_cache.h"
#include "network/http_server.h"
#include "wasm/registry.h"
#include "wasm/wasm_sandbox.h"

#if CONFIG_APP_DISPLAY_ENABLE
#include "cap_display.h"
#endif
#if CONFIG_APP_VOICE_ENABLE
#include "cap_music.h"
#include "voice/voice_glue.h"
#include "audio/mpx_audio.h"
#endif

namespace robot_tools {

namespace {

constexpr float kMaxRollDeg  = 25.0f;
constexpr float kMaxPitchDeg = 20.0f;
constexpr float kMaxYawDeg   = 30.0f;
constexpr int   kDefaultDriveMs = 3000;
constexpr int   kMaxDriveMs     = 10000;

constexpr const char *kGroupRobot   = "cap_robot";
constexpr const char *kGroupDisplay = "cap_display";
constexpr const char *kGroupSkill   = "cap_mpx_skill";
constexpr const char *kGroupMusic   = "cap_music";

/* ── helpers ─────────────────────────────────────────────────────────── */

float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

float num(const cJSON *obj, const char *key, float dflt)
{
    const cJSON *v = obj ? cJSON_GetObjectItem(obj, key) : nullptr;
    return cJSON_IsNumber(v) ? (float)v->valuedouble : dflt;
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

std::string fail(const char *error)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", false);
    cJSON_AddStringToObject(o, "error", error);
    return print_and_free(o);
}

Reply pi_refuses()
{
    Reply r;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", false);
    cJSON_AddStringToObject(o, "error", "pi_in_control");
    cJSON_AddStringToObject(o, "detail",
        "The Raspberry Pi (ROS) is controlling the robot right now, so it cannot "
        "move on request. It goes back to normal when the Pi releases control.");
    r.text = print_and_free(o);
    return r;
}

Reply not_ready()
{
    return { "Error: the robot did not initialise. The servo driver boards may be "
             "unpowered or unplugged.", true };
}

/* ── robot ───────────────────────────────────────────────────────────── */

void add_skill_invoke(cJSON *object, const skills::Entry &e);

bool is_builtin_movement(const std::string &movement)
{
    for (int k = 0; k < mpx_robot_gait_name_count(); k++) {
        const char *name = mpx_robot_gait_name_at(k);
        if (name && movement == name) return true;
    }
    return false;
}

void add_available_movements(cJSON *array)
{
    for (int k = 0; k < mpx_robot_gait_name_count(); k++) {
        if (const char *name = mpx_robot_gait_name_at(k)) {
            if (std::strcmp(name, "none") != 0) {
                cJSON_AddItemToArray(array, cJSON_CreateString(name));
            }
        }
    }
    for (const skills::Entry &e : skills::all()) {
        if (!e.valid || e.provides_gait.empty() || is_builtin_movement(e.provides_gait)) {
            continue;
        }
        const std::optional<skills::Entry> unique = skills::by_gait(e.provides_gait.c_str());
        if (unique && unique->file == e.file) {
            cJSON_AddItemToArray(array, cJSON_CreateString(e.provides_gait.c_str()));
        }
    }
}

std::string motion_search_text(const std::string &text)
{
    std::string out;
    out.reserve(text.size() + 1);
    bool space = true;
    for (unsigned char c : text) {
        /* Preserve UTF-8 bytes; only ASCII case folding is needed for the
         * built-in names and manifests remain searchable in any language. */
        if (c >= 0x80 || std::isalnum(c)) {
            if (space && !out.empty()) out += ' ';
            out += static_cast<char>(c < 0x80 ? std::tolower(c) : c);
            space = false;
        } else {
            space = true;
        }
    }
    return out;
}

std::vector<std::string> motion_words(const std::string &text)
{
    std::vector<std::string> words;
    const std::string normalized = motion_search_text(text);
    size_t start = 0;
    while (start < normalized.size()) {
        const size_t end = normalized.find(' ', start);
        const std::string word = normalized.substr(
            start, end == std::string::npos ? end : end - start);
        if (!word.empty()) words.push_back(word);
        if (end == std::string::npos) break;
        start = end + 1;
    }
    return words;
}

bool motion_word_in(const std::vector<std::string> &words, const char *word)
{
    return std::find(words.begin(), words.end(), word) != words.end();
}

bool motion_query_ignored(const std::string &word)
{
    static constexpr const char *kIgnored[] = {
        "a", "an", "can", "could", "do", "does", "for", "go", "i",
        "just", "make", "me", "now", "please", "pupper", "robot", "the",
        "to", "want", "would", "you", "your",
    };
    return std::find(std::begin(kIgnored), std::end(kIgnored), word) != std::end(kIgnored);
}

struct MotionMatch {
    int score = 0;
    const char *kind = "related";
};

/* Only exact structured metadata confirms an action. Descriptions and token
 * overlap are discovery hints, never authority to move the robot. */
MotionMatch motion_match(const std::string &query, const std::vector<std::string> &names,
                         const std::vector<std::string> &keywords,
                         const std::string &description)
{
    MotionMatch best;
    const std::vector<std::string> query_words = motion_words(query);
    auto consider = [&](const std::string &field, const char *kind, int exact_score) {
        const std::string normalized = motion_search_text(field);
        if (normalized.empty()) return;
        MotionMatch match;
        if (normalized == query) {
            match = { exact_score, kind };
        } else {
            int overlap = 0;
            const std::vector<std::string> field_words = motion_words(normalized);
            for (const std::string &word : query_words) {
                if (motion_word_in(field_words, word.c_str())) overlap++;
            }
            /* Keep every related result below the confirmation threshold. */
            if (overlap > 0) match = { std::min(40, 5 + overlap * 5), "related" };
        }
        if (match.score > best.score) best = match;
    };
    for (const std::string &name : names) consider(name, "name", 100);
    for (const std::string &keyword : keywords) consider(keyword, "keyword", 90);
    consider(description, "related", 40);
    return best;
}

std::vector<std::string> builtin_motion_names(const char *name)
{
    std::vector<std::string> names = { name };
    struct Aliases { const char *name; const char *aliases[4]; };
    static constexpr Aliases kAliases[] = {
        { "stanford", { "walk", "walking", "trot", nullptr } },
        { "advance", { "forward", "walk forward", "go forward", nullptr } },
        { "back", { "backward", "walk backward", "go back", nullptr } },
        { "left", { "strafe left", nullptr, nullptr, nullptr } },
        { "right", { "strafe right", nullptr, nullptr, nullptr } },
        { "none", { "stop", "halt", "stop moving", "stop walking" } },
        { "init", { "stand", "stand up", "neutral pose", nullptr } },
        { "step", { "march", "march in place", nullptr, nullptr } },
    };
    for (const Aliases &entry : kAliases) {
        if (std::strcmp(name, entry.name) != 0) continue;
        for (const char *alias : entry.aliases) {
            if (alias) names.emplace_back(alias);
        }
        break;
    }
    return names;
}

Reply robot_discover_motion(const cJSON *args)
{
    const char *requested = str(args, "query");
    if (!requested) return { "Error: 'query' is required; pass the requested motion or posture.", true };
    const std::vector<std::string> raw_words = motion_words(requested);
    const bool negated = motion_word_in(raw_words, "not") || motion_word_in(raw_words, "no") ||
        motion_word_in(raw_words, "never") || motion_word_in(raw_words, "dont") ||
        motion_word_in(raw_words, "don");
    const bool compound = motion_word_in(raw_words, "and") || motion_word_in(raw_words, "then") ||
        motion_word_in(raw_words, "plus") || motion_word_in(raw_words, "or");
    if (negated || compound || strlen(requested) > 120) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddBoolToObject(o, "ok", true);
        cJSON_AddBoolToObject(o, "available", false);
        cJSON_AddStringToObject(o, "status", "invalid_request");
        cJSON_AddStringToObject(o, "next",
            negated
                ? "This is a negated request. Do not execute or discover a substitute motion."
                : compound
                    ? "The request contains multiple or alternative motions. Ask the user to choose one motion before discovery."
                    : "The query is too long. Pass one short motion name or posture.");
        return { print_and_free(o), false };
    }
    std::vector<std::string> query_words;
    for (const std::string &word : raw_words) {
        if (!motion_query_ignored(word) && !motion_word_in(query_words, word.c_str())) {
            query_words.push_back(word);
        }
    }
    std::string query;
    for (const std::string &word : query_words) {
        if (!query.empty()) query += ' ';
        query += word;
    }
    if (query.empty()) return { "Error: 'query' must contain a motion name or description.", true };

    struct Result {
        int score;
        cJSON *json;
    };
    std::vector<Result> results;
    for (int k = 0; k < mpx_robot_gait_name_count(); k++) {
        const char *name = mpx_robot_gait_name_at(k);
        if (!name) continue;
        const MotionMatch match = motion_match(query, builtin_motion_names(name), {}, "");
        if (match.score == 0) continue;
        cJSON *item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "source", "built_in");
        cJSON_AddStringToObject(item, "name", name);
        cJSON_AddStringToObject(item, "match", match.kind);
        cJSON *invoke = cJSON_AddObjectToObject(item, "invoke");
        cJSON_AddStringToObject(invoke, "tool", "robot_move");
        cJSON_AddStringToObject(invoke, "movement", name);
        results.push_back({ match.score, item });
    }
    for (const skills::Entry &e : skills::all()) {
        if (!e.valid) continue;
        std::vector<std::string> names = { e.slug, e.title };
        if (!e.provides_gait.empty()) names.push_back(e.provides_gait);
        const MotionMatch match = motion_match(query, names, e.keywords, e.description);
        if (match.score == 0) continue;
        cJSON *item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "source", "skill");
        cJSON_AddStringToObject(item, "id", e.slug.c_str());
        cJSON_AddStringToObject(item, "file", e.file.c_str());
        cJSON_AddStringToObject(item, "title", e.title.c_str());
        if (!e.description.empty()) cJSON_AddStringToObject(item, "description", e.description.c_str());
        cJSON_AddStringToObject(item, "match", match.kind);
        add_skill_invoke(item, e);
        results.push_back({ match.score, item });
    }
    std::stable_sort(results.begin(), results.end(), [](const Result &a, const Result &b) {
        return a.score > b.score;
    });

    int best_confirmed_score = 0;
    int builtin_count = 0;
    int skill_count = 0;
    Result *selected = nullptr;
    for (Result &result : results) {
        const char *kind = cJSON_GetStringValue(cJSON_GetObjectItem(result.json, "match"));
        if (!kind || std::strcmp(kind, "related") == 0) continue;
        if (best_confirmed_score == 0) best_confirmed_score = result.score;
        if (result.score != best_confirmed_score) continue;
        const char *source = cJSON_GetStringValue(cJSON_GetObjectItem(result.json, "source"));
        if (source && std::strcmp(source, "built_in") == 0) {
            builtin_count++;
            selected = &result;
        }
    }
    /* Built-ins take precedence over same-scoring skill metadata. */
    if (builtin_count == 0) {
        for (Result &result : results) {
            const char *kind = cJSON_GetStringValue(cJSON_GetObjectItem(result.json, "match"));
            if (!kind || std::strcmp(kind, "related") == 0 ||
                result.score != best_confirmed_score) continue;
            skill_count++;
            selected = &result;
        }
    }
    const bool available = selected &&
        (builtin_count == 1 || (builtin_count == 0 && skill_count == 1));
    const bool ambiguous = builtin_count > 1 || (builtin_count == 0 && skill_count > 1);

    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddStringToObject(o, "query", requested);
    cJSON_AddStringToObject(o, "normalized_query", query.c_str());
    cJSON_AddStringToObject(o, "status", available ? "confirmed" :
        ambiguous ? "ambiguous" : results.empty() ? "unavailable" : "related_only");
    cJSON_AddBoolToObject(o, "available", available);
    cJSON *matches = cJSON_AddArrayToObject(o, "matches");
    const size_t count = std::min<size_t>(results.size(), 5);
    for (size_t i = 0; i < count; i++) {
        if (available && results[i].json == selected->json) {
            cJSON_AddBoolToObject(results[i].json, "selected", true);
        }
        cJSON_AddItemToArray(matches, results[i].json);
    }
    for (size_t i = count; i < results.size(); i++) cJSON_Delete(results[i].json);
    cJSON_AddStringToObject(o, "next", available
        ? "Execute only the selected match's invoke object exactly. Do not also change gait configuration."
        : ambiguous
            ? "Multiple motions match equally. Ask the user to choose; do not execute any match."
            : !results.empty()
                ? "No exact action is confirmed. Describe a related match only as an option, never as the requested action; do not execute it without explicit user confirmation."
                : "Tell the user the requested motion is unavailable. Do not perform or suggest a different motion unless the user explicitly asks for alternatives. Never imitate a named motion with robot_set_config or robot_pose.");
    return { print_and_free(o), false };
}

Reply drive_reply(float f, float s, float t, int duration)
{
    mpx_robot_drive_for(f, s, t, (uint32_t)duration);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON *d = cJSON_AddObjectToObject(o, "driving");
    cJSON_AddNumberToObject(d, "forward", f);
    cJSON_AddNumberToObject(d, "strafe", s);
    cJSON_AddNumberToObject(d, "turn", t);
    if (duration > 0) {
        cJSON_AddNumberToObject(o, "stops_after_ms", duration);
        cJSON_AddStringToObject(o, "after", "none");
    }
    return { print_and_free(o), false };
}

Reply robot_move(const cJSON *args)
{
    if (!mpx_robot_ready()) return not_ready();
    if (mpx_robot_pi_in_control()) return pi_refuses();

    /* An agent call is a complete task, not a joystick being held down. Give
     * plain "go forward" a bounded default so it cannot mark time forever.
     * An explicit zero still requests a sustained move until the next call. */
    int duration = (int)num(args, "duration_ms", (float)kDefaultDriveMs);
    if (duration < 0) duration = 0;
    if (duration > kMaxDriveMs) duration = kMaxDriveMs;

    if (const char *movement = str(args, "movement")) {
        /* Keep voice turns on the smooth trot even if a model ignores the
         * schema and still sends one of the legacy named turn gaits. */
        if (std::strcmp(movement, "turnL") == 0) {
            return drive_reply(0.0f, 0.0f, 0.5f, duration);
        }
        if (std::strcmp(movement, "turnR") == 0) {
            return drive_reply(0.0f, 0.0f, -0.5f, duration);
        }
        /* Built-ins first, then a skill that provides the name (mpv2's
         * movement layer did the same: a downloaded skill must not shadow
         * "advance"). */
        /* A backflip on a battery fuller than CONFIG_APP_BACKFLIP_MAX_MV is refused: say why. */
        if (std::strncmp(movement, "backflip", 8) == 0) {
            char why[128];
            if (mpx_battery_backflip_refusal(why, sizeof(why), true)) {
                return { std::string("Refused: ") + why + ". Tell the user; it is a safety rule, not a fault.", false };
            }
        }
        const bool continuous = mpx_robot_gait_is_continuous(movement);
        if (mpx_robot_gait_by_name_for(movement, (uint32_t)duration) == ESP_OK) {
            cJSON *o = cJSON_CreateObject();
            cJSON_AddBoolToObject(o, "ok", true);
            cJSON_AddStringToObject(o, "movement", movement);
            if (duration > 0 && continuous) {
                cJSON_AddNumberToObject(o, "stops_after_ms", duration);
                cJSON_AddStringToObject(o, "after", "none");
            }
            return { print_and_free(o), false };
        }
        /* A skill owns the robot until it exits; cancel the previous agent
         * move before handing over, including a skill that drives servos
         * directly instead of selecting a different gait. */
        mpx_robot_cancel_timed_move();
        std::string slug;
        const char *why = network::skill_start_for_movement(movement, &slug);
        cJSON *o = cJSON_CreateObject();
        cJSON_AddBoolToObject(o, "ok", why == nullptr);
        cJSON_AddStringToObject(o, "movement", movement);
        if (why) {
            cJSON_AddStringToObject(o, "error", why);
            if (std::strcmp(why, "no such movement") == 0) {
                cJSON_AddStringToObject(o, "error_code", "movement_unavailable");
                cJSON_AddStringToObject(
                    o, "user_response",
                    "Say that the requested movement is not available on this robot. "
                    "Do not perform or suggest a different motion unless the user "
                    "explicitly asks for alternatives.");
                cJSON *available = cJSON_AddArrayToObject(o, "available_movements");
                add_available_movements(available);
            } else {
                cJSON_AddStringToObject(
                    o, "user_response",
                    "Tell the user that the requested movement could not start. "
                    "Do not claim that it ran or substitute another motion.");
            }
        } else {
            cJSON_AddStringToObject(o, "skill", slug.c_str());
            cJSON_AddStringToObject(o, "status", "running");
            cJSON_AddBoolToObject(o, "running", true);
            cJSON_AddBoolToObject(o, "finished", false);
            cJSON_AddStringToObject(o, "user_response",
                "Say that the requested skill-backed movement has started. "
                "Do not claim that it has finished.");
        }
        return { print_and_free(o), false };
    }

    const float f = clampf(num(args, "forward", 0.0f), -1.0f, 1.0f);
    const float s = clampf(num(args, "strafe", 0.0f), -1.0f, 1.0f);
    const float t = clampf(num(args, "turn", 0.0f), -1.0f, 1.0f);
    if (std::fabs(f) < 0.08f && std::fabs(s) < 0.08f && std::fabs(t) < 0.08f) {
        return { "Error: give either a movement name, or forward/strafe/turn past the 0.08 dead zone.", true };
    }
    return drive_reply(f, s, t, duration);
}

Reply robot_pose(const cJSON *args)
{
    if (!mpx_robot_ready()) return not_ready();
    if (mpx_robot_pi_in_control()) return pi_refuses();

    const float roll  = clampf(num(args, "roll", 0.0f), -kMaxRollDeg, kMaxRollDeg);
    const float pitch = clampf(num(args, "pitch", 0.0f), -kMaxPitchDeg, kMaxPitchDeg);
    const float yaw   = clampf(num(args, "yaw", 0.0f), -kMaxYawDeg, kMaxYawDeg);
    const float speed = num(args, "speed_dps", 0.0f);
    mpx_robot_set_attitude_speed(speed < 0.0f ? 0.0f : speed);
    mpx_robot_set_body_attitude(roll, pitch, yaw);

    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddNumberToObject(o, "roll", roll);
    cJSON_AddNumberToObject(o, "pitch", pitch);
    cJSON_AddNumberToObject(o, "yaw", yaw);
    return { print_and_free(o), false };
}

Reply robot_learn_intent(const cJSON *args)
{
    const char *phrase = str(args, "phrase");
    const char *tool = str(args, "tool");
    const cJSON *action = args ? cJSON_GetObjectItem(args, "args") : nullptr;
    const esp_err_t err = intent_cache::save_explicit(phrase, tool, action);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", err == ESP_OK);
    if (err != ESP_OK) {
        cJSON_AddStringToObject(o, "error", esp_err_to_name(err));
        cJSON_AddStringToObject(o, "user_response", err == ESP_ERR_INVALID_STATE
            ? "Say that intent learning is disabled in AI settings."
            : "Say that the alias needs a short phrase and valid motion, pose, or installed-skill arguments.");
    } else {
        cJSON_AddStringToObject(o, "phrase", phrase);
        cJSON_AddStringToObject(o, "tool", tool);
        cJSON_AddItemToObject(o, "args", cJSON_Duplicate(action, true));
        cJSON_AddStringToObject(o, "user_response",
            "Confirm briefly that the custom action name was saved. The mapping is editable in Files.");
    }
    return { print_and_free(o), false };
}

Reply robot_get_state(const cJSON *)
{
    if (!mpx_robot_ready()) return { fail("robot not initialised"), false };

    mpx_robot_config_t cfg;
    mpx_robot_imu_t imu;
    mpx_robot_get_config(&cfg);
    mpx_robot_imu_read(&imu);

    /* One servo temperature, not twelve: "is anything overheating" is the
     * question this answers; Servo Studio has the per-servo detail. */
    int hottest_id = 0;
    float hottest = -300.0f;
    for (int id = 1; id <= 12; id++) {
        const float c = mpx_robot_read_temperature_c(id);
        if (!std::isnan(c) && c > hottest) {
            hottest = c;
            hottest_id = id;
        }
    }

    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddStringToObject(o, "movement", mpx_robot_current_gait_name());
    cJSON *c = cJSON_AddObjectToObject(o, "config");
    cJSON_AddNumberToObject(c, "period", cfg.period);
    cJSON_AddNumberToObject(c, "height", cfg.height);
    cJSON_AddNumberToObject(c, "up_height", cfg.up_height);
    cJSON_AddNumberToObject(c, "stride", cfg.stride);
    cJSON_AddNumberToObject(c, "tilt", cfg.tilt);
    cJSON_AddNumberToObject(c, "speed_mm_s", cfg.sg_speed);
    cJSON *i = cJSON_AddObjectToObject(o, "imu");
    const double accel[3] = { imu.ax, imu.ay, imu.az };
    const double gyro[3]  = { imu.gx, imu.gy, imu.gz };
    cJSON_AddItemToObject(i, "accel_g", cJSON_CreateDoubleArray(accel, 3));
    cJSON_AddItemToObject(i, "gyro_dps", cJSON_CreateDoubleArray(gyro, 3));
    if (hottest_id != 0) {
        cJSON *h = cJSON_AddObjectToObject(o, "hottest_servo");
        cJSON_AddNumberToObject(h, "id", hottest_id);
        cJSON_AddNumberToObject(h, "celsius", hottest);
    }
    cJSON_AddStringToObject(o, "servos", mpx_robot_power_state());
    {
        mpx_battery_t bat;
        if (mpx_battery_get(&bat)) {
            cJSON *b = cJSON_AddObjectToObject(o, "battery");
            cJSON_AddNumberToObject(b, "volts", std::round(bat.volts * 100.0f) / 100.0);
            cJSON_AddNumberToObject(b, "percent", bat.percent);
        }
    }
    cJSON *moves = cJSON_AddArrayToObject(o, "movements");
    add_available_movements(moves);
    return { print_and_free(o), false };
}

Reply robot_set_config(const cJSON *args)
{
    if (!mpx_robot_ready()) return not_ready();
    if (mpx_robot_pi_in_control()) return pi_refuses();

    /* Read-modify-write: every field is optional and an omitted one keeps
     * its value rather than resetting to a default. */
    mpx_robot_config_t cfg;
    mpx_robot_get_config(&cfg);
    cfg.period    = (int)clampf(num(args, "period",     (float)cfg.period),     1.0f, 200.0f);
    cfg.height    = (int)clampf(num(args, "height",     (float)cfg.height),     0.0f, 150.0f);
    cfg.up_height = (int)clampf(num(args, "up_height",  (float)cfg.up_height),  0.0f,  50.0f);
    cfg.stride    = (int)clampf(num(args, "stride",     (float)cfg.stride),     0.0f,  50.0f);
    cfg.tilt      = (int)clampf(num(args, "tilt",       (float)cfg.tilt),     -30.0f,  30.0f);
    cfg.sg_speed  = (int)clampf(num(args, "speed_mm_s", (float)cfg.sg_speed),   0.0f, 200.0f);
    mpx_robot_set_config(&cfg);

    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddNumberToObject(o, "period", cfg.period);
    cJSON_AddNumberToObject(o, "height", cfg.height);
    cJSON_AddNumberToObject(o, "up_height", cfg.up_height);
    cJSON_AddNumberToObject(o, "stride", cfg.stride);
    cJSON_AddNumberToObject(o, "tilt", cfg.tilt);
    cJSON_AddNumberToObject(o, "speed_mm_s", cfg.sg_speed);
    return { print_and_free(o), false };
}

/* ── display ─────────────────────────────────────────────────────────── */

#if CONFIG_APP_DISPLAY_ENABLE
Reply display_result(esp_err_t err, const char *bad)
{
    if (err == ESP_OK) return { "{\"ok\":true}", false };
    if (err == ESP_ERR_NOT_SUPPORTED) return { fail("this robot has no screen"), false };
    return { std::string("Error: ") + (bad ? bad : esp_err_to_name(err)), true };
}

Reply display_show_text(const cJSON *args)
{
    const char *text = str(args, "text");
    if (!text) return { "Error: 'text' is required", true };
    return display_result(cap_display_show_text(text), nullptr);
}

Reply display_show_emotion(const cJSON *args)
{
    const char *name = str(args, "emotion");
    if (!name) return { "Error: 'emotion' is required", true };
    const esp_err_t err = cap_display_show_emotion(name);
    if (err == ESP_ERR_NOT_FOUND) return { fail("no such emotion"), false };
    return display_result(err, nullptr);
}

Reply display_clear(const cJSON *) { return display_result(cap_display_clear(), nullptr); }

/* display_draw: mpv2-claw's "draw a crab" without agent-side Lua. The model
 * sends primitives; polylines and polygons are expanded here into lines and
 * triangles (a polygon is fanned from its first point, so convex shapes are
 * exact and the model is told to split concave ones). */
int16_t clamp16(float v) { return (int16_t)clampf(v, -2000.0f, 2000.0f); }

bool point_at(const cJSON *pts, int i, int16_t out[2])
{
    const cJSON *pt = cJSON_GetArrayItem(pts, i);
    if (!cJSON_IsArray(pt) || cJSON_GetArraySize(pt) < 2) return false;
    const cJSON *x = cJSON_GetArrayItem(pt, 0), *y = cJSON_GetArrayItem(pt, 1);
    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y)) return false;
    out[0] = clamp16((float)x->valuedouble);
    out[1] = clamp16((float)y->valuedouble);
    return true;
}

Reply display_draw(const cJSON *args)
{
    const cJSON *shapes = args ? cJSON_GetObjectItem(args, "shapes") : nullptr;
    if (!cJSON_IsArray(shapes)) return { "Error: 'shapes' (an array) is required", true };

    uint32_t bg = 0x000000;
    if (const char *b = str(args, "background")) {
        const int32_t v = cap_display_parse_color(b);
        if (v < 0) return { fail("unreadable background colour"), false };
        bg = (uint32_t)v;
    }
    const float secs = clampf(num(args, "seconds", 20.0f), 0.0f, 600.0f);

    std::vector<cap_draw_shape_t> out;
    out.reserve(32);
    int index = -1;
    const cJSON *it = nullptr;
    cJSON_ArrayForEach(it, shapes) {
        index++;
        const char *type = str(it, "type");
        if (!type) return { "Error: shape " + std::to_string(index) + " has no 'type'", true };

        cap_draw_shape_t sh = {};
        int32_t col = 0xFFFFFF;
        if (const char *cs = str(it, "color")) {
            col = cap_display_parse_color(cs);
            if (col < 0) return { "Error: shape " + std::to_string(index) + ": unreadable color", true };
        }
        sh.color = (uint32_t)col;
        sh.border_color = -1;
        if (const char *bs = str(it, "border")) sh.border_color = cap_display_parse_color(bs);
        const cJSON *fill = cJSON_GetObjectItem(it, "fill");
        sh.filled = !cJSON_IsBool(fill) || cJSON_IsTrue(fill);
        sh.width = clamp16(num(it, "width", 0.0f));
        sh.x = clamp16(num(it, "x", 0.0f));
        sh.y = clamp16(num(it, "y", 0.0f));
        const cJSON *pts = cJSON_GetObjectItem(it, "points");
        const int npts = cJSON_IsArray(pts) ? cJSON_GetArraySize(pts) : 0;

        if (!strcmp(type, "rect")) {
            sh.kind = CAP_DRAW_RECT;
            sh.w = clamp16(num(it, "w", 10.0f));
            sh.h = clamp16(num(it, "h", 10.0f));
            sh.r = clamp16(num(it, "radius", 0.0f));
            out.push_back(sh);
        } else if (!strcmp(type, "circle") || !strcmp(type, "oval")) {
            sh.kind = CAP_DRAW_CIRCLE;
            const float r = num(it, "r", 10.0f);
            sh.w = clamp16(2.0f * num(it, "rx", r));
            sh.h = clamp16(2.0f * num(it, "ry", r));
            out.push_back(sh);
        } else if (!strcmp(type, "arc")) {
            sh.kind = CAP_DRAW_ARC;
            sh.r = clamp16(num(it, "r", 20.0f));
            sh.start = clamp16(num(it, "start", 0.0f));
            sh.end = clamp16(num(it, "end", 180.0f));
            out.push_back(sh);
        } else if (!strcmp(type, "text")) {
            sh.kind = CAP_DRAW_TEXT;
            const char *t = str(it, "text");
            if (!t) return { "Error: shape " + std::to_string(index) + ": text needs 'text'", true };
            snprintf(sh.text, sizeof(sh.text), "%s", t);
            const char *size = str(it, "size");
            sh.size = (size && !strcmp(size, "large")) ? 2 : (size && !strcmp(size, "medium")) ? 1 : 0;
            out.push_back(sh);
        } else if (!strcmp(type, "line") || !strcmp(type, "polyline")) {
            if (npts < 2) return { "Error: shape " + std::to_string(index) + ": a line needs 2+ points", true };
            sh.kind = CAP_DRAW_LINE;
            for (int i = 0; i + 1 < npts; i++) {
                if (!point_at(pts, i, sh.p[0]) || !point_at(pts, i + 1, sh.p[1]))
                    return { "Error: shape " + std::to_string(index) + ": points are [x,y] pairs", true };
                out.push_back(sh);
            }
        } else if (!strcmp(type, "triangle") || !strcmp(type, "polygon")) {
            if (npts < 3) return { "Error: shape " + std::to_string(index) + ": needs 3+ points", true };
            sh.kind = CAP_DRAW_TRIANGLE;
            if (!point_at(pts, 0, sh.p[0])) return { "Error: points are [x,y] pairs", true };
            for (int i = 1; i + 1 < npts; i++) {
                if (!point_at(pts, i, sh.p[1]) || !point_at(pts, i + 1, sh.p[2]))
                    return { "Error: shape " + std::to_string(index) + ": points are [x,y] pairs", true };
                out.push_back(sh);
            }
        } else {
            return { "Error: shape " + std::to_string(index) + ": unknown type '" + type +
                     "' (rect, circle, oval, line, polyline, triangle, polygon, arc, text)", true };
        }
        if (out.size() > CAP_DRAW_MAX_SHAPES) {
            return { fail("too many shapes (max 200 after expanding lines and polygons)"), false };
        }
    }

    const esp_err_t err = cap_display_draw(out.data(), out.size(), bg, (uint32_t)(secs * 1000.0f));
    if (err == ESP_OK) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddBoolToObject(o, "ok", true);
        cJSON_AddNumberToObject(o, "primitives", (double)out.size());
        cJSON_AddNumberToObject(o, "seconds", secs);
        return { print_and_free(o), false };
    }
    return display_result(err, nullptr);
}

Reply display_set_colors(const cJSON *args)
{
    const char *bg = str(args, "background");
    const char *eyes = str(args, "eyes");
    if (!bg && !eyes) return { "Error: give 'background' and/or 'eyes'", true };
    const int32_t bg_rgb = bg ? cap_display_parse_color(bg) : -1;
    const int32_t eye_rgb = eyes ? cap_display_parse_color(eyes) : -1;
    if ((bg && bg_rgb < 0) || (eyes && eye_rgb < 0)) {
        return { fail("unreadable colour; use a name like blue or hex like #00ff00"), false };
    }
    return display_result(cap_display_set_colors(bg_rgb, eye_rgb), nullptr);
}

Reply display_set_brightness(const cJSON *args)
{
    const cJSON *p = args ? cJSON_GetObjectItem(args, "percent") : nullptr;
    if (!cJSON_IsNumber(p)) return { "Error: 'percent' is required", true };
    const int pct = (int)clampf((float)p->valuedouble, 0.0f, 100.0f);
    return display_result(cap_display_set_brightness(pct), nullptr);
}
#endif  /* CONFIG_APP_DISPLAY_ENABLE */

/* ── skills ──────────────────────────────────────────────────────────── */

struct SkillLookup {
    std::optional<skills::Entry> entry;
    bool ambiguous = false;
};

SkillLookup lookup_skill(const char *skill)
{
    SkillLookup result;
    const std::string path = skill[0] == '/' ? skill : std::string("/") + skill;
    if ((result.entry = skills::by_file(path.c_str()))) return result;
    for (const skills::Entry &e : skills::all()) {
        if (e.slug != skill) continue;
        if (result.entry) {
            result.entry.reset();
            result.ambiguous = true;
            return result;
        }
        result.entry = e;
    }
    return result;
}

void add_skill_invoke(cJSON *object, const skills::Entry &e)
{
    if (!e.valid) return;
    cJSON *invoke = cJSON_AddObjectToObject(object, "invoke");
    std::optional<skills::Entry> unique;
    if (!e.provides_gait.empty()) unique = skills::by_gait(e.provides_gait.c_str());
    const bool named_movement = !e.provides_gait.empty() &&
        !is_builtin_movement(e.provides_gait) && unique && unique->file == e.file;
    if (named_movement) {
        cJSON_AddStringToObject(invoke, "tool", "robot_move");
        cJSON_AddStringToObject(invoke, "movement", e.provides_gait.c_str());
    } else {
        /* Exact file identity avoids duplicate slugs and built-in gait shadows. */
        cJSON_AddStringToObject(invoke, "tool", "mpx_run_skill");
        cJSON_AddStringToObject(invoke, "skill", e.file.c_str());
    }
}

Reply mpx_list_skills(const cJSON *)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddBoolToObject(o, "safe_mode", false);
    if (network::skill_running()) {
        cJSON_AddStringToObject(o, "running", network::skill_running_name());
    } else {
        cJSON_AddNullToObject(o, "running");
    }
    cJSON *arr = cJSON_AddArrayToObject(o, "skills");
    for (const skills::Entry &e : skills::all()) {
        cJSON *s = cJSON_CreateObject();
        cJSON_AddStringToObject(s, "id", e.slug.c_str());
        cJSON_AddStringToObject(s, "name", e.slug.c_str());  // legacy clients
        cJSON_AddStringToObject(s, "file", e.file.c_str() + (e.file[0] == '/' ? 1 : 0));
        cJSON_AddStringToObject(s, "title", e.title.c_str());
        cJSON *keywords = cJSON_AddArrayToObject(s, "keywords");
        for (const std::string &keyword : e.keywords) {
            cJSON_AddItemToArray(keywords, cJSON_CreateString(keyword.c_str()));
        }
        cJSON_AddStringToObject(s, "kind", e.provides_gait.empty() ? "program" : "movement");
        cJSON_AddBoolToObject(s, "runnable", e.valid);
        if (!e.valid) cJSON_AddStringToObject(s, "error", e.error.c_str());
        cJSON_AddNumberToObject(s, "abi", e.abi);
        cJSON_AddBoolToObject(s, "autorun", e.autorun);
        cJSON_AddBoolToObject(s, "behaviour", e.behaviour);
        if (!e.provides_gait.empty()) {
            cJSON_AddStringToObject(s, "provides_movement", e.provides_gait.c_str());
        }
        add_skill_invoke(s, e);
        cJSON_AddItemToArray(arr, s);
    }
    return { print_and_free(o), false };
}

Reply mpx_skill_info(const cJSON *args)
{
    const char *skill = str(args, "skill");
    if (!skill) {
        return { "Error: 'skill' is required. Use an exact id or file from "
                 "mpx_list_skills.", true };
    }
    const SkillLookup lookup = lookup_skill(skill);
    const std::optional<skills::Entry> &installed = lookup.entry;
    if (!installed) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddBoolToObject(o, "ok", false);
        cJSON_AddStringToObject(o, "error", lookup.ambiguous ? "skill_ambiguous" : "skill_not_installed");
        cJSON_AddStringToObject(o, "skill", skill);
        cJSON_AddStringToObject(
            o, "user_response",
            lookup.ambiguous
                ? "The skill id is ambiguous. Use the exact file from mpx_list_skills."
                : "Say that the requested skill is not installed. Do not invent a filename "
                  "or substitute another skill.");
        return { print_and_free(o), false };
    }

    const skills::Entry &e = *installed;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddStringToObject(o, "id", e.slug.c_str());
    cJSON_AddStringToObject(o, "file", e.file.c_str() + (e.file[0] == '/' ? 1 : 0));
    cJSON_AddStringToObject(o, "title", e.title.c_str());
    cJSON_AddStringToObject(o, "description", e.description.c_str());
    cJSON *keywords = cJSON_AddArrayToObject(o, "keywords");
    for (const std::string &keyword : e.keywords) {
        cJSON_AddItemToArray(keywords, cJSON_CreateString(keyword.c_str()));
    }
    cJSON_AddStringToObject(o, "kind", e.provides_gait.empty() ? "program" : "movement");
    cJSON_AddBoolToObject(o, "runnable", e.valid);
    if (!e.valid) cJSON_AddStringToObject(o, "error", e.error.c_str());
    cJSON_AddNumberToObject(o, "abi", e.abi);
    cJSON_AddBoolToObject(o, "autorun", e.autorun);
    cJSON_AddBoolToObject(o, "behaviour", e.behaviour);
    if (!e.provides_gait.empty()) {
        cJSON_AddStringToObject(o, "provides_movement", e.provides_gait.c_str());
    }
    add_skill_invoke(o, e);
    return { print_and_free(o), false };
}

Reply mpx_run_skill(const cJSON *args)
{
    const char *skill = str(args, "skill");
    if (!skill) {
        return { "Error: 'skill' is required. Call mpx_list_skills and use an exact "
                 "installed id or file.", true };
    }
    const SkillLookup lookup = lookup_skill(skill);
    const std::optional<skills::Entry> &installed = lookup.entry;
    if (!installed || !installed->valid) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddBoolToObject(o, "ok", false);
        const char *error = lookup.ambiguous ? "skill_ambiguous" :
            (installed ? "skill_unavailable" : "skill_not_installed");
        cJSON_AddStringToObject(o, "error", error);
        cJSON_AddStringToObject(o, "skill", skill);
        cJSON_AddStringToObject(
            o, "user_response",
            lookup.ambiguous
                ? "The skill id is ambiguous. Use the exact file from mpx_list_skills."
                : installed
                    ? "Say that the installed skill is unavailable or invalid. Do not invent "
                      "a filename, run a different skill, or suggest a substitute unless "
                      "explicitly asked."
                    : "Say that the requested skill is not installed. Do not invent a filename, "
                      "run a different skill, or suggest a substitute unless explicitly asked.");
        cJSON_AddStringToObject(
            o, "next",
            lookup.ambiguous
                ? "Ask for clarification or use the exact file from mpx_list_skills."
                : "Report the failure naturally. Do not claim success, retry another skill, "
                  "or perform a substitute motion.");
        return { print_and_free(o), false };
    }
    if (mpx_robot_pi_in_control()) return pi_refuses();
    const char *params = str(args, "params");
    std::string resolved;
    /* A skill may own the servo bus without selecting a new gait, so gait-name
     * checks alone cannot protect it from an older timed agent move. */
    mpx_robot_cancel_timed_move();
    const char *why = network::skill_start(skill, params ? params : "", &resolved);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", why == nullptr);
    if (why) {
        cJSON_AddStringToObject(o, "status", "failed_to_start");
        cJSON_AddStringToObject(o, "skill", skill);
        cJSON_AddStringToObject(o, "error", why);
        cJSON_AddBoolToObject(o, "running", false);
        cJSON_AddBoolToObject(o, "finished", false);
        cJSON_AddStringToObject(
            o, "user_response",
            "Tell the user that the requested skill could not start. Do not claim "
            "it ran or substitute another skill unless alternatives were requested.");
        if (network::skill_running()) {
            cJSON_AddStringToObject(o, "active_skill", network::skill_running_name());
        }
    } else {
        /* The MCP gateway applies a shorter tool deadline than many dances.
         * Return a truthful started/running result immediately; blocking here
         * made the gateway improvise an apology while the robot was dancing. */
        cJSON_AddStringToObject(o, "status", "running");
        cJSON_AddStringToObject(o, "skill", resolved.c_str());
        cJSON_AddStringToObject(o, "started", resolved.c_str());  // legacy clients
        cJSON_AddBoolToObject(o, "running", true);
        cJSON_AddBoolToObject(o, "finished", false);
        cJSON_AddBoolToObject(o, "async", true);
        cJSON_AddStringToObject(
            o, "user_response",
            "Say that the requested skill has started. It is ongoing, not failed; "
            "do not claim that it has finished.");
        cJSON_AddStringToObject(
            o, "next",
            "No further tool call is required to start it. Use mpx_skill_status "
            "only when completion state is needed; do not start a substitute.");
    }
    return { print_and_free(o), false };
}

Reply mpx_skill_status(const cJSON *)
{
    const bool running = network::skill_running();
    const int code = network::skill_last_result();
    const bool stopped = !running && code >= 0 && network::skill_stop_requested();
    const bool succeeded = !running && !stopped &&
        code == static_cast<int>(wasm::SandboxResult::Success);
    const char *status = running ? "running" : stopped ? "stopped" :
        succeeded ? "succeeded" : code >= 0 ? "failed" : "idle";
    const char *name = running ? network::skill_running_name() : network::skill_last_name();
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddStringToObject(o, "status", status);
    cJSON_AddBoolToObject(o, "running", running);
    cJSON_AddBoolToObject(o, "finished", !running && code >= 0);
    cJSON_AddBoolToObject(o, "succeeded", succeeded);
    if (name && name[0]) cJSON_AddStringToObject(o, "skill", name);
    if (!running && code >= 0) {
        cJSON_AddNumberToObject(o, "result_code", code);
        cJSON_AddStringToObject(o, "user_response", succeeded
            ? "Say that the skill finished successfully."
            : stopped ? "Say that the skill was stopped."
                      : "Say that the skill failed; do not claim it is still running or succeeded.");
    } else if (running) {
        cJSON_AddStringToObject(o, "user_response",
            "Say that the skill is still running. Do not describe it as failed or finished.");
    }
    return { print_and_free(o), false };
}

Reply mpx_stop_skill(const cJSON *)
{
    const bool was = network::skill_running();
    network::skill_stop();
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddBoolToObject(o, "was_running", was);
    return { print_and_free(o), false };
}

/* ── music ───────────────────────────────────────────────────────────── */

#if CONFIG_APP_VOICE_ENABLE
#if CONFIG_APP_MUSIC_ENABLE
Reply music_play(const cJSON *args)
{
    if (voice_glue::held()) {
        return { "voice/audio is held by a skill or policy; stop it before starting music", false };
    }
    const char *url = str(args, "url");
    const char *genre = str(args, "genre");
    const char *what = url ? url : genre;
    const bool matched = !url && what && cap_music_matches_station(what);
    char title[48] = {0};
    const esp_err_t err = cap_music_play(what, title, sizeof(title));
    if (err != ESP_OK) {
        return { fail(err == ESP_ERR_NOT_SUPPORTED ? "this robot has no speaker"
                                                   : esp_err_to_name(err)), false };
    }
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddStringToObject(o, "playing", title);
    cJSON_AddStringToObject(o, "source", url ? "url" : "SomaFM internet radio");
    cJSON_AddStringToObject(o, "note",
        url ? "starts as soon as you finish talking"
        : matched ? "a live radio station; starts as soon as you finish talking"
                  : "no station matched that, so a random one; starts as soon as you finish talking");
    return { print_and_free(o), false };
}

Reply music_stop(const cJSON *)
{
    const bool was = cap_music_active();
    cap_music_stop();
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddBoolToObject(o, "was_playing", was);
    return { print_and_free(o), false };
}
#endif  /* CONFIG_APP_MUSIC_ENABLE */

/* The speaker volume (software, 0-100 %, saved in NVS; mpx_audio). The model had no tool for it, so
 * "louder" or "volume 100" by voice did nothing. percent sets it, change steps it, neither reads it.
 * mpx_audio_set_volume() writes NVS: fine from the voice_tools task's PSRAM stack with SPIRAM XIP on,
 * as robot_set_config already does. */
Reply speaker_set_volume(const cJSON *args)
{
    const int was = mpx_audio_get_volume();
    int v = was;
    const cJSON *p = args ? cJSON_GetObjectItem(args, "percent") : nullptr;
    const cJSON *c = args ? cJSON_GetObjectItem(args, "change") : nullptr;
    if (cJSON_IsNumber(p)) {
        v = (int)std::lround(clampf((float)p->valuedouble, 0.0f, 100.0f));
    } else if (cJSON_IsNumber(c)) {
        v = (int)std::lround(clampf((float)(was + c->valuedouble), 0.0f, 100.0f));
    }
    if (v != was) mpx_audio_set_volume(v);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddNumberToObject(o, "volume", mpx_audio_get_volume());
    cJSON_AddNumberToObject(o, "was", was);
    if (!mpx_audio_have_speaker()) cJSON_AddStringToObject(o, "note", "this robot has no speaker");
    return { print_and_free(o), false };
}
#endif  /* CONFIG_APP_VOICE_ENABLE */

/* ── the table ───────────────────────────────────────────────────────── */

const Tool kTools[] = {
    { "robot_discover_motion", kGroupRobot,
      "Discover whether a requested motion or posture exists as a built-in "
      "movement or installed skill, without moving the robot. Search before "
      "any named motion unless an intent-cache invoke already matches. Act "
      "only when available is true, using the selected invoke object. Related "
      "or ambiguous matches require user confirmation. Never substitute gait "
      "configuration or a body pose.",
      "Find motion in built-ins/skills before acting. Read-only. Act only if "
      "available=true; use selected invoke. Never imitate with config/pose.",
      "{\"type\":\"object\",\"properties\":{"
      "\"query\":{\"type\":\"string\",\"maxLength\":120,\"description\":"
      "\"Requested motion or posture, such as 'sit', 'moonwalk' or 'backflip'.\"}},"
      "\"required\":[\"query\"]}",
      robot_discover_motion },
    { "robot_move", kGroupRobot,
      "Make the robot walk, turn, or perform a named movement. For a named "
      "motion, call robot_discover_motion first unless a matching intent-cache "
      "invoke was supplied; use the discovered invocation exactly. Directions are "
      "from the robot's perspective. For every turn, omit movement and use "
      "analog turn: 0.5 for a normal left turn, -0.5 for a normal right turn. "
      "This selects the smooth stanford gait; do not use named turnL/turnR. "
      "Positive strafe is left, negative is right. Continuous moves stop in "
      "the neutral stand after duration_ms (default 3000); set duration_ms "
      "to 0 only when the move should hold until another robot_move call. "
      "If a requested movement is unavailable, say so; never perform or suggest "
      "a different motion unless the user explicitly asks for alternatives.",
      "Run a confirmed discovery invoke or analog drive. Turns: omit movement "
      "and use turn +/-0.5. If a movement is unavailable, tell the "
      "user; never substitute or suggest another motion unless explicitly asked.",
      "{\"type\":\"object\",\"properties\":{"
      "\"movement\":{\"type\":\"string\",\"description\":"
      "\"A confirmed built-in or skill movement name returned by robot_discover_motion. Do not use turnL/turnR; omit movement and use turn instead.\"},"
      "\"forward\":{\"type\":\"number\",\"minimum\":-1,\"maximum\":1},"
      "\"strafe\":{\"type\":\"number\",\"minimum\":-1,\"maximum\":1,"
      "\"description\":\"Robot's left is positive; robot's right is negative.\"},"
      "\"turn\":{\"type\":\"number\",\"minimum\":-1,\"maximum\":1,"
      "\"description\":\"Use this alone for all turns: robot's left positive, right negative; normal speed is +/-0.5. Omit movement. Opposite sign convention to robot_pose.yaw.\"},"
      "\"duration_ms\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":10000,"
      "\"description\":\"Milliseconds before stopping in the neutral stand "
      "(default 3000). Use it for 'forward for 3 seconds'; 0 holds until "
      "the next move.\"}}}",
      robot_move },
    { "robot_pose", kGroupRobot,
      "Hold a body attitude in degrees while the feet stay planted. Use it to "
      "make the robot look up, tilt its head, or lean. Directions are from "
      "the robot's perspective. Roll is limited to 25, pitch to 20 and yaw "
      "to 30 degrees. Positive yaw looks right; negative yaw looks left, "
      "opposite to robot_move.turn.",
      nullptr,
      "{\"type\":\"object\",\"properties\":{"
      "\"roll\":{\"type\":\"number\",\"minimum\":-25,\"maximum\":25},"
      "\"pitch\":{\"type\":\"number\",\"minimum\":-20,\"maximum\":20,"
      "\"description\":\"Positive raises the nose.\"},"
      "\"yaw\":{\"type\":\"number\",\"minimum\":-30,\"maximum\":30,"
      "\"description\":\"Look robot's right with positive; left with negative. Opposite sign convention to robot_move.turn.\"},"
      "\"speed_dps\":{\"type\":\"number\",\"minimum\":0,\"description\":"
      "\"Degrees per second. 0 snaps instantly.\"}}}",
      robot_pose },
    { "robot_learn_intent", kGroupRobot,
      "Save a custom action name ONLY when the user explicitly asks to create, "
      "remember, or alias an action. Map their phrase to robot_move, robot_pose, "
      "or mpx_run_skill and exact arguments already established in the conversation. "
      "Never invent an alias for an ordinary motion request; use robot_discover_motion "
      "for that. Saved mappings appear in matching tool descriptions and Files.",
      "Save an explicit user-defined motion/pose/skill alias to the editable intent cache.",
      "{\"type\":\"object\",\"properties\":{"
      "\"phrase\":{\"type\":\"string\",\"description\":\"Short user phrase, such as sit down\"},"
      "\"tool\":{\"type\":\"string\",\"enum\":[\"robot_move\",\"robot_pose\",\"mpx_run_skill\"]},"
      "\"args\":{\"type\":\"object\",\"description\":\"Exact arguments for the selected tool\"}},"
      "\"required\":[\"phrase\",\"tool\",\"args\"]}",
      robot_learn_intent },
    { "robot_get_state", kGroupRobot,
      "Read what the robot is doing: the current movement, gait settings, an "
      "IMU sample, the hottest servo, and every movement name that can be "
      "passed to robot_move. **Do not guess these values.**",
      nullptr,
      "{\"type\":\"object\",\"properties\":{}}",
      robot_get_state },
    { "robot_set_config", kGroupRobot,
      "Tune numeric gait settings only when the user explicitly asks to change "
      "those settings. This never performs a named motion or posture: height 0 "
      "does not mean sit. For sit, lie, dance, or any other action, use "
      "robot_discover_motion. Every field is optional; omitted fields keep their "
      "current value. Read robot_get_state first.",
      "Only explicit numeric gait tuning. Never perform/imitate sit, lie, dance "
      "or another motion; height 0 is not sit. Discover named motions first.",
      "{\"type\":\"object\",\"properties\":{"
      "\"period\":{\"type\":\"integer\",\"minimum\":1,\"maximum\":200,"
      "\"description\":\"Gait period in ms per phase. Lower is faster.\"},"
      "\"height\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":150,"
      "\"description\":\"Body height in mm.\"},"
      "\"up_height\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":50,"
      "\"description\":\"Foot lift in mm.\"},"
      "\"stride\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":50},"
      "\"tilt\":{\"type\":\"integer\",\"minimum\":-30,\"maximum\":30},"
      "\"speed_mm_s\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":200}}}",
      robot_set_config },
#if CONFIG_APP_DISPLAY_ENABLE
    { "display_show_text", kGroupDisplay,
      "Show a short TEXT message on the robot's screen, a few words, big.",
      nullptr,
      "{\"type\":\"object\",\"properties\":{"
      "\"text\":{\"type\":\"string\",\"maxLength\":120}},\"required\":[\"text\"]}",
      display_show_text },
    { "display_show_emotion", kGroupDisplay,
      "Show a face on the robot's screen: neutral, happy, excited, sad, sleepy, "
      "angry, surprised, love, confused, wink, dizzy, scared, pleading, "
      "determined, bliss, cool or curious. It holds until the next one; neutral "
      "hands the eyes back to the IMU. A reaction to what was said.",
      "Show a face on the robot's screen (neutral, happy, excited, sad, sleepy, "
      "angry, surprised, love, confused, wink, dizzy, scared, pleading, "
      "determined, bliss, cool, curious). Holds until the next; neutral frees the eyes.",
      "{\"type\":\"object\",\"properties\":{"
      "\"emotion\":{\"type\":\"string\",\"enum\":[\"neutral\",\"happy\",\"excited\","
      "\"sad\",\"sleepy\",\"angry\",\"surprised\",\"love\",\"confused\",\"wink\","
      "\"dizzy\",\"scared\",\"pleading\",\"determined\",\"bliss\",\"cool\","
      "\"curious\"]}},\"required\":[\"emotion\"]}",
      display_show_emotion },
    { "display_clear", kGroupDisplay,
      "Stop showing a message and go back to the robot's resting face.",
      nullptr,
      "{\"type\":\"object\",\"properties\":{}}",
      display_clear },
    { "display_draw", kGroupDisplay,
      "Draw a picture on the robot's 320x240 screen (0,0 = top left) from shapes: "
      "rect, circle, oval, line, polyline, triangle, polygon (convex), arc, text. "
      "Use it for anything that is not one of the faces: an animal, an object, a "
      "symbol, a number. It replaces the face for 'seconds' (default 20, 0 = until "
      "display_clear). Read the mpx_display_draw skill first.",
      "Draw a picture on the 320x240 screen ((0,0) top left) from shapes: rect, "
      "circle, oval, line, polyline, triangle, polygon, arc, text. For anything that "
      "is not a face. Read skill mpx_display_draw first.",
      "{\"type\":\"object\",\"properties\":{"
      "\"background\":{\"type\":\"string\",\"description\":\"colour name or #rrggbb, default black\"},"
      "\"seconds\":{\"type\":\"number\",\"minimum\":0,\"maximum\":600},"
      "\"shapes\":{\"type\":\"array\",\"items\":{\"type\":\"object\",\"properties\":{"
      "\"type\":{\"type\":\"string\",\"enum\":[\"rect\",\"circle\",\"oval\",\"line\","
      "\"polyline\",\"triangle\",\"polygon\",\"arc\",\"text\"]},"
      "\"color\":{\"type\":\"string\"},\"border\":{\"type\":\"string\"},"
      "\"fill\":{\"type\":\"boolean\"},\"width\":{\"type\":\"number\"},"
      "\"x\":{\"type\":\"number\"},\"y\":{\"type\":\"number\"},"
      "\"w\":{\"type\":\"number\"},\"h\":{\"type\":\"number\"},\"radius\":{\"type\":\"number\"},"
      "\"r\":{\"type\":\"number\"},\"rx\":{\"type\":\"number\"},\"ry\":{\"type\":\"number\"},"
      "\"start\":{\"type\":\"number\"},\"end\":{\"type\":\"number\"},"
      "\"points\":{\"type\":\"array\",\"items\":{\"type\":\"array\",\"items\":{\"type\":\"number\"}}},"
      "\"text\":{\"type\":\"string\"},"
      "\"size\":{\"type\":\"string\",\"enum\":[\"small\",\"medium\",\"large\"]}},"
      "\"required\":[\"type\"]}}},\"required\":[\"shapes\"]}",
      display_draw },
    { "display_set_colors", kGroupDisplay,
      "Change the colours of the robot's face: the screen background and/or the "
      "eyes. Use this when someone asks to make the screen or background a "
      "colour, or to change the eye colour. Colour names (black, white, red, "
      "green, blue, yellow, orange, purple, pink, cyan, grey) or hex like "
      "#00ff00. The default is yellow eyes on black.",
      "Change the robot's face colours: screen background and/or eyes. Colour "
      "names (black, white, red, green, blue, yellow, orange, purple, pink, cyan, "
      "grey) or hex like #00ff00. Default: yellow eyes on black.",
      "{\"type\":\"object\",\"properties\":{"
      "\"background\":{\"type\":\"string\",\"description\":\"screen background colour\"},"
      "\"eyes\":{\"type\":\"string\",\"description\":\"eye colour\"}}}",
      display_set_colors },
    { "display_set_brightness", kGroupDisplay,
      "Set the screen backlight from 0 to 100 percent. 0 turns it off, which is "
      "the polite thing to do when someone says the robot should sleep.",
      nullptr,
      "{\"type\":\"object\",\"properties\":{"
      "\"percent\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":100}},"
      "\"required\":[\"percent\"]}",
      display_set_brightness },
#endif
    { "mpx_list_skills", kGroupSkill,
      "List installed WebAssembly skills concisely with exact ids, titles, keywords, "
      "and structured invocation. Match requests semantically, then use invoke "
      "exactly. Call mpx_skill_info to read a full description. Never invent a "
      ".wasm file or substitute when nothing matches.",
      "List installed WASM skills with ids, titles, keywords and invoke objects. "
      "Use mpx_skill_info for full descriptions; never invent {action}.wasm or "
      "substitute another skill.",
      "{\"type\":\"object\",\"properties\":{}}",
      mpx_list_skills },
    { "mpx_skill_info", kGroupSkill,
      "Read one installed WebAssembly skill's full description, keywords, metadata "
      "and exact invocation. Use an exact id or file from mpx_list_skills; do not "
      "guess a filename.",
      nullptr,
      "{\"type\":\"object\",\"properties\":{"
      "\"skill\":{\"type\":\"string\",\"description\":\"Exact installed id or file returned by mpx_list_skills\"}},"
      "\"required\":[\"skill\"]}",
      mpx_skill_info },
    { "mpx_run_skill", kGroupSkill,
      "Run an installed WebAssembly program by exact id or file returned by "
      "mpx_list_skills. When invoked by discovery, use its invoke object exactly; "
      "robot_move is correct only when invoke.tool specifies it. Starts "
      "asynchronously and returns status=running before completion; use "
      "mpx_skill_status if completion state is needed. Only one skill runs at a time. Never construct "
      "{action}.wasm. Unknown skills are refused without substitution.",
      "Run an exact id/file from mpx_list_skills. Follow discovery's invoke "
      "exactly. Never invent {action}.wasm or substitute an unavailable skill.",
      "{\"type\":\"object\",\"properties\":{"
      "\"skill\":{\"type\":\"string\",\"description\":\"Exact installed id or file returned by mpx_list_skills\"},"
      "\"params\":{\"type\":\"string\",\"description\":"
      "\"Optional name=value;name=value string the skill can read.\"}},"
      "\"required\":[\"skill\"]}",
      mpx_run_skill },
    { "mpx_skill_status", kGroupSkill,
      "Report whether the last or current WebAssembly skill is running, "
      "succeeded, stopped, or failed, with its result code. Use after "
      "mpx_run_skill only when completion state is needed; running is not failure.",
      "Check current/last skill: running, succeeded, stopped, or failed. Running is not failure.",
      "{\"type\":\"object\",\"properties\":{}}",
      mpx_skill_status },
    { "mpx_stop_skill", kGroupSkill,
      "Stop the running robot skill. Cooperative: the skill gets to clean up, so "
      "the robot settles rather than dropping.",
      nullptr,
      "{\"type\":\"object\",\"properties\":{}}",
      mpx_stop_skill },
#if CONFIG_APP_VOICE_ENABLE
#if CONFIG_APP_MUSIC_ENABLE
    { "music_play", kGroupMusic,
      "Play music on the robot's speaker until music_stop. Give a genre or mood "
      "(chill, pop, indie, 80s, 70s, jazz, lounge, soul, funk, hip hop, house, "
      "country, folk, reggae, metal, trance, ambient, sleep, covers) to pick an "
      "internet radio station, nothing for a random one, or `url`: a direct link "
      "to an audio stream or file (mp3, aac, m4a, flac, wav). It plays radio, not "
      "a named song on demand; for a specific song you need a direct audio URL. "
      "Call it again to change station.",
      "Play music on the robot's speaker until music_stop: a genre or mood "
      "(jazz, chill, pop, 80s, ambient...) picks an internet radio station, "
      "nothing picks a random one, or url: a direct audio link. Radio, not songs "
      "on demand.",
      "{\"type\":\"object\",\"properties\":{"
      "\"genre\":{\"type\":\"string\",\"description\":\"Genre or mood in English.\"},"
      "\"url\":{\"type\":\"string\",\"description\":\"Direct http(s) link to audio.\"}}}",
      music_play },
    { "music_stop", kGroupMusic,
      "Stop the music playing on the robot's speaker.",
      nullptr,
      "{\"type\":\"object\",\"properties\":{}}",
      music_stop },
#endif
    { "speaker_set_volume", kGroupMusic,
      "Set how loud the robot's speaker is (its voice and music), 0 to 100 percent; "
      "it is saved. Use percent for an exact level: 'volume 100', 'maximum' or 'full "
      "volume' = 100, 'mute' = 0. Use change for a step: 'louder' = 20, 'quieter' = -20. "
      "With no arguments it only reports the current volume.",
      "Set the robot speaker volume (voice and music), 0-100 %, saved: percent for an exact "
      "level (maximum = 100, mute = 0), change for a step (louder 20, quieter -20). No "
      "arguments: read it.",
      "{\"type\":\"object\",\"properties\":{"
      "\"percent\":{\"type\":\"integer\",\"minimum\":0,\"maximum\":100,"
      "\"description\":\"The volume to set, 0-100.\"},"
      "\"change\":{\"type\":\"integer\",\"minimum\":-100,\"maximum\":100,"
      "\"description\":\"A step from the current volume, e.g. 20 (louder) or -20 (quieter).\"}}}",
      speaker_set_volume },
#endif
};
constexpr size_t kToolCount = sizeof(kTools) / sizeof(kTools[0]);

}  // namespace

const Tool *all(size_t *count)
{
    if (count) *count = kToolCount;
    return kTools;
}

const Tool *find(const char *name)
{
    if (!name) return nullptr;
    /* Tolerate xiaozhi's "self." prefix in case the server remembered it. */
    if (std::strncmp(name, "self.", 5) == 0) name += 5;
    for (const Tool &t : kTools) {
        if (std::strcmp(t.name, name) == 0) return &t;
    }
    return nullptr;
}

const char *claw_description(const Tool &t)
{
    return t.brief ? t.brief : t.description;
}

cJSON *descriptor(const Tool &t, bool include_intent_hints)
{
    cJSON *tool = cJSON_CreateObject();
    cJSON_AddStringToObject(tool, "name", t.name);
    std::string description = t.description;
    if (include_intent_hints &&
        (std::strcmp(t.name, "robot_move") == 0 ||
         std::strcmp(t.name, "robot_pose") == 0 ||
         std::strcmp(t.name, "mpx_run_skill") == 0)) {
        const std::string hints = intent_cache::tool_hints(t.name);
        if (!hints.empty()) {
            description += "\nLearned intent shortcuts from successful earlier runs. "
                           "When the user's request matches a phrase, invoke this tool "
                           "directly with its exact arguments; do not repeat discovery. "
                           "If rejected, use normal discovery:\n";
            description += hints;
        }
    }
    cJSON_AddStringToObject(tool, "description", description.c_str());
    cJSON *schema = cJSON_Parse(t.schema);
    cJSON_AddItemToObject(tool, "inputSchema",
                          schema ? schema : cJSON_Parse("{\"type\":\"object\",\"properties\":{}}"));
    return tool;
}

Reply run(const Tool &t, const cJSON *args)
{
    return t.run(cJSON_IsObject(args) ? args : nullptr);
}

Reply call(const char *name, const char *arguments_json)
{
    const Tool *tool = find(name);
    if (!tool) {
        return { "unknown tool", true };
    }
    cJSON *args = (arguments_json && arguments_json[0]) ? cJSON_Parse(arguments_json) : nullptr;
    const Reply r = run(*tool, args);
    cJSON_Delete(args);
    return r;
}

}  // namespace robot_tools
