#pragma once

#include <cstdint>
#include <string>

#include "cJSON.h"
#include "esp_err.h"

namespace intent_cache {

/** Append matching learned action hints to a user prompt. Returns a copy of
 *  text when the cache is disabled, empty, or has no useful match. */
std::string augment_prompt(const char *text);

/** Queue a successful action for its request. A request is learned only if it
 *  contains one successful robot_move/mpx_run_skill action, not a sequence. */
void note_success(uint32_t request_id, const char *user_text, const char *tool_name,
                  const cJSON *args, const char *result_json);

/** Commit the queued action only after a successful user-facing answer.
 *  Always remove the pending request, including failed/empty completions. */
void finish_request(uint32_t request_id, bool answered);

/** Up to four recent successful mappings for one tool, for MCP tools/list.
 * The remote model has no transcript hook, so these descriptions let it use
 * an exact learned invoke directly instead of repeating discovery. */
std::string tool_hints(const char *tool_name);

/** Learn one successful remote-MCP discovery -> execution sequence.
 * Empty phrase, malformed arguments, disabled cache, and failed tool results
 * are ignored. The caller owns all inputs. */
void learn_direct(const char *phrase, const char *tool_name, const cJSON *args,
                  const char *result_json);

/** Persist an explicitly user-defined alias. Unlike learned observations this
 * needs no earlier tool success, but supports only motion/pose/skill actions. */
esp_err_t save_explicit(const char *phrase, const char *tool_name, const cJSON *args);

/** Files-screen writer. Uses the same lock as learning and validates the
 *  editable document before replacing it. Works while lookup is disabled. */
esp_err_t replace_user_content(const std::string &content);

}  // namespace intent_cache
