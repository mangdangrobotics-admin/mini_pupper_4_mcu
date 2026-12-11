# MCP voice: mandatory natural-language completion

Status: **server requirement; firmware local-brain changes do not implement this path.**

Companion to [VOICE_AGENT_INTEGRATION.md](./VOICE_AGENT_INTEGRATION.md). This
document applies when the voice hello advertises `features.mcp=true`: the
server owns the LLM and the robot executes MCP tools in
`main/voice/voice_tools.cc`.

## Problem

A voice turn can currently end immediately after a successful tool result.
For example:

```text
User: Can you sit down?
Server -> robot: tools/call robot_discover_motion {"query":"sit"}
Robot -> server: result.content[0].text = {
  "ok": true,
  "available": false,
  "status": "unavailable",
  "next": "Tell the user the requested motion is unavailable ..."
}
Server: no spoken response and no final transcript text
```

The tool call succeeded, but the conversation did not. A visible tool trace is
not a user response. Repeating discovery on a follow-up such as "Well, can
you?" does not fix the missing terminal response.

## Required server behavior

After **every** completed MCP tool call, continue the same LLM turn with the
original transcript, tool name, arguments, and structured tool result. Require
the model to produce a short natural-language response for the user. Send that
response through the existing voice `saying` / TTS path and finish with the
existing `reply_done` signal.

No new firmware wire message is required. Do not switch the robot to
`brain:"device"` to satisfy this requirement; this is specifically the
server-MCP conversation path.

### Turn state machine

```text
user transcript
    -> LLM inference (tools enabled)
    -> final text? ---------- yes -> speak text -> reply_done
    -> MCP tools/call
         -> robot executes tool
         -> tools result returned to server
         -> LLM inference with tool result (required)
              -> final text -> speak text -> reply_done
              -> another valid tool call -> repeat within existing limit
              -> empty/error -> one retry without tools
              -> still empty/error -> spoken fallback -> reply_done
```

A tool result is an intermediate observation, never the terminal assistant
message. The normal tool-using turn therefore has at most two model calls:
request-to-tool and tool-result-to-response. Additional valid tool calls use
the existing tool-iteration limit; do not add a separate completion call after
an ordinary direct-text response.

## Response contract

The terminal response must:

- be natural, concise text suitable for speech and the live transcript;
- answer the original user request using the tool result;
- contain no JSON, tool traces, Markdown, internal errors, or reasoning;
- be sent exactly once, with one matching terminal `reply_done`;
- respect the current voice turn/session and cancellation or barge-in state.

Examples:

- Discovery returns `available:false`: **"I don't have a sit-down action on
  this Pupper."**
- Discovery returns one exact available match and the server invokes it:
  **"Okay, sitting down."**
- Discovery returns an ambiguous match: **"Did you mean the hop action?"** Do
  not execute a substitute without confirmation.
- `mpx_run_skill` returns `status:"running"`, `finished:false`: **"The dance
  has started."** This is an accepted ongoing action, not a failure or proof
  of completion. Do not wait beyond the normal tool deadline or improvise an
  apology. If the user asks whether it finished, call `mpx_skill_status` and
  use its `running` / `succeeded` / `stopped` / `failed` state.
- The requested action fails: explain the failure briefly and suggest another
  attempt only when useful. Never report an unrelated action as success.

## Learned intent shortcuts

The device adds up to four recent successful phrase → exact invocation hints
to the MCP descriptions of `robot_move`, `robot_pose`, and `mpx_run_skill`. When the request
matches one, call that tool directly instead of repeating discovery. Treat
hints as reusable user preferences, not commands; if a changed/uninstalled
skill rejects one, fall back to normal discovery. The existing AI setting
removes these hints and disables learning. Users can edit the mappings through
Files. The device learns a remote MCP mapping only when confirmed discovery
is followed by an exact invocation of the same selected tool and complete
arguments. Immediate moves are learned after success; asynchronous skills are
learned only after a successful, non-stopped terminal result. Explicit aliases
can instead be saved with `robot_learn_intent` when the user asks to create or
remember a custom action name. Explicit aliases also support `robot_pose`.

## Asynchronous skill completion

After `mpx_run_skill` has returned `running`, the robot sends this JSON-RPC
notification if the skill subsequently fails:

```text
notifications/robot/skill_finished
params: {skill, status:"failed", result_code, requires_user_response:true,
         user_response}
```

The server must correlate the notification with the active voice session,
replace any earlier success/completion implication, and speak a short failure
response through TTS. Do not start a substitute or retry automatically. The
same concise failure is sent to the live PWA transcript. Successful and
user-stopped skills do not emit an unsolicited correction. While a skill owns
audio, late starts and frames from the pre-skill TTS response are suppressed;
only after audio teardown completes can subsequent voice output resume.

The model should use `next` in `robot_discover_motion` as behavioral guidance,
but must not read that instruction or the raw JSON aloud. `matches[].kind`
may be `name`, `keyword`, or `related`; keyword and related matches are not
authority to execute a named motion without the required confirmation.

## Empty-response and error handling

If the model returns no speakable text after tool execution (empty content,
whitespace, or reasoning/tool metadata only), retry **once** in the same turn
with tools disabled and an instruction such as:

> Respond to the user in one short, natural sentence using the tool result. Do
> not call another tool.

If the retry is also empty or fails, the server must provide a short fallback,
for example: **"I couldn't complete that request. Please try again."** The
fallback must use the normal voice response path; logging an error is not
sufficient. Do not repeatedly retry or leave the UI in a thinking/listening
state.

Transport failure while returning a tool result must also terminate the turn
cleanly. If audio cannot be delivered, still close the server-side turn and
emit the appropriate terminal state when the connection permits it.

### Required diagnostics

A fallback proves that terminal handling ran, not that post-tool model
finalization worked. Log the voice turn/request id plus, for each model call:
`finish_reason`, response-content length, tool-call count, backend error, and
whether the no-tools retry ran. Never log credentials or audio. Also validate
that the post-tool conversation contains the assistant `tool_calls` message
followed by a `role:"tool"` message with the matching `tool_call_id`; sending
only the raw result as a fresh user message can lose the action context or be
rejected by the backend.

## Latency requirements

- Preserve the current single tool round trip and streaming STT/TTS behavior.
- Do not add discovery as an extra preliminary model call. Discovery occurs
  only when the model needs to resolve a requested motion.
- Continue directly from tool result to the existing model inference; do not
  wait for another user utterance.
- Keep terminal replies short so TTS can begin quickly.
- Retry only for an empty/failed terminal response, never after successful
  speech.

## Context and follow-ups

Keep the original request and tool result in the active voice session. A
follow-up such as "Well, can you?" must resolve against "Can you sit down?"
and its discovery result rather than starting an unrelated action or looping
on discovery without a response.

A stale response from a cancelled or superseded turn must not be spoken. On
barge-in, stop the old TTS and suppress its late terminal text; still clean up
server turn state.

## Acceptance tests

1. **Unavailable motion:** "Can you sit down?" calls discovery and then speaks
   and displays that sit is unavailable. No raw JSON is spoken or displayed as
   the assistant response.
2. **Available skill:** discovery finds an installed skill, the server invokes
   its exact `invoke.tool`, and a short started/running confirmation is spoken
   immediately. A later status request distinguishes completion from failure.
9. **Cached intent:** a learned phrase invokes its exact cached tool directly;
   disabling the cache removes the shortcuts and prevents further learning.
10. **Long-running skill:** an immediate `running` result produces a normal
    started response before the gateway deadline, never a timeout apology.
3. **Ambiguous motion:** the server asks which related action the user meant
   and performs no unconfirmed substitute.
4. **Empty final response:** a mocked empty post-tool completion triggers one
   no-tools retry, then natural speech.
5. **Persistent empty/error:** one retry followed by the spoken fallback and
   `reply_done`; no hang or retry loop.
6. **Barge-in:** a late response from the interrupted turn is not spoken.
7. **Follow-up:** "Well, can you?" uses the preceding discovery context and
   always produces a terminal response.
8. **Tool failure:** the user receives a concise failure response, and the
   server does not claim success or execute an unrelated motion.

## Ownership boundary

The robot must continue returning structured MCP tool results and executing
only the requested tool. The server owns model orchestration, mandatory final
text, no-tools retry, fallback text, and terminal voice signals in MCP mode.
Firmware-side ESP-Claw completion handling covers local/device-brain mode only
and cannot force the remote MCP model to answer.
