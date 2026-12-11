---
{
  "name": "mpx_skills",
  "description": "Run and manage the compiled WebAssembly robot skills installed on the quadruped.",
  "author": "MangDang",
  "metadata": {
    "cap_groups": [
      "cap_mpx_skill",
      "cap_robot"
    ],
    "manage_mode": "readonly"
  }
}
---


# Robot skills

## Two things are called "skills" here

This device has two unrelated systems that both use the word, and confusing
them will waste a turn:

**ESP-Claw skills** are Markdown documents — this file is one. They give you
instructions and unlock capability groups. You activate them with
`activate_skill`. They are not programs.

**Robot skills** are compiled WebAssembly modules that drive the servos
directly through a 74-function ABI. They are files like `moonwalk.wasm` or
`dance.mpxe` sitting in the robot's storage. You run them with
`mpx_run_skill`. They are programs, and while one is running it owns the
robot's legs.

Everything below is about the second kind.

## Finding out what is installed

For a named robot motion or posture, use `robot_discover_motion` first. It
checks built-ins and this installed-skill index together and returns exact
invocations without moving the robot. For other installed programs,
`mpx_list_skills` is the concise installed-skill index. It returns each
module's exact `id` and `file`, human-readable `title`, semantic `keywords`,
`kind` (`movement` or `program`), whether it is `runnable`, and an exact
structured `invoke` object. Match requests against id, title and keywords
rather than guessing from a verb. Call `mpx_skill_info` with an exact listed id
or file to read the full capability `description` and metadata. Never construct
`{action}.wasm`. If nothing matches, say the requested skill is not installed
and do not run or suggest a substitute unless the user explicitly asks for
alternatives.

When an `[Intent cache]` section supplies a matching previously successful
`invoke`, use it directly instead of repeating this discovery. Cached entries
can be stale: if one is rejected, fall back to the installed-skill index.

Follow `invoke` exactly. Unambiguous skill movement names call `robot_move`
and also appear in `robot_get_state.movements`. Programs, duplicate movement
names, and names shadowed by a built-in call `mpx_run_skill` with the exact
installed `file`, avoiding wrong-motion dispatch.

## Running one

Only one runs at a time, and a request that arrives while another is running
is refused rather than queued. That is deliberate: a queue means the robot
performing a movement someone asked for long enough ago that they have stopped
expecting it. If you get "a skill is already running", either stop it or tell
the user what is running — do not retry.

`mpx_run_skill` accepts only an exact installed `id` or `file`; unknown names
are refused. Do not append `.wasm` or retry with a different skill. It starts
asynchronously and returns `status: "running"` before completion. Tell the user
it has started, not that it failed or already finished. Call `mpx_skill_status`
only when completion state is needed: it distinguishes `running`, `succeeded`,
`stopped`, and `failed` and includes the sandbox result code when finished.

`params` is a flat `name=value;name=value` string, not JSON, and what a given
skill accepts is not discoverable. Pass it only when the user has told you
what to pass.

Two modes, which change what "done" means:

- **One-shot** skills finish on their own, with a 60-second watchdog.
- **Behaviour** skills run until stopped. There is no watchdog. If you start
  one, say so, because nothing else will end it.

`mpx_stop_skill` is cooperative — the skill gets to clean up, so the robot
settles rather than dropping. It is safe to call when nothing is running.

## Safe mode

A skill can be marked to start at boot. If one crashes the robot three times
running, autorun disables itself and `mpx_list_skills` reports
`safe_mode: true`. That is a protection, not a fault: it is what stops a bad
module from turning the robot into a brick that reboots into the same crash
forever.

If you see it, say plainly that a boot skill has been failing and that the
robot is fine but will not auto-start it any more. Clearing safe mode without
fixing or removing the skill just repeats the loop, so do not offer to clear
it as the first suggestion.

## Encrypted skills

`.mpxe` files are encrypted and bound to this specific robot's UUID. They will
not load on another robot, and there is nothing to be done about that from
here — it is how the marketplace works. If one fails to decrypt, the likely
cause is that it was bought for a different device.
