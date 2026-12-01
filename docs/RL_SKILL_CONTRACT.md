# RL skill contract (`.mpxp` version 2)

The firmware runs **any** RL skill, not only walks: the `.mpxp` file says which inputs its network reads and
how the robot runs it, and the runner (`main/rl/`) follows it. A new skill made from the input blocks below
needs **no firmware change**: train it in mini_pupper_4_rl, `mpx rl export`, `mpx rl upload`, run it from the
app's **Skills → RL skills** or `mpx rl run`.

A firmware change is needed only for a new **input block** (something the robot does not measure yet: foot
contact, a camera, a height scan) or a new **run mode**. Never for a new skill.

## What stays as it was

- The network (fully connected layers, ELU; 32-, 16- or 8-bit weights), its fixtures and the self-test.
- The header: timing, calibration, servo signs, action scale, band, IMU mounting, servo configuration.
- The decoders: the plain one (`pol_decode`), mini_pupper_4_rl's (the DEC1 block: target filter, stance
  offset, joint bounds, fall and hand-back rules) and the climb's reference block.
- **Version 1 files run unchanged.** The firmware builds the same description from their flags
  (`pol_program_v1`), so there is one code path, and a host test proves the inputs are bit for bit the old
  code's (below).

## The file

A version 2 file is a version 1 file with `version = 2` in its header and one more block, **SKL1**, last
(after the fixtures, the climb block and the DEC1 block). Little-endian, every field 4 bytes, 85 words
(`policy_core.h` `mpxp_skill_t`):

| Offset | Field | Meaning |
|---|---|---|
| 0 | `magic` `"SKL1"`, `version` 1, `words` 85 | the block |
| 12 | `title[32]`, `summary[96]` | what the app shows (UTF-8, NUL-terminated) |
| 140 | `mode` | how it runs: 0 continuous, 1 one-shot, 2 after a fall |
| 144 | `command` | where the COMMAND input comes from: 0 none, 1 velocity, 2 velocity with the heading held |
| 148 | `controls` | the app's sheet: 0 stick, 1 forward speed only, 2 Start / Stop only |
| 152 | `ui_flags` | bit 0: lift the robot onto a stand for its first run |
| 156 | `length_s` | one-shot: the motion's length (its phase 0 → 1); get-up: its phase length, for show |
| 160 | `settle_s` | one-shot: the phase held at 1 this long after the motion |
| 164 | `hold_in_s` | one-shot: the stand held before it |
| 168 | `max_s` | continuous: the skill's own longest run (0: until Stop) |
| 172 | `tilt_grace_s` | one-shot: the tilt may be past the stop this long |
| 176 | `n_inputs`, `inputs[16]` | the input blocks, in order: `{uint32 id, float param}` |
| 308 | `reserved[8]` | 0 (a file with one set is refused: it needs newer firmware) |

`pol_parse` refuses anything it does not know (a mode, an input block, a reserved field) with a reason
such as *"unknown input block (newer firmware needed)"*: a file is never misread. Firmware from before the
contract refuses a version 2 file the same way ("unsupported policy file version").

## Input blocks

The network's input is the blocks' values in the file's order: one observation. With a history (the header's
`history` k > 1) the last k observations are stacked **per block**, each block's frames oldest first, as
mjlab and mini_pupper_4_rl's `HistoryStacker` do. The network's input size must be the blocks' sum × the
history (at most 64 floats per observation, 768 in all).

| id | Block | Floats | Value |
|---|---|---|---|
| 1 | `gyro` | 3 | body angular velocity, rad/s, the gyro bias removed |
| 2 | `gravity` | 3 | gravity direction in the body frame, (0, 0, −1) upright |
| 3 | `command` | 3 | (vx, vy, wz) after its source (a forward-only skill: vx, 0, 0) |
| 4 | `phase` | 3 | φ, sin 2πφ, cos 2πφ; φ 0 → 1 over the motion, then held at 1 |
| 5 | `clock` | 2 | sin 2πft, cos 2πft; f = param (Hz, ≤ 10), t from the start of the policy |
| 6 | `joint_pos` | 12 | joint angles about the policy's stand, rad (minus the stance offset) |
| 7 | `joint_vel` | 12 | joint speeds, rad/s (the velocity filter) |
| 8 | `prev_action` | 12 | the previous applied target, action units |
| 9 | `heading_err` | 1 | the heading loop's error clipped to ±0.8 rad, over 0.8 (+ = turn left); 0 while a turn is commanded. mini_pupper_4_rl's `heading_error` |
| 10 | `zero` | param | param zeros (1-48): an input the robot does not have, so the layout lines up |

mini_pupper_4_rl's 45 are `gyro, gravity, command, joint_pos, joint_vel, prev_action`; its get-up has `phase`
in the command's place.

**Where the phase comes from:** a one-shot's own clock (φ = steps × 0.02 s / `length_s`), a get-up's clock
(the DEC1 block's `phase_s`, restarted as its rules say), or the climb's reference. A `phase` input in a
continuous skill is refused.

## Run modes

| Mode | What a run does |
|---|---|
| continuous | servo setup, 1 s gyro bias, ramp to the stand, hold, the policy until Stop, its time or `max_s`, ramp to the stand, hold, the robot's gait again. A walk. mini_pupper_4_rl's fall rules and "never stays down" apply as before. |
| one-shot | the same start (the stand held `hold_in_s`), the policy for `length_s` with its phase 0 → 1, `settle_s` more with the phase at 1, the same end. No get-up, no stairs or keep-up: a fall stops it (limp). The tilt stop with its grace instead of the fall detector. |
| after a fall | a get-up: from wherever the robot lies to the stand, then the hand-back rule. **An uploaded get-up becomes the robot's get-up** (`/fs/rl_getup.mpxp`): the Get up button, "never stays down", Balance + get up and "always gets back up" use it; `POST /v1/policy {"action":"getup_builtin"}` (`mpx rl getup --builtin`) brings the built-in one back. |

## Safety

The file's limits may only be **stricter** than the firmware's. `pol_parse` refuses a file over them, at the
upload, with the reason:

| Limit | Where | Firmware's |
|---|---|---|
| step limit (a target's move per 20 ms step) | header `step_limit_deg` | 30° |
| tilt stop (not a get-up: it starts lying down) | header `tilt_limit_deg` | 75° |
| tilt grace (one-shots) | `tilt_grace_s` | 0.6 s |
| servo current cap | header `cap_ma` | 2000 mA (every shipped policy's) |
| one-shot length, settle, hold | `length_s`, `settle_s`, `hold_in_s` | 10 s, 5 s, 10 s |

Always on, and no file can change them: the 2 s dead-man, the IMU check, the servo temperature stop
(menuconfig `APP_POLICY_TEMP_STOP_C`), the joint band and bounds, the target-near-a-track-end check, the board
checks, the current guards, the dry-run option and Stop.

## Status: `GET /v1/policy`

`"skill"` describes the selected skill (a version 1 file: from its flags; before anything is loaded: the
selected built-in's header), and stays after a run releases the network, so the app knows what to show:

```json
"skill": {"version": 2, "title": "Jump", "summary": "a hop on the spot", "mode": "oneshot",
          "command": "none", "controls": "start_stop", "on_stand": true, "length_s": 1.2, "settle_s": 1.0,
          "max_s": 0, "phase": 0.0, "inputs": ["gyro", "gravity", "phase", "joint_pos", "joint_vel", "prev_action"]},
"getup_custom": false
```

`phase` is a one-shot run's progress. `getup_custom`: the get-up is an uploaded one.

## Who writes what

| | |
|---|---|
| `tools/policy/export_mpxp.py` (and the SDK's vendored copy) | writes SKL1 from the policy's meta: `kind` (walk → continuous, getup → after a fall, climb → one-shot), `history`, `obs_terms_extra`, and for a new kind `skill` (`mode`, `length_s`, `title`, ...) or `obs_terms`; command-line options over it (`--mode`, `--length`, `--inputs`, ...). `--format 1` writes the old file. |
| `mpx rl export / upload / run / getup / status` | the same options; `run` follows `controls` (no `--vx` for a Start / Stop skill), `upload` says where a get-up went |
| the app's Skills sheet (`RLSkillSheet.svelte`) | built from `skill.controls`: the stick, a forward speed or Start / Stop; the uploaded get-up has its own entry |
| `main/rl/policy_core.c` | `pol_parse` (SKL1 and the limits), `pol_program_v1`, `pol_observe_prog`, `pol_hist_stack_prog` |
| `main/rl/policy_run.cc` | the observation from the blocks, one-shots, the uploaded get-up, the status |

## Tests (on a PC)

```bash
cd tools/policy/host_test
python3 test_skill.py /path/to/mini_pupper_4_rl   # builds host_skill with cc, needs numpy
```

- every version 1 layout (8 flag combinations × 7 history lengths, random data): the block-built input is
  **bit for bit** the old code's;
- the built-in policies: parsed, their inputs bit for bit the old code's, self-tests;
- mini_pupper_4_rl's walker and get-up exported in both formats: the same network, decoder and input;
- a one-shot "jump" (no firmware change), a walker with the heading-error input (46 inputs);
- files over the hard limits, with unknown blocks or reserved fields: refused by the exporter and by the robot.
