/*
 * SPDX-FileCopyrightText: 2026 MangDang
 * SPDX-License-Identifier: Apache-2.0
 *
 * mpx_policy: an RL walk policy running on the ESP32-S3 itself.
 *
 * What the Pi runner (omniRL mp3_walk_policy/runner.py) did over the J-PI
 * link, here, on the robot: the same observation, network and action
 * decoding (src/policy_core.c, checked against the Python), driven by a 200 Hz
 * tick with a policy step every 4th tick (50 Hz), and the same sequence:
 * servo configuration -> gyro bias (1 s) -> ramp to the stand (2 s) -> hold
 * -> walk -> ramp to the stand (1 s) -> hold -> limp -> the robot's own gait
 * takes over again. No Wi-Fi in the loop.
 *
 * The policy is a .mpxp file (tools/policy/export_mpxp.py) built into the
 * firmware (rl/policies/default.mpxp). The app drives it through /v1/policy
 * (network/http_policy.cc, the RL Walk page). Ported from mpv2-uros.
 *
 * Any skill, not only walks (docs/RL_SKILL_CONTRACT.md): a version 2 file
 * says what its inputs are and how it runs (continuous, one-shot, after a
 * fall), and the runner follows it, so a new skill made from the existing
 * input blocks needs no firmware change. Version 1 files run as before.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MPX_POLICY_IDLE = 0,
    MPX_POLICY_PREP,       /* taking the robot, servo configuration, gyro bias */
    MPX_POLICY_RAMP_IN,    /* to the stand */
    MPX_POLICY_HOLD_IN,
    MPX_POLICY_RUN,        /* the policy drives the joints */
    MPX_POLICY_RAMP_OUT,
    MPX_POLICY_HOLD_OUT,
    MPX_POLICY_GETUP,      /* the get-up policy drives the joints (after a fall, or the app's Get up) */
    MPX_POLICY_CLIMB,      /* the climb policy drives the joints (the app's Climb: onto a box, then the stand) */
} mpx_policy_state_t;

typedef struct {
    mpx_policy_state_t state;
    char     name[48];          /* the loaded policy */
    char     robot[16];         /* the robot its contract describes */
    bool     omni;
    bool     robot_offsets;     /* calibration: the robot's own (true) or the contract's */
    bool     dry;               /* the current (or last) run touches no servo */
    float    cmd[3];            /* vx, vy (m/s), wz (rad/s), after clamping */
    uint32_t steps;             /* policy steps in this (or the last) run */
    uint32_t late_steps;
    uint32_t forward_us_max;    /* slowest network evaluation */
    uint32_t exchange_us_max;   /* slowest servo exchange (all four boards) */
    uint32_t tick_us_max;       /* slowest tick, start to end: over 5000 the next one is late */
    float    tilt_deg;
    float    temp_max_c;
    float    gyro_bias[3];      /* rad/s, sensor frame */
    char     last_stop[64];     /* why the last run ended */
    /* The get-up policy (policies/getup.mpxp, built in when present). */
    bool     getup_ready;       /* loaded and self-tested */
    char     getup_name[48];
    char     getup_error[64];   /* why the built-in get-up could not be loaded ("" = loaded, or not tried yet) */
    bool     auto_getup;        /* runs started now get up after a fall instead of going limp */
    bool     auto_right;        /* "always gets back up": lying still with nothing running starts the get-up */
    bool     keep_up;           /* this run is Balance + get up's "keep up" (mpx_policy_set_keep_up) */
    bool     stairs;            /* this run is a Stairs run: no get-up (mpx_policy_set_stairs) */
    uint32_t getups;            /* get-ups in this (or the last) run */
    uint32_t getups_ok;         /* ... that reached the stand */
    /* The climb policy (policies/climb.mpxp, built in when present: omniRL climb_track.py --residual-deg,
     * a correction on trajopt's climb7_fast). */
    bool     climb_ready;       /* loaded and self-tested */
    char     climb_name[48];
    float    climb_s;           /* its motion's length, s */
    float    climb_phase;       /* the current (or last) climb's phase, 0..1 */
    /* The walk network's weights as it runs them (APP_POLICY_WEIGHT_BITS,
     * mpx_policy_set_weight_bits()). */
    uint8_t  weight_bits;       /* 32 (the file's floats), 16 or 8 */
    uint32_t weights_bytes;     /* the weights, biases and scales */
    uint32_t weights_internal;  /* ... of which in internal RAM */
    float    weights_worst_deg; /* the self-test against training: largest joint error, deg */
    float    weights_mean_deg;  /* ... and the mean */
    /* Internal RAM (Wi-Fi, the tasks, DMA): now, the lowest since boot, the largest block. */
    uint32_t ram_free, ram_min_free, ram_largest;
    /* The selected skill (the walk slot), as its file describes it: a version 2 file's skill block, a version 1
     * file's from its flags. Kept after the run releases the network, so the app knows what to show. */
    bool     skill_known;       /* false until a policy has been loaded or looked at */
    uint8_t  skill_version;     /* the file's format, 1 or 2 */
    uint8_t  skill_mode;        /* 0 continuous, 1 one-shot, 2 after a fall (policy_core.h POL_MODE_*) */
    uint8_t  skill_command;     /* 0 none, 1 velocity, 2 velocity with the heading held (POL_CMD_*) */
    uint8_t  skill_controls;    /* 0 stick, 1 forward only, 2 Start/Stop only (POL_UI_*) */
    bool     skill_on_stand;    /* the first run on a stand */
    char     skill_title[32];   /* "" for a version 1 file */
    char     skill_summary[96];
    float    skill_length_s;    /* a one-shot's motion; a get-up's phase */
    float    skill_settle_s;    /* a one-shot's settle after it */
    float    skill_max_s;       /* a continuous skill's own longest run (0: until Stop) */
    char     skill_inputs[120]; /* its input blocks, "gyro,gravity,command,..." */
    float    skill_phase;       /* a one-shot run's phase now (or where it ended), 0..1 */
    bool     getup_custom;      /* the get-up is an uploaded one (MPX_POLICY_CUSTOM_GETUP_FILE) */
} mpx_policy_status_t;

/** Load the built-in policy and start the policy task (core 1), lazily.
 * Called from the first actual policy command in http_policy.cc. app_main()
 * and GET status deliberately do not call this: no model loading, self-test,
 * worker tasks or timer exist until the user requests a policy. Initialization
 * suspends and releases AFE; every finished/stopped run releases the complete
 * policy again before restoring audio. Stop also releases an idle load. */
esp_err_t mpx_policy_init(void);

/**
 * Start a run: `seconds` of policy (0 = until stopped), after holding the
 * stand `hold_s` seconds. Refused (with a reason in `why`) if a run is on, the
 * robot is held by ROS, the policy is for another robot (unless `force`), ...
 *
 * `dry` (runner --dry): no servo is touched. The gyro bias, the IMU, the
 * network and the timing are real; the joints are taken to be at the stand.
 * For checking a robot (or a bare board) before anything moves.
 */
esp_err_t mpx_policy_start(float seconds, float hold_s, bool force, bool dry, char *why, int why_len);

/**
 * "Never stays down": with `on`, a walk started from now on that falls (tilt
 * over the walk policy's limit) runs the get-up policy instead of going limp,
 * and walks on once it stands (at most MPX_POLICY_MAX_GETUPS times a run). Off
 * by default and without a get-up policy; false if none is loaded.
 */
#define MPX_POLICY_MAX_GETUPS 3
bool mpx_policy_set_auto_getup(bool on);

/**
 * "Keep up" (Balance + get up): for the next run started, a recovery walk with its get-up only. It gets up after
 * every fall (no limit on falls), and it ends only on Stop or when one get-up fails MPX_POLICY_KEEP_UP_TRIES times
 * in a row (or its time limit passes): late network steps, a short IMU dropout and the app going quiet (the command
 * drops to zero, it keeps balancing) no longer end it. The servo protections (current, temperature, a board that
 * stops answering, a target at a track end) still stop it.
 */
#define MPX_POLICY_KEEP_UP_TRIES 3
void mpx_policy_set_keep_up(bool on);

/**
 * "Stairs" (the RL page's Stairs): for the next run started, no get-up. The walk keeps walking through the pitch of
 * high steps: the recovery walker's fall detector (60 deg held 0.3 s, or 45 deg with a fast turn) is replaced by one
 * that stops (limp) only when the robot lies over, tilt above MPX_POLICY_STAIRS_FALL_DEG for
 * MPX_POLICY_STAIRS_FALL_S. "Always gets back up" then waits until the robot has stood upright again.
 */
#define MPX_POLICY_STAIRS_FALL_DEG 75.0
#define MPX_POLICY_STAIRS_FALL_S   1.0
void mpx_policy_set_stairs(bool on);

/**
 * Run the get-up policy alone: from wherever the robot lies (on its back, a
 * side, ...) to the stand, then the robot is given back standing. Refused like
 * mpx_policy_start(), and without a get-up policy.
 */
esp_err_t mpx_policy_getup(bool force, char *why, int why_len);

/**
 * "Always gets back up" (default: menuconfig APP_POLICY_AUTO_RIGHT): with `on`,
 * whenever no run is on, no move is playing and no host holds the robot, a
 * robot lying still on its back or a side for 0.3 s runs the get-up (as
 * mpx_policy_getup()), at most 3 times until it has been upright again.
 */
void mpx_policy_set_auto_right(bool on);

/** The last get-up's per-servo log on flash (targets, positions, currents every 20 ms), or NULL if none. */
const char *mpx_policy_getup_log_file(void);

/**
 * Climb onto a box (the climb policy, policies/climb.mpxp): the robot stands in front of the box, square to it,
 * its front paws about 3 cm from the box's face (the base 7.4-8.6 cm before it, as in training); it stands up
 * (2 s), holds 1 s, climbs (the motion's length), holds 3 s on top and is given back standing. The tilt stop is
 * the climb policy's (55 deg), the current guard the get-up's. Refused like mpx_policy_start(), and without a
 * climb policy.
 */
esp_err_t mpx_policy_climb(bool force, char *why, int why_len);

/** A graceful stop: ramp to the stand, hold, limp, give the robot back. */
void mpx_policy_stop(const char *reason);

/** The command the policy follows (clamped to the policy's training range). */
void mpx_policy_set_cmd(float vx, float vy, float wz);

/**
 * A dead-man for remote control (the web app): with `ms` > 0, a run that hears
 * no mpx_policy_keepalive() for that long stops gracefully (ramp to the
 * stand, hold, limp), so a locked phone, a closed tab or lost Wi-Fi cannot
 * leave the robot walking. 0 turns it off. Set it
 * before mpx_policy_start(); it holds until changed.
 */
void mpx_policy_set_deadman_ms(uint32_t ms);
void mpx_policy_keepalive(void);

/** The self-test against training's outputs and the time per
 * step on the policy's core. False with no policy or while a run is on. */
bool mpx_policy_selftest(float *max_err, float *us_avg, float *us_max);
/** The same check as at load: `ok` judged for the weights as they run (32-bit:
 * the raw outputs within 1e-4; 16-/8-bit: the joint targets within 0.5 / 5 deg
 * of training's, `worst_deg`), and the weight bits. */
bool mpx_policy_selftest_full(float *max_err, float *worst_deg, int *bits, bool *ok, float *us_avg, float *us_max);

/*
 * The size test: how big a network this robot can run. Networks of the walk's
 * shape (45, h, h, h/2, 12) for growing h, random weights, are placed in
 * memory as a real policy would be (layers, biggest first, in internal RAM
 * while APP_POLICY_INTERNAL_RESERVE_KB stays free, the rest in PSRAM; the
 * loaded walk's own internal copies are released for the test and restored
 * after) and timed on the policy's core, with the data cache flushed before
 * each evaluation as a real run's other tasks would (a 64 KB buffer, taken
 * after the network so it never decides whether one fits). Nothing moves.
 */
#define MPX_POLICY_BENCH_MAX 9
typedef struct {
    uint16_t hidden;            /* h */
    uint32_t params;            /* weights and biases */
    uint32_t bytes;             /* params * 4 */
    uint32_t bytes_internal;    /* of which in internal RAM */
    float    us_avg, us_max;    /* one network evaluation */
    uint32_t fail_bytes;        /* not ok: the block (one layer) that found no room */
    bool     ok;                /* false: out of memory (the sweep stops there) */
    bool     flushed;           /* the cache was flushed before each evaluation */
} mpx_policy_bench_row_t;

typedef struct {
    bool     running;
    bool     done;
    int      n_rows;            /* finished so far */
    int      n_total;
    uint32_t internal_free;     /* bytes, with the walk's internal copies released */
    uint32_t internal_reserve;  /* bytes kept free (APP_POLICY_INTERNAL_RESERVE_KB) */
    uint32_t internal_largest;  /* the largest single free block */
    uint32_t psram_free;
    uint32_t psram_largest;
    uint8_t  bits;              /* the weights tested: 32, 16 or 8 */
    char     error[48];
    mpx_policy_bench_row_t rows[MPX_POLICY_BENCH_MAX];
} mpx_policy_bench_t;

/** Start the size test with `bits` weights (32, 16 or 8; a few seconds, in the
 *  background). Refused while a run is on. */
esp_err_t mpx_policy_bench_start(int bits, char *why, int why_len);

/**
 * Run the walk network with 32-bit (the file's floats), 16- or 8-bit weights
 * from now on (until the next boot: APP_POLICY_WEIGHT_BITS is the default).
 * The built-in policy is placed again and self-tested against training; on a
 * failure (memory, too much rounding) the current weights stay. Idle only.
 */
esp_err_t mpx_policy_set_weight_bits(int bits, char *why, int why_len);

/**
 * The walk policies built into the firmware (main/rl/policies/: "walk" is
 * default.mpxp; "terrain" terrain.mpxp, "sku1" sku1.mpxp and "sku1_terrain"
 * sku1_terrain.mpxp when they are there). Select one (idle only; until the next boot, which starts with the
 * first one trained for APP_POLICY_ROBOT); it is self-tested first and the
 * current one stays on a failure.
 */
int mpx_policy_builtin_count(void);

/**
 * A walk policy uploaded at run time (POST /v1/policy/upload, the SDK's
 * `mpx rl upload`): saved as MPX_POLICY_CUSTOM_FILE and listed after the
 * built-ins as MPX_POLICY_CUSTOM_ID, selected and self-tested like them.
 * Never the default at boot.
 */
#define MPX_POLICY_CUSTOM_ID   "custom"
#define MPX_POLICY_CUSTOM_FILE "/fs/rl_custom.mpxp"
#define MPX_POLICY_CUSTOM_MAX  (2u * 1024u * 1024u)
const char *mpx_policy_builtin_id(int i);
const char *mpx_policy_builtin_current(void);
/* The uploaded walk (MPX_POLICY_CUSTOM_FILE) was written or removed: look it up again. */
void mpx_policy_custom_changed(void);

/**
 * An uploaded get-up (a file whose skill runs after a fall: version 2 mode after_fall, or a version 1 get-up):
 * POST /v1/policy/upload saves it as MPX_POLICY_CUSTOM_GETUP_FILE instead, and it replaces the built-in get-up
 * for the Get up button, "never stays down", Balance + get up and "always gets back up". Removing the file
 * (mpx_policy_forget_getup) brings the built-in one back.
 */
#define MPX_POLICY_CUSTOM_GETUP_FILE "/fs/rl_getup.mpxp"
/** Whether a policy file's first bytes (its header) describe a get-up. */
bool mpx_policy_file_is_getup(const void *head, size_t len);
/** Load the get-up again (the uploaded one if there is one, else the built-in): idle only. On a refusal of the
 *  uploaded file the reason is in `why`, the file is removed and the built-in one stays. */
esp_err_t mpx_policy_reload_getup(char *why, int why_len);
/** Remove the uploaded get-up: the built-in one from now on. Idle only. */
esp_err_t mpx_policy_forget_getup(char *why, int why_len);
esp_err_t mpx_policy_select(const char *id, char *why, int why_len);
void mpx_policy_bench_get(mpx_policy_bench_t *out);

/** The loaded policy's command limits: vx, vy (m/s), wz (rad/s). */
bool mpx_policy_cmd_max(float out[3]);

/** Which calibration the next run uses: the robot's own (true) or the one
 * saved in the policy file (false). The default after loading a policy: the
 * robot's own for a policy trained for this robot, the policy's otherwise.
 * Refused (false) while a run is on. */
bool mpx_policy_set_own_calibration(bool own);

/**
 * A per-step log of the next run (every 20 ms step, all phases but PREP):
 * timing, servo exchange, network time, tracking error, tilt, temperature,
 * current, command. Up to MPX_POLICY_LOG_MAX steps (the rest is dropped and
 * counted). Read it after the run with mpx_policy_log_count()/_row().
 */
#define MPX_POLICY_LOG_MAX 6000
void mpx_policy_set_log(bool on);
size_t mpx_policy_log_count(size_t *dropped);
const char *mpx_policy_log_header(void);
/** Row i as one CSV line (no newline). False past the end or while a run is on. */
bool mpx_policy_log_row(size_t i, char *buf, size_t len);

/**
 * After every logged run the robot prints its summary on the serial port and
 * saves the log as a CSV file on its flash (it outlives a reboot, and a run
 * without Wi-Fi). The file's path when there is one, else NULL; saving: the
 * file is being written now (a run cannot start meanwhile).
 */
const char *mpx_policy_log_file(void);
bool mpx_policy_log_saving(void);
/** Why the last run's (or get-up's) log could not be saved to flash, "" when it was (the status's "log_error"). */
const char *mpx_policy_log_error(void);

bool mpx_policy_active(void);
/** The body's tilt from upright now, deg (0 standing, 180 on its back), measured as a run does; NAN without an IMU sample or a policy. */
float mpx_policy_tilt_now(void);
void mpx_policy_get_status(mpx_policy_status_t *out);
const char *mpx_policy_state_name(mpx_policy_state_t s);

#ifdef __cplusplus
}
#endif
