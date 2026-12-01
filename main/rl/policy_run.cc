/*
 * SPDX-FileCopyrightText: 2026 MangDang
 * SPDX-License-Identifier: Apache-2.0
 *
 * The policy on the robot: omniRL's runner.py (Runner, ObservationBuilder,
 * the run sequence and its stop rules), on a 200 Hz tick here instead of the
 * Pi's STATE stream. The arithmetic is policy_core.c; this file is the timing,
 * the servos and the safety.
 *
 * The network runs in its own task (infer_task, same core, one priority
 * below the tick): a step boundary hands it the observation, the ticks go on
 * (servos, IMU, guards every 5 ms) while it computes, and the first tick after
 * it is done turns its action into servo targets, before that tick's exchange.
 * A network under one tick (today's 31k) lands exactly where it did when it
 * ran inside the tick; a bigger one has most of the 20 ms step, and lands one
 * tick (5 ms) later for each tick it takes. Still running at the next step
 * boundary: that step is late (no new observation), and two in a row stop the
 * run, as before.
 *
 * Servos go through the raw path the Pi's RL link used (robot::host::begin(),
 * driver_board_sync_raw()): the gait is parked, the AT32 boards get absolute
 * targets in their own units (dd) every tick, and robot::host::end() puts the
 * walk's servo gains back and glides the robot into its stand afterwards.
 *
 * Stops, as the runner's:
 *   immediate (limp now): tilt over the policy's limit (low-passed, 0.1 s),
 *     a servo over the current or temperature guard, a board silent;
 *   graceful (ramp to the stand, hold, limp): a stop from the app, the run's time
 *     up, the IMU invalid, a servo at the policy's stop temperature, a
 *     non-finite action, two late steps in a row.
 *
 * The get-up policy (policies/getup.mpxp, omniRL getup.py; built in when the
 * file is there) is a second network with the walk's inputs and outputs and a
 * wider range about the stand. It drives the joints in GETUP: on its own
 * (the app's Get up, mpx_policy_getup(): from wherever the robot lies to the
 * stand, then the robot is given back), or inside a walk with "never stays
 * down" on (mpx_policy_set_auto_getup()): a tilt over the walk's limit starts
 * it instead of going limp, and the walk goes on once the robot stands. GETUP
 * has no tilt stop (lying on the back is where it starts), a higher current
 * guard, and a time limit; the servo, temperature and board guards stay.
 *
 * mini_pupper_4_recovery's walker and get-up (SKU2; files with its decoder
 * block, MPXP_FLAG_DECODER: policies/sku2_recovery.mpxp and getup.mpxp)
 * run as its Pi runner (deploy/runner.py) does, with the numbers the block
 * carries: the robot's own calibration ("use my calibration", the default for
 * this robot; the bounds' track limits move with it) or the file's; the
 * walker's stand 12 deg wider at the abductions and its targets through the
 * joint bounds; a fall
 * from a complementary-filter tilt (60 deg for 0.3 s, or 45 deg turning faster
 * than 2 rad/s) switches to the get-up at the next step, its decoder seeded
 * from the measured pose and its phase clock from 0 (restarted after 1 s at
 * its end while still tilted over 45 deg); 25 steps upright, still and near
 * the stand hand back to the walker, seeded from the pose, the heading held
 * again. No current guard in the get-up (1500 mA for 0.5 s walking), the
 * temperature guard on (APP_POLICY_TEMP_STOP_C: 85 degC stop, 90 for 1 s limp), at most 10
 * get-ups, 20 s each; any stop during the get-up goes limp at once.
 */
#include "mpx_policy.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <sys/stat.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "fs/littlefs_manager.h"
#include "policy_core.h"
#include "robot/driver_board.h"
#include "robot/robot.h"
#include "voice/voice_glue.h"

extern "C" {
extern const uint8_t default_mpxp_start[] asm("_binary_default_mpxp_start");
extern const uint8_t default_mpxp_end[] asm("_binary_default_mpxp_end");
#ifdef MPX_POLICY_HAVE_GETUP
extern const uint8_t getup_mpxp_start[] asm("_binary_getup_mpxp_start");
extern const uint8_t getup_mpxp_end[] asm("_binary_getup_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_GETUP_SKU1
extern const uint8_t getup_sku1_mpxp_start[] asm("_binary_getup_sku1_mpxp_start");
extern const uint8_t getup_sku1_mpxp_end[] asm("_binary_getup_sku1_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_RECOVERY
extern const uint8_t sku1v2_recovery_mpxp_start[] asm("_binary_sku1v2_recovery_mpxp_start");
extern const uint8_t sku1v2_recovery_mpxp_end[] asm("_binary_sku1v2_recovery_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_CLIMB
extern const uint8_t climb_mpxp_start[] asm("_binary_climb_mpxp_start");
extern const uint8_t climb_mpxp_end[] asm("_binary_climb_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_TERRAIN
extern const uint8_t terrain_mpxp_start[] asm("_binary_terrain_mpxp_start");
extern const uint8_t terrain_mpxp_end[] asm("_binary_terrain_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1
extern const uint8_t sku1_mpxp_start[] asm("_binary_sku1_mpxp_start");
extern const uint8_t sku1_mpxp_end[] asm("_binary_sku1_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1_TERRAIN
extern const uint8_t sku1_terrain_mpxp_start[] asm("_binary_sku1_terrain_mpxp_start");
extern const uint8_t sku1_terrain_mpxp_end[] asm("_binary_sku1_terrain_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1_TERR11K
extern const uint8_t sku1_terr11k_mpxp_start[] asm("_binary_sku1_terr11k_mpxp_start");
extern const uint8_t sku1_terr11k_mpxp_end[] asm("_binary_sku1_terr11k_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1_TERR15K
extern const uint8_t sku1_terr15k_mpxp_start[] asm("_binary_sku1_terr15k_mpxp_start");
extern const uint8_t sku1_terr15k_mpxp_end[] asm("_binary_sku1_terr15k_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_STAIRS
extern const uint8_t sku1v2_stairs_mpxp_start[] asm("_binary_sku1v2_stairs_mpxp_start");
extern const uint8_t sku1v2_stairs_mpxp_end[] asm("_binary_sku1v2_stairs_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_405_STAIRS
extern const uint8_t sku1v2_405_stairs_mpxp_start[] asm("_binary_sku1v2_405_stairs_mpxp_start");
extern const uint8_t sku1v2_405_stairs_mpxp_end[] asm("_binary_sku1v2_405_stairs_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_405_WALK
extern const uint8_t sku1v2_405_walk_mpxp_start[] asm("_binary_sku1v2_405_walk_mpxp_start");
extern const uint8_t sku1v2_405_walk_mpxp_end[] asm("_binary_sku1v2_405_walk_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_405V2_STAIRS
extern const uint8_t sku1v2_405v2_stairs_mpxp_start[] asm("_binary_sku1v2_405v2_stairs_mpxp_start");
extern const uint8_t sku1v2_405v2_stairs_mpxp_end[] asm("_binary_sku1v2_405v2_stairs_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU2_STAIRS
extern const uint8_t sku2_stairs_mpxp_start[] asm("_binary_sku2_stairs_mpxp_start");
extern const uint8_t sku2_stairs_mpxp_end[] asm("_binary_sku2_stairs_mpxp_end");
#endif
#ifdef MPX_POLICY_HAVE_SKU2_RECOVERY
extern const uint8_t sku2_recovery_mpxp_start[] asm("_binary_sku2_recovery_mpxp_start");
extern const uint8_t sku2_recovery_mpxp_end[] asm("_binary_sku2_recovery_mpxp_end");
#endif
}

namespace {

const char *TAG = "policy";

constexpr int64_t TICK_US        = 5000;    // the servo tick (runner STATE_DT)
constexpr int     TICKS_PER_STEP = 4;       // 50 Hz policy steps
constexpr double  DEG            = M_PI / 180.0;
constexpr float   BIAS_S = 1.0f, RAMP_IN_S = 2.0f, RAMP_OUT_S = 1.0f, HOLD_OUT_S = 2.0f;
constexpr int64_t IMU_MAX_AGE_US = 30000;   // a sample older than this is a dropout
constexpr double  ACC_DROPOUT_G  = 0.001;   // runner ACC_DROPOUT_MG
// The firmware guard mp4-link and the Pi's RL link apply (rl_link.cc).
constexpr int     GUARD_CUR_MA   = 500;
constexpr int64_t GUARD_CUR_US   = 500000;
// The temperature checks (the start's "wait below", the policy's stop
// temperature, this guard): off unless APP_POLICY_TEMP_GUARD. The temperature
// is still read, shown and logged.
#ifdef CONFIG_APP_POLICY_TEMP_GUARD
constexpr bool    TEMP_GUARD     = true;
#else
constexpr bool    TEMP_GUARD     = false;
#endif
// The limits themselves (menuconfig APP_POLICY_TEMP_STOP_C, default 85 degC; 0 = no temperature check at all), for
// every run that checks (APP_POLICY_TEMP_GUARD, or a recovery policy, which always does): no start with a servo at
// stop - 5 degC or more, the stop (a ramp down; limp in a get-up) at the stop temperature, limp after 1 s at stop + 5.
// They replace the policy files' own (45 / 55 / 60 degC).
#ifndef CONFIG_APP_POLICY_TEMP_STOP_C
#define CONFIG_APP_POLICY_TEMP_STOP_C 85
#endif
constexpr int     TEMP_STOP_C    = CONFIG_APP_POLICY_TEMP_STOP_C;
constexpr bool    TEMP_CHECKS    = TEMP_STOP_C > 0;
constexpr float   TEMP_START_C   = TEMP_STOP_C - 5.0f;
constexpr int     GUARD_TEMP_DC  = (TEMP_STOP_C + 5) * 10;
constexpr int64_t GUARD_TEMP_US  = 1000000;
// During a get-up (MPX_POLICY_GETUP) none of these checks run unless APP_POLICY_TEMP_IN_GETUP: pushing the body
// over heats the servos, and a stop there drops the robot limp halfway up. The walk after it checks again.
#ifdef CONFIG_APP_POLICY_TEMP_IN_GETUP
constexpr bool    TEMP_IN_GETUP  = true;
#else
constexpr bool    TEMP_IN_GETUP  = false;
#endif
constexpr int     BOARD_LOST_TICKS = 20;   // ramps and holds: as rl_link
constexpr int     BOARD_LOST_TICKS_RUN = 2; // the policy: its observation would be stale
// GETUP: pushing the body over loads the servos for longer than a walk does.
constexpr int     GETUP_CUR_MA   = 1000;
constexpr int64_t GETUP_CUR_US   = 1000000;
constexpr float   GETUP_MAX_S    = 10.0f;   // then it gives up (ramp to the stand, limp)
// "Standing": as omniRL getup.py's at_stand, held 0.5 s.
constexpr double  GETUP_OK_TILT_DEG = 12.0;
constexpr double  GETUP_OK_GYRO     = 0.8;  // rad/s
constexpr double  GETUP_OK_RMS_DEG  = 10.0; // joints from the stand, rms
constexpr int     GETUP_OK_STEPS    = 25;
constexpr double  GETUP_PHASE_LYING_DEG = 60.0;   // a tracked get-up motion starts from its beginning beyond this tilt
// CLIMB (the climb policy, omniRL climb_track.py --residual-deg): as trained, the stand held before the trigger,
// the motion (phase 0..1), then holding on top (training's hold_s) before the robot is given back.
constexpr float   CLIMB_HOLD_IN_S = 1.0f;
constexpr float   CLIMB_HOLD_TOP_S = 3.0f;
// A recovery policy's clocks count policy steps of exactly this (the Pi runner's STATE ticks x 4).
constexpr double  STEP_S = TICKS_PER_STEP * TICK_US * 1e-6;
constexpr int     KEEP_UP_LATE_RUN = 25;       // keep up: late policy steps in a row that stop a run (0.5 s)
constexpr int     KEEP_UP_IMU_BAD_TICKS = 50;  // keep up: ticks without a valid IMU sample that stop it (0.25 s)
// Any run: ticks without a valid sample it rides out on the last good one (40 ms). Other work on core 0
// (a flash erase blocks it for up to 20 ms, CONFIG_SPI_FLASH_ERASE_YIELD_DURATION_MS) can delay the IMU
// task past the 30 ms age limit for a tick or two; stopping on the first such tick ended healthy walks.
// A sensor that is really gone still stops the run, within about 70 ms of its last sample.
constexpr int     IMU_BAD_TICKS = 8;

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

// The loaded policy (PSRAM). Replaced only while idle.
const uint8_t *s_file = nullptr;   /* built-ins map directly from firmware */
bool       s_file_owned = false;   /* only heap-copied external files are freed */
bool       s_gu_file_owned = false;
bool       s_cl_file_owned = false;
size_t    s_file_len = 0;
pol_net_t s_net;
float    *s_work = nullptr;
bool      s_builtin = true;
// The layers' own copies (place_layers(): 16- or 8-bit blocks, in internal
// RAM or PSRAM, or float copies in internal RAM; the file itself sits in PSRAM).
void     *s_int_blk[MPXP_MAX_LAYERS] = {};
size_t    s_int_bytes = 0, s_weight_bytes = 0;
// Weights as the network runs them: 32 (the file's floats), 16 or 8 bits.
#ifndef CONFIG_APP_POLICY_WEIGHT_BITS
#define CONFIG_APP_POLICY_WEIGHT_BITS 16
#endif
int       s_bits = CONFIG_APP_POLICY_WEIGHT_BITS;
// The get-up policy (PSRAM; loaded once at init when built in).
pol_net_t s_gu_net;
float    *s_gu_work = nullptr;
void     *s_gu_int_blk[MPXP_MAX_LAYERS] = {};
bool      s_gu_ok = false;
// The climb policy (policies/climb.mpxp), installed like the get-up's.
pol_net_t s_cl_net;
float    *s_cl_work = nullptr;
bool      s_cl_ok = false;
bool      s_auto_getup = false;
bool      s_keep_up = false;      // the next run is a "keep up" one (mpx_policy_set_keep_up)
bool      s_stairs = false;       // the next run is a Stairs one (mpx_policy_set_stairs)

// Requests from other tasks (under s_mux).
bool  s_req_start = false, s_req_stop = false, s_req_dry = false, s_req_getup = false, s_req_climb = false;
bool  s_bench_busy = false;   // the size test (or the Test button) has the network
float s_req_seconds = 0.0f, s_req_hold = 0.0f;
char  s_req_why[64];
// "Always gets back up" (APP_POLICY_AUTO_RIGHT, mpx_policy_set_auto_right()): with nothing driving the legs (no run,
// no move playing, no ROS or other host), a robot lying still on its back or a side for AR_HOLD_US starts the get-up
// on its own (mpx_policy_getup(): from where it lies to the stand, then the robot is given back standing). At most
// AR_TRIES in a row, AR_PAUSE_US apart; the count starts again once it has been upright for AR_UP_US.
#ifdef CONFIG_APP_POLICY_AUTO_RIGHT
constexpr bool    AUTO_RIGHT_DEFAULT = true;
#else
constexpr bool    AUTO_RIGHT_DEFAULT = false;
#endif
constexpr double  AR_TILT_DEG = 60.0;      // lying: a side is 90 deg, the back 180
constexpr double  AR_UP_DEG   = 30.0;      // upright again
constexpr double  AR_GYRO_DPS = 15.0;      // still: not rocking, turned over or carried about
constexpr int64_t AR_HOLD_US  = 300000;    // still that long (its gyro readings are the run's bias)
constexpr int64_t AR_UP_US    = 2000000;
constexpr int64_t AR_PAUSE_US = 3000000;
constexpr int64_t AR_REFUSED_US = 10000000;
constexpr int     AR_TRIES    = 3;
std::atomic<bool> s_auto_right{AUTO_RIGHT_DEFAULT};
// The tick task's own: the run on now was started by it; lying / upright since; the next try not before; tries.
bool     s_ar_run = false;
int64_t  s_ar_since = -1, s_ar_up_since = -1, s_ar_next = 0;
int      s_ar_tries = 0;
// The gyro while lying still (rad/s, sensor frame, summed over the hold): the get-up's bias, so its PREP skips the
// second of "keep still" a run otherwise measures (AR_PREP_S instead: the servos' first answers).
double   s_ar_gsum[3];
int      s_ar_gn = 0;
bool     s_ar_bias_ready = false;
double   s_ar_bias[3];
constexpr float AR_PREP_S = 0.05f;
constexpr int   AR_BIAS_MIN_N = 40;        // 0.2 s of ticks
// The per-step log (mpx_policy_set_log). Written by the tick task during a
// run only; read by others only while idle.
struct LogRec {
    uint32_t t_ms;          // since the run began
    uint32_t dt_us;         // since the previous step
    uint16_t tick_us;       // this step's tick, start to end
    uint16_t ex_us;         // its servo exchange
    uint16_t fwd_us;        // the network (RUN only)
    uint8_t  phase;         // mpx_policy_state_t
    uint8_t  flags;         // bit 0: a tick of this step came late; bits 4..7: fresh legs
    int16_t  tilt_cdeg;
    int16_t  temp_dc;
    int16_t  cur_ma;        // the largest |current| this tick
    int16_t  trk_mean_cdeg; // mean |target - measured| over the joints, 0.01 deg
    int16_t  trk_max_cdeg;
    int16_t  vx_mm, vy_mm;  // command, mm/s
    int16_t  wz_mrad;
};
LogRec  *s_log = nullptr;
size_t   s_log_n = 0, s_log_dropped = 0;
bool     s_log_req = false;   // log the next run
bool     s_log_on = false;    // this run is logged
// After a logged run (after_task): its summary on the serial port, and the
// log saved to flash so it outlives a reboot (or a run without Wi-Fi).
constexpr const char *LOG_FILE = "/fs/rl_last_run.csv";
// The get-up's own log (every logged run that gets up): each servo's target as sent, its measured position (both in
// AT32 dd, 10 per degree) and its current, every 20 ms step in GETUP, up to GU_LOG_MAX steps; saved after the run to
// GU_LOG_FILE (GET /v1/policy/getup_log) with the calibration and bounds in its header, and summarised per servo on
// the serial port. 80 bytes a step, 120 KB of PSRAM, taken at the first logged run.
constexpr const char *GU_LOG_FILE = "/fs/getup_last.csv";
constexpr size_t GU_LOG_MAX = 1500;   // 30 s of get-up
struct GuRec {
    uint32_t t_ms;
    int16_t  tilt_cdeg;
    uint8_t  getup;      // which get-up of the run (1, 2, ...)
    uint8_t  fresh;      // legs answering this tick (bit per board)
    uint16_t tgt[12];    // dd as sent
    uint16_t pos[12];    // dd measured (0: none)
    int16_t  cur[12];    // mA
};
GuRec   *s_gu = nullptr;
size_t   s_gu_n = 0;
char     s_gu_name[48];
double   s_gu_off[12];   // the calibration this run used (deg)
TaskHandle_t s_after = nullptr;
volatile bool s_saving = false;

// voice_glue::hold() can wait about two seconds for the wake front end to
// stop, so it belongs on pol_after, never on the 200 Hz policy tick. A run
// may enter start_run() only once this is HELD; finish() releases the same
// counted hold after robot::host::end(). FAILED rejects the queued run before
// any servo is touched.
enum class AudioHold : uint8_t { FREE, ACQUIRING, HELD, FAILED, RELEASING };
std::atomic<AudioHold> s_audio_hold{AudioHold::FREE};
esp_err_t s_audio_hold_err = ESP_OK;
// Init loads under the audio hold, but must not release it before the HTTP
// request has queued its run. A cancelled or finished request sets this.
std::atomic<bool> s_release_on_idle{false};

bool release_audio_hold()
{
    AudioHold expected = AudioHold::HELD;
    if (!s_audio_hold.compare_exchange_strong(expected, AudioHold::RELEASING)) return false;
    if (s_after) xTaskNotifyGive(s_after);
    return true;
}

// The remote dead-man (mpx_policy_set_deadman_ms), under s_mux.
int64_t s_deadman_us = 0, s_keepalive_us = 0;
float s_cmd[3];
bool  s_use_robot_offsets = false;

mpx_policy_status_t s_st;   // under s_mux
volatile mpx_policy_state_t s_state = MPX_POLICY_IDLE;

TaskHandle_t       s_task  = nullptr;
esp_timer_handle_t s_timer = nullptr;
/* Published only after the walk and every required runtime resource are
 * ready. The mutex itself is static: lazy init allocates no heap object just
 * to serialize two first commands. */
std::atomic<bool>  s_ready{false};
StaticSemaphore_t  s_init_mutex_buf;
SemaphoreHandle_t  s_init_mutex = nullptr;
std::atomic<bool>  s_workers_run{false};
StaticSemaphore_t  s_tick_done_buf, s_infer_done_buf, s_after_done_buf;
SemaphoreHandle_t  s_tick_done, s_infer_done, s_after_done;
std::atomic<uint32_t> s_stop_serial{0};

void policy_lock()
{
    portENTER_CRITICAL(&s_mux);
    if (!s_init_mutex) s_init_mutex = xSemaphoreCreateMutexStatic(&s_init_mutex_buf);
    portEXIT_CRITICAL(&s_mux);
    xSemaphoreTake(s_init_mutex, portMAX_DELAY);
}

void policy_unlock()
{
    xSemaphoreGive(s_init_mutex);
}

esp_err_t policy_acquire_audio()
{
    if (s_audio_hold.load() == AudioHold::HELD) return ESP_OK;
    const esp_err_t err = voice_glue::hold("policy");
    if (err != ESP_OK) {
        voice_glue::release("policy");
        return err;
    }
    const esp_err_t free_err = voice_glue::release_front_end();
    if (free_err != ESP_OK) {
        voice_glue::release("policy");
        return free_err;
    }
    s_audio_hold.store(AudioHold::HELD);
    return ESP_OK;
}

// ── run state (tick task only) ──────────────────────────────────────────
struct Run {
    const pol_net_t *net;             // the network driving the joints: s_net (walk) or s_gu_net (GETUP)
    float    *work;
    bool      getup_only;             // Get up alone: GETUP, then give the robot back
    bool      auto_up;                // never stays down: a fall starts GETUP
    bool      keep_up;                // Balance + get up: only Stop or MPX_POLICY_KEEP_UP_TRIES failed tries end it
    int       gu_tries;               //   the current get-up's failed tries (phase restarts)
    int       imu_bad;                //   consecutive ticks without a valid IMU sample
    bool      deadman_noted;          //   the app went quiet: the command was zeroed (said once)
    bool      stairs;                 // Stairs: no get-up; stops only when it lies over (MPX_POLICY_STAIRS_FALL_*)
    double    st_over_since;          //   when the tilt went over MPX_POLICY_STAIRS_FALL_DEG (-1: not over)
    uint32_t  getups;
    int       gu_steps, gu_ok;        // GETUP: steps so far, consecutive steps standing
    int       gu_pstep, gu_back;      // GETUP_PHASE: steps since the motion (re)started, steps still on the back
    double    gu_phase0;              //   the phase it started at
    bool      climb_only;             // Climb: stand, CLIMB, then give the robot back
    uint32_t  cl_step;                // CLIMB: policy steps since the climb began (its phase step)
    float     seconds, hold_s;
    double    off[POL_N];
    int       stand_dd[POL_N];
    int       target[POL_N];          // what each tick sends
    int       target_sent[POL_N];     // what the last exchange sent (the log's tracking error)
    int       from[POL_N];            // a ramp's start
    int       ramp_k, ramp_n;         // policy-rate steps of a ramp or a hold
    int       sub;                    // ticks into the current 50 Hz step
    uint32_t  steps_left;             // RUN: 0 = until stopped
    bool      unlimited;
    bool      armed;
    // PREP
    int       prep_ticks, syncs;
    double    bias_sum[3];
    int       bias_n;
    double    bias[3];
    bool      pre_bias;               // an "always gets back up" get-up: bias measured by its watcher, short PREP
    // feedback
    uint16_t  pos_dd[POL_N];
    bool      pos_ok[POL_N];          // ever had a fresh reading this run
    int64_t   over_cur_us[POL_N], over_temp_us[POL_N];
    uint16_t  lost[4];
    // observation
    pol_velfilt_t vf;
    pol_decoder_t dec;
    pol_tilt_t    tilt;
    pol_hist_t    hist;               // the observation history (a terrain / stairs walk: 10 steps)
    pol_heading_t hd;                 // the heading loop (MPXP_FLAG_HEADING)
    double    acc[3], gyr[3];         // latest valid sample, sensor frame (g, rad/s)
    bool      imu_ok;
    int32_t   imu_age_ms;             //   age of the newest IMU sample at the last read; -1: never sampled
    int       late_run;
    bool      late_in_step;
    int64_t   t_prev;
    bool      have_host;              // robot::host::begin() succeeded for this run
    bool      dry;                    // no servo is touched (runner --dry)
    bool      dry_tilt_noted;         // dry: "would disarm" said once
    // a one-shot skill (a version 2 file's ONESHOT mode: a jump, a trick): the motion once from the stand, its phase
    // 0 -> 1 over the skill's length, held at 1 while it settles, then back to the stand; its tilt grace
    bool      oneshot;
    uint32_t  run_step;               // policy steps since the driving network began (the phase and CLOCK inputs)
    int64_t   tilt_over_us;           //   how long the tilt has been over the stop (a one-shot's grace)
    // the log
    int64_t   t0_us, last_step_us;
    uint32_t  log_fwd_us;
    bool      log_late;
    // mini_pupper_4_recovery (MPXP_FLAG_DECODER files): its runner's rules
    const mpxp_dec_t *rules;          // fall, tilt filter, hand-back, guards: the walk's block, else the get-up's
    double    off_walk[POL_N];        // the walk's calibration (R.off is the driving network's)
    double    off_gu[POL_N];          // a recovery get-up's: the robot's own, or its file's
    pol_cf_t  cf;                     // estimators.GravityFilter: the tilt the rules use
    pol_fall_t fall;                  // estimators.FallDetector (a recovery walk)
    double    tilt_cf, gyro_norm;     // deg, rad/s
    bool      fall_pending;           // fallen: the get-up takes over at the next step
    uint32_t  ticks;                  // armed ticks (the fall detector's clock)
};
Run R;

// ── the network's task (infer_task) ─────────────────────────────────────
enum : int { JOB_IDLE = 0, JOB_RUNNING = 1, JOB_DONE = 2 };
struct Job {
    const pol_net_t *net;
    float    *work;
    float     obs[POL_IN_MAX];        // dims[0] floats: the observation, or its history
    float     raw[POL_ACT];
    uint32_t  step;                   // CLIMB: the phase step of the observation (pol_climb_action)
    uint32_t  us;                     // the evaluation, start to end (ticks included)
    uint32_t  gen;                    // s_gen when handed over
    std::atomic<int> state{ JOB_IDLE };
};
Job s_job;
TaskHandle_t s_infer = nullptr;
// Bumped on every state change: a result from before one is dropped (a ramp,
// a stop, the walk handing over to the get-up policy and back).
uint32_t s_gen = 0;

void set_state(mpx_policy_state_t s)
{
    ++s_gen;
    s_state = s;
    portENTER_CRITICAL(&s_mux);
    s_st.state = s;
    portEXIT_CRITICAL(&s_mux);
}

void note_stop(const char *why)
{
    portENTER_CRITICAL(&s_mux);
    std::snprintf(s_st.last_stop, sizeof(s_st.last_stop), "%s", why);
    portEXIT_CRITICAL(&s_mux);
}

// ── servos ──────────────────────────────────────────────────────────────

/* One exchange with the boards: every servo POSITION at its target (armed),
 * or HOLD (keep what they were last told). Then read what came back. */
void exchange(bool armed, uint8_t *answered, uint8_t *fresh)
{
    uint16_t mode[POL_N], pos[POL_N];
    int16_t  cur[POL_N];
    const int16_t cap = static_cast<int16_t>(s_net.h->cap_ma);
    for (int i = 0; i < POL_N; ++i) {
        mode[i] = armed ? DB_MODE_POSITION : DB_MODE_HOLD;
        int t = R.target[i];
        if (t < 0) t = 0;
        if (t > 3100) t = 3100;
        pos[i] = static_cast<uint16_t>(t);
        cur[i] = armed ? cap : 0;
        R.target_sent[i] = t;
    }
    driver_board_sync_raw(mode, pos, cur, answered, fresh);
    // Only a leg whose board sent a FRESH reply this exchange: raw_feedback
    // keeps returning the previous values for one that answered stale.
    for (int i = 0; i < POL_N; ++i) {
        uint16_t p = 0;
        if ((*fresh >> (i / 3) & 1u) && driver_board_raw_feedback(i + 1, &p, nullptr, nullptr, nullptr)) {
            R.pos_dd[i] = p;
            R.pos_ok[i] = true;
        }
    }
}

/* Limp every servo where it is (runner Disarm). */
void limp()
{
    uint16_t mode[POL_N], pos[POL_N];
    int16_t  cur[POL_N] = {};
    for (int i = 0; i < POL_N; ++i) {
        uint16_t p = 0;
        mode[i] = DB_MODE_IDLE;
        pos[i] = driver_board_raw_feedback(i + 1, &p, nullptr, nullptr, nullptr) ? p : 1550;
    }
    driver_board_sync_raw(mode, pos, cur, nullptr, nullptr);
}

/* The configuration the policy was identified with, written and read back
 * (runner.preflight refuses to start without it). Returns false if any servo
 * did not take it. */
bool write_servo_config()
{
    const mpxp_header_t *h = s_net.h;
    int bad = 0;
    for (int id = 1; id <= POL_N; ++id) {
        for (uint32_t k = 0; k < h->n_cfg; ++k) {
            const int pid = static_cast<int>(h->cfg[k].param_id);
            const float want = h->cfg[k].value;
            float got = NAN;
            if (!driver_board_set_param(id, pid, want) || !driver_board_get_param(id, pid, &got) ||
                !(std::fabs(got - want) <= 1e-6f + 1e-3f * std::fabs(want))) {
                if (bad++ == 0) ESP_LOGE(TAG, "servo %d parameter %d: wanted %g, reads %g", id, pid, want, got);
            }
        }
    }
    return bad == 0;
}

/* Back to the robot: stop the tick, put the gains back, glide into the stand. */
void finish(const char *why, bool limp_first)
{
    if (limp_first) limp();
    R.armed = false;
    if (R.have_host) robot::host::end();
    R.have_host = false;
    note_stop(why);
    // Busy until the log is summarised and saved (after_task), so nothing
    // (a new run, the app's Wi-Fi restore) sees an idle robot before that.
    const bool save = s_log_on && s_after;
    if (save) s_saving = true;
    set_state(MPX_POLICY_IDLE);
    const bool audio_release_queued = release_audio_hold();
    ESP_LOGW(TAG, "run ended: %s", why);
    {
        /* the run's timing, every run: a late step is one whose 5 ms tick (or more) came late */
        portENTER_CRITICAL(&s_mux);
        const unsigned steps = s_st.steps, late = s_st.late_steps, tick = s_st.tick_us_max;
        const unsigned net = s_st.forward_us_max, ex = s_st.exchange_us_max;
        portEXIT_CRITICAL(&s_mux);
        if (steps) {
            const unsigned pct10 = (late * 1000u + steps / 2) / steps;
            const char *verdict = late == 0 ? "on time" : pct10 <= 10 ? "OK" : "too many late";
            if (late == 0 || pct10 <= 10) {
                ESP_LOGI(TAG, "timing: %u steps, %u late (%u.%u%%, %s); slowest tick %u us (network %u, servos %u)",
                         steps, late, pct10 / 10, pct10 % 10, verdict, tick, net, ex);
            } else {
                ESP_LOGW(TAG, "timing: %u steps, %u late (%u.%u%%, %s); slowest tick %u us (network %u, servos %u)",
                         steps, late, pct10 / 10, pct10 % 10, verdict, tick, net, ex);
            }
        }
    }
    if (save && !audio_release_queued) xTaskNotifyGive(s_after);
}

// ── stops ───────────────────────────────────────────────────────────────

/* A ramp (to the stand) or a hold, counted in policy steps. */
void begin_ramp(mpx_policy_state_t st, float seconds)
{
    std::memcpy(R.from, R.target, sizeof(R.from));
    R.ramp_k = 0;
    R.ramp_n = std::max(1, static_cast<int>(std::lround(seconds / s_net.h->ctrl_dt)));
    R.sub = 0;
    set_state(st);
}

void graceful_stop(const char *why);

/* "IMU sample invalid", with why: how stale the newest sample was (the IMU
 * task did not get to run), never sampled, or an accelerometer reading of 0 g. */
void stop_imu_invalid()
{
    char why[64];
    if (R.imu_age_ms < 0)
        std::snprintf(why, sizeof(why), "IMU sample invalid (no sample yet)");
    else if (R.imu_age_ms * 1000LL > IMU_MAX_AGE_US)
        std::snprintf(why, sizeof(why), "IMU sample invalid (newest is %ld ms old)", static_cast<long>(R.imu_age_ms));
    else
        std::snprintf(why, sizeof(why), "IMU sample invalid (accelerometer reads 0 g)");
    graceful_stop(why);
}

void graceful_stop(const char *why)
{
    const mpx_policy_state_t s = s_state;
    if (s == MPX_POLICY_RAMP_OUT || s == MPX_POLICY_HOLD_OUT) return;   // already on the way down
    note_stop(why);
    ESP_LOGW(TAG, "stopping: %s", why);
    if (s == MPX_POLICY_PREP || !R.armed || R.dry) {
        finish(why, false);
        return;
    }
    if (s == MPX_POLICY_GETUP && R.net && R.net->dec) {
        // recovery runner: during a get-up, limp at once (no ramp from a fallen pose)
        char w[64];
        std::snprintf(w, sizeof(w), "%.40s (in GETUP: limp)", why);
        ESP_LOGE(TAG, "DISARM: %s", w);
        finish(w, true);
        return;
    }
    begin_ramp(MPX_POLICY_RAMP_OUT, RAMP_OUT_S);
}

void immediate_stop(const char *why)
{
    ESP_LOGE(TAG, "DISARM: %s", why);
    finish(why, true);
}

// ── the IMU ─────────────────────────────────────────────────────────────

void read_imu(int64_t now)
{
    const robot::ImuData d = robot::imu_read();
    const double a[3] = { d.ax, d.ay, d.az };
    const double n = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    R.imu_ok = d.seq != 0 && now - d.t_us <= IMU_MAX_AGE_US && n > ACC_DROPOUT_G;
    R.imu_age_ms = d.seq != 0 ? static_cast<int32_t>((now - d.t_us) / 1000) : -1;
    if (R.imu_ok) {
        std::memcpy(R.acc, a, sizeof(R.acc));
        R.gyr[0] = d.gx * DEG;
        R.gyr[1] = d.gy * DEG;
        R.gyr[2] = d.gz * DEG;
    }
}

// ── policy coordinates of what the boards report ────────────────────────
void pos_rel(double rel[POL_N])
{
    const mpxp_header_t *h = s_net.h;
    for (int i = 0; i < POL_N; ++i) rel[i] = pol_rel_from_dd(R.pos_dd[i], h->signs[i], R.off[i]);
}

/* Falls a run gets up from: the recovery rules', else MPX_POLICY_MAX_GETUPS. */
uint32_t max_getups()
{
    return R.rules ? R.rules->max_getups : static_cast<uint32_t>(MPX_POLICY_MAX_GETUPS);
}

/* The rules of a run with a recovery walk or get-up: the walk's block, else the get-up's when it can run. */
const mpxp_dec_t *run_rules()
{
    if (s_net.dec) return s_net.dec;
    if (s_gu_ok && s_gu_net.dec && (R.auto_up || R.getup_only)) return s_gu_net.dec;
    return nullptr;
}

// ── the phases ──────────────────────────────────────────────────────────

void start_run()
{
    float seconds, hold;
    portENTER_CRITICAL(&s_mux);
    if (!s_req_start) {               // cancelled by a stop in the meantime
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    s_req_start = false;
    seconds = s_req_seconds;
    hold = s_req_hold;
    const bool dry = s_req_dry;
    const bool getup_only = s_req_getup;
    s_req_getup = false;
    const bool climb_only = s_req_climb;
    s_req_climb = false;
    s_st.dry = dry;
    s_st.getups = 0;
    s_st.getups_ok = 0;
    s_st.steps = 0;
    s_st.late_steps = 0;
    s_st.forward_us_max = 0;
    s_st.exchange_us_max = 0;
    s_st.tick_us_max = 0;
    s_st.last_stop[0] = '\0';
    portEXIT_CRITICAL(&s_mux);

    std::memset(&R, 0, sizeof(R));
    R.net = &s_net;
    R.work = s_work;
    R.getup_only = getup_only && s_gu_ok;
    // "always gets back up" measured the bias while the robot lay still: the get-up starts after AR_PREP_S
    R.pre_bias = R.getup_only && s_ar_bias_ready;
    if (R.pre_bias) std::memcpy(R.bias, s_ar_bias, sizeof(R.bias));
    s_ar_bias_ready = false;
    R.climb_only = climb_only && s_cl_ok && !R.getup_only;
    // never stays down: with a get-up trained for the walk's robot (and its servo directions)
    R.auto_up = s_auto_getup && s_gu_ok && !getup_only && !R.climb_only &&
                std::strcmp(s_gu_net.h->robot, s_net.h->robot) == 0 &&
                std::memcmp(s_gu_net.h->signs, s_net.h->signs, sizeof(s_net.h->signs)) == 0;
    // Stairs: no get-up, a fall only when it lies over; "always gets back up" waits until it has stood again
    R.stairs = s_stairs && s_net.dec != nullptr && !getup_only && !R.climb_only;
    s_stairs = false;
    R.st_over_since = -1.0;
    if (R.stairs) {
        R.auto_up = false;
        s_ar_tries = AR_TRIES;
        ESP_LOGW(TAG, "stairs: no get-up; stops only past %.0f deg for %.1f s", MPX_POLICY_STAIRS_FALL_DEG,
                 MPX_POLICY_STAIRS_FALL_S);
    }
    // keep up (Balance + get up): a recovery walk that gets up by itself, only
    R.keep_up = s_keep_up && R.auto_up && s_net.dec != nullptr;
    s_keep_up = false;
    // A one-shot skill: from the stand, its motion once (its length, then it settles), back to the stand. No get-up,
    // no stairs or keep up: a fall ends it like any stop; its own hold before it, its own length.
    R.oneshot = s_net.skill && s_net.skill->mode == POL_MODE_ONESHOT && !getup_only && !R.climb_only;
    if (R.oneshot) {
        R.auto_up = R.keep_up = R.stairs = false;
        seconds = s_net.skill->length_s + s_net.skill->settle_s;
        hold = s_net.skill->hold_in_s;
        ESP_LOGW(TAG, "one-shot \"%s\": hold %.1f s, %.2f s motion, %.1f s settle", s_net.skill->title,
                 static_cast<double>(hold), static_cast<double>(s_net.skill->length_s),
                 static_cast<double>(s_net.skill->settle_s));
    } else if (s_net.skill && s_net.skill->mode == POL_MODE_CONTINUOUS && s_net.skill->max_s > 0.0f &&
               !getup_only && !R.climb_only && (seconds <= 0.0f || seconds > s_net.skill->max_s)) {
        seconds = s_net.skill->max_s;   // the skill's own longest run
    }
    portENTER_CRITICAL(&s_mux);
    s_st.keep_up = R.keep_up;
    s_st.stairs = R.stairs;
    s_st.skill_phase = 0.0f;
    portEXIT_CRITICAL(&s_mux);
    if (R.keep_up) ESP_LOGW(TAG, "keep up: gets up after every fall; ends on Stop or %d failed get-up tries",
                            MPX_POLICY_KEEP_UP_TRIES);
    R.seconds = seconds;
    R.hold_s = hold;
    R.dry = dry;
    R.t0_us = R.last_step_us = esp_timer_get_time();
    s_log_on = s_log_req;
    s_log_n = s_log_dropped = 0;
    if (s_log_on && !s_log) {
        s_log = static_cast<LogRec *>(heap_caps_calloc(MPX_POLICY_LOG_MAX, sizeof(LogRec), MALLOC_CAP_SPIRAM));
        if (!s_log) {
            s_log_on = false;
            ESP_LOGW(TAG, "no memory for the run log");
        }
    }
    s_gu_n = 0;
    if (s_log_on && !s_gu && s_gu_ok) {
        s_gu = static_cast<GuRec *>(heap_caps_calloc(GU_LOG_MAX, sizeof(GuRec), MALLOC_CAP_SPIRAM));
        if (!s_gu) ESP_LOGW(TAG, "no memory for the get-up log");
    }
    R.unlimited = seconds <= 0.0f;
    R.steps_left = R.unlimited ? 0
                               : static_cast<uint32_t>(std::max(1L, std::lround(seconds / s_net.h->ctrl_dt)));
    const mpxp_header_t *h = s_net.h;
    // The robot's own calibration or the file's (a recovery policy: its bounds' track limits follow it,
    // pol_bounds_calibrate; mpx_policy_start() has run its decoder self-test on it).
    const bool own = s_use_robot_offsets;
    for (int i = 0; i < POL_N; ++i) {
        R.off[i] = own ? robot::get_offset(i + 1) : h->offsets_deg[i];
        R.off_walk[i] = R.off[i];
        R.off_gu[i] = (own || !s_gu_ok) ? R.off[i] : s_gu_net.h->offsets_deg[i];
        R.stand_dd[i] = own ? pol_dd_from_rel(0.0, h->signs[i], R.off[i]) : h->stand_dd[i];
    }
    if (s_net.dec) {
        pol_bounds_calibrate(&s_net, R.off_walk);
        pol_stand_dd(&s_net, R.off, R.stand_dd);   // the stance offset, through the bounds
    }
    if (s_gu_ok && s_gu_net.dec) pol_bounds_calibrate(&s_gu_net, R.off_gu);
    pol_tilt_init(&R.tilt, h->tilt_tau_s, static_cast<double>(TICK_US) * 1e-6);
    R.rules = run_rules();
    if (R.rules) pol_cf_init(&R.cf, R.rules->cf_tau_s, R.rules->cf_gate_lo_g, R.rules->cf_gate_hi_g);
    pol_fall_reset(&R.fall);
    R.tilt_cf = NAN;
    set_state(MPX_POLICY_PREP);

    // A skill may have been accepted while the audio hold was starting.
    // host::begin() only requests a stop; never overlap its sandbox teardown.
    if (robot::skill_running()) {
        finish("a skill is still running or shutting down", false);
        return;
    }
    if (R.dry) {
        R.t_prev = esp_timer_get_time();
        ESP_LOGW(TAG, "DRY run: %s, no servo is touched; measuring the gyro bias (%.0f s, keep still)",
                 h->name, BIAS_S);
        return;
    }
    // host::begin() parks any gait or move and takes the servo bus. Do not
    // gate on playing_move(): that is display state and can remain "attitude"
    // or "lookpad" after the ordinary gait has been commanded to none.
    if (robot::master_active() || robot::host::active() || !robot::host::begin()) {
        finish("another controller (ROS, a host link) holds the robot", false);
        return;
    }
    R.have_host = true;
    // Pair this with start_skill_async()'s post-acceptance host check. If the
    // two submissions crossed, whichever took ownership second unwinds.
    if (robot::skill_running()) {
        finish("a skill started while the policy was taking the robot", false);
        return;
    }
    driver_board_raw_invalidate();
    if (!write_servo_config()) {
        finish("the servos did not take the policy's configuration", false);
        return;
    }
    R.t_prev = esp_timer_get_time();
    if (R.pre_bias) {
        ESP_LOGW(TAG, "run: %s, servos configured; the gyro bias from lying still, getting up", h->name);
    } else {
        ESP_LOGW(TAG, "run: %s, servos configured; measuring the gyro bias (%.0f s, keep still)",
                 h->name, BIAS_S);
    }
}

void enter_run(bool from_pose = false)
{
    R.net = &s_net;
    R.work = s_work;
    std::memcpy(R.off, R.off_walk, sizeof(R.off));
    // runner.loop: decoder and observation reset at the stand; the history refilled from the first observation,
    // the heading held from here. A recovery walk handed back from its get-up: its decoder seeded from the measured
    // pose (runner.loop: walker_decoder.reset(pos)), the fall detector cleared.
    pol_hist_reset(&R.hist, pol_history(s_net.h));
    pol_heading_reset(&R.hd);
    double rel[POL_N];
    pos_rel(rel);
    pol_decoder_seed(&R.dec, &s_net, from_pose ? rel : nullptr);
    pol_fall_reset(&R.fall);
    R.fall_pending = false;
    pol_vel_reset(&R.vf);
    pol_vel_push(&R.vf, rel);
    R.late_run = 0;
    R.late_in_step = false;
    R.sub = 0;
    R.run_step = 0;
    R.tilt_over_us = 0;
    set_state(MPX_POLICY_RUN);
    ESP_LOGW(TAG, "policy on%s", R.dry ? " (dry: servos untouched)" : "");
}

/* The get-up policy takes over, from wherever the joints are (its decoder
 * starts at the stand, as training's does after a reset). */
void enter_getup()
{
    R.net = &s_gu_net;
    R.work = s_gu_work;
    pol_hist_reset(&R.hist, pol_history(s_gu_net.h));
    // A recovery get-up: the run's calibration for it (the robot's own, or its file's), its decoder seeded from the
    // measured pose (runner.loop: getup.decoder.reset(pos)). Others start at the stand, as omniRL's training does.
    if (s_gu_net.dec) std::memcpy(R.off, R.off_gu, sizeof(R.off));
    double rel[POL_N];
    pos_rel(rel);
    pol_decoder_seed(&R.dec, &s_gu_net, rel);
    R.fall_pending = false;
    pol_vel_reset(&R.vf);
    pol_vel_push(&R.vf, rel);
    R.late_run = 0;
    R.late_in_step = false;
    R.sub = 0;
    R.run_step = 0;
    R.gu_steps = 0;
    R.gu_ok = 0;
    R.gu_pstep = 0;
    R.gu_back = 0;
    R.gu_phase0 = 0.0;
    R.gu_tries = 0;
    ++R.getups;
    portENTER_CRITICAL(&s_mux);
    s_st.getups = R.getups;
    portEXIT_CRITICAL(&s_mux);
    set_state(MPX_POLICY_GETUP);
    ESP_LOGW(TAG, "getting up (%u)%s", static_cast<unsigned>(R.getups), R.dry ? " (dry: servos untouched)" : "");
}

/* The climb policy takes over from the stand (training's trigger: standing in front of the box, phase 0, the
 * decoder at the stand). */
void enter_climb()
{
    R.net = &s_cl_net;
    R.work = s_cl_work;
    pol_hist_reset(&R.hist, pol_history(s_cl_net.h));
    pol_decoder_reset(&R.dec);
    pol_vel_reset(&R.vf);
    double rel[POL_N];
    pos_rel(rel);
    pol_vel_push(&R.vf, rel);
    R.late_run = 0;
    R.late_in_step = false;
    R.sub = 0;
    R.run_step = 0;
    R.cl_step = 0;
    portENTER_CRITICAL(&s_mux);
    s_st.climb_phase = 0.0f;
    portEXIT_CRITICAL(&s_mux);
    set_state(MPX_POLICY_CLIMB);
    ESP_LOGW(TAG, "climbing: %s, %.1f s%s", s_cl_net.h->name, static_cast<double>(s_cl_net.h->cmd_max[0]),
             R.dry ? " (dry: servos untouched)" : "");
}

void tick_prep()
{
    uint8_t answered = 0, fresh = 0;
    if (!R.dry) exchange(false, &answered, &fresh);
    if (++R.syncs < 3) return;   // the first replies can still be configuration echoes
    if (R.imu_ok) {
        for (int k = 0; k < 3; ++k) R.bias_sum[k] += R.gyr[k];
        ++R.bias_n;
    }
    const int prep_need = static_cast<int>((R.pre_bias ? AR_PREP_S : BIAS_S) * 1e6f / TICK_US);
    if (++R.prep_ticks < prep_need) return;

    if (R.dry) {
        if (R.bias_n < static_cast<int>(0.5 * BIAS_S * 1e6 / TICK_US)) {
            finish("too few valid IMU samples for the gyro bias", false);
            return;
        }
        for (int k = 0; k < 3; ++k) R.bias[k] = R.bias_sum[k] / R.bias_n;
        portENTER_CRITICAL(&s_mux);
        for (int k = 0; k < 3; ++k) s_st.gyro_bias[k] = static_cast<float>(R.bias[k]);
        portEXIT_CRITICAL(&s_mux);
        // The joints are taken to be at the stand.
        for (int i = 0; i < POL_N; ++i) {
            R.pos_dd[i] = static_cast<uint16_t>(R.stand_dd[i]);
            R.target[i] = R.stand_dd[i];
        }
        R.t_prev = esp_timer_get_time();
        ESP_LOGW(TAG, "gyro bias %.4f %.4f %.4f rad/s", R.bias[0], R.bias[1], R.bias[2]);
        if (R.getup_only) enter_getup();
        else if (R.climb_only) enter_climb();
        else enter_run();
        return;
    }
    if (answered != 0x0F || fresh != 0x0F) {
        finish("a driver board does not answer", false);
        return;
    }
    for (int i = 0; i < POL_N; ++i) {
        if (!R.pos_ok[i]) {
            finish("a servo reports no position", false);
            return;
        }
        int16_t t = 0;
        driver_board_raw_feedback(i + 1, nullptr, nullptr, &t, nullptr);
        // The "wait below" only with APP_POLICY_TEMP_GUARD: a recovery run starts whatever the temperature (its walk
        // still stops at APP_POLICY_TEMP_STOP_C). One reading here, unchecked for freshness, so a glitch could block it.
        const float t_start = TEMP_START_C;
        if (TEMP_CHECKS && TEMP_GUARD && t >= static_cast<int16_t>(t_start * 10.0f) && t < 1500) {
            char why[64];
            std::snprintf(why, sizeof(why), "servo %d at %.1f degC: wait below %.0f", i + 1, t / 10.0,
                          static_cast<double>(t_start));
            finish(why, false);
            return;
        }
    }
    if (!R.pre_bias) {
        if (R.bias_n < static_cast<int>(0.5 * BIAS_S * 1e6 / TICK_US)) {
            finish("too few valid IMU samples for the gyro bias", false);
            return;
        }
        for (int k = 0; k < 3; ++k) R.bias[k] = R.bias_sum[k] / R.bias_n;
    }
    portENTER_CRITICAL(&s_mux);
    for (int k = 0; k < 3; ++k) s_st.gyro_bias[k] = static_cast<float>(R.bias[k]);
    portEXIT_CRITICAL(&s_mux);

    // The ramp starts where the legs are.
    for (int i = 0; i < POL_N; ++i) R.target[i] = R.pos_dd[i];
    R.armed = true;
    R.t_prev = esp_timer_get_time();   // the guards count from the first armed tick
    if (R.getup_only) {
        ESP_LOGW(TAG, "gyro bias %.4f %.4f %.4f rad/s; getting up", R.bias[0], R.bias[1], R.bias[2]);
        enter_getup();
        return;
    }
    begin_ramp(MPX_POLICY_RAMP_IN, RAMP_IN_S);
    ESP_LOGW(TAG, "gyro bias %.4f %.4f %.4f rad/s; ramping to the stand%s", R.bias[0], R.bias[1], R.bias[2],
             R.climb_only ? " (then the climb)" : "");
}

void policy_apply();

/* Every tick of a RUN with a heading loop: the heading integrated from the gyro about the low-passed gravity
 * (runner.HeadingLoop.push, every STATE frame). */
void heading_tick()
{
    const mpxp_header_t *h = s_net.h;
    const bool rec_loop = s_net.dec && s_net.dec->heading_wz_max > 0.0f;   // the recovery runner's --heading-loop
    if (!h || !((h->flags & MPXP_FLAG_HEADING) || rec_loop) || !R.imu_ok) return;
    double gb[3], grav[3];
    pol_gyro_body(h, R.gyr, R.bias, gb);
    if (!pol_gravity_body(h, R.acc, grav)) return;
    pol_heading_push(&R.hd, gb, grav, static_cast<double>(h->state_dt));
}

/* A policy step (runner.loop body). */
void policy_step()
{
    // An answer that came in during this tick (while its exchange waited on
    // the servo bus) goes in first: the observation carries the last action.
    if (s_job.state.load() == JOB_DONE) {
        policy_apply();
        if (s_state != MPX_POLICY_RUN && s_state != MPX_POLICY_GETUP && s_state != MPX_POLICY_CLIMB) return;
    }
    const pol_net_t *net = R.net;
    const mpxp_header_t *h = net->h;
    float cmdf[3];
    portENTER_CRITICAL(&s_mux);
    std::memcpy(cmdf, s_cmd, sizeof(cmdf));
    portEXIT_CRITICAL(&s_mux);
    double cmd[3] = { cmdf[0], cmdf[1], cmdf[2] };
    if (!(h->flags & MPXP_FLAG_OMNI)) cmd[1] = cmd[2] = 0.0;
    if (h->flags & MPXP_FLAG_HEADING) {
        // A terrain / stairs walk was trained with its yaw rate from a heading loop (runner.HeadingLoop): the
        // app's turn steers (and the heading it ends on is held from then on); no turn: back to the held heading.
        if (std::fabs(cmd[2]) > 0.02) pol_heading_reset(&R.hd);
        else cmd[2] = pol_heading_wz(&R.hd, h->ctrl_dt, h->cmd_max[2]);
        if (cmd[0] < 0.0) cmd[0] = 0.0;                              // trained forward only (0 .. cmd_max[0])
        cmd[1] = 0.0;
    }
    if (net->dec && !(h->flags & MPXP_FLAG_GETUP) && net->dec->heading_wz_max > 0.0f) {
        // the recovery walker (omni): the stick's vx, vy as they are; no turn on the stick: the heading loop's yaw
        // rate (runner.HeadingLoop, wz_max 0.4), a turn: sent alone, and the heading it ends on held from then on
        if (std::fabs(cmd[2]) > 0.02) pol_heading_reset(&R.hd);
        else cmd[2] = pol_heading_wz(&R.hd, h->ctrl_dt, net->dec->heading_wz_max);
    }
    // The phase clock (the PHASE input; a version 1 file had it in its command inputs, pol_program_v1).
    double phase[3] = { 0.0, 0.0, 0.0 };
    auto set_phase = [&phase](double ph) {
        phase[0] = ph;
        phase[1] = std::sin(2.0 * M_PI * ph);
        phase[2] = std::cos(2.0 * M_PI * ph);
    };
    if ((h->flags & MPXP_FLAG_GETUP) && net->dec) {
        // the recovery get-up's clock: phi = t / getup_phase_s from this attempt's start, held at 1 (estimators.getup_phase)
        double ph = R.gu_pstep * STEP_S / static_cast<double>(net->dec->phase_s);
        if (ph > 1.0) ph = 1.0;
        set_phase(ph);
    } else if ((h->flags & MPXP_FLAG_GETUP) && (h->flags & MPXP_FLAG_GETUP_PHASE) && h->cmd_max[0] > 0.0f) {
        // a tracked get-up's motion (getup_track.py obs_phase); without the phase flag a get-up has zeros there
        double ph = R.gu_phase0 + R.gu_pstep * h->ctrl_dt / h->cmd_max[0];
        if (ph > 1.0) ph = 1.0;
        set_phase(ph);
    }
    if (h->flags & MPXP_FLAG_CLIMB) {
        // climb_track.py obs_phase: phi = steps since the trigger / (rows - 1), capped at 1
        double ph = static_cast<double>(R.cl_step) * h->ctrl_dt / h->cmd_max[0];
        if (ph > 1.0) ph = 1.0;
        set_phase(ph);
        portENTER_CRITICAL(&s_mux);
        s_st.climb_phase = static_cast<float>(ph);
        portEXIT_CRITICAL(&s_mux);
    } else if (R.oneshot && s_state == MPX_POLICY_RUN && net->skill) {
        // a one-shot skill: phi 0 -> 1 over its length from the first step, then held at 1 while it settles
        double ph = static_cast<double>(R.run_step) * h->ctrl_dt / static_cast<double>(net->skill->length_s);
        if (ph > 1.0) ph = 1.0;
        set_phase(ph);
        portENTER_CRITICAL(&s_mux);
        s_st.skill_phase = static_cast<float>(ph);
        portEXIT_CRITICAL(&s_mux);
    }

    double rel[POL_N], vel[POL_N];
    pol_obs_src_t src;
    pol_gyro_body(h, R.gyr, R.bias, src.gyro);
    pol_gravity_body(h, R.acc, src.gravity);
    std::memcpy(src.cmd, cmd, sizeof(cmd));
    std::memcpy(src.phase, phase, sizeof(phase));
    src.t_s = static_cast<double>(R.run_step) * h->ctrl_dt;
    src.heading_err = R.hd.err;   // set by pol_heading_wz() this step; 0 after a reset (a turn) or without the loop
    pos_rel(rel);
    if (net->dec)   // a recovery policy observes its positions about its own stand (the stance offset)
        for (int i = 0; i < POL_N; ++i) rel[i] -= pol_obs_offset(net, i);
    pol_vel_get(&R.vf, vel);
    src.pos = rel;
    src.vel = vel;
    src.prev_action = R.dec.prev_action;
    if (s_job.state.load() == JOB_RUNNING) {
        // The last step's network is not done: no new observation this step,
        // the joints keep the last targets.
        R.late_in_step = true;
        R.log_late = true;
    } else {
        // The observation from the file's input blocks (a version 1 file: the same 45 floats as ever), then its
        // history stacked per block (contract.py HistoryStacker).
        float obs1[POL_OBS_MAX];
        pol_observe_prog(&net->prog, &src, obs1);
        if (pol_history(h) > 1) pol_hist_stack_prog(&R.hist, &net->prog, obs1, s_job.obs);
        else std::memcpy(s_job.obs, obs1, sizeof(float) * static_cast<size_t>(net->prog.frame));
        s_job.net = net;
        s_job.work = R.work;
        s_job.step = R.cl_step;
        s_job.gen = s_gen;
        s_job.state.store(JOB_RUNNING);
        xTaskNotifyGive(s_infer);
    }
    ++R.run_step;

    R.late_run = R.late_in_step ? R.late_run + 1 : 0;
    portENTER_CRITICAL(&s_mux);
    s_st.steps++;
    if (R.late_in_step) s_st.late_steps++;
    portEXIT_CRITICAL(&s_mux);
    R.late_in_step = false;
    // keep up: a late step only holds the last targets 20 ms longer; give up on the timing only after half a second
    if (R.late_run >= (R.keep_up ? KEEP_UP_LATE_RUN : 2))
        graceful_stop(R.keep_up ? "late policy steps for 0.5 s" : "two late steps in a row");
}

/* The network's answer, at the start of the first tick after it is done (so
 * that tick's exchange sends it): the action decoded into servo targets. */
void policy_apply()
{
    if (s_job.state.load() != JOB_DONE) return;
    const bool ours = s_job.gen == s_gen &&
                      (s_state == MPX_POLICY_RUN || s_state == MPX_POLICY_GETUP || s_state == MPX_POLICY_CLIMB);
    const uint32_t step = s_job.step;
    const uint32_t us = s_job.us;
    float raw[POL_ACT];
    std::memcpy(raw, s_job.raw, sizeof(raw));
    const pol_net_t *net = s_job.net;
    s_job.state.store(JOB_IDLE);
    if (!ours) return;
    R.log_fwd_us = us;
    portENTER_CRITICAL(&s_mux);
    if (us > s_st.forward_us_max) s_st.forward_us_max = us;
    portEXIT_CRITICAL(&s_mux);
    for (int i = 0; i < POL_ACT; ++i) {
        if (!std::isfinite(raw[i])) {
            graceful_stop("non-finite action");
            return;
        }
    }
    if (net->h->flags & MPXP_FLAG_CLIMB) {
        // the correction on the reference's next servo command (climb_track.py ResidualServoAction)
        float full[POL_ACT];
        pol_climb_action(net, step, raw, full);
        pol_decode(&R.dec, net->h, R.off, full, R.target);
        return;
    }
    pol_decode_net(&R.dec, net, R.off, raw, R.target);   // a recovery policy's decoder, else pol_decode()
    if (net->dec) {
        // recovery checks.target_refusal: no target within target_end_deg of a track end (by construction never)
        const double m = 10.0 * static_cast<double>(net->dec->target_end_deg);
        for (int i = 0; i < POL_ACT; ++i) {
            if (R.target[i] < m || R.target[i] > 3100.0 - m) {
                char why[64];
                std::snprintf(why, sizeof(why), "target check: servo %d at %d dd, near its track end", i + 1,
                              R.target[i]);
                if (R.dry) graceful_stop(why);
                else immediate_stop(why);
                return;
            }
        }
    }
}

void infer_task(void *)
{
    while (s_workers_run.load(std::memory_order_acquire)) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        if (!s_workers_run.load(std::memory_order_acquire)) break;
        if (s_job.state.load() != JOB_RUNNING) continue;
        const int64_t t0 = esp_timer_get_time();
        pol_forward(s_job.net, s_job.obs, s_job.raw, s_job.work);
        s_job.us = static_cast<uint32_t>(esp_timer_get_time() - t0);
        s_job.state.store(JOB_DONE);
    }
    xSemaphoreGive(s_infer_done);
    vTaskDelete(NULL);
}

/* A GETUP step: the get-up network, then is the robot standing (upright,
 * still, the joints near the stand, for GETUP_OK_STEPS steps)? Then back to
 * the walk, or (Get up alone) to the stand and the end of the run. */
/* A GETUP step of a recovery get-up (runner.loop's MODE_GETUP branch, then its step): from the second step on, the
 * hand-back (the filtered tilt, |gyro| and the pose's rms from the stand, held handback_steps steps: the walk takes
 * over in this same step, seeded from the pose), the time limit (limp) and the phase clock's retry; then the network
 * at the clock's phase. */
void getup_step_rec()
{
    const mpxp_dec_t *g = s_gu_net.dec;
    const mpxp_dec_t *r = R.rules ? R.rules : g;
    if (R.gu_steps > 0) {
        double rel[POL_N], r2 = 0.0;
        pos_rel(rel);
        for (int i = 0; i < POL_N; ++i) r2 += rel[i] * rel[i];
        const bool ok = R.tilt_cf < r->handback_tilt_deg && R.gyro_norm < r->handback_gyro &&
                        std::sqrt(r2 / POL_N) / DEG < r->handback_rms_deg;
        R.gu_ok = ok ? R.gu_ok + 1 : 0;
        const double t_in = R.gu_steps * STEP_S;
        if (R.gu_ok >= static_cast<int>(r->handback_steps)) {
            portENTER_CRITICAL(&s_mux);
            s_st.getups_ok++;
            portEXIT_CRITICAL(&s_mux);
            ESP_LOGW(TAG, "hand-back after %.2f s in GETUP %u", t_in, static_cast<unsigned>(R.getups));
            if (R.getup_only) {
                // Get up alone: the robot stands, so the ramp to the walk's stand (graceful_stop would go limp in GETUP)
                if (R.dry) {
                    graceful_stop("stood up");
                } else {
                    note_stop("stood up");
                    begin_ramp(MPX_POLICY_RAMP_OUT, RAMP_OUT_S);
                }
                return;
            }
            enter_run(true);
            policy_step();
            return;
        }
        if (t_in > static_cast<double>(g->getup_timeout_s)) {
            char why[64];
            std::snprintf(why, sizeof(why), "get-up: not up after %.0f s (limp)", static_cast<double>(g->getup_timeout_s));
            if (R.dry) graceful_stop(why);
            else immediate_stop(why);
            return;
        }
        if (g->phase_restart_s > 0.0f &&
            R.gu_pstep * STEP_S >= static_cast<double>(g->phase_s + g->phase_restart_s) - 1e-9 &&
            R.tilt_cf > static_cast<double>(g->phase_restart_tilt_deg)) {
            ESP_LOGW(TAG, "GETUP %u: phase restarted after %.2f s (tilt %.0f deg)", static_cast<unsigned>(R.getups),
                     t_in, R.tilt_cf);
            // keep up: this try failed; after MPX_POLICY_KEEP_UP_TRIES of them, give up (limp)
            if (R.keep_up && ++R.gu_tries >= MPX_POLICY_KEEP_UP_TRIES) {
                char why[64];
                std::snprintf(why, sizeof(why), "get-up: %d tries, not up (limp)", R.gu_tries);
                if (R.dry) graceful_stop(why);
                else immediate_stop(why);
                return;
            }
            R.gu_pstep = 0;
        }
    }
    policy_step();
    if (s_state != MPX_POLICY_GETUP) return;
    ++R.gu_steps;
    ++R.gu_pstep;
}

void getup_step(double tilt)
{
    if (s_gu_net.dec) {
        getup_step_rec();
        return;
    }
    const mpxp_header_t *gh = s_gu_net.h;
    const bool phased = (gh->flags & MPXP_FLAG_GETUP_PHASE) != 0;
    if (phased && R.gu_steps == 0) {
        // where the motion starts, as in training: from its beginning when the robot lies tilted more than
        // 60 deg (on the back or a side), at its upright part when it is roughly upright already
        const bool lying = !std::isfinite(tilt) || tilt > GETUP_PHASE_LYING_DEG;
        R.gu_phase0 = lying ? 0.0 : static_cast<double>(gh->cmd_max[1]);
        ESP_LOGW(TAG, "get-up motion from phase %.2f (tilt %.0f deg)", R.gu_phase0, tilt);
    }
    policy_step();
    if (s_state != MPX_POLICY_GETUP) return;
    ++R.gu_steps;
    ++R.gu_pstep;
    if (phased && R.gu_pstep * gh->ctrl_dt >= gh->cmd_max[0]) {
        // the motion is over: still on the back for a second, start it again
        R.gu_back = (std::isfinite(tilt) && tilt > GETUP_PHASE_LYING_DEG) ? R.gu_back + 1 : 0;
        if (R.gu_back * gh->ctrl_dt >= 1.0) {
            ESP_LOGW(TAG, "still lying (tilt %.0f deg): the get-up motion again", tilt);
            R.gu_phase0 = 0.0;
            R.gu_pstep = 0;
            R.gu_back = 0;
        }
    }
    double g2 = 0.0, r2 = 0.0, rel[POL_N];
    for (int k = 0; k < 3; ++k) g2 += (R.gyr[k] - R.bias[k]) * (R.gyr[k] - R.bias[k]);
    pos_rel(rel);
    for (int i = 0; i < POL_N; ++i) r2 += rel[i] * rel[i];
    const bool ok = std::isfinite(tilt) && tilt < GETUP_OK_TILT_DEG && g2 < GETUP_OK_GYRO * GETUP_OK_GYRO &&
                    std::sqrt(r2 / POL_N) < GETUP_OK_RMS_DEG * DEG;
    R.gu_ok = ok ? R.gu_ok + 1 : 0;
    if (R.gu_ok >= GETUP_OK_STEPS) {
        portENTER_CRITICAL(&s_mux);
        s_st.getups_ok++;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "standing again after %.1f s", R.gu_steps * s_gu_net.h->ctrl_dt);
        if (R.getup_only) {
            graceful_stop("stood up");
        } else {
            enter_run();
            ESP_LOGW(TAG, "walking on");
        }
        return;
    }
    if (R.gu_steps * s_gu_net.h->ctrl_dt > GETUP_MAX_S) {
        char why[64];
        std::snprintf(why, sizeof(why), "could not get up in %.0f s", static_cast<double>(GETUP_MAX_S));
        graceful_stop(why);
    }
}

/* A CLIMB step: the climb network at the climb's phase; after the motion and the hold on top, the robot is
 * given back (ramp to the stand it already nearly is in, hold, limp). */
void climb_step()
{
    policy_step();
    if (s_state != MPX_POLICY_CLIMB) return;
    ++R.cl_step;
    const mpxp_header_t *ch = s_cl_net.h;
    if (R.cl_step * ch->ctrl_dt >= ch->cmd_max[0] + CLIMB_HOLD_TOP_S) {
        ESP_LOGW(TAG, "climb done (%.1f s)", R.cl_step * static_cast<double>(ch->ctrl_dt));
        graceful_stop("climbed");
    }
}

int16_t clamp16(double v)
{
    return static_cast<int16_t>(v > 32767 ? 32767 : v < -32768 ? -32768 : std::lround(v));
}

/* One log record per step (every 4th tick), at the end of the step's tick. */
void log_step(int64_t tick_start, mpx_policy_state_t phase, uint32_t ex_us, uint8_t fresh,
              double tilt, float tmax, int cur_max)
{
    if (!s_log_on) return;
    const int64_t now = esp_timer_get_time();
    if (phase == MPX_POLICY_GETUP && s_gu && s_gu_n < GU_LOG_MAX) {
        if (s_gu_n == 0) {
            std::snprintf(s_gu_name, sizeof(s_gu_name), "%s", s_gu_net.h ? s_gu_net.h->name : "?");
            for (int i = 0; i < POL_N; ++i) s_gu_off[i] = R.off[i];
        }
        GuRec &g = s_gu[s_gu_n++];
        g.t_ms = static_cast<uint32_t>((now - R.t0_us) / 1000);
        g.tilt_cdeg = std::isfinite(tilt) ? clamp16(tilt * 100.0) : INT16_MIN;
        g.getup = static_cast<uint8_t>(std::min<uint32_t>(R.getups, 255));
        g.fresh = fresh;
        for (int i = 0; i < POL_N; ++i) {
            g.tgt[i] = static_cast<uint16_t>(R.target_sent[i] < 0 ? 0 : R.target_sent[i]);
            g.pos[i] = R.pos_ok[i] ? R.pos_dd[i] : 0;
            int16_t c = 0;
            g.cur[i] = driver_board_raw_feedback(i + 1, nullptr, &c, nullptr, nullptr) ? c : 0;
        }
    }
    if (s_log_n >= MPX_POLICY_LOG_MAX) {
        ++s_log_dropped;
        return;
    }
    LogRec &r = s_log[s_log_n++];
    r.t_ms = static_cast<uint32_t>((now - R.t0_us) / 1000);
    r.dt_us = static_cast<uint32_t>(tick_start - R.last_step_us);
    R.last_step_us = tick_start;
    r.tick_us = static_cast<uint16_t>(std::min<int64_t>(now - tick_start, 65535));
    r.ex_us = static_cast<uint16_t>(std::min<uint32_t>(ex_us, 65535));
    r.fwd_us = static_cast<uint16_t>(phase == MPX_POLICY_RUN || phase == MPX_POLICY_GETUP || phase == MPX_POLICY_CLIMB
                                         ? std::min<uint32_t>(R.log_fwd_us, 65535) : 0);
    r.phase = static_cast<uint8_t>(phase);
    r.flags = static_cast<uint8_t>((R.log_late ? 1u : 0u) | ((fresh & 0x0Fu) << 4));
    R.log_late = false;
    r.tilt_cdeg = std::isfinite(tilt) ? clamp16(tilt * 100.0) : INT16_MIN;
    r.temp_dc = clamp16(tmax * 10.0f);
    r.cur_ma = clamp16(cur_max);
    // How far the servos are from what they were last told (dd: 10 per degree).
    double sum = 0.0, mx = 0.0;
    int n = 0;
    if (!R.dry) {
        for (int i = 0; i < POL_N; ++i) {
            if (!R.pos_ok[i]) continue;
            const double e = std::fabs(static_cast<double>(R.target_sent[i]) - R.pos_dd[i]) / 10.0;
            sum += e;
            mx = std::max(mx, e);
            ++n;
        }
    }
    r.trk_mean_cdeg = clamp16(n ? sum / n * 100.0 : 0.0);
    r.trk_max_cdeg = clamp16(mx * 100.0);
    float c[3];
    portENTER_CRITICAL(&s_mux);
    std::memcpy(c, s_cmd, sizeof(c));
    portEXIT_CRITICAL(&s_mux);
    r.vx_mm = clamp16(c[0] * 1000.0f);
    r.vy_mm = clamp16(c[1] * 1000.0f);
    r.wz_mrad = clamp16(c[2] * 1000.0f);
}

/* Every tick of a run with recovery rules (runner.imu_update): the complementary-filter tilt from the body-frame gyro
 * and accelerometer, |gyro|, and while the walk's side has the robot (the ramps and holds included) the fall
 * detector. */
void rec_imu_tick(uint32_t missed, mpx_policy_state_t st)
{
    const uint32_t gap = 1 + missed;
    R.ticks += gap;
    if (!R.rules || !R.imu_ok) return;
    const mpxp_header_t *h = s_net.h;
    double gb[3], ab[3];
    pol_gyro_body(h, R.gyr, R.bias, gb);
    for (int r = 0; r < 3; ++r)
        ab[r] = h->imu_R[3 * r] * R.acc[0] + h->imu_R[3 * r + 1] * R.acc[1] + h->imu_R[3 * r + 2] * R.acc[2];
    R.tilt_cf = pol_cf_update(&R.cf, gb, ab, std::min<uint32_t>(gap, 20) * (TICK_US * 1e-6));
    R.gyro_norm = std::sqrt(gb[0] * gb[0] + gb[1] * gb[1] + gb[2] * gb[2]);
    // the walk's side of the run (runner MODE_WALK: its stand ramp and the ramp down after a stop included)
    const bool walking = st == MPX_POLICY_RUN || st == MPX_POLICY_RAMP_IN || st == MPX_POLICY_HOLD_IN ||
                         st == MPX_POLICY_RAMP_OUT || st == MPX_POLICY_HOLD_OUT;
    if (walking && s_net.dec && R.stairs) {
        // Stairs: high steps pitch the body; only lying over for a while is a fall (then limp, no get-up)
        const double t = R.ticks * (TICK_US * 1e-6);
        if (R.tilt_cf > MPX_POLICY_STAIRS_FALL_DEG) {
            if (R.st_over_since < 0.0) R.st_over_since = t;
            if (t - R.st_over_since >= MPX_POLICY_STAIRS_FALL_S && !R.fall_pending) {
                R.fall_pending = true;
                ESP_LOGW(TAG, "stairs: lying over (tilt %.0f deg)", R.tilt_cf);
            }
        } else {
            R.st_over_since = -1.0;
        }
        return;
    }
    // (a one-shot has the tilt stop and its grace instead: tick_armed)
    if (walking && s_net.dec && !R.oneshot &&
        pol_fall_update(&R.fall, R.rules, R.tilt_cf, R.gyro_norm, R.ticks * (TICK_US * 1e-6)) && !R.fall_pending) {
        R.fall_pending = true;
        ESP_LOGW(TAG, "fall (%s, tilt %.0f deg)",
                 R.fall.trigger == 1 ? "tilt held" : "tilt and a fast turn", R.tilt_cf);
    }
}

/* A recovery walk has fallen: at this step boundary the get-up takes over (it computes this step), or, without one
 * or after max_getups, limp. Returns true if it handled the step. */
bool rec_fall_step()
{
    if (!R.fall_pending) return false;
    if (R.auto_up && (R.keep_up || R.getups < max_getups())) {   // keep up: no limit on falls
        enter_getup();
        getup_step(R.tilt_cf);
        return true;
    }
    char why[64];
    if (R.auto_up) std::snprintf(why, sizeof(why), "fall %u: %u get-ups reached (limp)",
                                 static_cast<unsigned>(R.getups + 1), static_cast<unsigned>(max_getups()));
    else if (R.stairs) std::snprintf(why, sizeof(why), "stairs: fell over (tilt %.0f deg, limp)", R.tilt_cf);
    else std::snprintf(why, sizeof(why), "fell (tilt %.0f deg)", R.tilt_cf);
    if (R.dry) graceful_stop(why);
    else immediate_stop(why);
    return true;
}

/* A dry tick: the IMU, the tilt (reported, not acted on), the policy on its
 * 50 Hz steps; no servo, so no servo guard. An IMU dropout and late steps
 * still end the run, as they would a real one. */
void tick_dry(int64_t now)
{
    const mpxp_header_t *h = s_net.h;
    const int64_t dt = now - R.t_prev;
    R.t_prev = now;
    const uint32_t missed = dt > TICK_US + TICK_US / 2 ? static_cast<uint32_t>((dt + TICK_US / 2) / TICK_US - 1) : 0;
    double tilt = NAN;
    if (R.imu_ok) {
        double b[3];
        for (int r = 0; r < 3; ++r)
            b[r] = h->imu_R[3 * r] * R.acc[0] + h->imu_R[3 * r + 1] * R.acc[1] + h->imu_R[3 * r + 2] * R.acc[2];
        const double as_sensor[3] = { b[0], b[1], -b[2] };
        tilt = pol_tilt_push(&R.tilt, as_sensor);
    }
    rec_imu_tick(missed, s_state);
    portENTER_CRITICAL(&s_mux);
    s_st.tilt_deg = static_cast<float>(R.rules ? R.tilt_cf : tilt);
    portEXIT_CRITICAL(&s_mux);
    if (std::isfinite(tilt) && tilt > h->tilt_limit_deg && !R.dry_tilt_noted && !s_net.dec) {
        R.dry_tilt_noted = true;
        ESP_LOGW(TAG, "tilt %.0f deg: a real run would disarm here (dry run goes on)", tilt);
    }
    const mpx_policy_state_t st = s_state;
    if (st != MPX_POLICY_RUN && st != MPX_POLICY_GETUP && st != MPX_POLICY_CLIMB) return;
    R.imu_bad = R.imu_ok ? 0 : R.imu_bad + 1;   // as a real run: ride out a short gap
    if (!R.imu_ok && R.imu_bad > IMU_BAD_TICKS) {
        stop_imu_invalid();
        return;
    }
    double rel[POL_N];
    pos_rel(rel);
    for (uint32_t k = 0; k < missed && k < 6; ++k) pol_vel_push(&R.vf, rel);
    if (missed) R.late_in_step = true;
    R.log_late |= missed > 0;
    pol_vel_push(&R.vf, rel);
    if (st == MPX_POLICY_RUN) heading_tick();
    if (++R.sub < TICKS_PER_STEP) return;
    R.sub = 0;
    if (st == MPX_POLICY_RUN && rec_fall_step()) {
        // the recovery get-up took over (or the run ended)
    } else if (st == MPX_POLICY_GETUP) {
        getup_step(tilt);
    } else if (st == MPX_POLICY_CLIMB) {
        climb_step();
    } else {
        policy_step();
        if (s_state == MPX_POLICY_RUN && !R.unlimited && R.steps_left > 0 && --R.steps_left == 0) {
            graceful_stop("completed");
        }
    }
    log_step(now, st, 0, 0, tilt, 0.0f, 0);
}

/* An armed tick: send, read back, the guards; at a step boundary, the next
 * ramp/hold target or the policy. */
void tick_armed(int64_t now)
{
    policy_apply();
    if (s_state == MPX_POLICY_IDLE) return;   // a non-finite action ended the run
    if (R.dry) {
        tick_dry(now);
        return;
    }
    const mpxp_header_t *h = s_net.h;
    uint8_t answered = 0, fresh = 0;
    const int64_t tx0 = esp_timer_get_time();
    exchange(true, &answered, &fresh);
    const uint32_t ex_us = static_cast<uint32_t>(esp_timer_get_time() - tx0);
    portENTER_CRITICAL(&s_mux);
    if (ex_us > s_st.exchange_us_max) s_st.exchange_us_max = ex_us;
    portEXIT_CRITICAL(&s_mux);
    const int64_t dt = now - R.t_prev;
    R.t_prev = now;
    // Ticks this one came late by (the timer skips, it does not queue).
    const uint32_t missed = dt > TICK_US + TICK_US / 2 ? static_cast<uint32_t>((dt + TICK_US / 2) / TICK_US - 1) : 0;

    R.log_late |= missed > 0;

    // Guards (rl_link.cc's): current, temperature, a silent board.
    const bool up_now = s_state == MPX_POLICY_GETUP;
    const bool climbing = s_state == MPX_POLICY_CLIMB;
    // the climb pushes the body up a box: the get-up's current guard. A stairs / terrain walk (MPXP_FLAG_HEADING)
    // has none: it lifts the body up each step, and the servos' own cap (the policy's cap_ma, 2000 mA) limits them.
    const bool terrain_walk = s_state == MPX_POLICY_RUN && s_net.h && (s_net.h->flags & MPXP_FLAG_HEADING);
    int cur_ma = (up_now || climbing) ? GETUP_CUR_MA : GUARD_CUR_MA;
    int64_t cur_us = (up_now || climbing) ? GETUP_CUR_US : GUARD_CUR_US;
    bool cur_off = terrain_walk;
    // A recovery policy's own current guard (its firmware's: walking 1500 mA for 0.5 s, none in the get-up), the
    // walk's in its ramps and holds; and the temperature guard always on.
    const mpxp_dec_t *drv = up_now ? s_gu_net.dec : climbing ? nullptr : s_net.dec;
    if (drv) {
        cur_ma = static_cast<int>(drv->cur_ma);
        cur_us = static_cast<int64_t>(static_cast<double>(drv->cur_s) * 1e6);
        cur_off = !(drv->cur_ma > 0.0f);
    }
    const bool temp_on = TEMP_CHECKS && (TEMP_GUARD || R.rules) && (TEMP_IN_GETUP || !up_now);
    const int temp_guard_dc = GUARD_TEMP_DC;
    const int64_t temp_guard_us = GUARD_TEMP_US;
    float tmax = 0.0f;
    int cur_max = 0;
    for (int i = 0; i < POL_N; ++i) {
        int16_t c = 0, t = 0;
        const bool valid = driver_board_raw_feedback(i + 1, nullptr, &c, &t, nullptr) && (fresh >> (i / 3) & 1u);
        if (!valid) continue;
        const int ac = c < 0 ? -c : c;
        if (ac > cur_max) cur_max = ac;
        R.over_cur_us[i] = (ac > cur_ma && !cur_off) ? R.over_cur_us[i] + dt : 0;
        const bool real_t = t < 1500;
        R.over_temp_us[i] = (real_t && t > temp_guard_dc) ? R.over_temp_us[i] + dt : 0;
        if (real_t && t / 10.0f > tmax) tmax = t / 10.0f;
        char why[64];
        if (R.over_cur_us[i] > cur_us) {
            std::snprintf(why, sizeof(why), "servo %d over %d mA for %lld ms", i + 1, cur_ma,
                          static_cast<long long>(cur_us / 1000));
            immediate_stop(why);
            return;
        }
        if (temp_on && R.over_temp_us[i] > temp_guard_us) {
            std::snprintf(why, sizeof(why), "servo %d over %.0f degC", i + 1, temp_guard_dc / 10.0);
            immediate_stop(why);
            return;
        }
    }
    const int lost_max = s_state == MPX_POLICY_RUN || up_now || climbing ? BOARD_LOST_TICKS_RUN : BOARD_LOST_TICKS;
    for (int b = 0; b < 4; ++b) {
        R.lost[b] = (fresh >> b & 1u) ? 0 : R.lost[b] + 1;
        if (R.lost[b] > lost_max) {
            char why[64];
            std::snprintf(why, sizeof(why), "leg %d: no fresh servo reading for %d ticks", b, R.lost[b]);
            immediate_stop(why);
            return;
        }
    }

    // The IMU and the tilt, every tick.
    // runner.tilt_deg takes the sensor frame and relies on the mount
    // flipping z; rotate first, so any mount reads 0 upright.
    double tilt = NAN;
    if (R.imu_ok) {
        double b[3];
        for (int r = 0; r < 3; ++r)
            b[r] = h->imu_R[3 * r] * R.acc[0] + h->imu_R[3 * r + 1] * R.acc[1] + h->imu_R[3 * r + 2] * R.acc[2];
        const double as_sensor[3] = { b[0], b[1], -b[2] };
        tilt = pol_tilt_push(&R.tilt, as_sensor);
    }
    rec_imu_tick(missed, s_state);
    portENTER_CRITICAL(&s_mux);
    s_st.tilt_deg = static_cast<float>(R.rules ? R.tilt_cf : tilt);
    s_st.temp_max_c = tmax;
    portEXIT_CRITICAL(&s_mux);
    // climbing: the climb policy's own tilt stop (the motion pitches the body ~30 deg)
    const double tilt_limit = climbing ? static_cast<double>(s_cl_net.h->tilt_limit_deg) : h->tilt_limit_deg;
    // A recovery walk: its fall detector instead (rec_imu_tick; the get-up takes over at the step boundary), and
    // limp at once on a fall while the robot ramps down after a stop.
    const bool rec_walk = s_net.dec != nullptr && !climbing && !R.oneshot;
    const bool stopping_now = s_state == MPX_POLICY_RAMP_OUT || s_state == MPX_POLICY_HOLD_OUT;
    if (rec_walk && stopping_now && R.fall_pending) {
        immediate_stop("fell while stopping");
        return;
    }
    // A one-shot's tilt grace: over the stop for at most its tilt_grace_s (a jump's flight, a flip) while it runs
    const bool over = std::isfinite(tilt) && tilt > tilt_limit && !up_now && !rec_walk;
    R.tilt_over_us = over ? R.tilt_over_us + dt : 0;
    const bool graced = over && R.oneshot && s_state == MPX_POLICY_RUN &&
                        R.tilt_over_us <= static_cast<int64_t>(static_cast<double>(s_net.skill->tilt_grace_s) * 1e6);
    if (over && !graced) {
        const mpx_policy_state_t s0 = s_state;
        const bool walking = s0 == MPX_POLICY_RUN || s0 == MPX_POLICY_RAMP_IN || s0 == MPX_POLICY_HOLD_IN;
        if (R.auto_up && walking && R.getups < max_getups()) {
            ESP_LOGW(TAG, "fell (tilt %.0f deg)", tilt);
            enter_getup();
        } else {
            char why[64];
            if (R.auto_up && walking)
                std::snprintf(why, sizeof(why), "fell %u times", static_cast<unsigned>(R.getups + 1));
            else
                std::snprintf(why, sizeof(why), "tilt %.0f deg", tilt);
            immediate_stop(why);
            return;
        }
    }
    const mpx_policy_state_t st = s_state;
    const bool stopping = st == MPX_POLICY_RAMP_OUT || st == MPX_POLICY_HOLD_OUT;
    // keep up: ride out a short IMU dropout on the last good sample
    R.imu_bad = R.imu_ok ? 0 : R.imu_bad + 1;
    if (!R.imu_ok && !stopping && R.imu_bad > (R.keep_up ? KEEP_UP_IMU_BAD_TICKS : IMU_BAD_TICKS)) {
        stop_imu_invalid();
        return;
    }
    if (temp_on && tmax >= static_cast<float>(TEMP_STOP_C) && !stopping) {
        char why[64];
        std::snprintf(why, sizeof(why), "servo at %.1f degC", tmax);
        graceful_stop(why);
        return;
    }

    // The velocity filter sees every tick; a missed tick repeats the last
    // sample (runner ObservationBuilder.push).
    if (st == MPX_POLICY_RUN || st == MPX_POLICY_GETUP || st == MPX_POLICY_CLIMB) {
        double rel[POL_N];
        pos_rel(rel);
        for (uint32_t k = 0; k < missed && k < 6; ++k) {
            double last[POL_N];
            std::memcpy(last, R.vf.hist[5], sizeof(last));
            pol_vel_push(&R.vf, last);
        }
        if (missed) R.late_in_step = true;
        pol_vel_push(&R.vf, rel);
    }
    if (st == MPX_POLICY_RUN) heading_tick();

    if (++R.sub < TICKS_PER_STEP) return;
    R.sub = 0;

    // a recovery walk (or its stand ramp) fell: the get-up computes this step
    if ((st == MPX_POLICY_RUN || st == MPX_POLICY_RAMP_IN || st == MPX_POLICY_HOLD_IN) && rec_fall_step()) {
        if (s_state != MPX_POLICY_IDLE) log_step(now, MPX_POLICY_GETUP, ex_us, fresh, R.tilt_cf, tmax, cur_max);
        return;
    }
    switch (st) {
    case MPX_POLICY_RAMP_IN:
    case MPX_POLICY_RAMP_OUT: {
        ++R.ramp_k;
        const double s = pol_smoothstep(static_cast<double>(R.ramp_k) / R.ramp_n);
        for (int i = 0; i < POL_N; ++i)
            R.target[i] = static_cast<int>(std::lround(R.from[i] + (R.stand_dd[i] - R.from[i]) * s));
        if (R.ramp_k >= R.ramp_n) {
            const bool in = st == MPX_POLICY_RAMP_IN;
            begin_ramp(in ? MPX_POLICY_HOLD_IN : MPX_POLICY_HOLD_OUT, in ? R.hold_s : HOLD_OUT_S);
            if (in) ESP_LOGW(TAG, "holding the stand %.1f s", R.hold_s);
        }
        break;
    }
    case MPX_POLICY_HOLD_IN:
    case MPX_POLICY_HOLD_OUT:
        std::memcpy(R.target, R.stand_dd, sizeof(R.target));
        if (++R.ramp_k >= R.ramp_n) {
            if (st == MPX_POLICY_HOLD_OUT) {
                char why[64];
                portENTER_CRITICAL(&s_mux);
                std::snprintf(why, sizeof(why), "%s", s_st.last_stop[0] ? s_st.last_stop : "stopped");
                portEXIT_CRITICAL(&s_mux);
                finish(why, true);
                return;
            }
            if (R.climb_only) enter_climb();
            else enter_run();
        }
        break;
    case MPX_POLICY_RUN:
        policy_step();
        if (s_state == MPX_POLICY_RUN && !R.unlimited && R.steps_left > 0 && --R.steps_left == 0) {
            graceful_stop("completed");
        }
        break;
    case MPX_POLICY_GETUP:
        getup_step(tilt);
        break;
    case MPX_POLICY_CLIMB:
        climb_step();
        break;
    default:
        break;
    }
    log_step(now, st, ex_us, fresh, R.rules ? R.tilt_cf : tilt, tmax, cur_max);
}

/* Every idle tick (5 ms): "always gets back up" (see s_auto_right), from the IMU alone. */
void auto_right_tick(int64_t now)
{
    if (s_ar_run) {   // the get-up it started has ended (stood, timed out or was stopped)
        s_ar_run = false;
        s_ar_next = now + AR_PAUSE_US;
        s_ar_since = -1;
    }
    if (!s_auto_right.load() || !s_gu_ok || !s_gu_net.h) {
        s_ar_since = -1;
        return;
    }
    const robot::ImuData d = robot::imu_read();
    const double a[3] = { d.ax, d.ay, d.az };
    const double an = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (d.seq == 0 || now - d.t_us > IMU_MAX_AGE_US || !(an > ACC_DROPOUT_G)) {
        s_ar_since = -1;
        return;
    }
    // the tilt as a run measures it (the get-up's IMU mount, then runner.tilt_deg)
    const float *m = s_gu_net.h->imu_R;
    double b[3];
    for (int r = 0; r < 3; ++r) b[r] = m[3 * r] * a[0] + m[3 * r + 1] * a[1] + m[3 * r + 2] * a[2];
    const double as_sensor[3] = { b[0], b[1], -b[2] };
    const double tilt = pol_tilt_deg(as_sensor);
    const double gn = std::sqrt(static_cast<double>(d.gx) * d.gx + static_cast<double>(d.gy) * d.gy +
                                static_cast<double>(d.gz) * d.gz);
    if (std::isfinite(tilt) && tilt < AR_UP_DEG) {
        if (s_ar_up_since < 0) s_ar_up_since = now;
        if (now - s_ar_up_since >= AR_UP_US) s_ar_tries = 0;
    } else {
        s_ar_up_since = -1;
    }
    const bool lying = std::isfinite(tilt) && tilt >= AR_TILT_DEG && an > 0.75 && an < 1.3 && gn < AR_GYRO_DPS;
    if (!lying) {
        s_ar_since = -1;
        return;
    }
    if (s_ar_since < 0) {
        s_ar_since = now;
        s_ar_gsum[0] = s_ar_gsum[1] = s_ar_gsum[2] = 0.0;
        s_ar_gn = 0;
    }
    s_ar_gsum[0] += d.gx * DEG;
    s_ar_gsum[1] += d.gy * DEG;
    s_ar_gsum[2] += d.gz * DEG;
    ++s_ar_gn;
    if (now - s_ar_since < AR_HOLD_US || now < s_ar_next || s_ar_tries >= AR_TRIES) return;
    // Nothing else may be moving the legs: a move still playing (a backflip turns the robot over on purpose), ROS,
    // or another host. Body attitude and the look pad are idle pose controls,
    // not one-shot moves; host::begin() parks them when recovery starts.
    const robot::GaitCmd gait = robot::current_gait_cmd();
    const bool move_active = gait != robot::GaitCmd::None && gait != robot::GaitCmd::BodyAttitude &&
                             gait != robot::GaitCmd::LookPad;
    if (move_active || robot::skill_running() || robot::master_active() || robot::host::active()) return;
    s_ar_since = -1;
    ++s_ar_tries;
    s_ar_bias_ready = s_ar_gn >= AR_BIAS_MIN_N;
    for (int k = 0; k < 3; ++k) s_ar_bias[k] = s_ar_gn > 0 ? s_ar_gsum[k] / s_ar_gn : 0.0;
    char why[96] = "";
    mpx_policy_set_log(true);   // every automatic get-up is logged (the get-up log: GET /v1/policy/getup_log)
    if (mpx_policy_getup(false, why, sizeof(why)) == ESP_OK) {
        s_ar_run = true;
        ESP_LOGI(TAG, "always gets back up: lying at %.0f deg, get-up %d of %d", tilt, s_ar_tries, AR_TRIES);
    } else {
        s_ar_next = now + AR_REFUSED_US;
        s_ar_bias_ready = false;
        ESP_LOGW(TAG, "always gets back up: the get-up was refused: %s", why);
    }
}

void tick_cb(void *)
{
    if (s_task) xTaskNotifyGive(s_task);
}

void tick_task(void *)
{
    while (s_workers_run.load(std::memory_order_acquire)) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        if (!s_workers_run.load(std::memory_order_acquire)) break;
        const int64_t now = esp_timer_get_time();
        bool start, stop;
        char why[64];
        portENTER_CRITICAL(&s_mux);
        start = s_req_start;
        stop = s_req_stop;
        s_req_stop = false;
        std::memcpy(why, s_req_why, sizeof(why));
        const bool deadman = s_deadman_us > 0 && now - s_keepalive_us > s_deadman_us;
        portEXIT_CRITICAL(&s_mux);

        // The timer always runs (an idle tick is these two tests): stopping
        // and restarting it from two tasks could lose a start. Audio is
        // acquired off-task first; a cancelled queued start releases an
        // unused hold instead of leaving voice off.
        if (start) {
            switch (s_audio_hold.load()) {
            case AudioHold::FREE:
                s_audio_hold_err = ESP_OK;
                s_audio_hold.store(AudioHold::ACQUIRING);
                xTaskNotifyGive(s_after);
                break;
            case AudioHold::HELD:
                start_run();
                break;
            case AudioHold::FAILED:
                portENTER_CRITICAL(&s_mux);
                s_req_start = false;
                s_req_getup = false;
                s_req_climb = false;
                s_state = MPX_POLICY_IDLE;
                s_st.state = MPX_POLICY_IDLE;
                std::snprintf(s_st.last_stop, sizeof(s_st.last_stop), "voice/audio hold failed: %s",
                              esp_err_to_name(s_audio_hold_err));
                portEXIT_CRITICAL(&s_mux);
                ESP_LOGE(TAG, "run refused: voice/audio hold failed: %s", esp_err_to_name(s_audio_hold_err));
                s_audio_hold.store(AudioHold::FREE);
                break;
            default:
                break;  // pol_after is acquiring or releasing the hold
            }
            continue;
        }
        if (s_state == MPX_POLICY_IDLE) {
            if (s_audio_hold.load() == AudioHold::HELD && s_release_on_idle.load()) {
                release_audio_hold();
            } else if (s_audio_hold.load() == AudioHold::FAILED) {
                s_audio_hold.store(AudioHold::FREE);
            }
            const AudioHold audio = s_audio_hold.load();
            if (audio == AudioHold::FREE ||
                (audio == AudioHold::HELD && !s_release_on_idle.load())) auto_right_tick(now);
            continue;
        }
        read_imu(now);
        if (stop) {
            graceful_stop(why[0] ? why : "stop");
            if (s_state == MPX_POLICY_IDLE) continue;
        }
        // (a get-up "always gets back up" started has no app behind it to answer)
        if (deadman && !s_ar_run && s_state != MPX_POLICY_RAMP_OUT && s_state != MPX_POLICY_HOLD_OUT) {
            if (R.keep_up && s_state != MPX_POLICY_IDLE) {
                // keep up: without the app it stands still and keeps balancing (and getting up) until Stop
                portENTER_CRITICAL(&s_mux);
                for (int i = 0; i < 3; ++i) s_cmd[i] = s_st.cmd[i] = 0.0f;
                portEXIT_CRITICAL(&s_mux);
                if (!R.deadman_noted) ESP_LOGW(TAG, "keep up: the app stopped answering: standing, until Stop");
                R.deadman_noted = true;
            } else {
                graceful_stop("the app stopped answering");
                if (s_state == MPX_POLICY_IDLE) continue;
            }
        } else if (!deadman) {
            R.deadman_noted = false;
        }
        if (s_state == MPX_POLICY_PREP) {
            tick_prep();
        } else {
            tick_armed(now);
            const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - now);
            portENTER_CRITICAL(&s_mux);
            if (us > s_st.tick_us_max) s_st.tick_us_max = us;
            portEXIT_CRITICAL(&s_mux);
        }
    }
    xSemaphoreGive(s_tick_done);
    vTaskDelete(NULL);
}

bool place_layers(pol_net_t *net, int bits, void *blk[MPXP_MAX_LAYERS], size_t *bytes_int, size_t *bytes_all,
                  bool internal = true);
void free_blocks(void *blk[MPXP_MAX_LAYERS]);

// What the self-test accepts for each weight format: floats match training to
// float rounding; 16-bit to a few thousandths of a degree; 8-bit is a real
// rounding of the weights (the bam_t5ub06 walk: 2.3 deg at worst, 0.36 mean).
bool selftest_ok(int bits, float raw, float worst_deg)
{
    if (bits == 32) return raw < 1e-4f;
    if (bits == 16) return worst_deg < 0.5f;
    return worst_deg < 5.0f;
}

/* EMBED_FILES lays the built-in files one after another without padding, so one can start off a 4-byte boundary
 * (pol_parse: "not 4-byte aligned"; it reads the file's floats in place). Such a file is copied into its own
 * aligned block, in PSRAM if it fits there; *owned says whether the caller now owns (and frees) it. NULL: out of
 * memory. An aligned file is used where it is, as before. */
const uint8_t *aligned_builtin(const uint8_t *start, size_t len, bool *owned)
{
    *owned = false;
    if ((reinterpret_cast<uintptr_t>(start) & 3u) == 0) return start;
    void *p = heap_caps_aligned_alloc(4, len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) p = heap_caps_aligned_alloc(4, len, MALLOC_CAP_8BIT);
    if (!p) return nullptr;
    std::memcpy(p, start, len);
    *owned = true;
    ESP_LOGI(TAG, "built-in policy file at %p is not 4-byte aligned: using a copy (%u bytes)",
             static_cast<const void *>(start), static_cast<unsigned>(len));
    return static_cast<const uint8_t *>(p);
}

/* The skill a file describes (its SKL1 block, or a version 1 file's flags) into the status: what the app shows. */
void skill_status_set(const mpxp_header_t *h, const mpxp_skill_t *skl, const pol_prog_t *prog, uint32_t mode,
                      uint32_t command, uint32_t controls)
{
    char ins[sizeof(s_st.skill_inputs)];
    size_t n = 0;
    ins[0] = '\0';
    for (int k = 0; k < prog->n && n < sizeof(ins); ++k) {
        const int w = (prog->id[k] == POL_IN_CLOCK || prog->id[k] == POL_IN_ZERO)
                          ? std::snprintf(ins + n, sizeof(ins) - n, "%s%s:%g", k ? "," : "", pol_input_name(prog->id[k]),
                                          static_cast<double>(prog->param[k]))
                          : std::snprintf(ins + n, sizeof(ins) - n, "%s%s", k ? "," : "", pol_input_name(prog->id[k]));
        if (w < 0) break;
        n += static_cast<size_t>(w);
    }
    float length = skl ? skl->length_s : 0.0f;
    if (!skl && (h->flags & (MPXP_FLAG_CLIMB | MPXP_FLAG_GETUP_PHASE))) length = h->cmd_max[0];
    portENTER_CRITICAL(&s_mux);
    s_st.skill_known = true;
    s_st.skill_version = static_cast<uint8_t>(h->version);
    s_st.skill_mode = static_cast<uint8_t>(mode);
    s_st.skill_command = static_cast<uint8_t>(command);
    s_st.skill_controls = static_cast<uint8_t>(controls);
    s_st.skill_on_stand = skl ? (skl->ui_flags & POL_UI_FLAG_STAND) != 0 : false;
    std::snprintf(s_st.skill_title, sizeof(s_st.skill_title), "%s", skl ? skl->title : "");
    std::snprintf(s_st.skill_summary, sizeof(s_st.skill_summary), "%s", skl ? skl->summary : "");
    s_st.skill_length_s = length;
    s_st.skill_settle_s = skl ? skl->settle_s : 0.0f;
    s_st.skill_max_s = skl ? skl->max_s : 0.0f;
    std::memcpy(s_st.skill_inputs, ins, sizeof(ins));
    portEXIT_CRITICAL(&s_mux);
}

void skill_status_from(const pol_net_t *net)
{
    uint32_t mode, command, controls;
    pol_skill_kind(net, &mode, &command, &controls);
    skill_status_set(net->h, net->skill, &net->prog, mode, command, controls);
}

/* A built-in file's skill without loading it (no checksum over the whole file, no copy): the header, and a
 * version 2 file's last 340 bytes. For the status before anything is loaded. */
bool skill_status_peek(const uint8_t *f, size_t len)
{
    if (len < MPXP_HEADER_SIZE + sizeof(mpxp_skill_t)) return false;
    mpxp_header_t h;
    std::memcpy(&h, f, sizeof(h));
    if (h.magic != MPXP_MAGIC) return false;
    pol_net_t net;
    std::memset(&net, 0, sizeof(net));
    net.h = &h;
    mpxp_skill_t skl;
    if (h.version == MPXP_VERSION_SKILL) {
        std::memcpy(&skl, f + len - sizeof(skl), sizeof(skl));
        if (skl.magic != MPXP_SKL_MAGIC || skl.n_inputs < 1 || skl.n_inputs > POL_PROG_MAX) return false;
        skl.title[sizeof(skl.title) - 1] = '\0';
        skl.summary[sizeof(skl.summary) - 1] = '\0';
        net.skill = &skl;
        for (uint32_t i = 0; i < skl.n_inputs; ++i) {   // names only: pol_parse checks them at the load
            net.prog.id[i] = static_cast<uint8_t>(skl.inputs[i].id < POL_IN_COUNT ? skl.inputs[i].id : 0);
            net.prog.param[i] = skl.inputs[i].param;
        }
        net.prog.n = static_cast<int>(skl.n_inputs);
    } else if (h.version == MPXP_VERSION) {
        pol_program_v1(&h, (h.flags & MPXP_FLAG_DECODER) != 0, &net.prog);
    } else {
        return false;
    }
    uint32_t mode, command, controls;
    pol_skill_kind(&net, &mode, &command, &controls);
    // a version 1 recovery walk's heading loop is in its decoder block: the command it shows is the stick either way
    skill_status_set(&h, net.skill, &net.prog, mode, command, controls);
    return true;
}

esp_err_t install(const uint8_t *file, size_t len, bool builtin, bool file_owned,
                  int bits, char *why, int why_len)
{
    pol_net_t net;
    const char *err = pol_parse(file, len, &net);
    if (err) {
        if (why) std::snprintf(why, why_len, "%s", err);
        return ESP_ERR_INVALID_ARG;
    }
    // What this runtime hard-codes (the 5 ms tick, a step every 4 ticks)
    // and what would turn into NaN or overflow further down.
    const mpxp_header_t *hh = net.h;
    const char *bad = nullptr;
    if (std::fabs(hh->ctrl_dt - 0.020f) > 1e-6f || std::fabs(hh->state_dt - 0.005f) > 1e-7f)
        bad = "timing other than 50 Hz policy / 200 Hz tick";
    else if (!(hh->tilt_tau_s > 0.0f) || !(hh->tilt_limit_deg > 0.0f) || !(hh->step_limit_deg > 0.0f))
        bad = "bad tilt or step limit";
    else if (!(hh->cap_ma > 0.0f) || hh->cap_ma > 32767.0f)
        bad = "bad current cap";
    for (int i = 0; i < POL_N && !bad; ++i) {
        if (!(hh->scale[i] > 0.0f) || !(hh->band_deg[i] > 0.0f) || (hh->signs[i] != 1.0f && hh->signs[i] != -1.0f))
            bad = "bad action scale, band or sign";
    }
    if (!bad && (hh->flags & MPXP_FLAG_GETUP))
        bad = "a get-up, not a walk: upload it (mpx rl upload) and it becomes the robot's get-up";
    if (!bad && net.dec) {
        // recovery checks.decoder_selftest, on the file's calibration (the one it runs on)
        double off[POL_N];
        for (int i = 0; i < POL_N; ++i) off[i] = hh->offsets_deg[i];
        bad = pol_decoder_selftest(&net, off);
    }
    if (bad) {
        if (why) std::snprintf(why, why_len, "%s", bad);
        return ESP_ERR_INVALID_ARG;
    }
    // Persistent inference scratch follows the weights into PSRAM. With three
    // networks loaded, generic 8-bit allocation silently consumed ~12 KB of
    // internal RAM even when the log reported zero internal weight bytes.
    float *work = static_cast<float *>(heap_caps_malloc(sizeof(float) * 2 * net.max_width,
                                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!work) {
        if (why) std::snprintf(why, why_len, "out of memory");
        return ESP_ERR_NO_MEM;
    }
    void *blk[MPXP_MAX_LAYERS];
    size_t b_int = 0, b_all = 0;
    if (!place_layers(&net, bits, blk, &b_int, &b_all)) {
        heap_caps_free(work);
        if (why) std::snprintf(why, why_len, "no memory for the %d-bit weights", bits);
        return ESP_ERR_NO_MEM;
    }
    float mean_deg = 0.0f;
    const float e = pol_selftest(&net, work);   // on the copies, as it will run
    const float worst_deg = pol_selftest_deg(&net, work, &mean_deg);
    if (!selftest_ok(bits, e, worst_deg)) {
        free_blocks(blk);
        heap_caps_free(work);
        if (why) std::snprintf(why, why_len, "%d-bit self-test failed (%.2f deg off training)", bits,
                               static_cast<double>(worst_deg));
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t *old_file = s_file;
    const bool old_file_owned = s_file_owned;
    float *old_work = s_work;
    void *old_blk[MPXP_MAX_LAYERS];
    std::memcpy(old_blk, s_int_blk, sizeof(old_blk));
    for (uint32_t l = 0; l < MPXP_MAX_LAYERS; ++l) s_int_blk[l] = l < net.h->n_layers ? blk[l] : nullptr;
    s_int_bytes = b_int;
    s_weight_bytes = b_all;
    s_bits = bits;
    s_file = file;
    s_file_owned = file_owned;
    s_file_len = len;
    s_net = net;
    s_work = work;
    s_builtin = builtin;
    // A policy trained for this robot runs on this robot's own calibration; one
    // for another robot on its contract's (as omniRL's Pi runner does).
    // mpx_policy_set_own_calibration() changes it until the next load.
    // (a recovery policy too: its bounds' track limits follow the robot's calibration, pol_bounds_calibrate)
    s_use_robot_offsets = std::strcmp(net.h->robot, CONFIG_APP_POLICY_ROBOT) == 0;
    portENTER_CRITICAL(&s_mux);
    s_st.robot_offsets = s_use_robot_offsets;
    std::snprintf(s_st.name, sizeof(s_st.name), "%s", net.h->name);
    std::snprintf(s_st.robot, sizeof(s_st.robot), "%s", net.h->robot);
    s_st.omni = (net.h->flags & MPXP_FLAG_OMNI) != 0;
    s_st.weight_bits = static_cast<uint8_t>(bits);
    s_st.weights_bytes = static_cast<uint32_t>(b_all);
    s_st.weights_internal = static_cast<uint32_t>(b_int);
    s_st.weights_worst_deg = worst_deg;
    s_st.weights_mean_deg = mean_deg;
    portEXIT_CRITICAL(&s_mux);
    skill_status_from(&s_net);
    if (old_file_owned && old_file) heap_caps_free((void *)old_file);
    if (old_work) heap_caps_free(old_work);
    free_blocks(old_blk);
    ESP_LOGI(TAG, "policy %s (%s, for %s): %u layers, %d-bit weights, %u of %u KB in internal RAM, "
                  "self-test %.3f deg worst, %.4f mean", net.h->name, builtin ? "built in" : "from flash",
             net.h->robot, static_cast<unsigned>(net.h->n_layers), bits, static_cast<unsigned>(b_int / 1024),
             static_cast<unsigned>(b_all / 1024), static_cast<double>(worst_deg), static_cast<double>(mean_deg));
    return ESP_OK;
}

// Until the build reruns menuconfig's step, a new Kconfig option is missing
// from sdkconfig.h: use its default.
#ifndef CONFIG_APP_POLICY_INTERNAL_RESERVE_KB
#define CONFIG_APP_POLICY_INTERNAL_RESERVE_KB 96
#endif

/* A get-up file into the get-up slot: it must be a get-up policy, run on the walk's timing and servo directions, and
 * pass its own self-test. NULL, or why not (then nothing is kept and an owned file is freed). */
const char *install_getup_file(const uint8_t *f, size_t len, bool owned, bool custom)
{
    pol_net_t net;
    const char *err = f ? pol_parse(f, len, &net) : "out of memory for an aligned copy";
    const mpxp_header_t *h = err ? nullptr : net.h;
    if (!err && !(h->flags & MPXP_FLAG_GETUP)) err = "not a get-up policy";
    if (!err && (std::fabs(h->ctrl_dt - 0.020f) > 1e-6f || std::fabs(h->state_dt - 0.005f) > 1e-7f))
        err = "timing other than 50 Hz policy / 200 Hz tick";
    if (!err && (!(h->step_limit_deg > 0.0f) || !(h->cap_ma > 0.0f) || h->cap_ma > 32767.0f))
        err = "bad step limit or current cap";
    // A recovery get-up (its decoder block) reaches 180 deg about the stand, inside its joint bounds; the others 150.
    const float band_max = (!err && net.dec && net.dec->has_bounds) ? 180.0f : 150.0f;
    for (int i = 0; i < POL_N && !err; ++i) {
        if (!(h->scale[i] > 0.0f) || !(h->band_deg[i] > 0.0f) || h->band_deg[i] > band_max)
            err = "bad action scale or band";
        else if (!net.dec && s_net.h && h->signs[i] != s_net.h->signs[i])
            err = "servo directions differ from the walk policy's";   // a recovery get-up: checked at each start
    }
    if (!err && net.dec) {
        double off[POL_N];
        for (int i = 0; i < POL_N; ++i) off[i] = h->offsets_deg[i];
        err = pol_decoder_selftest(&net, off);
        if (!err && net.dec->kind != 1) err = "its decoder block is not a get-up's";
    }
    float *work = err ? nullptr
                      : static_cast<float *>(heap_caps_malloc(sizeof(float) * 2 * net.max_width,
                                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!err && !work) err = "out of memory";
    // A big get-up (the recovery one: 45-512-256-128-12, 190k weights) reads every weight from PSRAM each step: the
    // walk's 16- or 8-bit copies (in PSRAM; internal RAM stays the walk's) halve or quarter that, if they pass.
    int gbits = 32;
    float gworst = 0.0f;
    if (!err && net.dec && s_bits != 32) {
        void *blk[MPXP_MAX_LAYERS];
        size_t b_int = 0, b_all = 0;
        if (place_layers(&net, s_bits, blk, &b_int, &b_all, false)) {
            float mean_deg = 0.0f;
            const float e = pol_selftest(&net, work);
            gworst = pol_selftest_deg(&net, work, &mean_deg);
            if (selftest_ok(s_bits, e, gworst)) {
                gbits = s_bits;
                std::memcpy(s_gu_int_blk, blk, sizeof(s_gu_int_blk));
            } else {
                free_blocks(blk);
                (void)pol_parse(f, len, &net);   // back to the file's floats
            }
        }
    }
    if (!err && gbits == 32) {
        const float e = pol_selftest(&net, work);
        if (!(e < 1e-4f)) err = "self-test failed";
    }
    if (err) {   // (no 16-/8-bit copies are kept on a failure: they are taken only after every check)
        if (work) heap_caps_free(work);
        if (owned && f) heap_caps_free(const_cast<uint8_t *>(f));
        return err;
    }
    if (gbits != 32)
        ESP_LOGI(TAG, "get-up weights: %d-bit copies in PSRAM, self-test %.3f deg worst", gbits,
                 static_cast<double>(gworst));
    s_gu_net = net;
    s_gu_work = work;
    s_gu_file_owned = owned;   // s_gu_net.h is the file: freed at deinit when it is our copy
    s_gu_ok = true;
    // The recovery get-up is what its walker is for: "never stays down" starts on (the page can turn it off). It
    // only acts on a walk for the same robot and servo directions (start_run).
    if (net.dec) s_auto_getup = true;
    portENTER_CRITICAL(&s_mux);
    s_st.getup_ready = true;
    s_st.getup_custom = custom;
    s_st.auto_getup = s_auto_getup;
    std::snprintf(s_st.getup_name, sizeof(s_st.getup_name), "%s", h->name);
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "get-up policy %s (%s, for %s), band %.0f deg", h->name, custom ? "uploaded" : "built in", h->robot,
             static_cast<double>(h->band_deg[0]));
    ESP_LOGI(TAG, "always gets back up: %s", s_auto_right.load() ? "on" : "off (menuconfig APP_POLICY_AUTO_RIGHT, "
             "or the RL page's switch)");
    return nullptr;
}

/* The uploaded get-up (MPX_POLICY_CUSTOM_GETUP_FILE) read into its own aligned block: NULL and *len 0 when there is
 * none, else the block (the caller owns it) or NULL with *why. */
const uint8_t *read_custom_getup(size_t *len, const char **why)
{
    *len = 0;
    *why = nullptr;
    FILE *fp = std::fopen(MPX_POLICY_CUSTOM_GETUP_FILE, "rb");
    if (!fp) return nullptr;
    long n = -1;
    if (std::fseek(fp, 0, SEEK_END) == 0) n = std::ftell(fp);
    std::rewind(fp);
    if (n < static_cast<long>(MPXP_HEADER_SIZE) || n > static_cast<long>(MPX_POLICY_CUSTOM_MAX)) {
        std::fclose(fp);
        *why = "bad size";
        return nullptr;
    }
    void *b = heap_caps_aligned_alloc(16, static_cast<size_t>(n), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!b) {
        std::fclose(fp);
        *why = "out of memory";
        return nullptr;
    }
    const size_t got = std::fread(b, 1, static_cast<size_t>(n), fp);
    std::fclose(fp);
    if (got != static_cast<size_t>(n)) {
        heap_caps_free(b);
        *why = "could not read it";
        return nullptr;
    }
    *len = static_cast<size_t>(n);
    return static_cast<const uint8_t *>(b);
}

/* The get-up, at init (and after an upload, mpx_policy_reload_getup): the uploaded one when there is one and it
 * passes, else the one built in for this robot (the MPXP stays mapped in firmware; only quantized layers and
 * scratch allocate). */
void install_getup()
{
    portENTER_CRITICAL(&s_mux);
    s_st.getup_error[0] = '\0';
    s_st.getup_custom = false;
    portEXIT_CRITICAL(&s_mux);
    char custom_err[64] = "";
    {
        size_t len = 0;
        const char *rerr = nullptr;
        const uint8_t *f = read_custom_getup(&len, &rerr);
        const char *err = f ? install_getup_file(f, len, true, true) : rerr;
        if (!err && f) return;
        if (err) {
            std::snprintf(custom_err, sizeof(custom_err), "uploaded get-up refused: %.36s", err);
            ESP_LOGE(TAG, "%s", custom_err);
        }
    }
#if defined(MPX_POLICY_HAVE_GETUP) || defined(MPX_POLICY_HAVE_GETUP_SKU1)
    // The get-ups built in (getup.mpxp, getup_sku1.mpxp): the one trained for this robot (APP_POLICY_ROBOT, the
    // header's robot), else the first.
    struct { const uint8_t *start, *end; } cand[] = {
#ifdef MPX_POLICY_HAVE_GETUP
        { getup_mpxp_start, getup_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_GETUP_SKU1
        { getup_sku1_mpxp_start, getup_sku1_mpxp_end },
#endif
    };
    size_t pick = 0;
    for (size_t i = 0; i < sizeof(cand) / sizeof(cand[0]); ++i) {
        mpxp_header_t hd;
        if (static_cast<size_t>(cand[i].end - cand[i].start) < sizeof(hd)) continue;
        std::memcpy(&hd, cand[i].start, sizeof(hd));
        if (std::strncmp(hd.robot, CONFIG_APP_POLICY_ROBOT, sizeof(hd.robot)) == 0) {
            pick = i;
            break;
        }
    }
    const size_t len = static_cast<size_t>(cand[pick].end - cand[pick].start);
    bool owned = false;
    const uint8_t *f = aligned_builtin(cand[pick].start, len, &owned);
    const char *err = install_getup_file(f, len, owned, false);
    if (err) ESP_LOGE(TAG, "built-in get-up policy refused: %s", err);
    if (err || custom_err[0]) {
        portENTER_CRITICAL(&s_mux);
        std::snprintf(s_st.getup_error, sizeof(s_st.getup_error), "%s", custom_err[0] ? custom_err : err);
        portEXIT_CRITICAL(&s_mux);
    }
#else
    if (custom_err[0]) {
        portENTER_CRITICAL(&s_mux);
        std::snprintf(s_st.getup_error, sizeof(s_st.getup_error), "%s", custom_err);
        portEXIT_CRITICAL(&s_mux);
    }
#endif
}

/* The get-up slot emptied (idle, under the lock): its copies, scratch and an owned file freed. */
void free_getup()
{
    free_blocks(s_gu_int_blk);
    if (s_gu_work) heap_caps_free(s_gu_work);
    if (s_gu_file_owned && s_gu_net.h) heap_caps_free((void *)s_gu_net.h);
    s_gu_work = nullptr;
    s_gu_file_owned = false;
    std::memset(&s_gu_net, 0, sizeof(s_gu_net));
    s_gu_ok = false;
    portENTER_CRITICAL(&s_mux);
    s_st.getup_ready = false;
    s_st.getup_custom = false;
    s_st.getup_name[0] = '\0';
    portEXIT_CRITICAL(&s_mux);
}

/* The built-in climb policy, once at init (mapped like the get-up's): a CLIMB policy with its reference, on the
 * walk's timing and servo directions, passing its own self-test. */
void install_climb()
{
#ifdef MPX_POLICY_HAVE_CLIMB
    const size_t len = static_cast<size_t>(climb_mpxp_end - climb_mpxp_start);
    bool owned = false;
    const uint8_t *f = aligned_builtin(climb_mpxp_start, len, &owned);
    pol_net_t net;
    const char *err = f ? pol_parse(f, len, &net) : "out of memory for an aligned copy";
    const mpxp_header_t *h = err ? nullptr : net.h;
    if (!err && !(h->flags & MPXP_FLAG_CLIMB)) err = "not a climb policy";
    if (!err && (std::fabs(h->ctrl_dt - 0.020f) > 1e-6f || std::fabs(h->state_dt - 0.005f) > 1e-7f))
        err = "timing other than 50 Hz policy / 200 Hz tick";
    if (!err && !(h->step_limit_deg > 0.0f)) err = "bad step limit";
    if (!err && !(h->tilt_limit_deg > 0.0f && h->tilt_limit_deg < 90.0f)) err = "bad tilt stop";
    for (int i = 0; i < POL_N && !err; ++i) {
        if (!(h->scale[i] > 0.0f) || !(h->band_deg[i] > 0.0f) || h->band_deg[i] > 150.0f)
            err = "bad action scale or band";
        else if (s_net.h && h->signs[i] != s_net.h->signs[i])
            err = "servo directions differ from the walk policy's";
    }
    float *work = err ? nullptr
                      : static_cast<float *>(heap_caps_malloc(sizeof(float) * 2 * net.max_width,
                                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!err && !work) err = "out of memory";
    if (!err) {
        const float e = pol_selftest(&net, work);
        if (!(e < 1e-4f)) err = "self-test failed";
    }
    if (err) {
        ESP_LOGE(TAG, "built-in climb policy refused: %s", err);
        if (work) heap_caps_free(work);
        if (owned && f) heap_caps_free(const_cast<uint8_t *>(f));
        return;
    }
    s_cl_net = net;
    s_cl_work = work;
    s_cl_file_owned = owned;
    s_cl_ok = true;
    portENTER_CRITICAL(&s_mux);
    s_st.climb_ready = true;
    s_st.climb_s = h->cmd_max[0];
    std::snprintf(s_st.climb_name, sizeof(s_st.climb_name), "%s", h->name);
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "climb policy %s (for %s), %.1f s, %u reference rows, correction +-%.0f deg", h->name, h->robot,
             static_cast<double>(h->cmd_max[0]), static_cast<unsigned>(net.n_ref), static_cast<double>(h->cmd_max[2]));
#endif
}

/* Each step reads every weight once, and from PSRAM that is most of the
 * step's time. The layers, biggest first, get their own blocks: a 16- or
 * 8-bit copy (always: in internal RAM while at least
 * APP_POLICY_INTERNAL_RESERVE_KB of it stays free for Wi-Fi, TLS and the
 * tasks, else in PSRAM), or for float weights a copy in internal RAM under
 * the same rule (else the layer reads the file). Separate blocks fit a
 * fragmented heap better than one. False: a 16-/8-bit block found no room
 * anywhere (nothing kept). */
bool place_layers(pol_net_t *net, int bits, void *blk[MPXP_MAX_LAYERS], size_t *bytes_int, size_t *bytes_all,
                  bool internal)
{
    constexpr uint32_t caps_int = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    const size_t reserve = static_cast<size_t>(CONFIG_APP_POLICY_INTERNAL_RESERVE_KB) * 1024u;
    const uint32_t nl = net->h->n_layers;
    size_t sz[MPXP_MAX_LAYERS];
    bool done[MPXP_MAX_LAYERS] = {};
    *bytes_int = 0;
    *bytes_all = 0;
    for (uint32_t l = 0; l < MPXP_MAX_LAYERS; ++l) blk[l] = nullptr;
    for (uint32_t l = 0; l < nl; ++l) {
        const int in = static_cast<int>(net->h->dims[l]), o = static_cast<int>(net->h->dims[l + 1]);
        sz[l] = bits == 32 ? sizeof(float) * (static_cast<size_t>(in) + 1u) * static_cast<size_t>(o)
                           : pol_quant_layer_size(in, o, bits);
        *bytes_all += sz[l];
    }
    for (uint32_t k = 0; k < nl; ++k) {
        int best = -1;
        for (uint32_t l = 0; l < nl; ++l)
            if (!done[l] && (best < 0 || sz[l] > sz[best])) best = static_cast<int>(l);
        done[best] = true;
        void *p = nullptr;
        if (internal && reserve > 0 && heap_caps_get_free_size(caps_int) >= sz[best] + reserve &&
            heap_caps_get_largest_free_block(caps_int) >= sz[best] + 16) {
            p = heap_caps_aligned_alloc(4, sz[best], caps_int);
            if (p) *bytes_int += sz[best];
        }
        if (!p && bits != 32) p = heap_caps_aligned_alloc(4, sz[best], MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) {
            if (bits == 32) continue;   // reads the file's floats
            free_blocks(blk);
            *bytes_int = 0;
            return false;
        }
        blk[best] = p;
        const int in = static_cast<int>(net->h->dims[best]), o = static_cast<int>(net->h->dims[best + 1]);
        if (bits == 32) {
            float *f = static_cast<float *>(p);
            const size_t nw = static_cast<size_t>(in) * o;
            std::memcpy(f, net->W[best], sizeof(float) * nw);
            std::memcpy(f + nw, net->b[best], sizeof(float) * o);
            net->W[best] = f;
            net->b[best] = f + nw;
        } else {
            pol_quantize_layer(net->W[best], net->b[best], in, o, bits, p);
            pol_use_quant_layer(net, static_cast<uint32_t>(best), bits, p);
        }
    }
    return true;
}

void free_blocks(void *blk[MPXP_MAX_LAYERS])
{
    for (uint32_t l = 0; l < MPXP_MAX_LAYERS; ++l) {
        if (blk[l]) heap_caps_free(blk[l]);
        blk[l] = nullptr;
    }
}

}  // namespace

// ── the built-in policy, and timing the network (mpx_policy_selftest) ──

namespace {

// The walk policies built in (main/rl/policies/): the page switches between them.
struct Builtin { const char *id; const uint8_t *start; const uint8_t *end; };
const Builtin BUILTINS[] = {
    { "walk", default_mpxp_start, default_mpxp_end },
#ifdef MPX_POLICY_HAVE_TERRAIN
    { "terrain", terrain_mpxp_start, terrain_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1
    { "sku1", sku1_mpxp_start, sku1_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1_TERRAIN
    { "sku1_terrain", sku1_terrain_mpxp_start, sku1_terrain_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1_TERR11K
    { "sku1_terr11k", sku1_terr11k_mpxp_start, sku1_terr11k_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1_TERR15K
    { "sku1_terr15k", sku1_terr15k_mpxp_start, sku1_terr15k_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_STAIRS
    { "sku1v2_stairs", sku1v2_stairs_mpxp_start, sku1v2_stairs_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_405_STAIRS
    { "sku1v2_405_stairs", sku1v2_405_stairs_mpxp_start, sku1v2_405_stairs_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_405_WALK
    { "sku1v2_405_walk", sku1v2_405_walk_mpxp_start, sku1v2_405_walk_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_405V2_STAIRS
    { "sku1v2_405v2_stairs", sku1v2_405v2_stairs_mpxp_start, sku1v2_405v2_stairs_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU2_RECOVERY
    // mini_pupper_4_recovery's walker (SKU2): with getup.mpxp (its get-up) and "never stays down", its Pi runner;
    // before the SKU2 stairs, so an sku2 robot defaults to it (the first built-in made for the robot)
    { "sku2_recovery", sku2_recovery_mpxp_start, sku2_recovery_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU2_STAIRS
    { "sku2_stairs", sku2_stairs_mpxp_start, sku2_stairs_mpxp_end },
#endif
#ifdef MPX_POLICY_HAVE_SKU1V2_RECOVERY
    // the same for SKU1 v2 (405 g; trained with the recovery recipe on SKU1 v2), with getup_sku1.mpxp
    { "sku1v2_recovery", sku1v2_recovery_mpxp_start, sku1v2_recovery_mpxp_end },
#endif
};
constexpr int N_BUILTINS = static_cast<int>(sizeof(BUILTINS) / sizeof(BUILTINS[0]));
int s_builtin_sel = -1;  // prospective default until a load or explicit selection

// The uploaded walk (POST /v1/policy/upload -> MPX_POLICY_CUSTOM_FILE), "custom":
// index N_BUILTINS in s_builtin_sel, listed after the built-ins while the file is there.
constexpr int CUSTOM_SEL = N_BUILTINS;

/* Whether /fs holds an uploaded walk. Every status reply asks (the app's and
 * `mpx rl run`'s keepalives, ~3 a second, several times per reply), and each
 * stat() read LittleFS with interrupts off on core 0: ~25 ms in which the RL
 * tick (esp_timer) and the IMU task could not run, a late step every ~360 ms.
 * Found with CONFIG_APP_STALL_PROBE. Looked up once, then only after
 * mpx_policy_custom_changed() (an upload) or a failed load. */
std::atomic<int> s_custom_present{-1};   // -1: not looked up yet
bool custom_present()
{
    int v = s_custom_present.load();
    if (v < 0) {
        struct stat st;
        v = (stat(MPX_POLICY_CUSTOM_FILE, &st) == 0 && st.st_size > 0) ? 1 : 0;
        s_custom_present.store(v);
    }
    return v == 1;
}

/* The loaded walk let go (its weight copies, scratch and owned file): idle only, under policy_lock. Its blocks sit
 * in the middle of the PSRAM a new file needs in one piece (a remove then an install again: 896 KB free in one
 * block at the first install, 384 KB at the second, for a 385 KB file). mpx_policy_select loads a built-in again
 * when the new one fails after this. */
void unload_walk()
{
    free_blocks(s_int_blk);
    if (s_work) heap_caps_free(s_work);
    if (s_file_owned && s_file) heap_caps_free(const_cast<uint8_t *>(s_file));
    s_work = nullptr;
    s_file = nullptr;
    s_file_owned = false;
    s_file_len = 0;
    std::memset(&s_net, 0, sizeof(s_net));
}

/* The uploaded file read into its own 16-byte aligned block (PSRAM when it fits; pol_parse reads the floats in
 * place) and install()ed from there, as a built-in is: checked, placed and self-tested, the current policy kept on
 * a failure. install() owns the block on success. */
esp_err_t policy_load_custom(int bits, char *why, int why_len)
{
    FILE *f = std::fopen(MPX_POLICY_CUSTOM_FILE, "rb");
    if (!f) {
        s_custom_present.store(-1);   // gone (deleted from Files?): look it up again
        std::snprintf(why, why_len, "no uploaded policy");
        return ESP_ERR_NOT_FOUND;
    }
    long len = -1;
    if (std::fseek(f, 0, SEEK_END) == 0) len = std::ftell(f);
    std::rewind(f);
    if (len < static_cast<long>(sizeof(mpxp_header_t)) || len > static_cast<long>(MPX_POLICY_CUSTOM_MAX)) {
        std::fclose(f);
        std::snprintf(why, why_len, "uploaded policy has a bad size (%ld bytes)", len);
        return ESP_ERR_INVALID_ARG;
    }
    void *p = heap_caps_aligned_alloc(16, static_cast<size_t>(len), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p && s_net.h && s_state == MPX_POLICY_IDLE) {
        // Not in one piece: the loaded walk let go (its blocks join the free space), then again
        ESP_LOGW(TAG, "no %ld KB in one piece (largest %u KB): unloading the current walk to make room", (len + 1023) / 1024,
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
        unload_walk();
        p = heap_caps_aligned_alloc(16, static_cast<size_t>(len), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!p) p = heap_caps_aligned_alloc(16, static_cast<size_t>(len), MALLOC_CAP_8BIT);
    if (!p) {
        std::fclose(f);
        std::snprintf(why, why_len, "not enough free memory in one piece for the policy (%ld KB; largest %u KB)",
                      (len + 1023) / 1024,
                      static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) / 1024));
        return ESP_ERR_NO_MEM;
    }
    const size_t got = std::fread(p, 1, static_cast<size_t>(len), f);
    std::fclose(f);
    if (got != static_cast<size_t>(len)) {
        heap_caps_free(p);
        std::snprintf(why, why_len, "could not read the uploaded policy");
        return ESP_FAIL;
    }
    const esp_err_t e = install(static_cast<const uint8_t *>(p), static_cast<size_t>(len), false, true, bits,
                                why, why_len);
    if (e != ESP_OK) heap_caps_free(p);
    return e;
}

int default_builtin_index()
{
    for (int i = 0; i < N_BUILTINS; ++i) {
        const size_t len = static_cast<size_t>(BUILTINS[i].end - BUILTINS[i].start);
        if (len < sizeof(mpxp_header_t)) continue;
        mpxp_header_t hd;
        std::memcpy(&hd, BUILTINS[i].start, sizeof(hd));
        if (std::strncmp(hd.robot, CONFIG_APP_POLICY_ROBOT, sizeof(hd.robot)) == 0) return i;
    }
    return 0;
}

esp_err_t policy_load_builtin(int bits, char *why, int why_len)
{
    if (s_builtin_sel < 0) s_builtin_sel = default_builtin_index();
    if (s_state != MPX_POLICY_IDLE) {
        std::snprintf(why, why_len, "a run is on");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_builtin_sel == CUSTOM_SEL) return policy_load_custom(bits, why, why_len);
    const Builtin &bi = BUILTINS[s_builtin_sel];
    const size_t len = static_cast<size_t>(bi.end - bi.start);
    bool owned = false;
    const uint8_t *f = aligned_builtin(bi.start, len, &owned);
    if (!f) {
        std::snprintf(why, why_len, "out of memory for an aligned copy of the policy (%u bytes)",
                      static_cast<unsigned>(len));
        return ESP_ERR_NO_MEM;
    }
    /* Embedded MPXP is already readable const data. Copying 393 KiB into one
     * PSRAM block made loading depend on heap fragmentation even when total
     * free memory was ample; quantized runtime weights still get their own
     * smaller blocks in place_layers(). */
    const esp_err_t e = install(f, len, true, owned, bits, why, why_len);
    if (e != ESP_OK && owned) heap_caps_free(const_cast<uint8_t *>(f));   // install() keeps it only on success
    return e;
}

/* The built-in policy in `bits`, or in floats when that fails (memory, or an
 * 8-bit rounding the self-test does not accept). */
esp_err_t policy_load_builtin_or_float(int bits, char *why, int why_len)
{
    esp_err_t e = policy_load_builtin(bits, why, why_len);
    if (e != ESP_OK && bits != 32) {
        ESP_LOGW(TAG, "%d-bit weights refused (%s): the float weights instead", bits, why);
        e = policy_load_builtin(32, why, why_len);
    }
    return e;
}

struct TimeJob {
    int n;
    float avg_us, max_us;
    SemaphoreHandle_t done;
};

void time_task(void *arg)
{
    TimeJob *j = static_cast<TimeJob *>(arg);
    float act[POL_ACT];
    float *work = static_cast<float *>(heap_caps_malloc(sizeof(float) * 2 * s_net.max_width, MALLOC_CAP_8BIT));
    if (work) {
        int64_t total = 0, worst = 0;
        for (int k = 0; k < j->n; ++k) {
            const int64_t t0 = esp_timer_get_time();
            pol_forward(&s_net, s_net.fix_obs + (size_t)(k % std::max<uint32_t>(1, s_net.h->n_fixtures)) * s_net.h->dims[0],
                        act, work);
            const int64_t us = esp_timer_get_time() - t0;
            total += us;
            worst = std::max(worst, us);
        }
        j->avg_us = static_cast<float>(total) / j->n;
        j->max_us = static_cast<float>(worst);
        heap_caps_free(work);
    }
    xSemaphoreGive(j->done);
    vTaskDelete(nullptr);
}

bool policy_time_forward(int n, float *avg_us, float *max_us)
{
    if (!s_net.h || s_state != MPX_POLICY_IDLE || n <= 0) return false;
    TimeJob j = { n, -1.0f, -1.0f, xSemaphoreCreateBinary() };
    if (!j.done) return false;
    // The policy task's core and priority: what a run would see.
    if (xTaskCreatePinnedToCore(time_task, "pol_time", 4096, &j, 22, nullptr, 1) != pdPASS) {
        vSemaphoreDelete(j.done);
        return false;
    }
    xSemaphoreTake(j.done, portMAX_DELAY);
    vSemaphoreDelete(j.done);
    *avg_us = j.avg_us;
    *max_us = j.max_us;
    return j.avg_us >= 0.0f;
}

// ── the size test (mpx_policy_bench_start) ─────────────────────────────

constexpr uint16_t BENCH_H[MPX_POLICY_BENCH_MAX] = { 128, 160, 192, 224, 256, 320, 384, 512, 640 };
constexpr int      BENCH_RUNS  = 50;
constexpr size_t   BENCH_SCRUB = 64 * 1024;    // the S3's largest data cache (this build: 32 KB)

mpx_policy_bench_t s_bench;   // under s_mux

/* The loaded walk goes back to its file's floats during the test (nothing
 * runs it then), so its own blocks -- internal RAM above all -- go back to the
 * heap a bigger network would get; restore_internal() places them again. */
void release_internal()
{
    pol_net_t f;
    if (!s_file || pol_parse(s_file, s_file_len, &f)) return;
    free_blocks(s_int_blk);
    s_net = f;
    s_int_bytes = 0;
}

void restore_internal()
{
    if (!s_file || !s_net.h) return;
    if (!place_layers(&s_net, s_bits, s_int_blk, &s_int_bytes, &s_weight_bytes) && s_bits != 32) {
        ESP_LOGW(TAG, "no room for the %d-bit weights after the size test: the float weights", s_bits);
        pol_net_t f;
        if (pol_parse(s_file, s_file_len, &f)) return;
        s_net = f;
        s_bits = 32;
        (void)place_layers(&s_net, 32, s_int_blk, &s_int_bytes, &s_weight_bytes);
    }
    portENTER_CRITICAL(&s_mux);
    s_st.weight_bits = static_cast<uint8_t>(s_bits);
    s_st.weights_bytes = static_cast<uint32_t>(s_weight_bytes);
    s_st.weights_internal = static_cast<uint32_t>(s_int_bytes);
    portEXIT_CRITICAL(&s_mux);
}

/* xorshift32: weights only need to be finite and of a sensible size. */
float bench_rand(uint32_t *x)
{
    *x ^= *x << 13;
    *x ^= *x >> 17;
    *x ^= *x << 5;
    return static_cast<float>(*x >> 8) * (2.0f / 16777216.0f) - 1.0f;   // [-1, 1)
}

/* One network of the walk's shape, placed as layers_to_internal() would, timed. */
bool bench_one(uint16_t hsz, int bits, mpx_policy_bench_row_t *row)
{
    constexpr uint32_t caps_int = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    const size_t reserve = static_cast<size_t>(CONFIG_APP_POLICY_INTERNAL_RESERVE_KB) * 1024u;
    mpxp_header_t *h = static_cast<mpxp_header_t *>(heap_caps_calloc(1, sizeof(mpxp_header_t), caps_int));
    if (!h) return false;
    h->n_layers = 4;
    const uint32_t dims[5] = { POL_OBS, hsz, hsz, static_cast<uint32_t>(hsz / 2), POL_ACT };
    std::memcpy(h->dims, dims, sizeof(dims));
    h->activation = MPXP_ACT_ELU;
    pol_net_t net = {};
    net.h = h;
    size_t sz[4];
    void *blk[4] = {};
    bool done[4] = {};
    row->hidden = hsz;
    row->params = 0;
    row->bytes = 0;
    row->bytes_internal = 0;
    for (int l = 0; l < 4; ++l) {
        const int in = static_cast<int>(dims[l]), o = static_cast<int>(dims[l + 1]);
        sz[l] = bits == 32 ? sizeof(float) * (static_cast<size_t>(in) + 1u) * static_cast<size_t>(o)
                           : pol_quant_layer_size(in, o, bits);
        row->bytes += static_cast<uint32_t>(sz[l]);
        row->params += static_cast<uint32_t>((dims[l] + 1u) * dims[l + 1]);
        net.max_width = std::max(net.max_width, static_cast<int>(std::max(dims[l], dims[l + 1])));
    }
    bool ok = true;
    for (int k = 0; k < 4 && ok; ++k) {
        int best = -1;
        for (int l = 0; l < 4; ++l)
            if (!done[l] && (best < 0 || sz[l] > sz[best])) best = l;
        done[best] = true;
        if (reserve > 0 && heap_caps_get_free_size(caps_int) >= sz[best] + reserve &&
            heap_caps_get_largest_free_block(caps_int) >= sz[best] + 16) {
            blk[best] = heap_caps_aligned_alloc(4, sz[best], caps_int);
            if (blk[best]) row->bytes_internal += static_cast<uint32_t>(sz[best]);
        }
        if (!blk[best]) blk[best] = heap_caps_aligned_alloc(4, sz[best], MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        ok = blk[best] != nullptr;
        if (!ok) row->fail_bytes = static_cast<uint32_t>(sz[best]);
    }
    float *work = ok ? static_cast<float *>(heap_caps_malloc(sizeof(float) * 2 * net.max_width, caps_int)) : nullptr;
    if (ok && !work) row->fail_bytes = static_cast<uint32_t>(sizeof(float) * 2 * net.max_width);
    ok = ok && work;
    // Taken after the network: the test's own buffer must not be what fails it.
    uint8_t *scrub = ok ? static_cast<uint8_t *>(heap_caps_malloc(BENCH_SCRUB, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT))
                        : nullptr;
    row->flushed = scrub != nullptr;
    if (scrub) std::memset(scrub, 1, BENCH_SCRUB);
    if (ok) {
        uint32_t x = esp_random() | 1u;
        for (int l = 0; l < 4; ++l) {
            const size_t nw = static_cast<size_t>(dims[l]) * dims[l + 1];
            const float g = 1.0f / std::sqrt(static_cast<float>(dims[l]));
            if (bits == 32) {
                float *f = static_cast<float *>(blk[l]);
                for (size_t i = 0; i < nw; ++i) f[i] = g * bench_rand(&x);
                for (size_t i = 0; i < dims[l + 1]; ++i) f[nw + i] = 0.0f;
                net.W[l] = f;
                net.b[l] = f + nw;
                continue;
            }
            // integer weights spread over their range, scaled to the same size
            pol_use_quant_layer(&net, static_cast<uint32_t>(l), bits, blk[l]);
            const float M = bits == 16 ? 32767.0f : 127.0f;
            for (size_t i = 0; i < nw; ++i) {
                const float v = bench_rand(&x) * M;
                if (bits == 16) static_cast<int16_t *>(blk[l])[i] = static_cast<int16_t>(v);
                else            static_cast<int8_t *>(blk[l])[i] = static_cast<int8_t>(v);
            }
            float *sc = const_cast<float *>(net.sq[l]);
            for (size_t j = 0; j < dims[l + 1]; ++j) {
                sc[j] = g / M;
                sc[dims[l + 1] + j] = 0.0f;   // the bias, right after the scales
            }
        }
        float obs[POL_OBS], act[POL_ACT];
        for (float &o : obs) o = bench_rand(&x);
        int64_t total = 0, worst = 0;
        for (int k = 0; k < BENCH_RUNS; ++k) {
            // A real step finds the cache full of the other tasks' data.
            if (scrub) {
                const volatile uint8_t *v = scrub;
                uint32_t sum = 0;
                for (size_t i = 0; i < BENCH_SCRUB; i += 32) sum += v[i];
                (void)sum;
            }
            const int64_t t0 = esp_timer_get_time();
            pol_forward(&net, obs, act, work);
            const int64_t us = esp_timer_get_time() - t0;
            total += us;
            worst = std::max(worst, us);
            vTaskDelay(1);   // the idle task on this core, and the watchdog
        }
        row->us_avg = static_cast<float>(total) / BENCH_RUNS;
        row->us_max = static_cast<float>(worst);
        if (!std::isfinite(act[0])) ok = false;
    }
    row->ok = ok;
    if (scrub) heap_caps_free(scrub);
    if (work) heap_caps_free(work);
    for (void *p : blk)
        if (p) heap_caps_free(p);
    heap_caps_free(h);
    return ok;
}

void bench_task(void *)
{
    release_internal();
    portENTER_CRITICAL(&s_mux);
    s_bench.internal_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    s_bench.internal_largest = static_cast<uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    s_bench.internal_reserve = static_cast<uint32_t>(CONFIG_APP_POLICY_INTERNAL_RESERVE_KB) * 1024u;
    s_bench.psram_free = static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    s_bench.psram_largest = static_cast<uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "size test: internal %lu KB free (largest block %lu), PSRAM %lu KB free (largest block %lu)",
             static_cast<unsigned long>(s_bench.internal_free / 1024),
             static_cast<unsigned long>(s_bench.internal_largest / 1024),
             static_cast<unsigned long>(s_bench.psram_free / 1024),
             static_cast<unsigned long>(s_bench.psram_largest / 1024));
    bool all_flushed = true;
    for (int i = 0; i < MPX_POLICY_BENCH_MAX; ++i) {
        mpx_policy_bench_row_t row = {};
        const bool ok = bench_one(BENCH_H[i], s_bench.bits, &row);
        if (ok && !row.flushed) all_flushed = false;
        portENTER_CRITICAL(&s_mux);
        s_bench.rows[i] = row;
        s_bench.n_rows = i + 1;
        portEXIT_CRITICAL(&s_mux);
        if (ok) {
            ESP_LOGI(TAG, "size test h=%u: %lu weights (%lu of %lu KB internal) avg %.0f us max %.0f us",
                     row.hidden, static_cast<unsigned long>(row.params),
                     static_cast<unsigned long>(row.bytes_internal / 1024),
                     static_cast<unsigned long>(row.bytes / 1024), static_cast<double>(row.us_avg),
                     static_cast<double>(row.us_max));
        } else {
            ESP_LOGW(TAG, "size test h=%u: %lu weights (%lu KB): no room for a %lu KB block",
                     row.hidden, static_cast<unsigned long>(row.params), static_cast<unsigned long>(row.bytes / 1024),
                     static_cast<unsigned long>(row.fail_bytes / 1024));
            break;
        }
    }
    restore_internal();
    portENTER_CRITICAL(&s_mux);
    if (!all_flushed) std::snprintf(s_bench.error, sizeof(s_bench.error), "some sizes ran without the cache flush");
    s_bench.running = false;
    s_bench.done = true;
    s_bench_busy = false;
    portEXIT_CRITICAL(&s_mux);
    vTaskDelete(nullptr);
}

}  // namespace

// ── after a logged run: the serial summary and the saved log ───────────

namespace {

struct Stat { float mean, p99, max; int n; };

Stat stat_of(float *v, int n)
{
    Stat s = { NAN, NAN, NAN, n };
    if (n <= 0) return s;
    double sum = 0.0;
    for (int i = 0; i < n; ++i) sum += v[i];
    std::sort(v, v + n);
    s.mean = static_cast<float>(sum / n);
    s.p99 = v[std::min(n - 1, static_cast<int>(n * 0.99f))];
    s.max = v[n - 1];
    return s;
}

/* The page's run summary, on the serial port: what a run without Wi-Fi (or
 * any run, with a cable) shows without the app. */
void log_summary()
{
    const size_t n = s_log_n;
    float *v = static_cast<float *>(heap_caps_malloc(sizeof(float) * (n + 1), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!v || n == 0) {
        if (v) heap_caps_free(v);
        return;
    }
    auto collect = [&](auto get, bool run_only, bool skip_first) {
        int k = 0;
        bool first = true;
        for (size_t i = 0; i < n; ++i) {
            const LogRec &r = s_log[i];
            if (run_only && r.phase != MPX_POLICY_RUN) continue;
            if (skip_first && first) {
                first = false;
                continue;
            }
            const float x = get(r);
            if (std::isfinite(x)) v[k++] = x;
        }
        return stat_of(v, k);
    };
    int walking = 0, late = 0, late_walk = 0;
    for (size_t i = 0; i < n; ++i) {
        const bool w = s_log[i].phase == MPX_POLICY_RUN;
        walking += w;
        late += s_log[i].flags & 1u;
        late_walk += w && (s_log[i].flags & 1u);
    }
    const Stat dt = collect([](const LogRec &r) { return r.dt_us / 1000.0f; }, true, true);
    const Stat tick = collect([](const LogRec &r) { return r.tick_us / 1000.0f; }, false, false);
    const Stat net = collect([](const LogRec &r) { return r.fwd_us / 1000.0f; }, true, false);
    const Stat ex = collect([](const LogRec &r) { return r.ex_us / 1000.0f; }, false, false);
    const Stat tilt = collect([](const LogRec &r) {
        return r.tilt_cdeg == INT16_MIN ? NAN : r.tilt_cdeg / 100.0f; }, true, false);
    const Stat temp = collect([](const LogRec &r) { return r.temp_dc / 10.0f; }, false, false);
    const Stat cur = collect([](const LogRec &r) { return static_cast<float>(r.cur_ma); }, false, false);
    const Stat trk = collect([](const LogRec &r) { return r.trk_max_cdeg / 100.0f; }, true, false);
    heap_caps_free(v);
    char stop[64];
    portENTER_CRITICAL(&s_mux);
    std::snprintf(stop, sizeof(stop), "%s", s_st.last_stop);
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "RL run log: %s, ended: %s", s_st.name, stop);
    ESP_LOGI(TAG, "  steps %u (walking %d), late ticks %d (walking %d)", static_cast<unsigned>(n), walking, late,
             late_walk);
    ESP_LOGI(TAG, "  step period walking: mean %.1f ms, p99 %.1f, max %.1f [20 ms]", dt.mean, dt.p99, dt.max);
    ESP_LOGI(TAG, "  tick: mean %.2f ms, p99 %.2f, max %.2f [5 ms] | network: mean %.2f ms, max %.2f | "
                  "servo exchange: mean %.2f ms, max %.2f", tick.mean, tick.p99, tick.max, net.mean, net.max,
             ex.mean, ex.max);
    ESP_LOGI(TAG, "  tilt walking: mean %.1f deg, max %.1f | tracking max p99 %.1f deg | hottest servo %.1f C | "
                  "max current %.0f mA", tilt.mean, tilt.max, trk.p99, temp.max, cur.max);
}

/* Whether LOG_FILE exists: the status reply asks every time (see
 * custom_present() for why not the file system). -1: not looked up yet. */
std::atomic<int> s_log_file_present{-1};

/* Why the last run's or get-up's log could not be saved to flash ("" when it was): the status's "log_error". */
std::atomic<const char *> s_log_error{""};

/* A log is written to <dest>.tmp, then checked (every write, the flush, the close: LittleFS writes its last block at
 * the close) and renamed over <dest>. A full storage keeps no cut log: the temporary file goes, and so does the
 * previous run's log, which would otherwise pass for this run's after a reboot. */
FILE *open_save(const char *dest, char *tmp, size_t n)
{
    std::snprintf(tmp, n, "%s.tmp", dest);
    FILE *f = std::fopen(tmp, "w");
    if (!f) ESP_LOGW(TAG, "could not save %s (%s)", dest, std::strerror(errno));
    return f;
}

bool finish_save(FILE *f, const char *tmp, const char *dest)
{
    bool ok = std::fflush(f) == 0 && !std::ferror(f);
    if (std::fclose(f) != 0) ok = false;
    if (ok && std::rename(tmp, dest) != 0) {
        std::remove(dest);
        ok = std::rename(tmp, dest) == 0;
    }
    if (!ok) {
        std::remove(tmp);
        std::remove(dest);
        ESP_LOGW(TAG, "could not save %s: storage full? (%u KB free); the log stays readable until the next run",
                 dest, static_cast<unsigned>(fs::free_bytes() / 1024));
    }
    return ok;
}

void save_log_file()
{
    char tmp[48];
    FILE *f = open_save(LOG_FILE, tmp, sizeof(tmp));
    if (!f) {
        s_log_error.store("storage full: the run log was not saved to flash");
        return;
    }
    std::fputs(mpx_policy_log_header(), f);
    std::fputc('\n', f);
    char line[200];
    size_t i = 0;
    for (; i < s_log_n; ++i) {
        if (!mpx_policy_log_row(i, line, sizeof(line))) break;
        std::fputs(line, f);
        std::fputc('\n', f);
    }
    if (!finish_save(f, tmp, LOG_FILE)) {
        s_log_file_present.store(0);
        s_log_error.store("storage full: the run log was not saved to flash");
        return;
    }
    s_log_file_present.store(1);
    s_log_error.store("");
    ESP_LOGI(TAG, "run log saved: %s (%u steps)", LOG_FILE, static_cast<unsigned>(i));
}

/* The get-up log to flash (GU_LOG_FILE), and per servo on the serial port: how far it stayed from its target, its
 * largest current, and where its targets went (to see a servo that does not follow or a range that is cut). */
void save_getup_file()
{
    static const char *const NAMES[12] = { "FR abd", "FR thigh", "FR calf", "FL abd", "FL thigh", "FL calf",
                                           "RR abd", "RR thigh", "RR calf", "RL abd", "RL thigh", "RL calf" };
    const pol_net_t &gn = s_gu_net;
    ESP_LOGW(TAG, "get-up log: %u steps (%.1f s) of %s", static_cast<unsigned>(s_gu_n), s_gu_n * 0.02, s_gu_name);
    ESP_LOGW(TAG, "  servo     | track err mean / max | target min..max | measured min..max | current max (mA)");
    for (int i = 0; i < POL_N; ++i) {
        double sum = 0.0, mx = 0.0;
        int n = 0, tlo = 65535, thi = 0, plo = 65535, phi = 0, cmx = 0;
        for (size_t k = 0; k < s_gu_n; ++k) {
            const GuRec &g = s_gu[k];
            tlo = std::min<int>(tlo, g.tgt[i]);
            thi = std::max<int>(thi, g.tgt[i]);
            cmx = std::max<int>(cmx, g.cur[i] < 0 ? -static_cast<int>(g.cur[i]) : static_cast<int>(g.cur[i]));
            if (!g.pos[i]) continue;
            plo = std::min<int>(plo, g.pos[i]);
            phi = std::max<int>(phi, g.pos[i]);
            const double e = std::fabs(static_cast<double>(g.tgt[i]) - g.pos[i]) / 10.0;
            sum += e;
            mx = std::max(mx, e);
            ++n;
        }
        const double sg = gn.h ? gn.h->signs[i] : 1.0;
        const auto rel = [&](int dd) { return pol_rel_from_dd(dd, sg, s_gu_off[i]) / DEG; };
        double a = rel(tlo), b = rel(thi), c = rel(plo), d = rel(phi);
        if (a > b) std::swap(a, b);
        if (c > d) std::swap(c, d);
        ESP_LOGW(TAG, "  %-9s | %6.1f / %6.1f deg   | %+5.0f..%+5.0f deg  | %+5.0f..%+5.0f deg    | %5d", NAMES[i],
                 n ? sum / n : 0.0, mx, a, b, c, d, cmx);
    }
    char tmp[48];
    FILE *f = open_save(GU_LOG_FILE, tmp, sizeof(tmp));
    if (!f) {
        s_log_error.store("storage full: the get-up log was not saved to flash");
        return;
    }
    std::fprintf(f, "# get-up log of %s, %u steps of 20 ms; dd = AT32 units, 10 per degree\n", s_gu_name,
                 static_cast<unsigned>(s_gu_n));
    std::fprintf(f, "# offsets_deg");
    for (int i = 0; i < POL_N; ++i) std::fprintf(f, ",%.2f", s_gu_off[i]);
    std::fprintf(f, "\n# signs");
    for (int i = 0; i < POL_N; ++i) std::fprintf(f, ",%.0f", gn.h ? gn.h->signs[i] : 0.0);
    if (gn.dec) {
        std::fprintf(f, "\n# bounds_lo_model_rad");
        for (int i = 0; i < POL_N; ++i) std::fprintf(f, ",%.4f", gn.blo[i]);
        std::fprintf(f, "\n# bounds_hi_model_rad");
        for (int i = 0; i < POL_N; ++i) std::fprintf(f, ",%.4f", gn.bhi[i]);
        std::fprintf(f, "\n# stand_model_rad");
        for (int i = 0; i < POL_N; ++i) std::fprintf(f, ",%.4f", static_cast<double>(gn.dec->stand_model[i]));
    }
    std::fprintf(f, "\nt_ms,getup,tilt_deg,fresh_legs");
    for (int i = 1; i <= 12; ++i) std::fprintf(f, ",tgt%d", i);
    for (int i = 1; i <= 12; ++i) std::fprintf(f, ",pos%d", i);
    for (int i = 1; i <= 12; ++i) std::fprintf(f, ",cur%d", i);
    std::fputc('\n', f);
    for (size_t k = 0; k < s_gu_n; ++k) {
        const GuRec &g = s_gu[k];
        std::fprintf(f, "%lu,%u,%.2f,%u", static_cast<unsigned long>(g.t_ms), static_cast<unsigned>(g.getup),
                     g.tilt_cdeg == INT16_MIN ? -1.0 : g.tilt_cdeg / 100.0,
                     static_cast<unsigned>(__builtin_popcount(g.fresh & 0x0Fu)));
        for (int i = 0; i < 12; ++i) std::fprintf(f, ",%u", static_cast<unsigned>(g.tgt[i]));
        for (int i = 0; i < 12; ++i) std::fprintf(f, ",%u", static_cast<unsigned>(g.pos[i]));
        for (int i = 0; i < 12; ++i) std::fprintf(f, ",%d", static_cast<int>(g.cur[i]));
        std::fputc('\n', f);
    }
    if (!finish_save(f, tmp, GU_LOG_FILE)) {
        s_log_error.store("storage full: the get-up log was not saved to flash");
        return;
    }
    ESP_LOGW(TAG, "get-up log saved: %s (GET /v1/policy/getup_log)", GU_LOG_FILE);
}

void policy_free_resources()
{
    /* pol_parse keeps header/layer pointers into each MPXP file. Built-ins
     * stay mapped in firmware; only an owned external copy would be freed. */
    free_blocks(s_int_blk);
    free_blocks(s_gu_int_blk);
    if (s_work) heap_caps_free(s_work);
    if (s_gu_work) heap_caps_free(s_gu_work);
    if (s_cl_work) heap_caps_free(s_cl_work);
    if (s_file_owned && s_file) heap_caps_free((void *)s_file);
    if (s_gu_file_owned && s_gu_net.h) heap_caps_free((void *)s_gu_net.h);
    if (s_cl_file_owned && s_cl_net.h) heap_caps_free((void *)s_cl_net.h);
    if (s_log) heap_caps_free(s_log);
    if (s_gu) heap_caps_free(s_gu);
    s_file = nullptr;
    s_file_owned = false;
    s_gu_file_owned = s_cl_file_owned = false;
    s_file_len = 0;
    s_work = nullptr;
    s_gu_work = nullptr;
    s_cl_work = nullptr;
    s_log = nullptr;
    s_gu = nullptr;
    s_log_n = s_log_dropped = s_gu_n = 0;
    s_log_on = false;
    std::memset(&s_net, 0, sizeof(s_net));
    std::memset(&s_gu_net, 0, sizeof(s_gu_net));
    std::memset(&s_cl_net, 0, sizeof(s_cl_net));
    s_int_bytes = s_weight_bytes = 0;
    s_gu_ok = s_cl_ok = s_auto_getup = false;
    s_auto_right.store(false);
    s_ar_run = false;
    s_ar_since = s_ar_up_since = -1;
    s_ar_next = 0;
    s_ar_tries = 0;
    s_ar_bias_ready = false;
    s_job.net = nullptr;
    s_job.state.store(JOB_IDLE);
    portENTER_CRITICAL(&s_mux);
    s_st.name[0] = '\0';
    s_st.robot[0] = '\0';
    s_st.omni = false;
    s_st.getup_ready = s_st.climb_ready = false;
    s_st.getup_name[0] = '\0';
    s_st.climb_name[0] = '\0';
    s_st.auto_getup = s_st.auto_right = false;
    s_st.weights_bytes = s_st.weights_internal = 0;
    s_st.weights_worst_deg = s_st.weights_mean_deg = 0;
    portEXIT_CRITICAL(&s_mux);
}

void policy_stop_workers()
{
    if (s_timer) (void)esp_timer_stop(s_timer);
    s_workers_run.store(false, std::memory_order_release);
    if (s_task) xTaskNotifyGive(s_task);
    if (s_infer) xTaskNotifyGive(s_infer);
    /* Both workers leave every spinlock and model access before acknowledging.
     * Never free a network underneath an in-flight inference or tick. */
    if (s_task) xSemaphoreTake(s_tick_done, portMAX_DELAY);
    if (s_infer) xSemaphoreTake(s_infer_done, portMAX_DELAY);
    s_task = s_infer = nullptr;
    if (s_timer) {
        (void)esp_timer_delete(s_timer);
        s_timer = nullptr;
    }
}

void after_task(void *)
{
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!s_workers_run.load(std::memory_order_acquire)) {
            xSemaphoreGive(s_after_done);
            vTaskDelete(NULL);
        }
        const AudioHold audio = s_audio_hold.load();
        if (audio == AudioHold::ACQUIRING) {
            const esp_err_t err = voice_glue::hold("policy");
            s_audio_hold_err = err;
            s_audio_hold.store(err == ESP_OK ? AudioHold::HELD : AudioHold::FAILED);
        }
        // Save before freeing the log buffers and their model metadata.
        if (s_saving && s_state == MPX_POLICY_IDLE) {
            if (s_log && s_log_n > 0) {
                log_summary();
                save_log_file();
            }
            if (s_gu && s_gu_n > 0) save_getup_file();
        }
        s_saving = false;
        if (audio != AudioHold::RELEASING) continue;

        /* Every exit lands here: timed completion, graceful/manual stop,
         * dead-man, safety stop and an unlimited run stopped by the user.
         * Release the model before recreating AFE; both need the same PSRAM. */
        /* Stop/join policy workers before taking the lifecycle lock. The size
         * benchmark does not use that lock; waiting for it while holding the
         * lock would deadlock its own cleanup path. */
        policy_stop_workers();
        for (;;) {
            portENTER_CRITICAL(&s_mux);
            const bool busy = s_bench_busy;
            portEXIT_CRITICAL(&s_mux);
            if (!busy) break;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        /* Self-tests, model changes and log/status readers now exclude the
         * actual free. A concurrent new load may finish first, but cannot be
         * freed while its caller is still using its allocations. */
        policy_lock();
        policy_free_resources();
        s_release_on_idle.store(false);
        voice_glue::release("policy");
        s_audio_hold.store(AudioHold::FREE);
        s_after = nullptr;
        s_ready.store(false, std::memory_order_release);
        ESP_LOGI(TAG, "policy resources released; PSRAM %u free, %u largest",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        policy_unlock();
        xSemaphoreGive(s_after_done);
        vTaskDelete(NULL);
    }
}

/* Failed initialization must not strand either policy allocations or the
 * audio hold. The caller releases voice after this rollback. */
void policy_init_rollback()
{
    policy_stop_workers();
    if (s_after) {
        s_workers_run.store(false, std::memory_order_release);
        xTaskNotifyGive(s_after);
        xSemaphoreTake(s_after_done, portMAX_DELAY);
        s_after = nullptr;
    }
    policy_free_resources();
    s_release_on_idle.store(false);
    s_ready.store(false, std::memory_order_release);
}

}  // namespace

extern "C" const char *mpx_policy_log_file(void)
{
    int v = s_log_file_present.load();
    if (v < 0) {
        FILE *f = std::fopen(LOG_FILE, "r");
        v = f ? 1 : 0;
        if (f) std::fclose(f);
        s_log_file_present.store(v);
    }
    return v == 1 ? LOG_FILE : nullptr;
}

extern "C" void mpx_policy_custom_changed(void)
{
    s_custom_present.store(-1);
}

extern "C" const char *mpx_policy_getup_log_file(void)
{
    FILE *f = std::fopen(GU_LOG_FILE, "r");
    if (!f) return nullptr;
    std::fclose(f);
    return GU_LOG_FILE;
}

extern "C" bool mpx_policy_log_saving(void)
{
    return s_saving;
}

extern "C" const char *mpx_policy_log_error(void)
{
    return s_log_error.load();
}

// ── public API ──────────────────────────────────────────────────────────

extern "C" esp_err_t mpx_policy_init(void)
{
    if (s_ready.load(std::memory_order_acquire)) {
        // Already up, but an optional model may have failed to load before (memory, say): try it again now, while
        // nothing runs, instead of only at the next full initialization ("Balance needs the get-up policy").
        // At most once a minute: a load that failed for lack of memory should not cost every start a retry.
        static int64_t s_retry_us = 0;
        const int64_t now_us = esp_timer_get_time();
        if ((!s_gu_ok || !s_cl_ok) && (s_retry_us == 0 || now_us - s_retry_us > 60LL * 1000000)) {
            s_retry_us = now_us;
            policy_lock();
            if (s_ready.load(std::memory_order_acquire) && s_state == MPX_POLICY_IDLE) {
                if (!s_gu_ok) install_getup();
                if (!s_cl_ok) install_climb();
            }
            policy_unlock();
        }
        return ESP_OK;
    }
    policy_lock();
    if (s_ready.load(std::memory_order_acquire)) {
        policy_unlock();
        return ESP_OK;
    }
    const uint32_t stop_at_start = s_stop_serial.load(std::memory_order_acquire);
    s_release_on_idle.store(false);
    esp_err_t result = ESP_OK;
    bool audio_held = false;
    char why[64] = "";
    const int bits = (CONFIG_APP_POLICY_WEIGHT_BITS == 8 || CONFIG_APP_POLICY_WEIGHT_BITS == 16) ?
                     CONFIG_APP_POLICY_WEIGHT_BITS : 32;
    const esp_timer_create_args_t ta = { .callback = tick_cb, .arg = nullptr,
                                         .dispatch_method = ESP_TIMER_TASK, .name = "policy",
                                         .skip_unhandled_events = true };
    // AFE and the policy cannot both fit in PSRAM. Use the existing
    // counted hold to stop/join voice first, then destroy only the front end.
    // HTTP, IMU, servo guards, the agent and the app remain available.
    result = policy_acquire_audio();
    if (result != ESP_OK) goto done;
    audio_held = true;
    s_audio_hold_err = ESP_OK;
    // Start with the first built-in walk trained for this robot (the header's
    // robot name), else the first one. A policy explicitly selected before
    // initialization must survive a failed default and remain selected here.
    if (s_builtin_sel < 0) s_builtin_sel = default_builtin_index();
    if (!s_net.h) result = policy_load_builtin_or_float(bits, why, sizeof(why));
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "built-in policy refused: %s", why);
        goto done;
    }
    // Optional models survive a late worker/timer failure; do not allocate a
    // second copy on every retry. GET reports a model that could not load.
    if (!s_gu_ok) install_getup();
    if (!s_cl_ok) install_climb();

    result = esp_timer_create(&ta, &s_timer);
    if (result != ESP_OK) goto done;
    /* Previous self-deleting workers leave static semaphore objects behind;
     * destroy them before reusing the storage for the next policy load. */
    if (s_tick_done) vSemaphoreDelete(s_tick_done);
    if (s_infer_done) vSemaphoreDelete(s_infer_done);
    if (s_after_done) vSemaphoreDelete(s_after_done);
    s_tick_done = xSemaphoreCreateBinaryStatic(&s_tick_done_buf);
    s_infer_done = xSemaphoreCreateBinaryStatic(&s_infer_done_buf);
    s_after_done = xSemaphoreCreateBinaryStatic(&s_after_done_buf);
    s_workers_run.store(true, std::memory_order_release);
    // Core 1 with the gait (parked while a run is on), above everything but
    // the servo bus itself; the network has its own task just below. These two
    // never write flash, so their stacks can live in PSRAM (XIP stays on).
    if (xTaskCreatePinnedToCoreWithCaps(tick_task, "policy", 6144, nullptr, 22, &s_task, 1,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_task = nullptr;
        result = ESP_ERR_NO_MEM;
        goto done;
    }
    // The network: same core, just below the tick, so the 5 ms tick always
    // gets its turn and the network has the time between.
    if (xTaskCreatePinnedToCoreWithCaps(infer_task, "pol_net", 4096, nullptr, 21, &s_infer, 1,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s_infer = nullptr;
        result = ESP_ERR_NO_MEM;
        goto done;
    }
    // Audio holds and log writes: low priority, core 0. The voice hold can
    // block, and neither it nor a flash write may hold up the policy tick.
    if (xTaskCreatePinnedToCore(after_task, "pol_after", 4096, nullptr, 3, &s_after, 0) != pdPASS) {
        s_after = nullptr;
        result = ESP_ERR_NO_MEM;
        goto done;
    }
    result = esp_timer_start_periodic(s_timer, TICK_US);
    if (result == ESP_OK) {
        s_ready.store(true, std::memory_order_release);
        if (s_stop_serial.load(std::memory_order_acquire) != stop_at_start) s_release_on_idle.store(true);
        policy_unlock();
        return ESP_OK;
    }

done:
    policy_init_rollback();
    if (audio_held) {
        voice_glue::release("policy");
        s_audio_hold.store(AudioHold::FREE);
    }
    policy_unlock();
    return result;
}

esp_err_t policy_start_locked(float seconds, float hold_s, bool force, bool dry, char *why, int why_len)
{
    if (!s_ready.load(std::memory_order_acquire)) {
        std::snprintf(why, why_len, "policy initialization is incomplete");
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_net.h) {
        std::snprintf(why, why_len, "no policy loaded");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state != MPX_POLICY_IDLE) {
        std::snprintf(why, why_len, "a run is already on (%s)", mpx_policy_state_name(s_state));
        return ESP_ERR_INVALID_STATE;
    }
    if (robot::skill_running()) {
        std::snprintf(why, why_len, "a skill is still running or shutting down");
        return ESP_ERR_INVALID_STATE;
    }
    if (!dry && (robot::master_active() || robot::host::active())) {
        std::snprintf(why, why_len, "the robot is held by ROS or another host");
        return ESP_ERR_INVALID_STATE;
    }
    // The contract converts dd with the AT32 range at 310 deg (3100 dd).
    if (!dry && std::fabs(driver_board_get_scale_dd() - 3100.0f) > 0.5f) {
        std::snprintf(why, why_len, "the servo boards' range is %.0f dd, the policy needs 3100",
                      static_cast<double>(driver_board_get_scale_dd()));
        return ESP_ERR_INVALID_STATE;
    }
    // A recovery policy on the calibration this run uses (the robot's own or the file's): its bounds moved to it,
    // and its decoder self-test (recovery checks.decoder_selftest: no target within 15 deg of a track end) passed.
    if (s_net.dec || (s_gu_ok && s_gu_net.dec)) {
        double off[POL_N], off_gu[POL_N];
        for (int i = 0; i < POL_N; ++i) {
            off[i] = s_use_robot_offsets ? robot::get_offset(i + 1) : s_net.h->offsets_deg[i];
            off_gu[i] = (s_use_robot_offsets || !s_gu_ok) ? off[i] : s_gu_net.h->offsets_deg[i];
        }
        const char *bad = nullptr;
        if (s_net.dec) {
            pol_bounds_calibrate(&s_net, off);
            bad = pol_decoder_selftest(&s_net, off);
        }
        if (!bad && s_gu_ok && s_gu_net.dec) {
            pol_bounds_calibrate(&s_gu_net, off_gu);
            if (pol_decoder_selftest(&s_gu_net, off_gu)) bad = "the get-up: a target too near a servo's track end";
        }
        if (bad) {
            std::snprintf(why, why_len, "%s with the %s calibration", bad,
                          s_use_robot_offsets ? "robot's own" : "policy file's");
            return ESP_ERR_INVALID_STATE;
        }
    }
    if (!force && !dry && std::strcmp(s_net.h->robot, CONFIG_APP_POLICY_ROBOT) != 0) {
        std::snprintf(why, why_len, "this policy is for %s, the robot is %s (add `force` to run it anyway)",
                      s_net.h->robot, CONFIG_APP_POLICY_ROBOT);
        return ESP_ERR_INVALID_ARG;
    }
    if (!std::isfinite(seconds) || !(seconds >= 0.0f) || seconds > 3600.0f || !std::isfinite(hold_s) ||
        !(hold_s >= 0.0f) || hold_s > 60.0f) {
        std::snprintf(why, why_len, "bad duration");
        return ESP_ERR_INVALID_ARG;
    }
    bool busy;
    portENTER_CRITICAL(&s_mux);
    const AudioHold audio = s_audio_hold.load();
    busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING || s_saving ||
           (audio != AudioHold::FREE && audio != AudioHold::HELD);
    if (!busy) {
        s_release_on_idle.store(true);
        s_req_start = true;
        s_req_stop = false;
        s_keepalive_us = esp_timer_get_time();
        s_req_seconds = seconds;
        s_req_hold = hold_s;
        s_req_dry = dry;
        // PREP from here: a load or a second start is refused until it ends.
        s_state = MPX_POLICY_PREP;
        s_st.state = MPX_POLICY_PREP;
    }
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        std::snprintf(why, why_len, "a run or the size test is on");
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

extern "C" esp_err_t mpx_policy_start(float seconds, float hold_s, bool force, bool dry, char *why, int why_len)
{
    policy_lock();
    const esp_err_t e = policy_start_locked(seconds, hold_s, force, dry, why, why_len);
    policy_unlock();
    return e;
}

extern "C" void mpx_policy_set_keep_up(bool on)
{
    s_keep_up = on;
}

extern "C" void mpx_policy_set_stairs(bool on)
{
    s_stairs = on;
}

extern "C" bool mpx_policy_set_auto_getup(bool on)
{
    if (on && !s_gu_ok) return false;
    s_auto_getup = on;
    portENTER_CRITICAL(&s_mux);
    s_st.auto_getup = on;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

extern "C" void mpx_policy_set_auto_right(bool on)
{
    s_auto_right.store(on);
    ESP_LOGI(TAG, "always gets back up: %s", on ? "on" : "off");
}

extern "C" esp_err_t mpx_policy_getup(bool force, char *why, int why_len)
{
    policy_lock();
    if (!s_gu_ok) {
        std::snprintf(why, why_len, "no get-up policy (none built in, none uploaded)");
        policy_unlock();
        return ESP_ERR_NOT_FOUND;
    }
    if (!force && std::strcmp(s_gu_net.h->robot, CONFIG_APP_POLICY_ROBOT) != 0) {
        std::snprintf(why, why_len, "the get-up policy is for %s, the robot is %s (add `force` to run it anyway)",
                      s_gu_net.h->robot, CONFIG_APP_POLICY_ROBOT);
        policy_unlock();
        return ESP_ERR_INVALID_ARG;
    }
    if (s_net.h && std::memcmp(s_gu_net.h->signs, s_net.h->signs, sizeof(s_net.h->signs)) != 0) {
        std::snprintf(why, why_len, "the get-up's servo directions differ from the walk's (%s): choose a %s walk",
                      s_net.h->name, s_gu_net.h->robot);
        policy_unlock();
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    const bool busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING;
    if (!busy) s_req_getup = true;
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        std::snprintf(why, why_len, "a run or the size test is on");
        policy_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    // The walk's checks and start (its servo configuration, calibration and
    // gyro bias); `force` also covers the walk policy's robot.
    const float gmax = s_gu_net.dec ? s_gu_net.dec->getup_timeout_s : GETUP_MAX_S;
    const esp_err_t e = policy_start_locked(gmax + 5.0f, 0.0f, true, false, why, why_len);
    if (e != ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        s_req_getup = false;
        portEXIT_CRITICAL(&s_mux);
    }
    policy_unlock();
    return e;
}

extern "C" bool mpx_policy_file_is_getup(const void *head, size_t len)
{
    if (len < MPXP_HEADER_SIZE) return false;
    mpxp_header_t h;
    std::memcpy(&h, head, sizeof(h));
    return h.magic == MPXP_MAGIC && (h.flags & MPXP_FLAG_GETUP) != 0;
}

namespace {
/* Idle and nothing queued (under the lock): the get-up slot may change. */
bool getup_slot_idle()
{
    portENTER_CRITICAL(&s_mux);
    const bool busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING;
    portEXIT_CRITICAL(&s_mux);
    return !busy;
}
}  // namespace

extern "C" esp_err_t mpx_policy_reload_getup(char *why, int why_len)
{
    // Not loaded yet: the first initialization reads the uploaded file (and refuses it the same way)
    if (!s_ready.load(std::memory_order_acquire)) {
        const esp_err_t e = mpx_policy_init();
        if (e != ESP_OK) {
            std::snprintf(why, why_len, "policy initialization failed: %s", esp_err_to_name(e));
            return e;
        }
    } else {
        policy_lock();
        if (!getup_slot_idle()) {
            policy_unlock();
            std::snprintf(why, why_len, "a run or a test is on");
            return ESP_ERR_INVALID_STATE;
        }
        free_getup();
        install_getup();
        policy_unlock();
    }
    mpx_policy_status_t st;
    portENTER_CRITICAL(&s_mux);
    st = s_st;
    portEXIT_CRITICAL(&s_mux);
    if (st.getup_custom) return ESP_OK;
    // refused: the built-in one stays, and the file goes (so no start tries it again)
    std::snprintf(why, why_len, "%s", st.getup_error[0] ? st.getup_error : "the uploaded get-up was not loaded");
    std::remove(MPX_POLICY_CUSTOM_GETUP_FILE);
    return ESP_ERR_INVALID_ARG;
}

extern "C" esp_err_t mpx_policy_forget_getup(char *why, int why_len)
{
    policy_lock();
    if (!getup_slot_idle()) {
        policy_unlock();
        std::snprintf(why, why_len, "a run or a test is on");
        return ESP_ERR_INVALID_STATE;
    }
    std::remove(MPX_POLICY_CUSTOM_GETUP_FILE);
    if (s_ready.load(std::memory_order_acquire)) {
        free_getup();
        install_getup();
    }
    portENTER_CRITICAL(&s_mux);
    s_st.getup_custom = false;
    portEXIT_CRITICAL(&s_mux);
    policy_unlock();
    ESP_LOGI(TAG, "uploaded get-up removed: the built-in one from now on");
    return ESP_OK;
}

extern "C" esp_err_t mpx_policy_climb(bool force, char *why, int why_len)
{
    policy_lock();
    if (!s_cl_ok) {
        std::snprintf(why, why_len, "no climb policy (policies/climb.mpxp) is built in");
        policy_unlock();
        return ESP_ERR_NOT_FOUND;
    }
    // trained for this robot, or a variant of it (sku1_lidar on an sku1)
    const char *pr = s_cl_net.h->robot;
    const size_t n = std::strlen(CONFIG_APP_POLICY_ROBOT);
    const bool same = std::strncmp(pr, CONFIG_APP_POLICY_ROBOT, n) == 0 && (pr[n] == '\0' || pr[n] == '_');
    if (!force && !same) {
        std::snprintf(why, why_len, "the climb policy is for %s, the robot is %s (add `force` to run it anyway)", pr,
                      CONFIG_APP_POLICY_ROBOT);
        policy_unlock();
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    const bool busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING;
    if (!busy) s_req_climb = true;
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        std::snprintf(why, why_len, "a run or the size test is on");
        policy_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    // The walk's checks and start (servo configuration, calibration, gyro bias, the ramp to the stand), then a
    // 1 s hold, then CLIMB (which ends the run itself).
    const float total = RAMP_IN_S + CLIMB_HOLD_IN_S + s_cl_net.h->cmd_max[0] + CLIMB_HOLD_TOP_S + 10.0f;
    const esp_err_t e = policy_start_locked(total, CLIMB_HOLD_IN_S, true, false, why, why_len);
    if (e != ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        s_req_climb = false;
        portEXIT_CRITICAL(&s_mux);
    }
    policy_unlock();
    return e;
}

extern "C" void mpx_policy_set_deadman_ms(uint32_t ms)
{
    portENTER_CRITICAL(&s_mux);
    s_deadman_us = static_cast<int64_t>(ms) * 1000;
    s_keepalive_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_mux);
}

extern "C" void mpx_policy_keepalive(void)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_mux);
    s_keepalive_us = now;
    portEXIT_CRITICAL(&s_mux);
}

extern "C" bool mpx_policy_selftest(float *max_err, float *us_avg, float *us_max)
{
    return mpx_policy_selftest_full(max_err, nullptr, nullptr, nullptr, us_avg, us_max);
}

extern "C" bool mpx_policy_selftest_full(float *max_err, float *worst_deg, int *bits, bool *ok, float *us_avg,
                                         float *us_max)
{
    policy_lock();
    if (!s_net.h || !s_work) {
        policy_unlock();
        return false;
    }
    portENTER_CRITICAL(&s_mux);
    const bool busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING;
    if (!busy) s_bench_busy = true;
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        policy_unlock();
        return false;
    }
    const float e = pol_selftest(&s_net, s_work);
    float mean_deg = 0.0f;
    const float wdeg = pol_selftest_deg(&s_net, s_work, &mean_deg);
    float avg = -1.0f, worst = -1.0f;
    (void)policy_time_forward(200, &avg, &worst);
    portENTER_CRITICAL(&s_mux);
    s_bench_busy = false;
    portEXIT_CRITICAL(&s_mux);
    if (max_err) *max_err = e;
    if (worst_deg) *worst_deg = wdeg;
    if (bits) *bits = s_bits;
    if (ok) *ok = selftest_ok(s_bits, e, wdeg);
    if (us_avg) *us_avg = avg;
    if (us_max) *us_max = worst;
    policy_unlock();
    return true;
}

extern "C" esp_err_t mpx_policy_bench_start(int bits, char *why, int why_len)
{
    if (bits != 32 && bits != 16 && bits != 8) {
        std::snprintf(why, why_len, "bits: 32, 16 or 8");
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    const bool busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING;
    if (!busy) {
        s_bench_busy = true;
        s_bench = {};
        s_bench.running = true;
        s_bench.n_total = MPX_POLICY_BENCH_MAX;
        s_bench.bits = static_cast<uint8_t>(bits);
    }
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        std::snprintf(why, why_len, "a run or a test is on");
        return ESP_ERR_INVALID_STATE;
    }
    // The policy's core and priority: what a run would see.
    if (xTaskCreatePinnedToCore(bench_task, "pol_bench", 4096, nullptr, 22, nullptr, 1) != pdPASS) {
        portENTER_CRITICAL(&s_mux);
        s_bench.running = false;
        s_bench_busy = false;
        portEXIT_CRITICAL(&s_mux);
        std::snprintf(why, why_len, "out of memory");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "size test started (%d-bit weights)", bits);
    return ESP_OK;
}

extern "C" int mpx_policy_builtin_count(void)
{
    return N_BUILTINS + (custom_present() ? 1 : 0);
}

extern "C" const char *mpx_policy_builtin_id(int i)
{
    if (i >= 0 && i < N_BUILTINS) return BUILTINS[i].id;
    if (i == CUSTOM_SEL && custom_present()) return MPX_POLICY_CUSTOM_ID;
    return nullptr;
}

extern "C" const char *mpx_policy_builtin_current(void)
{
    if (s_builtin_sel == CUSTOM_SEL) return MPX_POLICY_CUSTOM_ID;
    return BUILTINS[s_builtin_sel >= 0 ? s_builtin_sel : default_builtin_index()].id;
}

extern "C" esp_err_t mpx_policy_select(const char *id, char *why, int why_len)
{
    policy_lock();
    int k = -1;
    for (int i = 0; i < N_BUILTINS; ++i)
        if (id && std::strcmp(id, BUILTINS[i].id) == 0) k = i;
    if (id && std::strcmp(id, MPX_POLICY_CUSTOM_ID) == 0 && custom_present()) k = CUSTOM_SEL;
    if (k < 0) {
        std::snprintf(why, why_len, "no built-in policy '%s'", id ? id : "");
        policy_unlock();
        return ESP_ERR_NOT_FOUND;
    }
    portENTER_CRITICAL(&s_mux);
    const bool busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING;
    if (!busy) s_bench_busy = true;
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        std::snprintf(why, why_len, "a run or a test is on");
        policy_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    const bool fresh = !s_ready.load(std::memory_order_acquire) && !s_net.h;
    esp_err_t e = fresh ? policy_acquire_audio() : ESP_OK;
    const int old = s_builtin_sel;
    s_builtin_sel = k;
    // install() keeps the old policy until the new one is placed and self-tested.
    if (e == ESP_OK) e = policy_load_builtin(s_bits, why, why_len);
    if (e != ESP_OK && !fresh && !s_net.h) {
        // The walk was unloaded to make room (policy_load_custom) and the new one failed: a built-in again
        s_builtin_sel = default_builtin_index();
        char why2[96];
        if (policy_load_builtin(s_bits, why2, sizeof(why2)) == ESP_OK) {
            ESP_LOGW(TAG, "'%s' refused; the built-in walk '%s' is loaded again", id, BUILTINS[s_builtin_sel].id);
        } else {
            ESP_LOGE(TAG, "'%s' refused, and the built-in walk did not load again: %s", id, why2);
        }
    } else if (e != ESP_OK) {
        s_builtin_sel = old;
        if (fresh) {
            policy_init_rollback();
            voice_glue::release("policy");
            s_audio_hold.store(AudioHold::FREE);
        }
    } else {
        ESP_LOGI(TAG, "built-in policy now '%s'", id);
    }
    portENTER_CRITICAL(&s_mux);
    s_bench_busy = false;
    portEXIT_CRITICAL(&s_mux);
    policy_unlock();
    return e;
}

extern "C" esp_err_t mpx_policy_set_weight_bits(int bits, char *why, int why_len)
{
    policy_lock();
    if (bits != 32 && bits != 16 && bits != 8) {
        std::snprintf(why, why_len, "bits: 32, 16 or 8");
        policy_unlock();
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    const bool busy = s_state != MPX_POLICY_IDLE || s_req_start || s_bench_busy || s_job.state.load() == JOB_RUNNING;
    if (!busy) s_bench_busy = true;
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        std::snprintf(why, why_len, "a run or a test is on");
        policy_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    const bool fresh = !s_ready.load(std::memory_order_acquire) && !s_net.h;
    esp_err_t e = fresh ? policy_acquire_audio() : ESP_OK;
    // The old copy stays until the new one is placed and self-tested
    // (install()), so both fit or the old one stays.
    if (e == ESP_OK) e = policy_load_builtin(bits, why, why_len);
    if (e != ESP_OK && fresh) {
        policy_init_rollback();
        voice_glue::release("policy");
        s_audio_hold.store(AudioHold::FREE);
    }
    if (e == ESP_OK) ESP_LOGI(TAG, "weights now %d-bit", bits);
    portENTER_CRITICAL(&s_mux);
    s_bench_busy = false;
    portEXIT_CRITICAL(&s_mux);
    policy_unlock();
    return e;
}

extern "C" void mpx_policy_bench_get(mpx_policy_bench_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_bench;
    portEXIT_CRITICAL(&s_mux);
}

extern "C" bool mpx_policy_cmd_max(float out[3])
{
    if (!s_ready.load(std::memory_order_acquire) || !s_net.h) return false;
    std::memcpy(out, s_net.h->cmd_max, sizeof(float) * 3);
    return true;
}

extern "C" bool mpx_policy_set_own_calibration(bool own)
{
    if (s_state != MPX_POLICY_IDLE) return false;
    s_use_robot_offsets = own;
    portENTER_CRITICAL(&s_mux);
    s_st.robot_offsets = own;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

extern "C" void mpx_policy_set_log(bool on)
{
    s_log_req = on;
}

extern "C" size_t mpx_policy_log_count(size_t *dropped)
{
    policy_lock();
    if (dropped) *dropped = s_log_dropped;
    const size_t n = s_log ? s_log_n : 0;
    policy_unlock();
    return n;
}

extern "C" const char *mpx_policy_log_header(void)
{
    return "t_ms,phase,dt_us,tick_us,exchange_us,network_us,late,fresh_legs,tilt_deg,temp_c,"
           "current_ma,track_mean_deg,track_max_deg,vx,vy,wz";
}

extern "C" bool mpx_policy_log_row(size_t i, char *buf, size_t len)
{
    policy_lock();
    if (!s_log || i >= s_log_n || s_state != MPX_POLICY_IDLE) {
        policy_unlock();
        return false;
    }
    static const char *const ph[] = { "idle", "prep", "ramp_in", "hold_in", "run", "ramp_out", "hold_out",
                                      "getup", "climb" };
    const LogRec &r = s_log[i];
    char tilt[12];
    tilt[0] = '\0';
    if (r.tilt_cdeg != INT16_MIN) std::snprintf(tilt, sizeof(tilt), "%.2f", r.tilt_cdeg / 100.0);
    std::snprintf(buf, len, "%lu,%s,%lu,%u,%u,%u,%u,%u,%s,%.1f,%d,%.2f,%.2f,%.3f,%.3f,%.3f",
                  static_cast<unsigned long>(r.t_ms), r.phase < 9 ? ph[r.phase] : "?",
                  static_cast<unsigned long>(r.dt_us), r.tick_us, r.ex_us, r.fwd_us, r.flags & 1u,
                  __builtin_popcount(r.flags >> 4), tilt, r.temp_dc / 10.0, r.cur_ma,
                  r.trk_mean_cdeg / 100.0, r.trk_max_cdeg / 100.0, r.vx_mm / 1000.0, r.vy_mm / 1000.0,
                  r.wz_mrad / 1000.0);
    policy_unlock();
    return true;
}

extern "C" void mpx_policy_stop(const char *reason)
{
    /* Stop is also the explicit way out of a loaded-but-idle RL resource
     * mode. Latch it even during lazy initialization; init compares this
     * serial before enabling a subsequent start. */
    s_stop_serial.fetch_add(1, std::memory_order_acq_rel);
    s_release_on_idle.store(true);
    portENTER_CRITICAL(&s_mux);
    if (s_req_start) {
        // Accepted but not begun: cancel it; nothing has moved.
        s_req_start = false;
        s_state = MPX_POLICY_IDLE;
        s_st.state = MPX_POLICY_IDLE;
        std::snprintf(s_st.last_stop, sizeof(s_st.last_stop), "%s (before it began)", reason ? reason : "stop");
    } else if (s_state != MPX_POLICY_IDLE) {
        s_req_stop = true;
        std::snprintf(s_req_why, sizeof(s_req_why), "%s", reason ? reason : "stop");
    }
    portEXIT_CRITICAL(&s_mux);
}

extern "C" void mpx_policy_set_cmd(float vx, float vy, float wz)
{
    policy_lock();
    float m[3] = { 0.1f, 0.1f, 0.5f };
    if (s_net.h) std::memcpy(m, s_net.h->cmd_max, sizeof(m));
    const float in[3] = { vx, vy, wz };
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < 3; ++i) {
        float v = std::isfinite(in[i]) ? in[i] : 0.0f;
        if (v > m[i]) v = m[i];
        if (v < -m[i]) v = -m[i];
        s_cmd[i] = v;
        s_st.cmd[i] = v;
    }
    portEXIT_CRITICAL(&s_mux);
    policy_unlock();
}

extern "C" bool mpx_policy_active(void)
{
    return s_state != MPX_POLICY_IDLE;
}

/* The tilt as auto_right_tick() measures it (the get-up's IMU mount, else the walk policy's): the stress test's
 * "landed / still down" check. */
extern "C" float mpx_policy_tilt_now(void)
{
    policy_lock();
    const pol_net_t &n = (s_gu_ok && s_gu_net.h) ? s_gu_net : s_net;
    if (!n.h) {
        policy_unlock();
        return NAN;
    }
    const robot::ImuData d = robot::imu_read();
    const double a[3] = { d.ax, d.ay, d.az };
    const double an = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (d.seq == 0 || esp_timer_get_time() - d.t_us > IMU_MAX_AGE_US || !(an > ACC_DROPOUT_G)) return NAN;
    const float *m = n.h->imu_R;
    double b[3];
    for (int r = 0; r < 3; ++r) b[r] = m[3 * r] * a[0] + m[3 * r + 1] * a[1] + m[3 * r + 2] * a[2];
    const double as_sensor[3] = { b[0], b[1], -b[2] };
    const float tilt = static_cast<float>(pol_tilt_deg(as_sensor));
    policy_unlock();
    return tilt;
}

extern "C" void mpx_policy_get_status(mpx_policy_status_t *out)
{
    policy_lock();
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);
    out->state = s_state;
    out->auto_right = s_ready.load(std::memory_order_acquire) && s_auto_right.load() && s_gu_ok;
    constexpr uint32_t caps_int = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    out->ram_free = static_cast<uint32_t>(heap_caps_get_free_size(caps_int));
    out->ram_min_free = static_cast<uint32_t>(heap_caps_get_minimum_free_size(caps_int));
    /* heap_caps_get_largest_free_block() walks every block of the internal
     * heap under the heap's lock, a critical section: about 20 ms with
     * interrupts off on the caller's core. Called for every status reply (the
     * app's and `mpx rl run`'s 250 ms keepalives), it froze core 0 three times
     * a second during a run: the RL tick (esp_timer, core 0) skipped a step
     * every ~360 ms and the IMU task fell behind ("IMU sample invalid").
     * Found with CONFIG_APP_STALL_PROBE. Measure it only while idle, at most
     * every 5 s; during a run report the value from before it. */
    static uint32_t s_ram_largest = 0;
    static int64_t s_ram_largest_us = 0;
    const int64_t now_us = esp_timer_get_time();
    if (out->state == MPX_POLICY_IDLE && (s_ram_largest_us == 0 || now_us - s_ram_largest_us >= 5000000)) {
        s_ram_largest = static_cast<uint32_t>(heap_caps_get_largest_free_block(caps_int));
        s_ram_largest_us = now_us;
    }
    out->ram_largest = s_ram_largest;
    // Nothing loaded since boot: what the selected built-in is, from its header (no load, no checksum)
    if (!out->skill_known) {
        const int sel = s_builtin_sel >= 0 ? s_builtin_sel : default_builtin_index();
        if (sel < N_BUILTINS && skill_status_peek(BUILTINS[sel].start,
                                                  static_cast<size_t>(BUILTINS[sel].end - BUILTINS[sel].start))) {
            portENTER_CRITICAL(&s_mux);
            const mpx_policy_state_t st = out->state;
            const uint32_t lf = out->ram_free, lm = out->ram_min_free, ll = out->ram_largest;
            const bool ar = out->auto_right;
            *out = s_st;
            out->state = st;
            out->ram_free = lf;
            out->ram_min_free = lm;
            out->ram_largest = ll;
            out->auto_right = ar;
            portEXIT_CRITICAL(&s_mux);
        }
    }
    policy_unlock();
}

extern "C" const char *mpx_policy_state_name(mpx_policy_state_t s)
{
    switch (s) {
    case MPX_POLICY_IDLE:     return "idle";
    case MPX_POLICY_PREP:     return "preparing (servo config, gyro bias)";
    case MPX_POLICY_RAMP_IN:  return "ramping to the stand";
    case MPX_POLICY_HOLD_IN:  return "holding the stand";
    case MPX_POLICY_RUN:      return "RUNNING the policy";
    case MPX_POLICY_RAMP_OUT: return "stopping: ramping to the stand";
    case MPX_POLICY_HOLD_OUT: return "stopping: holding the stand";
    case MPX_POLICY_GETUP:    return "GETTING UP";
    case MPX_POLICY_CLIMB:    return "CLIMBING";
    }
    return "?";
}
