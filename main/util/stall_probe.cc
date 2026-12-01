#include "util/stall_probe.h"

#include "sdkconfig.h"

#if CONFIG_APP_STALL_PROBE

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/task.h"

/* Stall probe (diagnostics, CONFIG_APP_STALL_PROBE): who freezes core 0?
 *
 * The sampler runs on core 1 at the top priority, 1000 times a second, and
 * writes the name of the task running on CORE 0 at that instant into a ring.
 * A running task always has a valid control block, so this never touches a
 * deleted task (uxTaskGetSystemState() can: see APP_SYSMON_ENABLE).
 *
 * The detector runs on core 0 at priority 20 and wakes every 2 ms. When a
 * wake-up comes more than STALL_US late, core 0 was frozen for anything at
 * priority 20 and below, which is also what delays the RL tick (esp_timer,
 * priority 22) and the IMU task (10). It then prints one line: the core-0
 * tasks the sampler saw during the freeze, in milliseconds, and how many
 * samples are missing. Missing samples mean core 1 could not run either,
 * the signature of a flash operation, which pauses both cores.
 *
 * Printing a line takes ~15 ms at 115200 baud, so the detector only queues
 * the text; a priority-1 task prints it and never delays what is measured. */

namespace util {
namespace {

const char *TAG = "stall";

constexpr int     RING          = 512;     // 0.5 s of samples
constexpr int64_t STALL_US      = 4000;    // a 2 ms sleep that took longer than this (catches a 5 ms tick late by 2.5 ms+)
constexpr int     MAX_NAMES     = 6;
constexpr int     NAME_LEN      = CONFIG_FREERTOS_MAX_TASK_NAME_LEN;

struct Sample {
    int64_t t_us;
    char    name[NAME_LEN];
};

Sample *s_ring = nullptr;
QueueHandle_t s_lines = nullptr;           // formatted reports for the printer
constexpr int LINE_LEN = 384;
volatile uint32_t s_head = 0;              // samples written so far

void sampler_task(void *)
{
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        TaskHandle_t h = xTaskGetCurrentTaskHandleForCore(0);
        Sample &s = s_ring[s_head % RING];
        const char *n = h ? pcTaskGetName(h) : nullptr;
        std::strncpy(s.name, n ? n : "?", NAME_LEN - 1);
        s.name[NAME_LEN - 1] = '\0';
        s.t_us = esp_timer_get_time();
        s_head = s_head + 1;
        xTaskDelayUntil(&wake, 1);         // 1 ms (CONFIG_FREERTOS_HZ 1000)
    }
}

/* A report line may be cut short: it is a log line, and the queue holds a
 * fixed size. GCC's -Wformat-truncation (an error in this build) would refuse
 * the snprintf calls below for that, so it is off for this function only. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-truncation"
void report(int64_t from, int64_t to)
{
    struct Count { char name[NAME_LEN]; int ms; } counts[MAX_NAMES] = {};
    int n_counts = 0, seen = 0, other = 0;
    int64_t last = from, hole_us = 0;

    const uint32_t head = s_head;
    const uint32_t start = head > RING ? head - RING : 0;
    for (uint32_t i = start; i < head; ++i) {
        const Sample &s = s_ring[i % RING];
        if (s.t_us <= from || s.t_us >= to) continue;
        ++seen;
        if (s.t_us - last > hole_us) hole_us = s.t_us - last;
        last = s.t_us;
        int k = 0;
        while (k < n_counts && std::strncmp(counts[k].name, s.name, NAME_LEN) != 0) ++k;
        if (k == n_counts) {
            if (n_counts == MAX_NAMES) { ++other; continue; }
            std::memcpy(counts[k].name, s.name, NAME_LEN);
            ++n_counts;
        }
        ++counts[k].ms;
    }
    if (to - last > hole_us) hole_us = to - last;

    // busiest first
    for (int a = 0; a < n_counts; ++a)
        for (int b = a + 1; b < n_counts; ++b)
            if (counts[b].ms > counts[a].ms) { Count t = counts[a]; counts[a] = counts[b]; counts[b] = t; }

    char list[160] = "";
    std::size_t len = 0;
    for (int a = 0; a < n_counts && len < sizeof(list); ++a)
        len += std::snprintf(list + len, sizeof(list) - len, "%s%s %d", a ? ", " : "", counts[a].name, counts[a].ms);
    if (other && len < sizeof(list))
        std::snprintf(list + len, sizeof(list) - len, ", other %d", other);

    const int expected = static_cast<int>((to - from) / 1000);
    const int missing = expected > seen ? expected - seen : 0;
    char line[LINE_LEN];
    std::snprintf(line, sizeof(line),
                  "core 0 frozen %.1f ms at %lld ms | running on core 0 (ms): %s | sampler missed %d ms "
                  "(longest hole %.1f ms)%s",
                  (to - from) / 1000.0, static_cast<long long>(to / 1000), seen ? list : "nothing sampled",
                  missing, hole_us / 1000.0, missing >= 5 ? " -> core 1 was paused too: a flash operation" : "");
    (void)xQueueSend(s_lines, line, 0);     // full: drop it rather than wait
}
#pragma GCC diagnostic pop

void printer_task(void *)
{
    char line[LINE_LEN];
    for (;;) {
        if (xQueueReceive(s_lines, line, portMAX_DELAY) == pdTRUE) ESP_LOGW(TAG, "%s", line);
    }
}

void detector_task(void *)
{
    int64_t prev = esp_timer_get_time();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(2));
        const int64_t now = esp_timer_get_time();
        if (now - prev > STALL_US) report(prev, now);
        prev = esp_timer_get_time();         // the report's own time is not a freeze
    }
}

}  // namespace

bool stall_probe_start()
{
    s_ring = static_cast<Sample *>(heap_caps_calloc(RING, sizeof(Sample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!s_ring) return false;
    s_lines = xQueueCreateWithCaps(8, LINE_LEN, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_lines) return false;
    if (xTaskCreatePinnedToCoreWithCaps(printer_task, "stall_log", 4096, nullptr, 1,
                                        nullptr, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS)
        return false;
    /* Neither task ever returns, so neither has to delete itself (a WithCaps
     * task must not). PSRAM stacks: no internal RAM for a diagnostic. */
    if (xTaskCreatePinnedToCoreWithCaps(sampler_task, "stall_smp", 3072, nullptr, configMAX_PRIORITIES - 1,
                                        nullptr, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS)
        return false;
    if (xTaskCreatePinnedToCoreWithCaps(detector_task, "stall_det", 4096, nullptr, 20,
                                        nullptr, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS)
        return false;
    ESP_LOGW(TAG, "stall probe on: logs every freeze of core 0 longer than %d ms (diagnostic build)",
             static_cast<int>(STALL_US / 1000));
    return true;
}

}  // namespace util

#endif  // CONFIG_APP_STALL_PROBE
