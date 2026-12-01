#include "util/health.h"

#include <cstdio>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "fs/littlefs_manager.h"
#if CONFIG_APP_POLICY_ENABLE
#include "rl/mpx_policy.h"
#endif

static const char *TAG = "health";

namespace util {
namespace {

constexpr std::uint32_t INTERNAL_CAPS = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
constexpr std::uint32_t TASK_STACK    = 3584;
constexpr UBaseType_t   TASK_PRIORITY = 1;
constexpr BaseType_t    TASK_CORE     = 1;

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
Health       s_last = {};
TaskHandle_t s_task = nullptr;

bool run_on()
{
#if CONFIG_APP_POLICY_ENABLE
    return mpx_policy_active();
#else
    return false;
#endif
}

void sample(Health &h, bool storage)
{
    h.ram_free       = static_cast<std::uint32_t>(heap_caps_get_free_size(INTERNAL_CAPS));
    h.ram_min_free   = static_cast<std::uint32_t>(heap_caps_get_minimum_free_size(INTERNAL_CAPS));
    h.psram_free     = static_cast<std::uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    h.psram_min_free = static_cast<std::uint32_t>(heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
    h.ram_largest    = static_cast<std::uint32_t>(heap_caps_get_largest_free_block(INTERNAL_CAPS));
    h.psram_largest  = static_cast<std::uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    h.ram_low = h.ram_free < HEALTH_RAM_LOW_FREE || h.ram_min_free < HEALTH_RAM_MIN_FREE;
    if (storage) {
        std::size_t total = 0, used = 0;
        if (fs::stats(total, used) && total > 0 && used <= total) {
            h.storage_total    = static_cast<std::uint32_t>(total);
            h.storage_used     = static_cast<std::uint32_t>(used);
            h.storage_free     = static_cast<std::uint32_t>(total - used);
            h.storage_used_pct = static_cast<std::uint8_t>((static_cast<std::uint64_t>(used) * 100 + total / 2) / total);
            h.storage_full = h.storage_free < HEALTH_STORAGE_FULL_FREE;
            h.storage_low  = h.storage_full || h.storage_free < HEALTH_STORAGE_LOW_FREE ||
                             h.storage_used_pct >= HEALTH_STORAGE_LOW_PCT;
        }
    }
    h.valid = true;
}

/* One warning when a limit is crossed, one line when it clears. */
void report(const Health &was, const Health &now)
{
    const unsigned free_kb = now.storage_free / 1024, total_kb = now.storage_total / 1024;
    if (now.storage_full && !was.storage_full) {
        ESP_LOGW(TAG, "STORAGE FULL: %u KB free of %u KB (%u%% used) - uploads and saves will be refused; "
                      "delete skills, GIFs or logs", free_kb, total_kb, now.storage_used_pct);
    } else if (now.storage_low && !was.storage_low) {
        ESP_LOGW(TAG, "storage almost full: %u KB free of %u KB (%u%% used)", free_kb, total_kb,
                 now.storage_used_pct);
    } else if (was.valid && was.storage_low && !now.storage_low) {
        ESP_LOGI(TAG, "storage ok again: %u KB free of %u KB", free_kb, total_kb);
    }
    if (now.ram_low && !was.ram_low) {
        ESP_LOGW(TAG, "RAM LOW: internal %u KB free (lowest since boot %u KB); PSRAM %u KB free",
                 static_cast<unsigned>(now.ram_free / 1024), static_cast<unsigned>(now.ram_min_free / 1024),
                 static_cast<unsigned>(now.psram_free / 1024));
    } else if (was.valid && was.ram_low && !now.ram_low) {
        ESP_LOGI(TAG, "RAM ok again: internal %u KB free", static_cast<unsigned>(now.ram_free / 1024));
    }
}

void update(bool storage)
{
    Health was, now;
    taskENTER_CRITICAL(&s_mux);
    was = s_last;
    taskEXIT_CRITICAL(&s_mux);
    now = was;                        /* the storage keeps its last value when it is not sampled */
    sample(now, storage || !was.valid);
    taskENTER_CRITICAL(&s_mux);
    s_last = now;
    taskEXIT_CRITICAL(&s_mux);
    if (!was.valid) {
        ESP_LOGI(TAG, "storage %u of %u KB used (%u%%), internal RAM %u KB free, PSRAM %u KB free",
                 static_cast<unsigned>(now.storage_used / 1024), static_cast<unsigned>(now.storage_total / 1024),
                 now.storage_used_pct, static_cast<unsigned>(now.ram_free / 1024),
                 static_cast<unsigned>(now.psram_free / 1024));
    }
    report(was, now);
}

void health_task(void *)
{
    for (;;) {
        update(!run_on());
        vTaskDelay(pdMS_TO_TICKS(HEALTH_SAMPLE_S * 1000));
    }
}

}  // namespace

bool health_start()
{
    if (s_task) return true;
    if (xTaskCreatePinnedToCore(health_task, "health", TASK_STACK, nullptr, TASK_PRIORITY, &s_task, TASK_CORE) !=
        pdPASS) {
        s_task = nullptr;
        ESP_LOGW(TAG, "could not start the health monitor");
        return false;
    }
    return true;
}

Health health_get()
{
    taskENTER_CRITICAL(&s_mux);
    const Health h = s_last;
    taskEXIT_CRITICAL(&s_mux);
    return h;
}

void health_refresh()
{
    update(true);
}

std::size_t health_json(char *buf, std::size_t n)
{
    const Health h = health_get();
    char warn[64] = "";
    std::size_t w = 0;
    auto add = [&](bool on, const char *name) {
        if (!on || w >= sizeof(warn)) return;
        const int k = std::snprintf(warn + w, sizeof(warn) - w, "%s\"%s\"", w ? "," : "", name);
        if (k > 0) w += static_cast<std::size_t>(k);
    };
    add(h.storage_full, "storage_full");
    add(h.storage_low && !h.storage_full, "storage_low");
    add(h.ram_low, "ram_low");
    const int k = std::snprintf(buf, n,
        "{\"valid\":%s,\"storage_total\":%lu,\"storage_used\":%lu,\"storage_free\":%lu,\"storage_used_pct\":%u,"
        "\"ram_free\":%lu,\"ram_min_free\":%lu,\"ram_largest\":%lu,\"psram_free\":%lu,\"psram_min_free\":%lu,"
        "\"psram_largest\":%lu,\"warnings\":[%s]}",
        h.valid ? "true" : "false", static_cast<unsigned long>(h.storage_total),
        static_cast<unsigned long>(h.storage_used), static_cast<unsigned long>(h.storage_free),
        static_cast<unsigned>(h.storage_used_pct), static_cast<unsigned long>(h.ram_free),
        static_cast<unsigned long>(h.ram_min_free), static_cast<unsigned long>(h.ram_largest),
        static_cast<unsigned long>(h.psram_free), static_cast<unsigned long>(h.psram_min_free),
        static_cast<unsigned long>(h.psram_largest), warn);
    return (k > 0 && static_cast<std::size_t>(k) < n) ? static_cast<std::size_t>(k) : 0;
}

}  // namespace util
