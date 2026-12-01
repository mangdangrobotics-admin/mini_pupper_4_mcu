#pragma once
/* The robot's health: how full the storage is and how much RAM is left, and a warning when either runs low.
 *
 * A low-priority task (core 1) samples every HEALTH_SAMPLE_S seconds and keeps the last sample; readers
 * (the status replies, GET /v1/system/health) take that copy and never touch the file system themselves.
 * The storage is not sampled while an RL run is on (the file system walk would only compete with the run's
 * log); its last value stays. When a limit is crossed, one warning goes to the serial log, and one again
 * when it clears.
 *
 * Limits:
 *   storage_low   less than HEALTH_STORAGE_LOW_FREE free, or HEALTH_STORAGE_LOW_PCT % used
 *   storage_full  less than HEALTH_STORAGE_FULL_FREE free: an RL policy (~400 KB) or a skill no longer fits
 *   ram_low       internal RAM free now under HEALTH_RAM_LOW_FREE, or it fell under HEALTH_RAM_MIN_FREE since boot
 */
#include <cstddef>
#include <cstdint>

namespace util {

constexpr std::uint32_t HEALTH_SAMPLE_S          = 10;
constexpr std::uint32_t HEALTH_STORAGE_LOW_FREE  = 1024 * 1024;
constexpr std::uint32_t HEALTH_STORAGE_LOW_PCT   = 90;
constexpr std::uint32_t HEALTH_STORAGE_FULL_FREE = 256 * 1024;
constexpr std::uint32_t HEALTH_RAM_LOW_FREE      = 20 * 1024;
constexpr std::uint32_t HEALTH_RAM_MIN_FREE      = 10 * 1024;

struct Health {
    bool          valid;            /* a sample has been taken */
    std::uint32_t storage_total;    /* bytes, the LittleFS "storage" partition */
    std::uint32_t storage_used;
    std::uint32_t storage_free;
    std::uint8_t  storage_used_pct;
    std::uint32_t ram_free;         /* internal RAM (MALLOC_CAP_INTERNAL), bytes */
    std::uint32_t ram_min_free;     /* its lowest since boot */
    std::uint32_t psram_free;
    std::uint32_t psram_min_free;
    std::uint32_t ram_largest;      /* the largest block one allocation can get */
    std::uint32_t psram_largest;
    bool          storage_low;
    bool          storage_full;
    bool          ram_low;
};

/** Start the sampling task (after the file system is mounted). Safe to call twice. */
bool health_start();

/** The last sample (valid false before the first). No file-system access. */
Health health_get();

/** Sample the storage now (after a big write or delete); the calling task does the file-system walk. */
void health_refresh();

/** The last sample as a JSON object, {"storage_total":..,..,"warnings":["storage_low",..]}, into @p buf.
 * Returns the length written (0 when it does not fit). */
std::size_t health_json(char *buf, std::size_t n);

}  // namespace util
