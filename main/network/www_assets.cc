#include "network/www_assets.h"

#include <cstdio>
#include <cstring>
#include <sys/stat.h>
#include <vector>

#include "esp_log.h"
#include "esp_littlefs.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "fs/littlefs_manager.h"
#include "sdkconfig.h"

static const char *TAG = "www_assets";

/* ── LittleFS mount point (must match fs/littlefs_manager.cc) ── */
static constexpr const char *MOUNT_POINT = "/fs";

/* ── Embedded binary symbols (linked via EMBED_FILES in CMakeLists) ── */

// Each www file is linked as _binary_<filename>_start / _end
// NOTE: symbol names are based on the filename only (path prefix stripped).

#define DECLARE_EMBED(name)                                                  \
    extern const uint8_t _binary_##name##_start[];                           \
    extern const uint8_t _binary_##name##_end[]

// ── App shell (the large files are embedded as .gz only, see main/CMakeLists.txt)
DECLARE_EMBED(index_html);
DECLARE_EMBED(index_html_gz);
DECLARE_EMBED(index_css_gz);
DECLARE_EMBED(m_js_gz);
DECLARE_EMBED(manifest_json);
DECLARE_EMBED(manifest_json_gz);
DECLARE_EMBED(sw_js);
DECLARE_EMBED(sw_js_gz);

// ── Icons and the calibration viewer ─────────────────────────
DECLARE_EMBED(md_svg);
DECLARE_EMBED(md_svg_gz);
DECLARE_EMBED(eye_open_svg);
DECLARE_EMBED(eye_open_svg_gz);
DECLARE_EMBED(eye_close_svg);
DECLARE_EMBED(eye_close_svg_gz);
DECLARE_EMBED(m_pupper3d_js_gz);       // three.js viewer chunk, gz only
DECLARE_EMBED(m_preview3d_js_gz);      // skill-preview viewer chunk, gz only
DECLARE_EMBED(m_three_module_js_gz);   // shared three.js chunk, gz only
DECLARE_EMBED(pupper_model_json_gz);   // gz only, see main/CMakeLists.txt

/* ── File descriptor table ──────────────────────────────────── */

struct AssetFile {
    const char *name;              // path within /fs/www/
    const uint8_t *start;
    const uint8_t *end;

    std::size_t size() const { return static_cast<std::size_t>(end - start); }
};

// Helper macro to avoid repetition in the table
#define ASSET_ENTRY(path, sym)  { path, _binary_##sym##_start, _binary_##sym##_end }

static const AssetFile ASSETS[] = {
    // ── Common ───────────────────────────────────────────────
    ASSET_ENTRY("/index.html",       index_html),
    ASSET_ENTRY("/index.html.gz",    index_html_gz),
    ASSET_ENTRY("/index.css.gz",     index_css_gz),
    ASSET_ENTRY("/m.js.gz",          m_js_gz),
    ASSET_ENTRY("/manifest.json",    manifest_json),
    ASSET_ENTRY("/manifest.json.gz", manifest_json_gz),
    ASSET_ENTRY("/sw.js",            sw_js),
    ASSET_ENTRY("/sw.js.gz",         sw_js_gz),

    // ── Icons and the calibration viewer ─────────────────────
    ASSET_ENTRY("/md.svg",           md_svg),
    ASSET_ENTRY("/md.svg.gz",        md_svg_gz),
    ASSET_ENTRY("/eye-open.svg",     eye_open_svg),
    ASSET_ENTRY("/eye-open.svg.gz",  eye_open_svg_gz),
    ASSET_ENTRY("/eye-close.svg",    eye_close_svg),
    ASSET_ENTRY("/eye-close.svg.gz", eye_close_svg_gz),
    ASSET_ENTRY("/m-pupper3d.js.gz",     m_pupper3d_js_gz),
    ASSET_ENTRY("/m-preview3d.js.gz",    m_preview3d_js_gz),
    ASSET_ENTRY("/m-three.module.js.gz", m_three_module_js_gz),
    ASSET_ENTRY("/pupper_model.json.gz", pupper_model_json_gz),
};

static constexpr int NUM_ASSETS = sizeof(ASSETS) / sizeof(ASSETS[0]);

/* ── Public API ─────────────────────────────────────────────── */

const uint8_t *network::find_embedded_asset(const char *name, std::size_t *len)
{
    for (int i = 0; i < NUM_ASSETS; i++) {
        if (ASSETS[i].size() > 0 && std::strcmp(ASSETS[i].name, name) == 0) {
            if (len) *len = ASSETS[i].size();
            return ASSETS[i].start;
        }
    }
    return nullptr;
}

/* A stamp of the embedded app: CRC-32 of every asset's name and bytes. /fs/www/.stamp holds the stamp of the copy
 * on storage; when it matches (and every file is there at its size), the copy is current and boot skips it. */
static uint32_t embedded_stamp()
{
    uint32_t crc = 0;
    for (int i = 0; i < NUM_ASSETS; i++) {
        const auto &a = ASSETS[i];
        crc = esp_rom_crc32_le(crc, reinterpret_cast<const uint8_t *>(a.name), std::strlen(a.name));
        crc = esp_rom_crc32_le(crc, a.start, a.size());
    }
    return crc;
}

static constexpr const char *STAMP_FILE = "/www/.stamp";

static bool copy_is_current(uint32_t stamp)
{
    const std::vector<uint8_t> have = fs::read_file(STAMP_FILE);
    char want[12];
    std::snprintf(want, sizeof(want), "%08lx", static_cast<unsigned long>(stamp));
    if (have.size() != 8 || std::memcmp(have.data(), want, 8) != 0) return false;
    for (int i = 0; i < NUM_ASSETS; i++) {
        if (ASSETS[i].size() == 0) continue;
        char path[64];
        std::snprintf(path, sizeof(path), "%s/www%s", MOUNT_POINT, ASSETS[i].name);
        struct stat st = {};
        if (stat(path, &st) != 0 || static_cast<size_t>(st.st_size) != ASSETS[i].size()) return false;
    }
    return true;
}

bool network::deploy_www_assets()
{
    // The app's files are copied to LittleFS only when the firmware's copy changed (a new build of the app),
    // not every boot: ~420 KB of flash writes took seconds before the HTTP server could start, while the
    // screen already showed the robot's address. Unchanged: a stamp and a stat per file.
    const int64_t t0 = esp_timer_get_time();
    const uint32_t stamp = embedded_stamp();
    if (copy_is_current(stamp)) {
        ESP_LOGI(TAG, "PWA assets on LittleFS are current (%08lx), %d ms", static_cast<unsigned long>(stamp),
                 static_cast<int>((esp_timer_get_time() - t0) / 1000));
        return true;
    }

    // Create the /www/ subdirectory inside LittleFS
    {
        char dir_path[64];
        std::snprintf(dir_path, sizeof(dir_path), "%s/www", MOUNT_POINT);
        mkdir(dir_path, 0755);
        ESP_LOGI(TAG, "Ensured www directory exists: %s", dir_path);
    }
    fs::delete_file(STAMP_FILE);   // a copy cut short by a reset must not pass for current

    size_t total_bytes = 0;
    int deployed = 0;
    for (int i = 0; i < NUM_ASSETS; i++) {
        const auto &a = ASSETS[i];
        const size_t sz = a.size();
        if (sz == 0) {
            ESP_LOGW(TAG, "Skipping empty asset: %s", a.name);
            continue;
        }
        // Build the full LittleFS path
        char littlefs_path[64];
        std::snprintf(littlefs_path, sizeof(littlefs_path), "/www%s", a.name);
        // No free-space walk per file: each replaces its old copy, and a write that runs out fails safely
        if (fs::write_file(littlefs_path, a.start, sz, nullptr, false)) {
            total_bytes += sz;
            deployed++;
            ESP_LOGD(TAG, "  Deployed %s (%zu bytes)", a.name, sz);
        } else {
            ESP_LOGE(TAG, "  Failed to deploy %s", a.name);
            // The files after it may be an older firmware's. They would be served before the firmware's own
            // copy (http_server: storage first), so remove them: the app then comes from the firmware, whole
            // and current.
            for (int j = i; j < NUM_ASSETS; j++) {
                char stale[64];
                std::snprintf(stale, sizeof(stale), "%s/www%s", MOUNT_POINT, ASSETS[j].name);
                std::remove(stale);
            }
            return false;
        }
    }
    char text[12];
    std::snprintf(text, sizeof(text), "%08lx", static_cast<unsigned long>(stamp));
    fs::write_file(STAMP_FILE, text, 8, nullptr, false);
    ESP_LOGI(TAG, "Deployed %d PWA assets (%zu bytes) to LittleFS in %d ms (new app %08lx)",
             deployed, total_bytes, static_cast<int>((esp_timer_get_time() - t0) / 1000),
             static_cast<unsigned long>(stamp));
    return true;
}
