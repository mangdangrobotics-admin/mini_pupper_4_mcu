#include "network/wifi_ap.h"
#include "network/captive.h"

#include <cstdio>
#include <cstring>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_netif_ip_addr.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "lwip/ip4_addr.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "robot/board_config.h"

static const char *TAG = "wifi_ap";

/* ── NVS namespace for AP config ────────────────────────────── */
static constexpr const char *NVS_NS      = "wifi_ap";
static constexpr const char *NVS_KEY_SSID = "ssid";
static constexpr const char *NVS_KEY_PASS = "password";

/* ── Hotspot reset: hold SW3 (IO21_WAKE) while switching on ─────
 * A custom hotspot password that nobody remembers locks every phone out, and
 * the only way back was erasing the whole chip, calibration included. Holding
 * the WAKE button for 3 s at power-on forgets the custom hotspot name and
 * password only: calibration, Wi-Fi, settings and skills stay. A button that
 * is not pressed costs 10 ms of boot. */
static constexpr int HOTSPOT_RESET_HOLD_MS = 3000;

static bool wake_button_held_at_boot()
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << WAKE_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&cfg) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(10));                       /* let the pull-up settle */
    if (gpio_get_level(WAKE_BUTTON_GPIO) != 0) return false;   /* active low */

    ESP_LOGW(TAG, "WAKE button held: keep holding %d s to reset the hotspot",
             HOTSPOT_RESET_HOLD_MS / 1000);
    for (int t = 0; t < HOTSPOT_RESET_HOLD_MS; t += 100) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (gpio_get_level(WAKE_BUTTON_GPIO) != 0) {
            ESP_LOGI(TAG, "WAKE button released early: hotspot unchanged");
            return false;
        }
    }
    return true;
}

static void forget_ap_config()
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NS, NVS_READWRITE, &nvs) != ESP_OK) return;
    const esp_err_t err = nvs_erase_all(nvs);
    if (err == ESP_OK) (void)nvs_commit(nvs);
    nvs_close(nvs);
    ESP_LOGW(TAG, "Hotspot reset: custom name and password forgotten (%s)",
             esp_err_to_name(err));
}

/* ── Helpers in the network namespace ──────────────────────── */
namespace network {

static esp_netif_t *s_ap_netif = nullptr;
static bool s_initialized = false;

/* ── Active AP config (NVS-customised or compile-time default) ── */
static std::string s_active_ssid     = WIFI_AP_SSID;
static std::string s_active_password = WIFI_AP_PASSWORD;

namespace {

void wifi_event_handler(void *arg, esp_event_base_t base,
                        int32_t id, void *data)
{
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        auto *event = static_cast<wifi_event_ap_staconnected_t *>(data);
        ESP_LOGI(TAG, "Station connected: " MACSTR " (aid=%d)",
                 MAC2STR(event->mac), event->aid);
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        auto *event = static_cast<wifi_event_ap_stadisconnected_t *>(data);
        ESP_LOGI(TAG, "Station disconnected: " MACSTR " (aid=%d)",
                 MAC2STR(event->mac), event->aid);
    }
}

bool set_static_ip()
{
    esp_netif_dns_info_t dns;
    esp_netif_ip_info_t ip{};

    ip.ip.addr       = esp_ip4addr_aton(AP_IP_ADDR);
    ip.netmask.addr  = esp_ip4addr_aton(AP_NETMASK);
    ip.gw.addr       = esp_ip4addr_aton(AP_GATEWAY);

    if (esp_netif_dhcps_stop(s_ap_netif) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to stop DHCP server");
        return false;
    }

    if (esp_netif_set_ip_info(s_ap_netif, &ip) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set static IP");
        return false;
    }

    // Set DNS to the AP IP itself
    dns.ip.u_addr.ip4.addr = ip.ip.addr;
    dns.ip.type = ESP_IPADDR_TYPE_V4;
    esp_netif_set_dns_info(s_ap_netif, ESP_NETIF_DNS_MAIN, &dns);

    // Restart DHCP server with the new range
    esp_netif_dhcps_start(s_ap_netif);

    ESP_LOGI(TAG, "Static IP set to %s", AP_IP_ADDR);
    return true;
}

}  // anonymous namespace

/* ── NVS persistence ────────────────────────────────────────── */

bool wifi_ap_save_config(const char *ssid, const char *password)
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NS, NVS_READWRITE, &nvs) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS namespace '%s'", NVS_NS);
        return false;
    }

    esp_err_t ret;
    ret = nvs_set_str(nvs, NVS_KEY_SSID, ssid);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NVS write ssid failed: %s", esp_err_to_name(ret));
        nvs_close(nvs);
        return false;
    }

    ret = nvs_set_str(nvs, NVS_KEY_PASS, password);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NVS write password failed: %s", esp_err_to_name(ret));
        nvs_close(nvs);
        return false;
    }

    ret = nvs_commit(nvs);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NVS commit failed: %s", esp_err_to_name(ret));
        nvs_close(nvs);
        return false;
    }

    nvs_close(nvs);
    ESP_LOGI(TAG, "Saved AP config to NVS — SSID: \"%s\"", ssid);
    return true;
}

bool wifi_ap_load_config(std::string &ssid, std::string &password)
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NS, NVS_READONLY, &nvs) != ESP_OK) {
        return false;
    }

    char buf[64];
    size_t len;

    len = sizeof(buf);
    if (nvs_get_str(nvs, NVS_KEY_SSID, buf, &len) == ESP_OK) {
        ssid = buf;
    } else {
        nvs_close(nvs);
        return false;
    }

    len = sizeof(buf);
    if (nvs_get_str(nvs, NVS_KEY_PASS, buf, &len) == ESP_OK) {
        password = buf;
    } else {
        password.clear();
    }

    nvs_close(nvs);
    return true;
}

void wifi_ap_erase_config()
{
    nvs_handle_t nvs;
    if (nvs_open(NVS_NS, NVS_READWRITE, &nvs) != ESP_OK) return;

    nvs_erase_key(nvs, NVS_KEY_SSID);
    nvs_erase_key(nvs, NVS_KEY_PASS);
    nvs_commit(nvs);
    nvs_close(nvs);

    ESP_LOGI(TAG, "Erased AP config from NVS");
}

const char *wifi_ap_get_ssid()
{
    return s_active_ssid.c_str();
}

const char *wifi_ap_get_password()
{
    return s_active_password.c_str();
}

/* ── Public API ─────────────────────────────────────────────── */

bool init_wifi_ap()
{
    if (s_initialized) {
        ESP_LOGW(TAG, "Wi-Fi AP already initialised");
        return true;
    }

    // Initialise netif layer (idempotent)
    ESP_ERROR_CHECK(esp_netif_init());

    // Create default event loop if not already created
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // Register event handler
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                &wifi_event_handler, nullptr));

    // Create the AP netif
    s_ap_netif = esp_netif_create_default_wifi_ap();
    assert(s_ap_netif);

    // Init Wi-Fi with default config
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // Set Wi-Fi to AP+STA dual mode (STA netif created by init_wifi_sta)
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));

    // ── Load custom config from NVS, fall back to compile-time defaults ──
    if (wake_button_held_at_boot()) {
        forget_ap_config();
    }
    {
        std::string nvs_ssid, nvs_password;
        if (wifi_ap_load_config(nvs_ssid, nvs_password) && !nvs_ssid.empty()) {
            s_active_ssid     = nvs_ssid;
            s_active_password = nvs_password;
            ESP_LOGI(TAG, "Using NVS-customised AP config — SSID: \"%s\"",
                     s_active_ssid.c_str());
        } else {
            // The soft-AP MAC is unique per robot and matches the interface
            // broadcasting this SSID. Three bytes keep collisions unlikely
            // when several unconfigured robots are powered up together.
            uint8_t mac[6];
            ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));
            char suffix[8];
            std::snprintf(suffix, sizeof(suffix), "-%02X%02X%02X",
                          mac[3], mac[4], mac[5]);
            s_active_ssid     = std::string(WIFI_AP_SSID) + suffix;
            s_active_password = WIFI_AP_PASSWORD;
            ESP_LOGI(TAG, "Using default AP config with MAC suffix — SSID: \"%s\"",
                     s_active_ssid.c_str());
        }
    }

    // Configure AP
    wifi_config_t ap_config = {};
    std::strncpy(reinterpret_cast<char *>(ap_config.ap.ssid),
                 s_active_ssid.c_str(), sizeof(ap_config.ap.ssid) - 1);
    ap_config.ap.ssid_len = static_cast<uint8_t>(s_active_ssid.size());
    ap_config.ap.max_connection = WIFI_AP_MAX_CONN;
    ap_config.ap.channel = WIFI_AP_CHANNEL;

    if (s_active_password.empty()) {
        ap_config.ap.authmode = WIFI_AUTH_OPEN;
    } else {
        ap_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
        std::strncpy(reinterpret_cast<char *>(ap_config.ap.password),
                     s_active_password.c_str(), sizeof(ap_config.ap.password) - 1);
    }

    ap_config.ap.beacon_interval = 100;

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));

    // Set static IP before starting
    if (!set_static_ip()) {
        ESP_LOGE(TAG, "Failed to configure static IP");
        return false;
    }

    // Start Wi-Fi
    ESP_ERROR_CHECK(esp_wifi_start());
    // No modem sleep: with the default WIFI_PS_MIN_MODEM the radio naps between the home router's DTIM
    // beacons, and a phone on this AP (192.168.2.1) feels every nap as lag.
    (void)esp_wifi_set_ps(WIFI_PS_NONE);
    // Phones ask the AP for names and for a known page within seconds of joining, and leave a
    // network that does not answer (captive.h).
    captive_dns_start();

    ESP_LOGI(TAG, "Wi-Fi AP started — SSID: \"%s\", IP: %s, auth=%s",
             s_active_ssid.c_str(), AP_IP_ADDR,
             s_active_password.empty() ? "OPEN" : "WPA2");

    s_initialized = true;
    return true;
}

void deinit_wifi_ap()
{
    if (!s_initialized) return;

    esp_wifi_stop();
    esp_wifi_deinit();
    esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler);
    esp_netif_destroy_default_wifi(s_ap_netif);
    s_ap_netif = nullptr;
    s_initialized = false;

    ESP_LOGI(TAG, "Wi-Fi AP deinitialised");
}

}  // namespace network
