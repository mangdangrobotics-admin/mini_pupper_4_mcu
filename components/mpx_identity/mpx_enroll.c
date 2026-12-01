#include "mpx_enroll.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_http_client.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "mpx_efuse.h"
#include "mpx_efuse_record.h"
#include "mpx_id.h"
#include "mpx_identity.h"
#include "mpx_seal.h"
#include "mpx_seal_key.h"

static const char *TAG = "mpx_enroll";

static const char *const kNvsNamespace = "mpx_id";
static const char *const kNvsActivated = "activated";
static const char *const kNvsBlob = "seal";
static const char *const kNvsServer = "act_srv";

/* Activation is per cloud. The flag alone survived a firmware update that
 * moved the robot to another server (HK -> US), so the new server never heard
 * of the robot and refused its chat token. The server it was activated with is
 * stored next to the flag, and a different one means "announce again". */
#define MPX_ENROLL_STR2(x) #x
#define MPX_ENROLL_STR(x) MPX_ENROLL_STR2(x)
#if defined(CONFIG_APP_CHAT_SERVER_IP) && defined(CONFIG_APP_CHAT_SERVER_PORT)
static const char *const kEnrollServer =
    CONFIG_APP_CHAT_SERVER_IP ":" MPX_ENROLL_STR(CONFIG_APP_CHAT_SERVER_PORT);
#else
static const char *const kEnrollServer = "";
#endif

/* blobs are 392 bytes; hex doubles that, plus the JSON around it. */
#define ENROLL_BODY_MAX (2 * MPX_SEAL_BLOB_LEN + 256)

static bool load_blob(uint8_t blob[MPX_SEAL_BLOB_LEN])
{
    nvs_handle_t handle;
    size_t len = MPX_SEAL_BLOB_LEN;

    if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    const esp_err_t err = nvs_get_blob(handle, kNvsBlob, blob, &len);
    nvs_close(handle);
    return err == ESP_OK && len == MPX_SEAL_BLOB_LEN;
}

static bool save_blob(const uint8_t blob[MPX_SEAL_BLOB_LEN])
{
    nvs_handle_t handle;
    bool ok = false;

    if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open(%s) failed", kNvsNamespace);
        return false;
    }
    if (nvs_set_blob(handle, kNvsBlob, blob, MPX_SEAL_BLOB_LEN) == ESP_OK &&
        nvs_commit(handle) == ESP_OK) {
        ok = true;
    }
    nvs_close(handle);
    return ok;
}

bool mpx_enroll_activated(void)
{
    nvs_handle_t handle;
    uint8_t value = 0;

    if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    (void)nvs_get_u8(handle, kNvsActivated, &value);
    char server[96] = {0};
    size_t len = sizeof server;
    const bool have_server = nvs_get_str(handle, kNvsServer, server, &len) == ESP_OK;
    nvs_close(handle);
    /* A unit activated before the server was recorded announces itself once
     * more; a cloud that already holds it answers 409, which counts as done. */
    return value != 0 && have_server && strcmp(server, kEnrollServer) == 0;
}

esp_err_t mpx_enroll_set_activated(bool activated)
{
    nvs_handle_t handle;

    if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
        return ESP_FAIL;
    }
    esp_err_t err = nvs_set_u8(handle, kNvsActivated, activated ? 1u : 0u);
    if (err == ESP_OK) {
        err = activated ? nvs_set_str(handle, kNvsServer, kEnrollServer)
                        : nvs_erase_key(handle, kNvsServer);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            err = ESP_OK;
        }
    }
    if (err == ESP_OK) {
        (void)nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

#if CONFIG_APP_IDENTITY_SOURCE_EFUSE && CONFIG_APP_ENROLL_ENABLE

static void hex_encode(char *out, const uint8_t *in, size_t len)
{
    static const char kHex[] = "0123456789abcdef";

    for (size_t i = 0; i < len; i++) {
        out[2 * i] = kHex[in[i] >> 4];
        out[2 * i + 1] = kHex[in[i] & 0x0f];
    }
    out[2 * len] = '\0';
}

/* The seed the station never touches: an identity is enrolable only when both
 * halves are in the fuses. */
static bool identity_present(mpx_efuse_record_t *rec)
{
    uint8_t block = 0;

    /* A development ID must not enrol: it is not unique, and the cloud would
     * bind one robot's key to a name that every dev board shares. */
    return mpx_efuse_read_record(rec) == ESP_OK &&
           mpx_efuse_find_hmac_key(&block) &&
           mpx_id_valid(rec->robot_id);
}

bool mpx_enroll_pending(void)
{
    mpx_efuse_record_t rec;

    return !mpx_enroll_activated() && identity_present(&rec);
}

esp_err_t mpx_enroll_now(void)
{
    mpx_efuse_record_t rec;
    uint8_t blob[MPX_SEAL_BLOB_LEN];
    char *body = NULL;
    esp_http_client_handle_t client = NULL;
    char url[160];
    esp_err_t err = ESP_FAIL;
    int status = 0;
    const char *source = NULL;

    if (!identity_present(&rec)) {
        ESP_LOGW(TAG, "nothing to enrol: identity is not fully burned");
        return ESP_ERR_NOT_FOUND;
    }

    /* A blob stored by the bench listener is reused: the cloud should see one
     * envelope per robot, not a new one per retry. */
    if (!load_blob(blob)) {
        err = mpx_seal_key(rec.robot_id, rec.kv_base, NULL, 0, blob, &source);
        if (err != ESP_OK) {
            /* Nothing to post and nothing to invent: the key cannot be derived
             * without a working HMAC block, and a blob sealed from a wrong key
             * would be worse than a robot that keeps retrying. */
            ESP_LOGE(TAG, "cannot seal the key, enrolment stays pending");
            return err;
        }
        if (!save_blob(blob)) {
            ESP_LOGW(TAG, "sealed but not stored; the next attempt re-seals");
        }
    }

    body = malloc(ENROLL_BODY_MAX);
    if (body == NULL) {
        return ESP_ERR_NO_MEM;
    }
    char blob_hex[2 * MPX_SEAL_BLOB_LEN + 1];
    hex_encode(blob_hex, blob, sizeof blob);
    snprintf(body, ENROLL_BODY_MAX,
             "{\"robot_uuid\":\"%s\",\"kv\":%u,\"seal_key_id\":%d,\"blob\":\"%s\"}",
             rec.robot_id, (unsigned)rec.kv_base, CONFIG_APP_PROV_SEAL_KEY_ID,
             blob_hex);
    memset(blob_hex, 0, sizeof blob_hex);

    snprintf(url, sizeof url, "http://%s:%d%s", CONFIG_APP_CHAT_SERVER_IP,
             CONFIG_APP_CHAT_SERVER_PORT, CONFIG_APP_ENROLL_PATH);

    const esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 10000,
    };
    client = esp_http_client_init(&cfg);
    if (client == NULL) {
        free(body);
        return ESP_FAIL;
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_post_field(client, body, (int)strlen(body));

    err = esp_http_client_perform(client);
    if (err == ESP_OK) {
        status = esp_http_client_get_status_code(client);
    }
    esp_http_client_cleanup(client);
    free(body);
    memset(blob, 0, sizeof blob);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "enrolment POST failed: %s", esp_err_to_name(err));
        return err;
    }
    /* 409 means the cloud already holds this robot: the unit is enrolled even
     * though this particular call did not create the record. */
    if (status != 200 && status != 201 && status != 204 && status != 409) {
        ESP_LOGW(TAG, "cloud refused enrolment with status %d", status);
        return ESP_FAIL;
    }
    if (mpx_enroll_set_activated(true) != ESP_OK) {
        ESP_LOGW(TAG, "enrolled but could not record it; will re-send next boot");
    }
    ESP_LOGI(TAG, "enrolled %s kv=%u (%s key)", rec.robot_id,
             (unsigned)rec.kv_base, source != NULL ? source : "stored");
    return ESP_OK;
}

/* Retries are the normal case, not an error: the robot may boot before the
 * access point is up, and a bench unit may have no network at all. The first
 * minute retries every 5 s: until enrolment succeeds the cloud refuses the
 * robot's chat token (HTTP 401), so the first chat after boot would fail for up
 * to 30 s. After that the backoff is slow enough to be invisible in a log. */
#define ENROLL_FAST_RETRY_MS   5000
#define ENROLL_FAST_RETRIES    12
#define ENROLL_SLOW_RETRY_MS   30000
#define ENROLL_NET_POLL_MS     2000

/* Whether the robot's Wi-Fi station has an IP address. Without one (no Wi-Fi set up yet, or not joined) a POST
 * can only fail, and each failure prints three red lines from esp-tls and esp_http_client (no DNS). So the task
 * waits for the network quietly, and its retries count only from then. */
static bool sta_has_ip(void)
{
    esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip;

    return sta != NULL && esp_netif_get_ip_info(sta, &ip) == ESP_OK && ip.ip.addr != 0;
}

static void enroll_task(void *arg)
{
    (void)arg;
    unsigned attempts = 0;

    for (;;) {
        if (!mpx_enroll_pending()) {
            vTaskDelete(NULL);
            return;
        }
        if (!sta_has_ip()) {
            vTaskDelay(pdMS_TO_TICKS(ENROLL_NET_POLL_MS));
            continue;
        }
        if (mpx_enroll_now() == ESP_OK) {
            vTaskDelete(NULL);
            return;
        }
        ++attempts;
        vTaskDelay(pdMS_TO_TICKS(attempts < ENROLL_FAST_RETRIES ? ENROLL_FAST_RETRY_MS
                                                                : ENROLL_SLOW_RETRY_MS));
    }
}

esp_err_t mpx_enroll_init(void)
{
    static bool started = false;

    if (started) {
        return ESP_OK;
    }
    if (!mpx_enroll_pending()) {
        return ESP_OK;
    }
    started = true;
    /* 6 KB: the body is heap-allocated, this only holds TCP state. */
    if (xTaskCreate(enroll_task, "mpx_enroll", 6144, NULL, 3, NULL) != pdPASS) {
        started = false;
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "identity not yet announced; enrolment task started");
    return ESP_OK;
}

#else

bool mpx_enroll_pending(void)
{
    return false;
}

esp_err_t mpx_enroll_now(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t mpx_enroll_init(void)
{
    return ESP_OK;
}

#endif
