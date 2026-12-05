/* ESP-IDF NVS backend for nvs_store (target only). */
#if defined(ESP_PLATFORM)

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "nvs_store.h"

#define NAMESPACE        "fr7"
#define KEY              "cfg"
#define DEBOUNCE_MS      500
#define SAFE_WAIT_MAX_MS 5000

static const char *TAG = "nvs_store";
static nvs_handle_t s_handle;
static bool s_enabled;
static nvs_payload_t s_payload;        /* latest wanted state */
static nvs_payload_t s_written;        /* what is in flash */
static TaskHandle_t s_task;
static bool (*s_safe_window)(void);
static nvs_store_stats_t s_stats;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

nvs_store_result_t nvs_store_init(nvs_payload_t *out)
{
    nvs_payload_defaults(out);
    s_payload = s_written = *out;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition needs erase (%s)", esp_err_to_name(err));
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK || nvs_open(NAMESPACE, NVS_READWRITE, &s_handle) != ESP_OK) {
        ESP_LOGE(TAG, "NVS unusable (%s): settings will not persist", esp_err_to_name(err));
        return NVSS_ERROR;
    }
    s_enabled = true;

    uint8_t buf[NVS_RECORD_SIZE];
    size_t len = sizeof buf;
    err = nvs_get_blob(s_handle, KEY, buf, &len);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return NVSS_DEFAULTS;
    }
    nvs_payload_t p;
    if (err != ESP_OK || !nvs_record_decode(buf, len, &p)) {
        return NVSS_INVALID;
    }
    *out = p;
    s_payload = s_written = p;
    return NVSS_LOADED;
}

static void writer_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        while (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(DEBOUNCE_MS)) > 0) {
            /* still changing: wait for 500 ms of quiet */
        }
        nvs_payload_t snap;
        portENTER_CRITICAL(&s_lock);
        snap = s_payload;
        portEXIT_CRITICAL(&s_lock);
        if (memcmp(&snap, &s_written, sizeof snap) == 0) {
            continue;                               /* nothing new to store */
        }

        /* Wait for a moment when a flash stall cannot delay a pending reply. */
        bool safe = false;
        for (int ms = 0; ms < SAFE_WAIT_MAX_MS && !safe; ms++) {
            safe = s_safe_window == NULL || s_safe_window();
            if (!safe) vTaskDelay(1);
        }
        if (!safe) {
            s_stats.forced++;
        }

        uint8_t buf[NVS_RECORD_SIZE];
        nvs_record_encode(&snap, buf);
        const int64_t t0 = esp_timer_get_time();
        esp_err_t err = nvs_set_blob(s_handle, KEY, buf, sizeof buf);
        if (err == ESP_OK) err = nvs_commit(s_handle);
        const uint32_t dur = (uint32_t)(esp_timer_get_time() - t0);

        portENTER_CRITICAL(&s_lock);
        s_stats.last_write_us = dur;
        if (dur > s_stats.max_write_us) s_stats.max_write_us = dur;
        if (err == ESP_OK) s_stats.writes++; else s_stats.errors++;
        portEXIT_CRITICAL(&s_lock);

        if (err == ESP_OK) {
            s_written = snap;
            ESP_LOGI(TAG, "saved in %lu us%s", (unsigned long)dur, safe ? "" : " (no safe window: forced)");
        } else {
            ESP_LOGW(TAG, "write failed: %s", esp_err_to_name(err));
        }
    }
}

void nvs_store_start(bool (*safe_window)(void))
{
    s_safe_window = safe_window;
    if (s_enabled) {
        xTaskCreatePinnedToCore(writer_task, "nvs_store", 3072, NULL, 2, &s_task, 0);
    }
}

static void kick(void)
{
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

void nvs_store_set_settings(uint8_t mode, uint8_t reverse, uint8_t indication, uint16_t adjustment)
{
    portENTER_CRITICAL(&s_lock);
    s_payload.mode = mode;
    s_payload.reverse = reverse;
    s_payload.indication = indication;
    s_payload.adjustment = adjustment;
    portEXIT_CRITICAL(&s_lock);
    kick();
}

void nvs_store_set_limits(int32_t wide, int32_t tele, bool motor_dir_inverted)
{
    portENTER_CRITICAL(&s_lock);
    s_payload.wide_count = wide;
    s_payload.tele_count = tele;
    s_payload.motor_dir_inverted = motor_dir_inverted;
    s_payload.limits_valid = true;
    portEXIT_CRITICAL(&s_lock);
    kick();
}

void nvs_store_get_stats(nvs_store_stats_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_stats;
    portEXIT_CRITICAL(&s_lock);
}

bool nvs_store_enabled(void)
{
    return s_enabled;
}

#endif /* ESP_PLATFORM */
