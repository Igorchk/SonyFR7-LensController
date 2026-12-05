#include "persist.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define DEBOUNCE_MS 500

static const char *TAG = "persist";
static fram_store_t *s_store;
static fram_payload_t s_payload;
static bool s_enabled;
static TaskHandle_t s_task;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static void persist_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        while (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(DEBOUNCE_MS)) > 0) {
            /* more changes arrived: keep waiting for 500 ms of quiet */
        }
        fram_payload_t snap;
        portENTER_CRITICAL(&s_lock);
        snap = s_payload;
        portEXIT_CRITICAL(&s_lock);
        if (fram_store_save(s_store, &snap)) {
            ESP_LOGI(TAG, "saved (seq %lu, slot %c)", (unsigned long)s_store->seq, s_store->active ? 'B' : 'A');
        } else {
            ESP_LOGW(TAG, "FRAM write failed (%lu errors)", (unsigned long)s_store->write_errors);
        }
    }
}

void persist_start(fram_store_t *store, const fram_payload_t *loaded, bool enabled)
{
    s_store = store;
    s_payload = *loaded;
    s_enabled = enabled;
    if (enabled) {
        xTaskCreatePinnedToCore(persist_task, "persist", 3072, NULL, 2, &s_task, 0);
    }
}

bool persist_enabled(void)
{
    return s_enabled;
}

void persist_limits_changed(int32_t wide, int32_t tele, bool motor_dir_inverted)
{
    portENTER_CRITICAL(&s_lock);
    s_payload.wide_count = wide;
    s_payload.tele_count = tele;
    s_payload.motor_dir_inverted = motor_dir_inverted;
    s_payload.limits_valid = true;
    portEXIT_CRITICAL(&s_lock);
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

void persist_settings_changed(const visca_settings_t *s)
{
    portENTER_CRITICAL(&s_lock);
    s_payload.mode = s->mode;
    s_payload.reverse = s->reverse;
    s_payload.indication = s->indication;
    s_payload.adjustment = s->adjustment;
    portEXIT_CRITICAL(&s_lock);
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}
