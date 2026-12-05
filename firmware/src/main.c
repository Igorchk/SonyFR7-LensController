/* FR7 zoom controller: application wiring.
 *
 * Core 1: "visca" task (high priority) owns the UART link, the VISCA core and,
 *         until the TMC2209 motion task exists, the SIMULATED motion backend.
 *         It never logs or waits on I2C.
 * Core 0: "nvs_store" (debounced NVS writes, timed to safe windows) and "diag".
 *         NOTE: an internal-flash write pauses BOTH cores; nvs_store waits for
 *         uart_visca_safe_to_write() so the pause lands between camera requests. */
#include <stdio.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "i2c_bus.h"
#include "nvs_store.h"
#include "hardware/pins.h"
#include "motion_sim.h"
#include "uart_visca.h"
#include "visca.h"

#ifndef FR7_MOTION_BACKEND
#define FR7_MOTION_BACKEND 0     /* 0 = simulated motion, 1 = TMC2209 + AS5600 */
#endif
#if FR7_MOTION_BACKEND
#include "motion_hw.h"
#endif

#if !PIN_TOUCH_FLEX_REMOVED
#error "GPIO16/17/18/21 are touch-controller pins: remove the touch/display flex first"
#endif

static const char *TAG = "fr7";

static visca_t s_visca;
#if !FR7_MOTION_BACKEND
static motion_sim_t s_motion;
#endif
static volatile uint32_t s_button_inits;

/* ---------------------------------------------------------------- hooks */

static void hook_tx(void *user, const uint8_t *pkt, size_t len)
{
    (void)user;
    uart_visca_write(pkt, len);
}

static void hook_motion(void *user, const visca_motion_req_t *req)
{
    (void)user;
#if FR7_MOTION_BACKEND
    motion_hw_post_request(req);
#else
    motion_sim_request(&s_motion, req);
#endif
}

static void hook_settings(void *user, const visca_settings_t *s)
{
    (void)user;
    nvs_store_set_settings(s->mode, s->reverse, s->indication, s->adjustment);
#if FR7_MOTION_BACKEND
    motion_hw_post_settings(s->mode, s->reverse == VISCA_ON);
#endif
}

/* Feed motion feedback into the VISCA core (runs in the VISCA task). */
static void service_motion(float dt)
{
#if FR7_MOTION_BACKEND
    (void)dt;
    motion_event_t ev;
    while (motion_hw_poll_event(&ev)) {
        switch (ev.type) {
        case MEV_POSITION:
            visca_motion_position(&s_visca, ev.pos, ev.moving);
            break;
        case MEV_DONE:
            visca_motion_position(&s_visca, ev.pos, ev.moving);
            visca_motion_done(&s_visca, ev.token, ev.ok, ev.err);
            break;
        case MEV_FAULT:
            visca_set_fault(&s_visca, ev.u, ev.err);
            break;
        }
    }
#else
    motion_sim_event_t ev;
    if (motion_sim_step(&s_motion, dt, &ev)) {
        visca_motion_position(&s_visca, motion_sim_position(&s_motion), motion_sim_moving(&s_motion));
        visca_motion_done(&s_visca, ev.token, ev.ok, ev.err);
    }
    visca_motion_position(&s_visca, motion_sim_position(&s_motion), motion_sim_moving(&s_motion));
#endif
}

/* ---------------------------------------------------------------- tasks */

static void visca_task(void *arg)
{
    (void)arg;
    esp_task_wdt_add(NULL);
    visca_boot(&s_visca);                   /* Network Change 90 38 FF */

    uint8_t buf[64];
    int64_t last_us = esp_timer_get_time();
    int btn_stable = 1, btn_count = 0;

    for (;;) {
        const int n = uart_visca_read(buf, sizeof buf, pdMS_TO_TICKS(2));
        if (n > 0) {
            visca_rx_bytes(&s_visca, buf, (size_t)n);
        }

        const int64_t now = esp_timer_get_time();
        service_motion((float)(now - last_us) / 1e6f);
        last_us = now;

        /* KEY button (GPIO14): debounced press -> local INITIALIZE */
        const int level = gpio_get_level(PIN_BTN_INIT);
        if (level != btn_stable) {
            if (++btn_count >= 15) {        /* ~30 ms at 2 ms per loop */
                btn_stable = level;
                btn_count = 0;
                if (level == 0 && visca_local_initialize(&s_visca)) {
                    s_button_inits++;
                }
            }
        } else {
            btn_count = 0;
        }

        esp_task_wdt_reset();
    }
}

static void diag_task(void *arg)
{
    (void)arg;
    uint32_t seen_inits = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        uart_visca_stats_t st;
        uart_visca_get_stats(&st);
        const uint32_t avg = st.replies ? (uint32_t)(st.sum_latency_us / st.replies) : 0;
        ESP_LOGI(TAG, "frames %lu replies %lu | latency avg %lu us max %lu us | >2ms %lu >10ms %lu | "
                      "syntax %lu not-exec %lu overflow %lu rx-ovf %lu | q=%u p=%u u=%u err=%04X pos=%04X",
                 (unsigned long)s_visca.counters.frames, (unsigned long)st.replies, (unsigned long)avg,
                 (unsigned long)st.max_latency_us, (unsigned long)st.over_2ms, (unsigned long)st.over_10ms,
                 (unsigned long)s_visca.counters.syntax_errors, (unsigned long)s_visca.counters.not_executable,
                 (unsigned long)s_visca.counters.overflows, (unsigned long)st.rx_overflows, s_visca.q, s_visca.p,
                 s_visca.u, s_visca.err, visca_reported_position(&s_visca));
        nvs_store_stats_t ns;
        nvs_store_get_stats(&ns);
        if (ns.writes || ns.errors) {
            ESP_LOGI(TAG, "NVS writes %lu errors %lu forced %lu | last %lu us max %lu us (reply pause)",
                     (unsigned long)ns.writes, (unsigned long)ns.errors, (unsigned long)ns.forced,
                     (unsigned long)ns.last_write_us, (unsigned long)ns.max_write_us);
        }
        if (s_button_inits != seen_inits) {
            seen_inits = s_button_inits;
            ESP_LOGI(TAG, "KEY button: local INITIALIZE (%lu)", (unsigned long)seen_inits);
        }
    }
}

/* ----------------------------------------------------------------- main */

void app_main(void)
{
    ESP_LOGI(TAG, "FR7 lens controller firmware, LilyGO T-Display-S3, VISCA on GPIO%d/%d",
             PIN_VISCA_TX, PIN_VISCA_RX);
#if FR7_MOTION_BACKEND
    ESP_LOGI(TAG, "motion backend: TMC2209 + AS5600");
#else
    ESP_LOGW(TAG, "motion backend: SIMULATED (build with -DFR7_MOTION_BACKEND=1 for the motor)");
#endif

    /* buttons */
    const gpio_config_t btn = {
        .pin_bit_mask = (1ULL << PIN_BTN_INIT) | (1ULL << PIN_BTN_JOG_PLUS) | (1ULL << PIN_BTN_JOG_MINUS),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn);

    /* persistence: onboard NVS flash */
    nvs_payload_t payload;
    static const char *names[] = {"loaded", "nothing stored (defaults)", "invalid record (defaults)", "unusable"};
    const nvs_store_result_t r = nvs_store_init(&payload);
    ESP_LOGI(TAG, "NVS settings: %s (mode %u, reverse %u, indication %u%s)", names[r], payload.mode,
             payload.reverse, payload.indication, payload.limits_valid ? ", limits stored" : "");
    nvs_store_start(uart_visca_safe_to_write);

    if (i2c_bus_init() != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed (AS5600)");
    }

    /* VISCA core */
    visca_config_t cfg;
    visca_default_config(&cfg);
    const visca_settings_t settings = {
        .mode = (cfg.supported_modes & (1u << payload.mode)) ? payload.mode : 0,
        .reverse = payload.reverse,
        .indication = payload.indication,
        .adjustment = payload.adjustment,
    };
    const visca_hooks_t hooks = {.tx = hook_tx, .motion = hook_motion, .settings_changed = hook_settings};
    visca_init(&s_visca, &cfg, &settings, &hooks);
#if FR7_MOTION_BACKEND
    motion_hw_start(settings.mode, settings.reverse == VISCA_ON);   /* failure is reported as a system error */
#else
    motion_sim_init(&s_motion, 2.0f, 0x2000);
#endif

    ESP_ERROR_CHECK(uart_visca_init());
    uart_visca_stats_t st;
    uart_visca_get_stats(&st);
    if (!visca_baud_ok(st.baud_actual)) {
        visca_set_fault(&s_visca, VISCA_U_SYSTEM, FR7_ERR_BAUD);
        ESP_LOGE(TAG, "baud %lu outside 38400..39936: reporting system error", (unsigned long)st.baud_actual);
    } else {
        ESP_LOGI(TAG, "VISCA UART %lu baud (+%.2f %%)", (unsigned long)st.baud_actual,
                 (st.baud_actual - 38400.0) / 384.0);
    }

    xTaskCreatePinnedToCore(visca_task, "visca", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 1);
    xTaskCreatePinnedToCore(diag_task, "diag", 3072, NULL, 1, NULL, 0);
}
