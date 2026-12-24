#include "motion_hw.h"

#include <math.h>

#include "as5600.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motion_ctrl.h"
#include "nvs_store.h"
#include "stepgen.h"
#include "tmc2209.h"
#include "tmc_uart.h"

static const char *TAG = "motion";

typedef struct {
    enum { MREQ_MOTION, MREQ_SETTINGS } kind;
    visca_motion_req_t req;
    uint8_t mode;
    bool reverse_on;
} motion_msg_t;

static QueueHandle_t s_in, s_out;
static motion_ctrl_t s_mc;
static motion_params_t s_params;
static as5600_t s_enc;
static bool s_running;              /* false: no driver, every request fails */

static void post_event(const motion_event_t *ev)
{
    if (xQueueSend(s_out, ev, 0) != pdTRUE && ev->type != MEV_POSITION) {
        /* the queue only fills with position updates; drop the oldest to make room */
        motion_event_t junk;
        xQueueReceive(s_out, &junk, 0);
        xQueueSend(s_out, ev, 0);
    }
}

static void motion_task(void *arg)
{
    (void)arg;
    esp_task_wdt_add(NULL);
    const float steps_per_count = motion_steps_per_rev(&s_params) / 4096.0f * (s_params.encoder_invert ? -1.0f : 1.0f);
    mc_current_t current = MC_CURRENT_HOLD;
    bool driver_fault = false, driver_enabled = false;
    uint32_t tick = 0;
    uint16_t last_pos = 0xFFFF;
    bool last_moving = false;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, 1);                      /* 1 kHz */
        tick++;

        motion_msg_t m;
        while (xQueueReceive(s_in, &m, 0) == pdTRUE) {
            if (m.kind == MREQ_SETTINGS) {
                mc_set_mode(&s_mc, m.mode);
                mc_set_reverse(&s_mc, m.reverse_on);
            } else {
                if (!driver_enabled && m.req.type == VREQ_START) {
                    stepgen_enable_driver(true);
                    driver_enabled = true;
                }
                mc_request(&s_mc, &m.req, (float)stepgen_position());
            }
        }

        if ((tick & 1u) == 0) {
            as5600_update(&s_enc);                      /* 500 Hz */
        }
        if (tick % 100u == 0) {                         /* 10 Hz driver health */
            uint32_t v;
            if (tmc_read_reg(TMC_REG_DRV_STATUS, &v)) {
                const tmc_drv_status_t st = tmc_decode_drv_status(v);
                driver_fault = tmc_drv_status_fault(&st);
            }
        }

        const mc_inputs_t in = {
            .cmd_pos = (float)stepgen_position(),
            .enc_pos = (float)s_enc.counts * steps_per_count,
            .enc_ok = s_enc.ok,
            .driver_fault = driver_fault,
        };
        mc_outputs_t out;
        mc_tick(&s_mc, &in, 0.001f, &out);

        if (out.set_cmd_pos) {
            stepgen_set_position((int32_t)lroundf(out.new_cmd_pos));
        }
        stepgen_set_velocity(driver_fault ? 0.0f : out.velocity);

        if (out.current != current) {
            current = out.current;
            const uint16_t run = current == MC_CURRENT_HOME ? s_params.home_current_ma : s_params.run_current_ma;
            tmc_set_current(run, s_params.hold_current_ma, s_params.rsense_mohm);
        }
        if (out.limits_changed) {
            nvs_store_set_limits(out.limits.wide, out.limits.tele, s_params.shaft_invert);
        }
        if (out.done) {
            const motion_event_t ev = {.type = MEV_DONE, .pos = out.visca_pos, .moving = out.moving,
                                       .token = out.token, .ok = out.ok, .err = out.err};
            post_event(&ev);
        }
        if (out.fault) {
            const motion_event_t ev = {.type = MEV_FAULT, .u = out.fault_u, .err = out.fault_err};
            post_event(&ev);
        }
        if ((tick % 5u == 0) && (out.visca_pos != last_pos || out.moving != last_moving)) {
            last_pos = out.visca_pos;
            last_moving = out.moving;
            const motion_event_t ev = {.type = MEV_POSITION, .pos = out.visca_pos, .moving = out.moving};
            post_event(&ev);
        }
        esp_task_wdt_reset();
    }
}

bool motion_hw_start(uint8_t mode, bool reverse_on)
{
    s_in = xQueueCreate(8, sizeof(motion_msg_t));
    s_out = xQueueCreate(16, sizeof(motion_event_t));
    motion_params_defaults(&s_params);
    ESP_LOGW(TAG, "PROVISIONAL motion parameters: run %u mA, gear ratio %.2f, margin %.1f deg "
                  "(Phase 0 gate: set from docs/measurements.md before driving a lens)",
             s_params.run_current_ma, s_params.gear_ratio, s_params.soft_margin_ring_deg);
    mc_init(&s_mc, &s_params);
    mc_set_mode(&s_mc, mode);
    mc_set_reverse(&s_mc, reverse_on);
    as5600_init(&s_enc);

    ESP_ERROR_CHECK(stepgen_init());
    bool ok = tmc_uart_init() == ESP_OK && tmc_configure(&s_params);
    if (!ok) {
        ESP_LOGE(TAG, "TMC2209 not answering on PDN_UART: motion disabled, reporting system error");
        const motion_event_t ev = {.type = MEV_FAULT, .u = VISCA_U_SYSTEM, .err = FR7_ERR_DRIVER_UART};
        post_event(&ev);
        return false;
    }
    as5600_update(&s_enc);
    ESP_LOGI(TAG, "TMC2209 configured; encoder %s", s_enc.ok ? "ok" : "NOT detected");
    xTaskCreatePinnedToCore(motion_task, "motion", 4096, NULL, configMAX_PRIORITIES - 4, NULL, 0);
    s_running = true;
    return true;
}

void motion_hw_post_request(const visca_motion_req_t *req)
{
    if (!s_running) {                   /* no motion task to answer it */
        mc_outputs_t out;
        if (mc_reject(req, FR7_ERR_DRIVER_UART, &out)) {
            const motion_event_t done = {.type = MEV_DONE, .token = out.token, .ok = out.ok, .err = out.err};
            post_event(&done);
            const motion_event_t fault = {.type = MEV_FAULT, .u = out.fault_u, .err = out.fault_err};
            post_event(&fault);
        }
        return;
    }
    const motion_msg_t m = {.kind = MREQ_MOTION, .req = *req};
    xQueueSend(s_in, &m, 0);
}

void motion_hw_post_settings(uint8_t mode, bool reverse_on)
{
    const motion_msg_t m = {.kind = MREQ_SETTINGS, .mode = mode, .reverse_on = reverse_on};
    xQueueSend(s_in, &m, 0);
}

bool motion_hw_poll_event(motion_event_t *ev)
{
    return s_out && xQueueReceive(s_out, ev, 0) == pdTRUE;
}
