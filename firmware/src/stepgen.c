#include <math.h>
#include <stdbool.h>

#include "stepgen.h"

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "hal/gpio_ll.h"
#include "hardware/pins.h"

#define TIMER_HZ        10000000u     /* 0.1 us resolution */
#define IDLE_TICKS      10000u        /* 1 ms poll while stopped */
#define MIN_HALF_TICKS  50u           /* caps at 100 kHz steps */

static gptimer_handle_t s_timer;
static volatile int32_t s_pos;
static volatile int8_t s_dir;          /* -1, 0, +1 */
static volatile uint32_t s_half_ticks = IDLE_TICKS;
static volatile bool s_level;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static bool IRAM_ATTR on_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev, void *ctx)
{
    (void)ev;
    (void)ctx;
    if (s_dir != 0) {
        s_level = !s_level;
        gpio_ll_set_level(&GPIO, PIN_TMC_STEP, s_level);
        if (s_level) {
            s_pos += s_dir;                /* count on the rising edge */
        }
    } else if (s_level) {
        s_level = false;
        gpio_ll_set_level(&GPIO, PIN_TMC_STEP, 0);
    }
    const gptimer_alarm_config_t next = {
        .alarm_count = s_dir ? s_half_ticks : IDLE_TICKS,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    gptimer_set_alarm_action(timer, &next);
    return false;
}

esp_err_t stepgen_init(void)
{
    const gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_TMC_STEP) | (1ULL << PIN_TMC_DIR) | (1ULL << PIN_TMC_EN),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out);
    gpio_set_level(PIN_TMC_EN, 1);         /* disabled until configured */
    gpio_set_level(PIN_TMC_STEP, 0);
    gpio_set_level(PIN_TMC_DIR, 0);

    const gptimer_config_t cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_HZ,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &s_timer));
    const gptimer_event_callbacks_t cbs = {.on_alarm = on_alarm};
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(s_timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(s_timer));
    const gptimer_alarm_config_t first = {
        .alarm_count = IDLE_TICKS, .reload_count = 0, .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(s_timer, &first));
    return gptimer_start(s_timer);
}

void stepgen_set_velocity(float sps)
{
    const float mag = fabsf(sps);
    const int8_t dir = (mag < 1.0f) ? 0 : (sps > 0 ? 1 : -1);
    uint32_t half = IDLE_TICKS;
    if (dir) {
        const float h = (float)TIMER_HZ / (2.0f * mag);
        half = h < (float)MIN_HALF_TICKS ? MIN_HALF_TICKS : (uint32_t)h;
    }
    if (dir != s_dir && dir != 0) {
        portENTER_CRITICAL(&s_lock);
        s_dir = 0;                         /* stop stepping while DIR changes */
        portEXIT_CRITICAL(&s_lock);
        gpio_set_level(PIN_TMC_DIR, dir > 0 ? 1 : 0);
    }
    portENTER_CRITICAL(&s_lock);
    s_half_ticks = half;
    s_dir = dir;
    portEXIT_CRITICAL(&s_lock);
}

int32_t stepgen_position(void)
{
    portENTER_CRITICAL(&s_lock);
    const int32_t p = s_pos;
    portEXIT_CRITICAL(&s_lock);
    return p;
}

void stepgen_set_position(int32_t pos)
{
    portENTER_CRITICAL(&s_lock);
    s_pos = pos;
    portEXIT_CRITICAL(&s_lock);
}

void stepgen_enable_driver(bool on)
{
    gpio_set_level(PIN_TMC_EN, on ? 0 : 1);
}
