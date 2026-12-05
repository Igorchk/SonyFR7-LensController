#include "uart_visca.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "hardware/pins.h"

#define RX_RING 512
#define TX_RING 512

static QueueHandle_t s_events;
static uart_visca_stats_t s_stats;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_ff_us;          /* time the last unanswered FF reached the task */
static int64_t s_last_rx_us;     /* last received byte (guarded by s_lock) */
static int64_t s_reply_end_us;   /* when the last queued reply finishes on the wire */
static bool s_rx_partial;        /* bytes received since the last FF */

#define BYTE_US          260      /* one byte at 38400 8N1 */
#define IDLE_LINK_US     200000   /* no traffic for this long: link idle */
#define SAFE_AFTER_US    3000     /* window after a reply finished */

esp_err_t uart_visca_init(void)
{
    const uint32_t baud = VISCA_BAUD_NOMINAL + (VISCA_BAUD_NOMINAL * VISCA_BAUD_TRIM_PERMILLE) / 1000u;
    const uart_config_t cfg = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(VISCA_UART_PORT, RX_RING, TX_RING, 16, &s_events, ESP_INTR_FLAG_IRAM);
    if (err != ESP_OK) return err;
    ESP_ERROR_CHECK(uart_param_config(VISCA_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(VISCA_UART_PORT, PIN_VISCA_TX, PIN_VISCA_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(VISCA_UART_PORT, 1));   /* interrupt per byte */
    ESP_ERROR_CHECK(uart_set_rx_timeout(VISCA_UART_PORT, 1));
    uint32_t actual = 0;
    uart_get_baudrate(VISCA_UART_PORT, &actual);
    s_stats.baud_actual = actual;

    gpio_reset_pin(PIN_STATUS_PROBE);
    gpio_set_direction(PIN_STATUS_PROBE, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_STATUS_PROBE, 0);
    return ESP_OK;
}

int uart_visca_read(uint8_t *buf, size_t max, TickType_t timeout)
{
    uart_event_t ev;
    if (xQueueReceive(s_events, &ev, timeout) == pdTRUE) {
        if (ev.type == UART_FIFO_OVF || ev.type == UART_BUFFER_FULL) {
            uart_flush_input(VISCA_UART_PORT);
            xQueueReset(s_events);
            portENTER_CRITICAL(&s_lock);
            s_stats.rx_overflows++;
            portEXIT_CRITICAL(&s_lock);
            return 0;
        }
    }
    size_t avail = 0;
    uart_get_buffered_data_len(VISCA_UART_PORT, &avail);
    if (avail == 0) return 0;
    if (avail > max) avail = max;
    const int n = uart_read_bytes(VISCA_UART_PORT, buf, avail, 0);
    if (n > 0) {
        const int64_t now = esp_timer_get_time();
        const bool ends_with_ff = buf[n - 1] == 0xFF;
        const bool has_ff = memchr(buf, 0xFF, (size_t)n) != NULL;
        portENTER_CRITICAL(&s_lock);
        s_last_rx_us = now;
        s_rx_partial = !ends_with_ff;
        if (has_ff) s_ff_us = now;
        portEXIT_CRITICAL(&s_lock);
        if (has_ff) {
            gpio_set_level(PIN_STATUS_PROBE, 1);    /* latency probe: request seen */
        }
    }
    return n;
}

void uart_visca_write(const uint8_t *pkt, size_t len)
{
    uart_write_bytes(VISCA_UART_PORT, pkt, len);
    const int64_t now = esp_timer_get_time();
    bool measured = false;
    portENTER_CRITICAL(&s_lock);
    const int64_t start = s_reply_end_us > now ? s_reply_end_us : now;   /* queued behind earlier bytes */
    s_reply_end_us = start + (int64_t)len * BYTE_US;
    if (s_ff_us) {
        const uint32_t lat = (uint32_t)(now - s_ff_us);
        s_ff_us = 0;
        measured = true;
        s_stats.replies++;
        s_stats.sum_latency_us += lat;
        if (lat > s_stats.max_latency_us) s_stats.max_latency_us = lat;
        if (lat > 2000u) s_stats.over_2ms++;
        if (lat > 10000u) s_stats.over_10ms++;
    }
    portEXIT_CRITICAL(&s_lock);
    if (measured) {
        gpio_set_level(PIN_STATUS_PROBE, 0);        /* latency probe: reply queued */
    }
}

bool uart_visca_safe_to_write(void)
{
    size_t pending = 0;
    uart_get_buffered_data_len(VISCA_UART_PORT, &pending);
    if (pending) {
        return false;                               /* a request is waiting to be read */
    }
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    const int64_t last_rx = s_last_rx_us, reply_end = s_reply_end_us;
    const bool partial = s_rx_partial;
    const bool unanswered = s_ff_us != 0;
    portEXIT_CRITICAL(&s_lock);

    if (now - last_rx > IDLE_LINK_US && now >= reply_end) {
        return true;                                /* nobody is talking to us */
    }
    /* Just after our reply finished, before the camera's next request. */
    return !partial && !unanswered && reply_end >= last_rx && now >= reply_end && now - reply_end < SAFE_AFTER_US;
}

void uart_visca_get_stats(uart_visca_stats_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_stats;
    portEXIT_CRITICAL(&s_lock);
}
