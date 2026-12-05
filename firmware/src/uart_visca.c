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
    if (n > 0 && memchr(buf, 0xFF, (size_t)n) != NULL) {
        s_ff_us = esp_timer_get_time();
        gpio_set_level(PIN_STATUS_PROBE, 1);        /* latency probe: request seen */
    }
    return n;
}

void uart_visca_write(const uint8_t *pkt, size_t len)
{
    uart_write_bytes(VISCA_UART_PORT, pkt, len);
    if (s_ff_us) {
        const uint32_t lat = (uint32_t)(esp_timer_get_time() - s_ff_us);
        s_ff_us = 0;
        gpio_set_level(PIN_STATUS_PROBE, 0);        /* latency probe: reply queued */
        portENTER_CRITICAL(&s_lock);
        s_stats.replies++;
        s_stats.sum_latency_us += lat;
        if (lat > s_stats.max_latency_us) s_stats.max_latency_us = lat;
        if (lat > 2000u) s_stats.over_2ms++;
        if (lat > 10000u) s_stats.over_10ms++;
        portEXIT_CRITICAL(&s_lock);
    }
}

void uart_visca_get_stats(uart_visca_stats_t *out)
{
    portENTER_CRITICAL(&s_lock);
    *out = s_stats;
    portEXIT_CRITICAL(&s_lock);
}
