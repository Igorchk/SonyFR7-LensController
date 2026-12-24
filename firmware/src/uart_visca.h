/* VISCA UART: 38400 8N1 with +1 % baud trim on GPIO3 (TX) / GPIO44 (RX), UART1.
 * RX ISR in IRAM, 1-byte FIFO threshold, driver ring buffers. Only the VISCA task
 * calls read/write, so packets never interleave on the wire. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

typedef struct {
    uint32_t baud_actual;
    uint32_t replies;            /* request->reply pairs measured */
    uint32_t max_latency_us;     /* RX FF seen by task -> reply queued */
    uint64_t sum_latency_us;
    uint32_t over_2ms, over_10ms;
    uint32_t rx_overflows;
} uart_visca_stats_t;

esp_err_t uart_visca_init(void);
/* Wait up to `timeout` for received bytes; returns count read (0 on timeout). */
int uart_visca_read(uint8_t *buf, size_t max, TickType_t timeout);
/* Queue one reply packet (non-blocking into the TX ring buffer). */
void uart_visca_write(const uint8_t *pkt, size_t len);
void uart_visca_get_stats(uart_visca_stats_t *out);

/* True when a flash write (which pauses both cores) cannot delay a reply:
 * either a reply has just finished transmitting and nothing new has arrived,
 * or the link has been idle for over 200 ms. Safe to call from any task. */
bool uart_visca_safe_to_write(void);
