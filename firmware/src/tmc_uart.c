#include "tmc_uart.h"

#include <string.h>

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "hardware/pins.h"
#include "tmc2209.h"

#define TMC_BAUD   115200
#define TMC_SLAVE  0                 /* MS1 = MS2 = GND */
#define TIMEOUT    pdMS_TO_TICKS(10)

esp_err_t tmc_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = TMC_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(TMC_UART_PORT, 256, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    ESP_ERROR_CHECK(uart_param_config(TMC_UART_PORT, &cfg));
    return uart_set_pin(TMC_UART_PORT, PIN_TMC_TX, PIN_TMC_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static bool transact(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    uart_flush_input(TMC_UART_PORT);
    uart_write_bytes(TMC_UART_PORT, tx, tx_len);
    uint8_t echo[TMC_WRITE_LEN];
    if (uart_read_bytes(TMC_UART_PORT, echo, tx_len, TIMEOUT) != (int)tx_len || memcmp(echo, tx, tx_len) != 0) {
        return false;                      /* no echo: line not wired */
    }
    if (rx_len == 0) return true;
    return uart_read_bytes(TMC_UART_PORT, rx, rx_len, TIMEOUT) == (int)rx_len;
}

bool tmc_write_reg(uint8_t reg, uint32_t value)
{
    uint8_t d[TMC_WRITE_LEN];
    tmc_build_write(TMC_SLAVE, reg, value, d);
    return transact(d, sizeof d, NULL, 0);
}

bool tmc_read_reg(uint8_t reg, uint32_t *value)
{
    uint8_t q[TMC_READ_REQ_LEN], r[TMC_READ_REPLY_LEN];
    tmc_build_read(TMC_SLAVE, reg, q);
    return transact(q, sizeof q, r, sizeof r) && tmc_parse_reply(r, reg, value);
}

static bool s_vsense = true;           /* fixed at configure time from the run current */

bool tmc_set_current(uint16_t run_ma, uint16_t hold_ma, uint16_t rsense_mohm)
{
    const uint8_t run_cs = tmc_cs_for(run_ma, rsense_mohm, s_vsense);
    const uint8_t hold_cs = tmc_cs_for(hold_ma, rsense_mohm, s_vsense);
    return tmc_write_reg(TMC_REG_IHOLD_IRUN, tmc_ihold_irun_value(hold_cs, run_cs, 6));
}

bool tmc_configure(const motion_params_t *p)
{
    uint32_t ifcnt0 = 0, ifcnt1 = 0;
    if (!tmc_read_reg(TMC_REG_IFCNT, &ifcnt0)) return false;
    const tmc_current_t run = tmc_current_from_ma(p->run_current_ma, p->rsense_mohm);
    s_vsense = run.vsense;
    bool ok = tmc_write_reg(TMC_REG_GSTAT, 0x7)                       /* clear reset/error flags */
           && tmc_write_reg(TMC_REG_GCONF, tmc_gconf_value(p->shaft_invert))
           && tmc_write_reg(TMC_REG_CHOPCONF, tmc_chopconf_value(p->microsteps, run.vsense))
           && tmc_write_reg(TMC_REG_TPOWERDOWN, 20)                   /* ~0.4 s to hold current */
           && tmc_set_current(p->run_current_ma, p->hold_current_ma, p->rsense_mohm);
    if (!ok || !tmc_read_reg(TMC_REG_IFCNT, &ifcnt1)) return false;
    return ((ifcnt1 - ifcnt0) & 0xFFu) == 5u;                         /* all five writes counted */
}
