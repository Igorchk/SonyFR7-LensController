/* TMC2209 register access over the single-wire PDN_UART (UART2, GPIO17 TX via
 * 1 kOhm, GPIO18 RX). Our own request echoes back on RX and is discarded.
 * Called only from the motion task (blocking, a few ms at most). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "motion_params.h"

esp_err_t tmc_uart_init(void);
bool tmc_write_reg(uint8_t reg, uint32_t value);
bool tmc_read_reg(uint8_t reg, uint32_t *value);
/* Configure GCONF, CHOPCONF, currents; verify with IFCNT. */
bool tmc_configure(const motion_params_t *p);
/* Switch the active run current (hold, run or homing current). */
bool tmc_set_current(uint16_t run_ma, uint16_t hold_ma, uint16_t rsense_mohm);
