/* I2C bus on GPIO12/13 (400 kHz). Since the FRAM was dropped (2026-12-05) the
 * AS5600 encoder (0x36) is its only device. */
#pragma once

#include "esp_err.h"

esp_err_t i2c_bus_init(void);
