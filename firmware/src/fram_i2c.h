/* Shared I2C bus (GPIO12/13) and the MB85RC256V FRAM transport for fram_store. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t i2c_bus_init(void);
bool fram_i2c_read(void *user, uint16_t addr, uint8_t *buf, size_t len);
bool fram_i2c_write(void *user, uint16_t addr, const uint8_t *buf, size_t len);
