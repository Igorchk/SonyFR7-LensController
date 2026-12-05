#include "fram_i2c.h"

#include <string.h>

#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "hardware/pins.h"

#define I2C_TIMEOUT pdMS_TO_TICKS(20)
#define FRAM_MAX_CHUNK 32u

esp_err_t i2c_bus_init(void)
{
    const i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,     /* weak; external 4.7 kOhm on the bus */
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_BUS_HZ,
    };
    esp_err_t err = i2c_param_config(I2C_BUS_PORT, &conf);
    if (err != ESP_OK) return err;
    return i2c_driver_install(I2C_BUS_PORT, I2C_MODE_MASTER, 0, 0, 0);
}

bool fram_i2c_read(void *user, uint16_t addr, uint8_t *buf, size_t len)
{
    (void)user;
    const uint8_t a[2] = {(uint8_t)(addr >> 8), (uint8_t)addr};
    return i2c_master_write_read_device(I2C_BUS_PORT, I2C_ADDR_FRAM, a, 2, buf, len, I2C_TIMEOUT) == ESP_OK;
}

bool fram_i2c_write(void *user, uint16_t addr, const uint8_t *buf, size_t len)
{
    (void)user;
    /* FRAM has no page boundary or write delay; chunk only to bound the stack buffer. */
    while (len) {
        const size_t n = len > FRAM_MAX_CHUNK ? FRAM_MAX_CHUNK : len;
        uint8_t tx[2 + FRAM_MAX_CHUNK];
        tx[0] = (uint8_t)(addr >> 8);
        tx[1] = (uint8_t)addr;
        memcpy(&tx[2], buf, n);
        if (i2c_master_write_to_device(I2C_BUS_PORT, I2C_ADDR_FRAM, tx, n + 2, I2C_TIMEOUT) != ESP_OK) {
            return false;
        }
        addr = (uint16_t)(addr + n);
        buf += n;
        len -= n;
    }
    return true;
}
