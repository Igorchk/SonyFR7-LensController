#include "i2c_bus.h"

#include "driver/i2c.h"
#include "hardware/pins.h"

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
