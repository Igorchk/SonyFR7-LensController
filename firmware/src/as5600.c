#include "as5600.h"

#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "hardware/pins.h"

#define REG_STATUS     0x0Bu
#define REG_RAW_ANGLE  0x0Cu
#define STATUS_MD      (1u << 5)      /* magnet detected */
#define STATUS_ML      (1u << 4)      /* too weak */
#define STATUS_MH      (1u << 3)      /* too strong */

void as5600_init(as5600_t *e)
{
    e->counts = 0;
    e->last_raw = 0;
    e->primed = false;
    e->ok = false;
}

bool as5600_update(as5600_t *e)
{
    uint8_t reg = REG_STATUS, buf[3];
    /* STATUS (0x0B) and RAW ANGLE (0x0C..0x0D) are consecutive: one burst read */
    if (i2c_master_write_read_device(I2C_BUS_PORT, I2C_ADDR_AS5600, &reg, 1, buf, 3, pdMS_TO_TICKS(5)) != ESP_OK) {
        e->ok = false;
        return false;
    }
    const uint8_t st = buf[0];
    const uint16_t raw = (uint16_t)(((buf[1] & 0x0Fu) << 8) | buf[2]);
    e->ok = (st & STATUS_MD) && !(st & (STATUS_ML | STATUS_MH));
    if (!e->primed) {
        e->last_raw = raw;
        e->primed = true;
        return e->ok;
    }
    int32_t delta = (int32_t)raw - (int32_t)e->last_raw;
    if (delta > 2048) delta -= 4096;
    if (delta < -2048) delta += 4096;
    e->counts += delta;
    e->last_raw = raw;
    return e->ok;
}
