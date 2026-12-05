/* AS5600 magnetic encoder on the shared I2C bus (0x36): raw angle, magnet status,
 * multi-turn unwrap. Called from the motion task only. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t counts;      /* multi-turn, 4096 per revolution */
    uint16_t last_raw;
    bool primed;
    bool ok;             /* last read succeeded and the magnet is in range */
} as5600_t;

void as5600_init(as5600_t *e);
/* Read and unwrap. Returns e->ok. */
bool as5600_update(as5600_t *e);
