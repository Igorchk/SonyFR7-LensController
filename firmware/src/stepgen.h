/* STEP/DIR pulse generator on a GPTimer (10 MHz) with an IRAM ISR.
 * The ISR counts every step it issues, so stepgen_position() is the exact
 * commanded position. Velocity is updated by the motion task at 1 kHz. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t stepgen_init(void);
void stepgen_set_velocity(float steps_per_s);
int32_t stepgen_position(void);
void stepgen_set_position(int32_t pos);
void stepgen_enable_driver(bool on);   /* TMC EN pin (active low) */
