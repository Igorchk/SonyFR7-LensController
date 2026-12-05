/* Debounced, non-blocking persistence of settings to FRAM.
 * persist_settings_changed() is called from the VISCA task: it only copies the
 * values and notifies the low-priority persist task, which writes after 500 ms
 * of quiet. Nothing in the reply path waits on I2C. */
#pragma once

#include <stdbool.h>

#include "fram_store.h"
#include "visca.h"

void persist_start(fram_store_t *store, const fram_payload_t *loaded, bool enabled);
void persist_settings_changed(const visca_settings_t *s);
/* Calibration result (from the motion task). */
void persist_limits_changed(int32_t wide, int32_t tele, bool motor_dir_inverted);
bool persist_enabled(void);
