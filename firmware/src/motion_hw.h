/* Real motion backend: TMC2209 + step generator + AS5600, run by a 1 kHz task on
 * core 0. Talks to the VISCA task only through queues:
 *   VISCA task -> motion_hw_post_request() / motion_hw_post_settings()
 *   motion task -> motion_hw_poll_event()  (drained by the VISCA task)
 * Select with -DFR7_MOTION_BACKEND=1 (default 0 = simulated). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "visca.h"

typedef enum { MEV_POSITION = 0, MEV_DONE, MEV_FAULT } motion_event_type_t;

typedef struct {
    motion_event_type_t type;
    uint16_t pos;
    bool moving;
    uint32_t token;
    bool ok;
    uint16_t err;
    uint8_t u;
} motion_event_t;

/* Starts the motion task. Returns false (and posts a driver fault event) if the
 * TMC2209 does not answer; every later motion request then fails with that error. */
bool motion_hw_start(uint8_t mode, bool reverse_on);
void motion_hw_post_request(const visca_motion_req_t *req);
void motion_hw_post_settings(uint8_t mode, bool reverse_on);
bool motion_hw_poll_event(motion_event_t *ev);
