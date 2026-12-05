/* Hard-stop homing for OPTION UNIT INITIALIZE (SKILL rule 3, PLAN 2.3):
 *   seek Wide (weak current, slow) until the encoder reports a stall
 *   -> back off -> seek Tele until stall -> soft limits = stops moved inward
 *   by the margin -> check the span -> park at the Wide soft limit (0000h).
 * Fails with a maker error code on timeout, excessive travel, a span that is
 * too small, or a missing encoder. Pure C, driven by motion_ctrl. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "motion_core.h"

typedef enum {
    CAL_IDLE = 0, CAL_SEEK_WIDE, CAL_BACKOFF, CAL_SEEK_TELE, CAL_PARK, CAL_DONE, CAL_FAILED
} cal_state_t;

typedef enum { CALCMD_VELOCITY = 0, CALCMD_POSITION } calcmd_kind_t;

typedef struct {
    uint32_t seq;          /* increments when a new planner command must be issued */
    calcmd_kind_t kind;
    float value;           /* steps/s or target steps */
    float vmax;            /* for CALCMD_POSITION */
    bool homing_current;   /* weak current for the seek legs */
} calib_cmd_t;

typedef struct {
    cal_state_t st;
    const motion_params_t *p;
    int dir_wide;          /* step direction toward the Wide stop: -1 normally, +1 with REVERSE on */
    float leg_start;
    float t_leg;
    float stop_wide, stop_tele;
    uint16_t err;
    motion_limits_t result;
    calib_cmd_t cmd;
} calib_t;

void calib_start(calib_t *c, const motion_params_t *p, bool reverse_on, float pos_now);
/* pos: actual position in steps (encoder-corrected). stalled: divergence detector.
 * arrived: planner reached its position target. */
cal_state_t calib_tick(calib_t *c, float pos, bool stalled, bool encoder_ok, bool arrived, float dt);
void calib_abort(calib_t *c);
