/* Motion controller: turns VISCA motion requests into planner commands, runs
 * homing, supervises encoder divergence and driver faults, and reports
 * position / completion back for the VISCA core. Pure C; the platform layer
 * feeds it the step counter and encoder each tick and applies its outputs
 * (step rate, driver current). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "calib.h"
#include "motion_core.h"
#include "visca.h"

typedef enum { MC_CURRENT_HOLD = 0, MC_CURRENT_RUN, MC_CURRENT_HOME } mc_current_t;

typedef struct {
    float cmd_pos;        /* step counter (steps actually issued to the driver) */
    float enc_pos;        /* encoder position in steps, multi-turn, raw */
    bool enc_ok;          /* encoder present and magnet in range */
    bool driver_fault;    /* TMC2209 overtemperature / short */
} mc_inputs_t;

typedef struct {
    float velocity;       /* steps/s for the step generator */
    mc_current_t current;
    bool set_cmd_pos;     /* overwrite the step counter (after a stall the motor did not move) */
    float new_cmd_pos;
    /* completion of the request identified by token */
    bool done;
    uint32_t token;
    bool ok;
    uint16_t err;
    /* asynchronous anomaly not tied to a request */
    bool fault;
    uint8_t fault_u;
    uint16_t fault_err;
    /* calibration produced new limits (persist them) */
    bool limits_changed;
    motion_limits_t limits;
    /* for visca_motion_position() */
    uint16_t visca_pos;
    bool moving;
} mc_outputs_t;

typedef struct {
    motion_params_t p;
    planner_t pl;
    calib_t cal;
    divergence_t div;
    motion_limits_t lim;
    uint8_t mode;
    bool reverse_on;
    bool active;              /* a request is in progress */
    bool calibrating;
    visca_motion_kind_t kind;
    uint32_t token;
    uint32_t cal_seq_applied;
    bool encoder_fault_reported;
    bool driver_fault_reported;
} motion_ctrl_t;

void mc_init(motion_ctrl_t *mc, const motion_params_t *p);
void mc_set_mode(motion_ctrl_t *mc, uint8_t mode);
void mc_set_reverse(motion_ctrl_t *mc, bool on);
void mc_request(motion_ctrl_t *mc, const visca_motion_req_t *req, float cmd_pos);
void mc_tick(motion_ctrl_t *mc, const mc_inputs_t *in, float dt, mc_outputs_t *out);
/* Answer a request when there is no working driver: fail it at once and raise a
 * system error with `err`. Returns false for VREQ_STOP (nothing to answer). */
bool mc_reject(const visca_motion_req_t *req, uint16_t err, mc_outputs_t *out);
