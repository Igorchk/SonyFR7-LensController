#include "motion_ctrl.h"

#include <math.h>
#include <string.h>

static float spr(const motion_ctrl_t *mc) { return motion_steps_per_rev(&mc->p); }

void mc_init(motion_ctrl_t *mc, const motion_params_t *p)
{
    memset(mc, 0, sizeof(*mc));
    mc->p = *p;
    planner_init(&mc->pl, p->accel_rps2 * motion_steps_per_rev(p), (float)p->arrive_tol_steps);
    mc->lim.valid = false;          /* never self-initialize: limits come from INITIALIZE */
}

void mc_set_mode(motion_ctrl_t *mc, uint8_t mode) { mc->mode = mode; }
void mc_set_reverse(motion_ctrl_t *mc, bool on) { mc->reverse_on = on; }

static void apply_bounds(motion_ctrl_t *mc)
{
    if (mc->lim.valid) {
        planner_set_bounds(&mc->pl, (float)mc->lim.wide, (float)mc->lim.tele);
    } else {
        planner_clear_bounds(&mc->pl);
    }
}

void mc_request(motion_ctrl_t *mc, const visca_motion_req_t *r, float cmd_pos)
{
    mc->token = r->token;
    if (r->type == VREQ_STOP) {
        if (mc->calibrating) {
            calib_abort(&mc->cal);
            mc->calibrating = false;
        }
        planner_stop(&mc->pl);
        mc->active = false;
        return;
    }

    mc->kind = r->kind;
    mc->active = true;

    if (r->kind == VM_INIT) {
        mc->lim.valid = false;      /* old limits no longer trusted */
        mc->calibrating = true;
        planner_clear_bounds(&mc->pl);
        calib_start(&mc->cal, &mc->p, mc->reverse_on, cmd_pos);
        mc->cal_seq_applied = 0;
        return;
    }
    if (!mc->lim.valid) {           /* VISCA core prevents this; be safe anyway */
        mc->active = false;
        return;
    }
    apply_bounds(mc);

    if (r->kind == VM_MOVE || r->kind == VM_MOVE_HRS) {
        const float v = (r->kind == VM_MOVE) ? speed_variable_sps(&mc->p, mc->mode, (uint8_t)r->speed)
                                             : speed_hrs_sps(&mc->p, mc->mode, r->speed);
        const int dir = (r->tele ? 1 : -1) * tele_direction(&mc->lim);
        planner_velocity(&mc->pl, (float)dir * v);
        return;
    }

    const float target = (float)steps_from_pos(&mc->lim, r->pos);
    const float vmax = mc->p.vmax_rps * spr(mc);
    float v = vmax;
    if (r->kind == VM_DIRECT_HRS) {
        v = speed_hrs_sps(&mc->p, mc->mode, r->speed);
    } else if (r->kind == VM_DIRECT_MT) {
        v = planner_move_time_speed(target - cmd_pos, (float)r->time_10ms * 0.01f, mc->pl.a, vmax);
    }
    planner_position(&mc->pl, target, v);
}

bool mc_reject(const visca_motion_req_t *r, uint16_t err, mc_outputs_t *out)
{
    memset(out, 0, sizeof(*out));
    if (r->type != VREQ_START) {
        return false;
    }
    out->done = true;
    out->token = r->token;
    out->ok = false;
    out->err = err;
    out->fault = true;
    out->fault_u = VISCA_U_SYSTEM;
    out->fault_err = err;
    return true;
}

static void finish(motion_ctrl_t *mc, mc_outputs_t *out, bool ok, uint16_t err)
{
    if (mc->active) {
        out->done = true;
        out->token = mc->token;
        out->ok = ok;
        out->err = err;
    } else if (!ok) {
        out->fault = true;
        out->fault_u = VISCA_U_ROTATION;
        out->fault_err = err;
    }
    mc->active = false;
}

void mc_tick(motion_ctrl_t *mc, const mc_inputs_t *in, float dt, mc_outputs_t *out)
{
    memset(out, 0, sizeof(*out));
    const float threshold = mc->p.stall_threshold_fullsteps * (float)mc->p.microsteps;
    const bool moving_before = mc->pl.mode != PL_IDLE;

    /* ---- supervision ---- */
    bool stalled = false;
    if (in->enc_ok) {
        if (!moving_before) {
            divergence_resync(&mc->div, in->cmd_pos, in->enc_pos);   /* idle: follow the encoder */
        } else {
            stalled = divergence_update(&mc->div, in->cmd_pos, in->enc_pos, threshold, mc->p.stall_hold_s, dt);
        }
    }
    const float actual = in->enc_ok ? in->enc_pos - mc->div.offset : in->cmd_pos;

    if (in->driver_fault && !mc->driver_fault_reported) {
        mc->driver_fault_reported = true;
        planner_halt(&mc->pl);
        if (mc->calibrating) {
            calib_abort(&mc->cal);
            mc->calibrating = false;
        }
        if (mc->active) {
            out->done = true;
            out->token = mc->token;
            out->ok = false;
            out->err = FR7_ERR_DRIVER_FAULT;
            mc->active = false;
        }
        out->fault = true;
        out->fault_u = VISCA_U_SYSTEM;
        out->fault_err = FR7_ERR_DRIVER_FAULT;
    } else if (!in->driver_fault) {
        mc->driver_fault_reported = false;
    }

    if (!in->enc_ok && !mc->calibrating && !mc->encoder_fault_reported && mc->lim.valid) {
        mc->encoder_fault_reported = true;     /* lost the encoder after calibration */
        planner_halt(&mc->pl);
        finish(mc, out, false, FR7_ERR_ENCODER);
        out->fault = true;
        out->fault_u = VISCA_U_SYSTEM;
        out->fault_err = FR7_ERR_ENCODER;
    } else if (in->enc_ok) {
        mc->encoder_fault_reported = false;
    }

    /* ---- homing ---- */
    if (mc->calibrating) {
        planner_event_t pev = planner_tick(&mc->pl, in->cmd_pos, dt);
        if (stalled) {
            /* the motor stopped at a hard stop: the steps after it were never made */
            planner_halt(&mc->pl);
            out->set_cmd_pos = true;
            out->new_cmd_pos = actual;
            divergence_resync(&mc->div, actual, in->enc_pos);
        }
        const cal_state_t st = calib_tick(&mc->cal, actual, stalled, in->enc_ok, pev == PE_ARRIVED, dt);
        if (mc->cal.cmd.seq != mc->cal_seq_applied) {
            mc->cal_seq_applied = mc->cal.cmd.seq;
            if (mc->cal.cmd.kind == CALCMD_VELOCITY) {
                if (mc->cal.cmd.value == 0.0f) planner_halt(&mc->pl);
                else planner_velocity(&mc->pl, mc->cal.cmd.value);
            } else {
                planner_position(&mc->pl, mc->cal.cmd.value, mc->cal.cmd.vmax);
            }
        }
        if (st == CAL_DONE) {
            mc->calibrating = false;
            mc->lim = mc->cal.result;
            apply_bounds(mc);
            out->limits_changed = true;
            out->limits = mc->lim;
            finish(mc, out, true, 0);
        } else if (st == CAL_FAILED) {
            mc->calibrating = false;
            planner_halt(&mc->pl);
            finish(mc, out, false, mc->cal.err);
            out->fault = false;                  /* reported through the INIT completion */
        }
        out->current = mc->cal.cmd.homing_current ? MC_CURRENT_HOME : MC_CURRENT_RUN;
    } else {
        /* ---- normal motion ---- */
        if (stalled && moving_before) {
            planner_halt(&mc->pl);
            out->set_cmd_pos = true;
            out->new_cmd_pos = actual;
            divergence_resync(&mc->div, actual, in->enc_pos);
            finish(mc, out, false, FR7_ERR_DIVERGENCE);
        } else {
            const planner_event_t pev = planner_tick(&mc->pl, in->cmd_pos, dt);
            if (pev == PE_ARRIVED || pev == PE_LIMIT) {
                finish(mc, out, true, 0);
            }
        }
        out->current = (mc->pl.mode != PL_IDLE) ? MC_CURRENT_RUN : MC_CURRENT_HOLD;
    }

    out->velocity = mc->pl.v;
    out->moving = mc->pl.mode != PL_IDLE;
    const float pos_for_report = out->set_cmd_pos ? out->new_cmd_pos : in->cmd_pos;
    out->visca_pos = mc->lim.valid ? pos_from_steps(&mc->lim, (int32_t)lroundf(pos_for_report)) : 0;
}
