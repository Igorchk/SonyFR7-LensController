#include "calib.h"

#include <math.h>
#include <string.h>

#include "visca_defs.h"

static void new_cmd(calib_t *c, calcmd_kind_t kind, float value, float vmax, bool homing)
{
    c->cmd.seq++;
    c->cmd.kind = kind;
    c->cmd.value = value;
    c->cmd.vmax = vmax;
    c->cmd.homing_current = homing;
}

static void enter(calib_t *c, cal_state_t st, float pos)
{
    c->st = st;
    c->leg_start = pos;
    c->t_leg = 0.0f;
}

static void fail(calib_t *c, uint16_t err)
{
    c->st = CAL_FAILED;
    c->err = err;
    new_cmd(c, CALCMD_VELOCITY, 0.0f, 0.0f, false);
}

void calib_start(calib_t *c, const motion_params_t *p, bool reverse_on, float pos_now)
{
    const uint32_t seq = c->cmd.seq;
    memset(c, 0, sizeof(*c));
    c->cmd.seq = seq;
    c->p = p;
    c->dir_wide = reverse_on ? +1 : -1;
    enter(c, CAL_SEEK_WIDE, pos_now);
    new_cmd(c, CALCMD_VELOCITY, (float)c->dir_wide * p->home_speed_rps * motion_steps_per_rev(p), 0.0f, true);
}

void calib_abort(calib_t *c)
{
    if (c->st != CAL_IDLE && c->st != CAL_DONE && c->st != CAL_FAILED) {
        fail(c, FR7_ERR_INIT_ABORTED);
    }
}

cal_state_t calib_tick(calib_t *c, float pos, bool stalled, bool encoder_ok, bool arrived, float dt)
{
    if (c->st == CAL_IDLE || c->st == CAL_DONE || c->st == CAL_FAILED) {
        return c->st;
    }
    const motion_params_t *p = c->p;
    const float spr = motion_steps_per_rev(p);
    const float home_v = p->home_speed_rps * spr;
    c->t_leg += dt;

    if (!encoder_ok) {
        fail(c, FR7_ERR_ENCODER);
        return c->st;
    }

    switch (c->st) {
    case CAL_SEEK_WIDE:
    case CAL_SEEK_TELE: {
        const bool wide = c->st == CAL_SEEK_WIDE;
        if (stalled) {
            if (wide) {
                c->stop_wide = pos;
                enter(c, CAL_BACKOFF, pos);
                new_cmd(c, CALCMD_POSITION, pos - (float)c->dir_wide * 0.05f * spr, home_v, true);
            } else {
                c->stop_tele = pos;
                const float span = fabsf(c->stop_tele - c->stop_wide);
                const float margin = p->soft_margin_ring_deg * motion_steps_per_ring_deg(p);
                if (span < p->min_span_ring_deg * motion_steps_per_ring_deg(p) || span <= 2.0f * margin) {
                    fail(c, FR7_ERR_SPAN_TOO_SMALL);
                    break;
                }
                c->result.wide = (int32_t)lroundf(c->stop_wide - (float)c->dir_wide * margin);
                c->result.tele = (int32_t)lroundf(c->stop_tele + (float)c->dir_wide * margin);
                c->result.valid = true;
                enter(c, CAL_PARK, pos);
                new_cmd(c, CALCMD_POSITION, (float)c->result.wide, p->vmax_rps * spr, false);
            }
            break;
        }
        if (fabsf(pos - c->leg_start) > p->max_travel_rev * spr || c->t_leg > p->leg_timeout_s) {
            fail(c, wide ? FR7_ERR_WIDE_NOT_FOUND : FR7_ERR_TELE_NOT_FOUND);
        }
        break;
    }
    case CAL_BACKOFF:
        if (arrived) {
            enter(c, CAL_SEEK_TELE, pos);
            new_cmd(c, CALCMD_VELOCITY, -(float)c->dir_wide * home_v, 0.0f, true);
        } else if (c->t_leg > p->leg_timeout_s) {
            fail(c, FR7_ERR_INIT_TIMEOUT);
        }
        break;
    case CAL_PARK:
        if (arrived) {
            c->st = CAL_DONE;
        } else if (stalled) {
            fail(c, FR7_ERR_DIVERGENCE);
        } else if (c->t_leg > p->leg_timeout_s) {
            fail(c, FR7_ERR_INIT_TIMEOUT);
        }
        break;
    default:
        break;
    }
    return c->st;
}
