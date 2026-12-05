#include "motion_core.h"

#include <math.h>
#include <stddef.h>

#define POS_TELE 0x4000

/* ---------------------------------------------------------------- params */

void motion_params_defaults(motion_params_t *p)
{
    p->full_steps_per_rev = 200;
    p->microsteps = 64;
    p->rsense_mohm = 110;
    p->run_current_ma = 400;        /* PROVISIONAL - gate M8 */
    p->home_current_ma = 250;       /* PROVISIONAL - weak for homing into the stops */
    p->hold_current_ma = 100;
    p->shaft_invert = false;
    p->encoder_invert = false;
    p->gear_ratio = 2.8f;           /* PROVISIONAL - gate M6 (112T ring / 40T pinion example) */
    p->soft_margin_ring_deg = 1.5f; /* PROVISIONAL - gate M7 */
    p->min_span_ring_deg = 30.0f;
    p->vmax_rps = 1.0f;             /* 60 rpm */
    p->vmin_rps = 0.02f;            /* 1.2 rpm crawl */
    p->accel_rps2 = 2.0f;
    p->home_speed_rps = 0.25f;
    p->max_travel_rev = 3.0f;
    p->leg_timeout_s = 20.0f;
    p->stall_threshold_fullsteps = 2.0f;
    p->stall_hold_s = 0.05f;
    p->arrive_tol_steps = 2;
}

float motion_steps_per_rev(const motion_params_t *p)
{
    return (float)p->full_steps_per_rev * (float)p->microsteps;
}

float motion_steps_per_ring_deg(const motion_params_t *p)
{
    return motion_steps_per_rev(p) * p->gear_ratio / 360.0f;
}

/* ---------------------------------------------------------- speed curves */

static float curve(const motion_params_t *p, uint8_t mode, float x)
{
    if (x < 0.0f) x = 0.0f;
    if (x > 1.0f) x = 1.0f;
    const float shaped = (mode == 1) ? x * x : x;
    const float rps = p->vmin_rps + (p->vmax_rps - p->vmin_rps) * shaped;
    return rps * motion_steps_per_rev(p);
}

float speed_variable_sps(const motion_params_t *p, uint8_t mode, uint8_t speed_p)
{
    return curve(p, mode, (float)(speed_p > 7 ? 7 : speed_p) / 7.0f);
}

float speed_hrs_sps(const motion_params_t *p, uint8_t mode, uint16_t speed)
{
    return curve(p, mode, (float)speed / 32766.0f);   /* 7FFEh = full speed, 0 = crawl */
}

/* ---------------------------------------------------------- position map */

uint16_t pos_from_steps(const motion_limits_t *lim, int32_t steps)
{
    if (!lim->valid || lim->tele == lim->wide) {
        return 0;
    }
    const float frac = (float)(steps - lim->wide) / (float)(lim->tele - lim->wide);
    long v = lroundf(frac * (float)POS_TELE);
    if (v < 0) v = 0;
    if (v > POS_TELE) v = POS_TELE;
    return (uint16_t)v;
}

int32_t steps_from_pos(const motion_limits_t *lim, uint16_t pos)
{
    if (pos > POS_TELE) pos = POS_TELE;
    return lim->wide + (int32_t)lroundf((float)(lim->tele - lim->wide) * (float)pos / (float)POS_TELE);
}

int tele_direction(const motion_limits_t *lim)
{
    return lim->tele >= lim->wide ? 1 : -1;
}

/* --------------------------------------------------------------- planner */

void planner_init(planner_t *pl, float accel_sps2, float tol_steps)
{
    pl->mode = PL_IDLE;
    pl->v = pl->v_target = pl->vmax = 0.0f;
    pl->a = accel_sps2;
    pl->target = 0.0f;
    pl->tol = tol_steps;
    pl->stopping = false;
    planner_clear_bounds(pl);
}

void planner_set_bounds(planner_t *pl, float lo, float hi)
{
    pl->lo = lo < hi ? lo : hi;
    pl->hi = lo < hi ? hi : lo;
}

void planner_clear_bounds(planner_t *pl)
{
    pl->lo = -1e12f;
    pl->hi = 1e12f;
}

void planner_velocity(planner_t *pl, float v)
{
    pl->mode = PL_VELOCITY;
    pl->v_target = v;
    pl->stopping = false;
}

void planner_position(planner_t *pl, float target, float vmax)
{
    if (target < pl->lo) target = pl->lo;
    if (target > pl->hi) target = pl->hi;
    pl->mode = PL_POSITION;
    pl->target = target;
    pl->vmax = fabsf(vmax);
    pl->stopping = false;
}

void planner_stop(planner_t *pl)
{
    if (pl->mode != PL_IDLE) {
        pl->mode = PL_VELOCITY;
        pl->v_target = 0.0f;
        pl->stopping = true;
    }
}

void planner_halt(planner_t *pl)
{
    pl->mode = PL_IDLE;
    pl->v = 0.0f;
    pl->v_target = 0.0f;
    pl->stopping = false;
}

static float ramp(float v, float target, float dv)
{
    if (target > v + dv) return v + dv;
    if (target < v - dv) return v - dv;
    return target;
}

planner_event_t planner_tick(planner_t *pl, float pos, float dt)
{
    if (pl->mode == PL_IDLE || dt <= 0.0f) {
        return PE_NONE;
    }
    const float dv = pl->a * dt;

    if (pl->mode == PL_POSITION) {
        const float d = pl->target - pos;
        if (fabsf(d) <= pl->tol && fabsf(pl->v) <= dv * 2.0f) {
            planner_halt(pl);
            return PE_ARRIVED;
        }
        /* fastest speed that can still stop at the target */
        float vdes = sqrtf(2.0f * pl->a * fabsf(d));
        if (vdes > pl->vmax) vdes = pl->vmax;
        if (vdes * dt > fabsf(d)) vdes = fabsf(d) / dt;        /* never step past the target */
        pl->v = ramp(pl->v, d >= 0.0f ? vdes : -vdes, dv);
        if (fabsf(pl->v) * dt > fabsf(d)) pl->v = d / dt;      /* hard clamp: no overshoot */
        return PE_NONE;
    }

    /* velocity mode with soft bounds */
    float vt = pl->v_target;
    if (vt != 0.0f) {
        const float room = vt > 0.0f ? pl->hi - pos : pos - pl->lo;
        float vcap = room > 0.0f ? sqrtf(2.0f * pl->a * room) : 0.0f;
        if (vcap * dt > room) vcap = room > 0.0f ? room / dt : 0.0f;   /* never step past a bound */
        if (fabsf(vt) > vcap) vt = vt > 0.0f ? vcap : -vcap;
    }
    pl->v = ramp(pl->v, vt, dv);
    if (pl->v > 0.0f && pl->v * dt > pl->hi - pos) pl->v = (pl->hi - pos) > 0.0f ? (pl->hi - pos) / dt : 0.0f;
    if (pl->v < 0.0f && -pl->v * dt > pos - pl->lo) pl->v = (pos - pl->lo) > 0.0f ? -(pos - pl->lo) / dt : 0.0f;
    if (pl->v == 0.0f && vt == 0.0f) {
        const bool at_limit = !pl->stopping && pl->v_target != 0.0f;
        pl->mode = PL_IDLE;
        pl->stopping = false;
        return at_limit ? PE_LIMIT : PE_STOPPED;
    }
    return PE_NONE;
}

float planner_move_time_speed(float dist, float t, float accel, float vmax)
{
    dist = fabsf(dist);
    if (t <= 0.0f || dist <= 0.0f) {
        return vmax;
    }
    /* trapezoid: dist = v*t - v^2/a  ->  v = (a t - sqrt(a^2 t^2 - 4 a dist)) / 2 */
    const float disc = accel * accel * t * t - 4.0f * accel * dist;
    if (disc < 0.0f) {
        return vmax;                     /* too short to make it: go as fast as allowed */
    }
    const float v = (accel * t - sqrtf(disc)) / 2.0f;
    return v > vmax ? vmax : v;
}

/* ------------------------------------------------------------ divergence */

void divergence_resync(divergence_t *d, float cmd_steps, float enc_steps)
{
    d->offset = enc_steps - cmd_steps;
    d->hold = 0.0f;
}

bool divergence_update(divergence_t *d, float cmd_steps, float enc_steps, float threshold, float hold_s, float dt)
{
    const float err = (enc_steps - d->offset) - cmd_steps;
    if (fabsf(err) > threshold) {
        d->hold += dt;
    } else {
        d->hold = 0.0f;
    }
    return d->hold >= hold_s;
}
