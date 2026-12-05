#include "motion_sim.h"

#include <math.h>
#include <string.h>

void motion_sim_init(motion_sim_t *m, float full_range_s, float start_pos)
{
    memset(m, 0, sizeof(*m));
    m->vmax = (float)VISCA_POS_TELE / full_range_s;
    m->init_frac = 0.5f;
    m->pos = start_pos;
    m->kind = VM_NONE;
}

static float hrs_speed(const motion_sim_t *m, uint16_t s)
{
    return m->vmax * (float)(s ? s : 1u) / (float)VISCA_HRS_SPEED_MAX;
}

void motion_sim_request(motion_sim_t *m, const visca_motion_req_t *r)
{
    m->token = r->token;
    if (r->type == VREQ_STOP) {
        m->kind = VM_NONE;
        return;
    }
    m->kind = r->kind;
    switch (r->kind) {
    case VM_INIT:
        m->nphases = 0;
        m->phases[m->nphases++] = 0.0f;                     /* find Wide */
        if (!m->fail_init) {
            m->phases[m->nphases++] = (float)VISCA_POS_TELE;  /* find Tele */
            m->phases[m->nphases++] = 0.0f;                 /* park at Wide */
        }
        break;
    case VM_MOVE:
        m->velocity = (r->tele ? 1.0f : -1.0f) * m->vmax * (float)(r->speed + 1u) / 8.0f;
        break;
    case VM_MOVE_HRS:
        m->velocity = (r->tele ? 1.0f : -1.0f) * hrs_speed(m, r->speed);
        break;
    case VM_DIRECT:
        m->target = r->pos;
        m->velocity = m->vmax;
        break;
    case VM_DIRECT_HRS:
        m->target = r->pos;
        m->velocity = hrs_speed(m, r->speed);
        break;
    case VM_DIRECT_MT: {
        m->target = r->pos;
        const float t = (float)r->time_10ms * 0.01f;
        const float dist = fabsf(m->target - m->pos);
        float v = (t <= 0.0f) ? m->vmax : dist / t;
        if (v > m->vmax) v = m->vmax;
        if (v < 1.0f) v = 1.0f;
        m->velocity = v;
        break;
    }
    default:
        m->kind = VM_NONE;
        break;
    }
}

static bool approach(float *pos, float target, float step)
{
    if (fabsf(target - *pos) <= step) {
        *pos = target;
        return true;
    }
    *pos += (target > *pos) ? step : -step;
    return false;
}

bool motion_sim_step(motion_sim_t *m, float dt, motion_sim_event_t *ev)
{
    memset(ev, 0, sizeof(*ev));
    if (m->kind == VM_NONE || dt <= 0.0f) {
        return false;
    }
    if (m->kind == VM_MOVE || m->kind == VM_MOVE_HRS) {
        m->pos += m->velocity * dt;
        if (m->pos <= 0.0f || m->pos >= (float)VISCA_POS_TELE) {
            m->pos = m->pos <= 0.0f ? 0.0f : (float)VISCA_POS_TELE;
            m->kind = VM_NONE;                              /* end reached: motor stops */
            *ev = (motion_sim_event_t){.done = true, .token = m->token, .ok = true};
            return true;
        }
        return false;
    }
    if (m->kind == VM_INIT) {
        if (approach(&m->pos, m->phases[0], m->vmax * m->init_frac * dt)) {
            memmove(&m->phases[0], &m->phases[1], sizeof(float) * 2);
            m->nphases--;
            if (m->fail_init) {
                m->kind = VM_NONE;
                *ev = (motion_sim_event_t){.done = true, .token = m->token, .ok = false,
                                           .err = FR7_ERR_TELE_NOT_FOUND};
                return true;
            }
            if (m->nphases == 0) {
                m->kind = VM_NONE;
                *ev = (motion_sim_event_t){.done = true, .token = m->token, .ok = true};
                return true;
            }
        }
        return false;
    }
    if (approach(&m->pos, m->target, m->velocity * dt)) {   /* DIRECT family */
        m->kind = VM_NONE;
        *ev = (motion_sim_event_t){.done = true, .token = m->token, .ok = true};
        return true;
    }
    return false;
}

uint16_t motion_sim_position(const motion_sim_t *m)
{
    float p = m->pos;
    if (p < 0.0f) p = 0.0f;
    if (p > (float)VISCA_POS_TELE) p = (float)VISCA_POS_TELE;
    return (uint16_t)lroundf(p);
}

bool motion_sim_moving(const motion_sim_t *m)
{
    return m->kind != VM_NONE;
}
