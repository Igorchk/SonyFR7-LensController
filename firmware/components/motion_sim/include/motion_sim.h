/* Simulated zoom motion backend (no motor). Same kinematics as tools/lens_sim.py.
 *
 * Used by the host integration tests, and on the target until the TMC2209 motion
 * task exists: with it, the real board answers tools/fr7_emulator.py end to end. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "visca.h"

typedef struct {
    float pos;              /* 0..0x4000 */
    float vmax;             /* units/s at full speed */
    float init_frac;        /* INIT runs at this fraction of vmax */
    visca_motion_kind_t kind;
    uint32_t token;
    float target, velocity;
    float phases[3];
    int nphases;
    bool fail_init;         /* fault injection */
} motion_sim_t;

typedef struct {
    bool done;
    uint32_t token;
    bool ok;
    uint16_t err;
} motion_sim_event_t;

void motion_sim_init(motion_sim_t *m, float full_range_s, float start_pos);
void motion_sim_request(motion_sim_t *m, const visca_motion_req_t *req);
/* Advance by dt seconds. Returns true and fills *ev when a motion finished. */
bool motion_sim_step(motion_sim_t *m, float dt, motion_sim_event_t *ev);
uint16_t motion_sim_position(const motion_sim_t *m);
bool motion_sim_moving(const motion_sim_t *m);
