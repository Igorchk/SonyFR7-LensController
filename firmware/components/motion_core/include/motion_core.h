/* Motion building blocks (pure C, host-tested):
 *  - speed curves: VISCA speed -> motor steps/s, selected by OPERATION MODE
 *  - position map: calibrated soft limits (steps) <-> VISCA 0000h..4000h
 *  - planner: trapezoidal velocity/position control with soft limits
 *  - divergence: encoder vs commanded position (stall / lost steps) */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "motion_params.h"

/* ---------------------------------------------------------- speed curves */
/* mode 0: linear; mode 1: quadratic (finer control at low speed). */
float speed_variable_sps(const motion_params_t *p, uint8_t mode, uint8_t speed_p);   /* p 0..7 */
float speed_hrs_sps(const motion_params_t *p, uint8_t mode, uint16_t speed);         /* 0000..7FFE */

/* ---------------------------------------------------------- position map */
typedef struct {
    int32_t wide;      /* soft limit at Wide (VISCA 0000h), in steps */
    int32_t tele;      /* soft limit at Tele (VISCA 4000h); may be below `wide` */
    bool valid;
} motion_limits_t;

uint16_t pos_from_steps(const motion_limits_t *lim, int32_t steps);
int32_t steps_from_pos(const motion_limits_t *lim, uint16_t pos);
/* +1 if Tele is at higher step counts, else -1. */
int tele_direction(const motion_limits_t *lim);

/* --------------------------------------------------------------- planner */
typedef enum { PL_IDLE = 0, PL_VELOCITY, PL_POSITION } planner_mode_t;
typedef enum { PE_NONE = 0, PE_ARRIVED, PE_LIMIT, PE_STOPPED } planner_event_t;

typedef struct {
    planner_mode_t mode;
    float v;              /* current commanded velocity, steps/s */
    float v_target;       /* velocity mode target */
    float vmax;           /* position mode cruise speed */
    float a;              /* steps/s^2 */
    float target;         /* position mode target */
    float lo, hi;         /* soft bounds (velocity and position modes) */
    float tol;            /* arrival tolerance, steps */
    bool stopping;
} planner_t;

void planner_init(planner_t *pl, float accel_sps2, float tol_steps);
void planner_set_bounds(planner_t *pl, float lo, float hi);
void planner_clear_bounds(planner_t *pl);
void planner_velocity(planner_t *pl, float v);
void planner_position(planner_t *pl, float target, float vmax);
void planner_stop(planner_t *pl);              /* decelerate to 0 */
void planner_halt(planner_t *pl);              /* v = 0 now (fault) */
/* Advance one step of dt seconds at current position `pos` (steps). */
planner_event_t planner_tick(planner_t *pl, float pos, float dt);

/* Cruise speed so a trapezoidal move of `dist` steps takes `t` seconds (DIRECT MOVE TIME).
 * Returns vmax if the time is too short to achieve. */
float planner_move_time_speed(float dist, float t, float accel, float vmax);

/* ------------------------------------------------------------ divergence */
typedef struct {
    float offset;         /* encoder - command at last resync */
    float hold;           /* seconds the divergence has exceeded the threshold */
} divergence_t;

void divergence_resync(divergence_t *d, float cmd_steps, float enc_steps);
/* Returns true once |(enc - offset) - cmd| > threshold for hold_s. */
bool divergence_update(divergence_t *d, float cmd_steps, float enc_steps, float threshold, float hold_s, float dt);
