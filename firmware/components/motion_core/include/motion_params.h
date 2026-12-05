/* Mechanical and drive parameters.
 *
 * !!! PROVISIONAL VALUES - PHASE 0 GATE !!!
 * gear_ratio, run_current_ma and soft_margin_ring_deg depend on Phase 0 measurements
 * M6-M8 (ring OD/teeth, ring torque, throw). The defaults below are conservative
 * placeholders so the firmware is complete; they MUST be replaced from
 * docs/measurements.md before the motor drives a real lens (PLAN.md "Phase 0 gates"). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* motor / driver */
    uint16_t full_steps_per_rev;   /* 200 for a 1.8 deg motor */
    uint16_t microsteps;           /* 64 (TMC interpolates to 256) */
    uint16_t rsense_mohm;          /* 110 on BTT TMC2209 V1.3 */
    uint16_t run_current_ma;       /* PROVISIONAL (gate M8): normal moves */
    uint16_t home_current_ma;      /* PROVISIONAL: homing, deliberately weak */
    uint16_t hold_current_ma;      /* zoom rings hold by friction */
    bool shaft_invert;             /* flip motor direction in the driver */
    bool encoder_invert;           /* AS5600 counts opposite to steps [U: check on bench] */

    /* mechanics */
    float gear_ratio;              /* PROVISIONAL (gate M6): ring teeth / pinion teeth */
    float soft_margin_ring_deg;    /* PROVISIONAL (gate M7): soft limit inside each hard stop */
    float min_span_ring_deg;       /* calibration fails if the stops are closer than this */

    /* kinematics (motor revolutions) */
    float vmax_rps;                /* full speed */
    float vmin_rps;                /* slowest crawl (speed 0 / p 0) */
    float accel_rps2;
    float home_speed_rps;
    float max_travel_rev;          /* per homing leg before "stop not found" */
    float leg_timeout_s;

    /* supervision */
    float stall_threshold_fullsteps;   /* encoder vs command divergence */
    float stall_hold_s;                /* divergence must persist this long */
    int32_t arrive_tol_steps;
} motion_params_t;

void motion_params_defaults(motion_params_t *p);
float motion_steps_per_rev(const motion_params_t *p);
/* Motor microsteps for a ring rotation in degrees. */
float motion_steps_per_ring_deg(const motion_params_t *p);
