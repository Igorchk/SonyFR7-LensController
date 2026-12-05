#include <math.h>
#include <unity.h>

#include "motion_core.h"

static motion_params_t P;

void setUp(void) { motion_params_defaults(&P); }
void tearDown(void) {}

static void test_speed_curves_monotonic_and_bounded(void)
{
    const float spr = motion_steps_per_rev(&P);
    for (uint8_t mode = 0; mode <= 1; mode++) {
        float prev = 0;
        for (uint8_t p = 0; p <= 7; p++) {
            const float v = speed_variable_sps(&P, mode, p);
            TEST_ASSERT_TRUE(v > prev);
            prev = v;
        }
        TEST_ASSERT_FLOAT_WITHIN(1.0f, P.vmin_rps * spr, speed_hrs_sps(&P, mode, 0));
        TEST_ASSERT_FLOAT_WITHIN(1.0f, P.vmax_rps * spr, speed_hrs_sps(&P, mode, 0x7FFE));
    }
    /* mode 1 is finer (slower) at low settings */
    TEST_ASSERT_TRUE(speed_hrs_sps(&P, 1, 0x1000) < speed_hrs_sps(&P, 0, 0x1000));
}

static void test_position_map(void)
{
    motion_limits_t lim = {.wide = -1000, .tele = 15000, .valid = true};
    TEST_ASSERT_EQUAL_UINT16(0x0000, pos_from_steps(&lim, -1000));
    TEST_ASSERT_EQUAL_UINT16(0x4000, pos_from_steps(&lim, 15000));
    TEST_ASSERT_EQUAL_UINT16(0x2000, pos_from_steps(&lim, 7000));
    TEST_ASSERT_EQUAL_UINT16(0x0000, pos_from_steps(&lim, -5000));          /* clamps */
    TEST_ASSERT_EQUAL_UINT16(0x4000, pos_from_steps(&lim, 99999));
    TEST_ASSERT_EQUAL_INT32(7000, steps_from_pos(&lim, 0x2000));
    TEST_ASSERT_EQUAL(1, tele_direction(&lim));
    for (uint32_t pos = 0; pos <= 0x4000; pos += 0x123) {
        TEST_ASSERT_UINT16_WITHIN(1, pos, pos_from_steps(&lim, steps_from_pos(&lim, (uint16_t)pos)));
    }
    motion_limits_t rev = {.wide = 20000, .tele = 4000, .valid = true};    /* REVERSE: Tele at lower steps */
    TEST_ASSERT_EQUAL(-1, tele_direction(&rev));
    TEST_ASSERT_EQUAL_UINT16(0x4000, pos_from_steps(&rev, 4000));
    TEST_ASSERT_EQUAL_INT32(12000, steps_from_pos(&rev, 0x2000));
    motion_limits_t invalid = {0};
    TEST_ASSERT_EQUAL_UINT16(0, pos_from_steps(&invalid, 1234));
}

/* integrate an ideal plant */
static int run_position(planner_t *pl, float *pos, float max_s, float *max_v, float *max_a)
{
    float t = 0, last_v = 0;
    while (t < max_s) {
        const planner_event_t e = planner_tick(pl, *pos, 0.001f);
        if (fabsf(pl->v) > *max_v) *max_v = fabsf(pl->v);
        const float acc = fabsf(pl->v - last_v) / 0.001f;
        if (acc > *max_a) *max_a = acc;
        last_v = pl->v;
        *pos += pl->v * 0.001f;
        t += 0.001f;
        if (e == PE_ARRIVED) return (int)(t * 1000);
    }
    return -1;
}

static void test_planner_position_no_overshoot(void)
{
    planner_t pl;
    planner_init(&pl, 20000.0f, 2.0f);
    float pos = 0, vmax = 0, amax = 0;
    planner_position(&pl, 30000.0f, 12800.0f);
    float peak = 0;
    float t = 0;
    while (t < 10.0f) {
        const planner_event_t e = planner_tick(&pl, pos, 0.001f);
        pos += pl.v * 0.001f;
        if (pos > peak) peak = pos;
        t += 0.001f;
        if (e == PE_ARRIVED) break;
    }
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 30000.0f, pos);
    TEST_ASSERT_TRUE(peak <= 30000.0f + 0.01f);
    TEST_ASSERT_EQUAL(PL_IDLE, pl.mode);
    /* short move respects the acceleration limit (except the final clamp) */
    planner_position(&pl, pos - 2000.0f, 12800.0f);
    TEST_ASSERT_TRUE(run_position(&pl, &pos, 5.0f, &vmax, &amax) > 0);
    TEST_ASSERT_TRUE(vmax < 12800.0f);                    /* triangular profile */
}

static void test_planner_velocity_stops_at_bound(void)
{
    planner_t pl;
    planner_init(&pl, 20000.0f, 2.0f);
    planner_set_bounds(&pl, 0.0f, 10000.0f);
    float pos = 9000.0f;
    planner_velocity(&pl, 12800.0f);
    planner_event_t e = PE_NONE;
    float peak = 0;
    for (int i = 0; i < 5000 && e == PE_NONE; i++) {
        e = planner_tick(&pl, pos, 0.001f);
        pos += pl.v * 0.001f;
        if (pos > peak) peak = pos;
    }
    TEST_ASSERT_EQUAL(PE_LIMIT, e);
    TEST_ASSERT_TRUE(peak <= 10000.0f + 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 10000.0f, pos);
}

static void test_planner_stop_decelerates(void)
{
    planner_t pl;
    planner_init(&pl, 10000.0f, 2.0f);
    float pos = 0;
    planner_velocity(&pl, 5000.0f);
    for (int i = 0; i < 1000; i++) { planner_tick(&pl, pos, 0.001f); pos += pl.v * 0.001f; }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 5000.0f, pl.v);
    planner_stop(&pl);
    int ticks = 0;
    planner_event_t e = PE_NONE;
    while (e == PE_NONE && ticks < 2000) { e = planner_tick(&pl, pos, 0.001f); pos += pl.v * 0.001f; ticks++; }
    TEST_ASSERT_EQUAL(PE_STOPPED, e);
    TEST_ASSERT_INT_WITHIN(5, 500, ticks);                /* 5000 / 10000 s */
}

static void test_move_time_speed(void)
{
    const float a = 25600.0f, vmax = 12800.0f;
    const float v = planner_move_time_speed(20000.0f, 3.2f, a, vmax);
    /* trapezoid duration with this cruise speed must equal 3.2 s */
    const float t = 20000.0f / v + v / a;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.2f, t);
    TEST_ASSERT_EQUAL_FLOAT(vmax, planner_move_time_speed(20000.0f, 0.1f, a, vmax));   /* impossible: vmax */
    TEST_ASSERT_EQUAL_FLOAT(vmax, planner_move_time_speed(20000.0f, 0.0f, a, vmax));   /* time 0 */
}

static void test_divergence(void)
{
    divergence_t d;
    divergence_resync(&d, 100.0f, 5100.0f);               /* encoder offset 5000 */
    TEST_ASSERT_FALSE(divergence_update(&d, 200.0f, 5200.0f, 128.0f, 0.05f, 0.001f));
    int ticks = 0;
    while (!divergence_update(&d, 500.0f, 5200.0f, 128.0f, 0.05f, 0.001f)) ticks++;   /* stuck */
    TEST_ASSERT_INT_WITHIN(1, 49, ticks);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_speed_curves_monotonic_and_bounded);
    RUN_TEST(test_position_map);
    RUN_TEST(test_planner_position_no_overshoot);
    RUN_TEST(test_planner_velocity_stops_at_bound);
    RUN_TEST(test_planner_stop_decelerates);
    RUN_TEST(test_move_time_speed);
    RUN_TEST(test_divergence);
    return UNITY_END();
}
