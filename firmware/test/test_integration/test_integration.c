/* visca_core + motion_sim end to end, with simulated time (DG section 7 flows). */
#include "../support/visca_harness.h"
#include "motion_sim.h"

static motion_sim_t M;

static void sim_motion(void *user, const visca_motion_req_t *r)
{
    h_motion(user, r);
    motion_sim_request(&M, r);
}

void setUp(void)
{
    memset(&H, 0, sizeof H);
    visca_config_t cfg;
    visca_settings_t s;
    visca_default_config(&cfg);
    visca_default_settings(&s);
    const visca_hooks_t hooks = {.tx = h_tx, .motion = sim_motion, .settings_changed = h_settings};
    visca_init(&V, &cfg, &s, &hooks);
    motion_sim_init(&M, 1.0f, 0x2345);
}
void tearDown(void) {}

/* Advance simulated time in 1 ms steps; returns seconds until `stop` packet count is reached. */
static float run_until_replies(int count, float max_s)
{
    float t = 0;
    while (t < max_s && H.npkts < count) {
        motion_sim_event_t ev;
        if (motion_sim_step(&M, 0.001f, &ev)) {
            visca_motion_position(&V, motion_sim_position(&M), motion_sim_moving(&M));
            visca_motion_done(&V, ev.token, ev.ok, ev.err);
        }
        visca_motion_position(&V, motion_sim_position(&M), motion_sim_moving(&M));
        t += 0.001f;
    }
    return t;
}

static void run_for(float s)
{
    run_until_replies(1000, s);
}

static void test_case1_startup_init_then_camera_direct(void)
{
    visca_boot(&V);
    h_expect("90 38 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 00 00 00 FF");
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    const float t = run_until_replies(1, 10.0f);
    h_expect("90 51 FF");
    TEST_ASSERT_TRUE(t > 1.0f);                                  /* it really travelled */
    h_xfer("81 09 7E 04 4A FF", "90 50 03 00 00 FF");
    h_xfer("81 09 04 47 FF", "90 50 00 00 00 00 FF");            /* parked at Wide */
    h_xfer("81 01 04 47 02 00 00 00 FF", "90 41 FF");            /* camera's initial position */
    run_until_replies(1, 5.0f);
    h_expect("90 51 FF");
    h_xfer("81 09 04 47 FF", "90 50 02 00 00 00 FF");
}

static void test_move_time_arrives_on_time(void)
{
    h_make_ready();
    motion_sim_init(&M, 1.0f, 0);
    h_xfer("81 01 7E 04 49 00 00 00 01 04 00 03 00 00 00 FF", "90 41 FF");   /* 3.2 s to 3000h */
    const float t = run_until_replies(1, 10.0f);
    h_expect("90 51 FF");
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.2f, t);
}

static void test_overtake_ordering_with_real_motion(void)
{
    h_make_ready();
    motion_sim_init(&M, 1.0f, 0);
    h_xfer("81 01 04 47 04 00 00 00 FF", "90 41 FF");
    run_for(0.2f);
    h_xfer("81 01 04 47 01 00 00 00 FF", "90 42 FF | 90 51 FF");
    run_until_replies(1, 5.0f);
    h_expect("90 52 FF");
    h_xfer("81 09 04 47 FF", "90 50 01 00 00 00 FF");
}

static void test_speed_zoom_to_end_then_stop(void)
{
    h_make_ready();
    motion_sim_init(&M, 1.0f, 0x3F00);
    h_xfer("81 01 04 07 27 FF", "90 41 FF | 90 51 FF");
    run_for(0.5f);
    h_expect("");
    h_xfer("81 09 7E 04 4A FF", "90 50 03 00 00 FF");            /* end reached: s=0 */
    h_xfer("81 09 04 47 FF", "90 50 04 00 00 00 FF");
}

static void test_cancel_stops_motion(void)
{
    h_make_ready();
    motion_sim_init(&M, 1.0f, 0);
    h_xfer("81 01 04 47 04 00 00 00 FF", "90 41 FF");
    run_for(0.25f);
    h_xfer("81 21 FF", "90 61 04 FF");
    const uint16_t at_cancel = motion_sim_position(&M);
    run_for(0.5f);
    h_expect("");
    TEST_ASSERT_EQUAL_UINT16(at_cancel, motion_sim_position(&M));
    TEST_ASSERT_TRUE(at_cancel > 0x0800 && at_cancel < 0x4000);
}

static void test_failed_init_reports_q1(void)
{
    M.fail_init = true;
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    run_until_replies(1, 10.0f);
    h_expect("90 51 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 11 00 00 FF");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_case1_startup_init_then_camera_direct);
    RUN_TEST(test_move_time_arrives_on_time);
    RUN_TEST(test_overtake_ordering_with_real_motion);
    RUN_TEST(test_speed_zoom_to_end_then_stop);
    RUN_TEST(test_cancel_stops_motion);
    RUN_TEST(test_failed_init_reports_q1);
    return UNITY_END();
}
