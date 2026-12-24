/* motion_ctrl against a simulated lens with real hard stops and an encoder. */
#include <math.h>
#include <string.h>
#include <unity.h>

#include "motion_ctrl.h"
#include "../support/visca_harness.h"

typedef struct {
    float cmd;            /* step counter */
    float actual;         /* where the ring really is (stops clamp it) */
    float stop_lo, stop_hi;
    float enc_offset;     /* encoder zero differs from step zero */
    bool enc_ok, driver_fault;
    float block_at;       /* NAN or a position where the ring jams */
} plant_t;

static motion_params_t P;
static motion_ctrl_t MC;
static plant_t PL;
static uint32_t token;

static void plant_init(float start, float lo, float hi)
{
    memset(&PL, 0, sizeof PL);
    PL.cmd = PL.actual = start;
    PL.stop_lo = lo;
    PL.stop_hi = hi;
    PL.enc_offset = 777.0f;
    PL.enc_ok = true;
    PL.block_at = NAN;
}

void setUp(void)
{
    motion_params_defaults(&P);
    mc_init(&MC, &P);
    plant_init(5000, -8000, 30000);
    token = 0;
}
void tearDown(void) {}

static void request(visca_req_type_t type, visca_motion_kind_t kind, bool tele, uint16_t speed, uint16_t pos, uint32_t t10)
{
    const visca_motion_req_t r = {.type = type, .kind = kind, .token = ++token, .tele = tele,
                                  .speed = speed, .pos = pos, .time_10ms = t10};
    mc_request(&MC, &r, PL.cmd);
}

/* Run until a done event (returns seconds) or timeout (-1). */
static float run(float max_s, mc_outputs_t *last, bool *fault_seen)
{
    float t = 0;
    while (t < max_s) {
        const mc_inputs_t in = {.cmd_pos = PL.cmd, .enc_pos = PL.actual + PL.enc_offset,
                                .enc_ok = PL.enc_ok, .driver_fault = PL.driver_fault};
        mc_outputs_t out;
        mc_tick(&MC, &in, 0.001f, &out);
        if (out.set_cmd_pos) PL.cmd = out.new_cmd_pos;
        const float step = out.velocity * 0.001f;
        PL.cmd += step;
        float next = PL.actual + step;
        if (!isnan(PL.block_at) && ((step > 0 && next > PL.block_at && PL.actual <= PL.block_at) ||
                                    (step < 0 && next < PL.block_at && PL.actual >= PL.block_at))) {
            next = PL.block_at;
        }
        if (next < PL.stop_lo) next = PL.stop_lo;
        if (next > PL.stop_hi) next = PL.stop_hi;
        PL.actual = next;
        t += 0.001f;
        if (fault_seen && out.fault) *fault_seen = true;
        *last = out;
        if (out.done) return t;
    }
    return -1;
}

static float margin_steps(void) { return P.soft_margin_ring_deg * motion_steps_per_ring_deg(&P); }

static void home_ok(void)
{
    mc_outputs_t out;
    request(VREQ_START, VM_INIT, false, 0, 0, 0);
    const float t = run(60, &out, NULL);
    TEST_ASSERT_TRUE_MESSAGE(t > 0, "homing did not finish");
    TEST_ASSERT_TRUE(out.ok);
    TEST_ASSERT_TRUE(out.limits_changed);
}

static void test_homing_finds_both_stops_and_parks_at_wide(void)
{
    mc_outputs_t out;
    request(VREQ_START, VM_INIT, false, 0, 0, 0);
    const float t = run(60, &out, NULL);
    TEST_ASSERT_TRUE(t > 0);
    TEST_ASSERT_TRUE(out.ok);
    TEST_ASSERT_EQUAL_UINT32(token, out.token);
    TEST_ASSERT_TRUE(out.limits_changed);
    TEST_ASSERT_INT_WITHIN(3, (int)(-8000 + margin_steps()), out.limits.wide);
    TEST_ASSERT_INT_WITHIN(3, (int)(30000 - margin_steps()), out.limits.tele);
    TEST_ASSERT_FLOAT_WITHIN(3.0f, (float)out.limits.wide, PL.actual);     /* parked at Wide */
    TEST_ASSERT_EQUAL_UINT16(0, out.visca_pos);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, PL.actual, PL.cmd);                     /* counter resynced */
}

static void test_homing_with_reverse(void)
{
    mc_set_reverse(&MC, true);
    mc_outputs_t out;
    request(VREQ_START, VM_INIT, false, 0, 0, 0);
    TEST_ASSERT_TRUE(run(60, &out, NULL) > 0);
    TEST_ASSERT_TRUE(out.ok);
    TEST_ASSERT_INT_WITHIN(3, (int)(30000 - margin_steps()), out.limits.wide);   /* Wide at the high stop */
    TEST_ASSERT_TRUE(out.limits.tele < out.limits.wide);
}

static void test_homing_fails_without_stop(void)
{
    plant_init(0, -1e9f, 1e9f);
    mc_outputs_t out;
    request(VREQ_START, VM_INIT, false, 0, 0, 0);
    TEST_ASSERT_TRUE(run(60, &out, NULL) > 0);
    TEST_ASSERT_FALSE(out.ok);
    TEST_ASSERT_EQUAL_HEX16(FR7_ERR_WIDE_NOT_FOUND, out.err);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.velocity);
}

static void test_homing_fails_on_small_span(void)
{
    plant_init(500, 0, 1000);
    mc_outputs_t out;
    request(VREQ_START, VM_INIT, false, 0, 0, 0);
    TEST_ASSERT_TRUE(run(60, &out, NULL) > 0);
    TEST_ASSERT_FALSE(out.ok);
    TEST_ASSERT_EQUAL_HEX16(FR7_ERR_SPAN_TOO_SMALL, out.err);
}

static void test_homing_fails_without_encoder(void)
{
    PL.enc_ok = false;
    mc_outputs_t out;
    request(VREQ_START, VM_INIT, false, 0, 0, 0);
    TEST_ASSERT_TRUE(run(5, &out, NULL) > 0);
    TEST_ASSERT_FALSE(out.ok);
    TEST_ASSERT_EQUAL_HEX16(FR7_ERR_ENCODER, out.err);
}

static void test_stop_aborts_homing_quietly(void)
{
    mc_outputs_t out;
    request(VREQ_START, VM_INIT, false, 0, 0, 0);
    run(0.5f, &out, NULL);
    request(VREQ_STOP, VM_NONE, false, 0, 0, 0);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, run(2, &out, NULL));      /* no completion: VISCA side handled it */
    TEST_ASSERT_FALSE(out.moving);
    TEST_ASSERT_FALSE(MC.calibrating);
}

static void test_direct_arrives_and_reports_position(void)
{
    home_ok();
    mc_outputs_t out;
    request(VREQ_START, VM_DIRECT, false, 0, 0x2000, 0);
    TEST_ASSERT_TRUE(run(10, &out, NULL) > 0);
    TEST_ASSERT_TRUE(out.ok);
    TEST_ASSERT_UINT16_WITHIN(1, 0x2000, out.visca_pos);
    run(0.2f, &out, NULL);
    TEST_ASSERT_FALSE(out.moving);
    TEST_ASSERT_UINT16_WITHIN(1, 0x2000, out.visca_pos);
}

static void test_speed_zoom_stops_at_soft_limit(void)
{
    home_ok();
    mc_outputs_t out;
    request(VREQ_START, VM_MOVE, true, 7, 0, 0);
    TEST_ASSERT_TRUE(run(20, &out, NULL) > 0);                 /* reaching the end completes it */
    TEST_ASSERT_TRUE(out.ok);
    TEST_ASSERT_EQUAL_UINT16(0x4000, out.visca_pos);
    TEST_ASSERT_TRUE(PL.actual < 30000.0f);                    /* never touched the hard stop */
}

static void test_move_time_duration(void)
{
    home_ok();
    mc_outputs_t out;
    request(VREQ_START, VM_DIRECT_MT, false, 0, 0x3000, 320);  /* 3.2 s */
    const float t = run(10, &out, NULL);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 3.2f, t);
    TEST_ASSERT_UINT16_WITHIN(1, 0x3000, out.visca_pos);
}

static void test_jam_during_direct_is_rotation_error(void)
{
    home_ok();
    PL.block_at = 10000.0f;
    mc_outputs_t out;
    request(VREQ_START, VM_DIRECT, false, 0, 0x4000, 0);
    TEST_ASSERT_TRUE(run(10, &out, NULL) > 0);
    TEST_ASSERT_FALSE(out.ok);
    TEST_ASSERT_EQUAL_HEX16(FR7_ERR_DIVERGENCE, out.err);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 10000.0f, PL.cmd);          /* counter resynced to reality */
}

static void test_driver_fault_halts(void)
{
    home_ok();
    mc_outputs_t out;
    bool fault = false;
    request(VREQ_START, VM_DIRECT, false, 0, 0x4000, 0);
    run(0.3f, &out, NULL);
    PL.driver_fault = true;
    TEST_ASSERT_TRUE(run(1, &out, &fault) > 0);
    TEST_ASSERT_FALSE(out.ok);
    TEST_ASSERT_EQUAL_HEX16(FR7_ERR_DRIVER_FAULT, out.err);
    TEST_ASSERT_TRUE(out.fault);
    TEST_ASSERT_EQUAL_UINT8(VISCA_U_SYSTEM, out.fault_u);
}

/* TMC2209 absent: INITIALIZE must still finish, as failed, with the UART error. */
static void test_init_without_driver_fails_instead_of_hanging(void)
{
    h_init();
    h_xfer("81 01 04 19 01 FF", "90 41 FF");

    mc_outputs_t out;
    TEST_ASSERT_TRUE(mc_reject(h_last_req(), FR7_ERR_DRIVER_UART, &out));
    visca_motion_done(&V, out.token, out.ok, out.err);
    TEST_ASSERT_TRUE(out.fault);
    visca_set_fault(&V, out.fault_u, out.fault_err);
    h_expect("90 51 FF");

    h_xfer("81 09 7E 04 4A FF", "90 50 11 00 01 FF");
    h_xfer("81 09 7E 04 4C FF", "90 50 00 03 00 02 FF");

    const visca_motion_req_t stop = {.type = VREQ_STOP, .token = 9};
    TEST_ASSERT_FALSE(mc_reject(&stop, FR7_ERR_DRIVER_UART, &out));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_homing_finds_both_stops_and_parks_at_wide);
    RUN_TEST(test_homing_with_reverse);
    RUN_TEST(test_homing_fails_without_stop);
    RUN_TEST(test_homing_fails_on_small_span);
    RUN_TEST(test_homing_fails_without_encoder);
    RUN_TEST(test_stop_aborts_homing_quietly);
    RUN_TEST(test_direct_arrives_and_reports_position);
    RUN_TEST(test_speed_zoom_stops_at_soft_limit);
    RUN_TEST(test_move_time_duration);
    RUN_TEST(test_jam_during_direct_is_rotation_error);
    RUN_TEST(test_driver_fault_halts);
    RUN_TEST(test_init_without_driver_fails_instead_of_hanging);
    return UNITY_END();
}
