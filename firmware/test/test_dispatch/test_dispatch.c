/* Every packet, reply and error code from references/visca-protocol-spec.md. */
#include "../support/visca_harness.h"

void setUp(void) { h_init(); }
void tearDown(void) {}

/* ------------------------------------------------------------ interface */

static void test_network_change_on_boot(void)
{
    visca_boot(&V);
    h_expect("90 38 FF");
}

static void test_address_set_passes_next_address(void)
{
    h_xfer("88 30 01 FF", "88 30 02 FF");
}

static void test_if_clear_addressed_and_broadcast(void)
{
    h_xfer("81 01 00 01 FF", "90 50 FF");
    h_xfer("88 01 00 01 FF", "88 01 00 01 FF");
}

static void test_version_inquiry(void)
{
    h_xfer("81 09 00 02 FF", "90 50 00 00 00 01 00 01 02 FF");
}

static void test_foreign_header_ignored(void)
{
    h_xfer("82 09 04 47 FF", "");
    h_xfer("88 09 04 47 FF", "");
    TEST_ASSERT_EQUAL_UINT32(2, V.counters.ignored);
}

static void test_overlong_packet_length_error(void)
{
    h_xfer("81 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 FF", "90 60 01 FF");
}

static void test_two_packets_in_one_buffer(void)
{
    h_xfer("81 09 04 47 FF 81 09 7E 04 4C FF", "90 50 00 00 00 00 FF | 90 50 00 00 00 00 FF");
}

/* ------------------------------------------------------------- inquiries */

static void test_boot_inquiries(void)
{
    h_xfer("81 09 7E 04 4A FF", "90 50 00 00 00 FF");      /* q=0 uninitialized */
    h_xfer("81 09 04 47 FF", "90 50 00 00 00 00 FF");      /* 0000h */
    h_xfer("81 09 7E 04 4C FF", "90 50 00 00 00 00 FF");   /* error code 0 */
    h_xfer("81 09 7E 04 59 FF", "90 50 00 FF");            /* mode 0 */
    h_xfer("81 09 7E 04 5A FF", "90 50 03 FF");            /* reverse Off */
    h_xfer("81 09 7E 04 51 FF", "90 50 02 FF");            /* indication On */
    h_xfer("81 09 7E 04 4D FF", "90 50 00 00 00 00 FF");   /* adjustment */
}

static void test_position_hidden_until_initialized(void)
{
    visca_motion_position(&V, 0x1234, false);
    h_xfer("81 09 04 47 FF", "90 50 00 00 00 00 FF");
    h_make_ready();
    visca_motion_position(&V, 0x0C38, false);
    h_xfer("81 09 04 47 FF", "90 50 00 0C 03 08 FF");
}

static void test_status_moving_bit_follows_motion_layer(void)
{
    h_make_ready();
    visca_motion_position(&V, 0x100, true);
    h_xfer("81 09 7E 04 4A FF", "90 50 03 01 00 FF");
    visca_motion_position(&V, 0x100, false);
    h_xfer("81 09 7E 04 4A FF", "90 50 03 00 00 FF");
}

/* ---------------------------------------------------------------- syntax */

static void test_syntax_errors(void)
{
    h_make_ready();
    H.nreqs = 0;
    h_xfer("81 01 04 99 FF", "90 60 02 FF");                         /* unknown command */
    h_xfer("81 01 04 47 01 10 00 00 FF", "90 60 02 FF");             /* non-nibble */
    h_xfer("81 01 04 47 04 00 00 01 FF", "90 60 02 FF");             /* 4001h > Tele */
    h_xfer("81 01 04 47 01 00 00 FF", "90 60 02 FF");                /* 3 nibbles */
    h_xfer("81 01 04 07 28 FF", "90 60 02 FF");                      /* variable p=8 */
    h_xfer("81 01 04 07 04 FF", "90 60 02 FF");                      /* bad zoom byte */
    h_xfer("81 01 7E 04 17 02 07 0F 0F 0F FF", "90 60 02 FF");       /* HRS 7FFFh */
    h_xfer("81 01 7E 04 17 04 00 00 00 01 FF", "90 60 02 FF");       /* HRS bad direction */
    h_xfer("81 01 7E 04 17 00 00 00 00 01 FF", "90 60 02 FF");       /* HRS stop with speed */
    h_xfer("81 01 7E 04 48 07 0F 0F 0F 00 00 00 00 FF", "90 60 02 FF"); /* DIRECT HRS speed 7FFF */
    h_xfer("81 01 7E 04 48 00 00 00 01 04 00 00 01 FF", "90 60 02 FF"); /* DIRECT HRS pos 4001 */
    h_xfer("81 01 7E 04 49 00 00 00 01 04 00 04 00 00 01 FF", "90 60 02 FF"); /* MOVE TIME pos 4001 */
    h_xfer("81 01 7E 04 49 00 00 01 04 00 03 00 00 00 FF", "90 60 02 FF");  /* MOVE TIME short */
    h_xfer("81 09 7E 04 99 FF", "90 60 02 FF");                      /* unknown inquiry */
    h_xfer("81 09 04 FF", "90 60 02 FF");                            /* truncated inquiry */
    TEST_ASSERT_EQUAL(0, H.nreqs);
}

/* ---------------------------------------------------------- before init */

static void test_motion_refused_before_init(void)
{
    h_xfer("81 01 04 47 02 00 00 00 FF", "90 61 41 FF");
    h_xfer("81 01 04 07 25 FF", "90 61 41 FF");
    h_xfer("81 01 04 07 02 FF", "90 61 41 FF");
    h_xfer("81 01 7E 04 17 02 01 0F 0F 0F FF", "90 61 41 FF");
    h_xfer("81 01 7E 04 48 04 00 00 00 01 00 00 00 FF", "90 61 41 FF");
    h_xfer("81 01 7E 04 49 00 00 00 01 04 00 03 00 00 00 FF", "90 61 41 FF");
    TEST_ASSERT_EQUAL(0, H.nreqs);
}

static void test_zoom_stop_always_acknowledged(void)
{
    h_xfer("81 01 04 07 00 FF", "90 41 FF | 90 51 FF");           /* DG 5.4: Stop before INIT */
    h_xfer("81 01 7E 04 17 00 00 00 00 00 FF", "90 41 FF | 90 51 FF");
}

/* ------------------------------------------------------------ initialize */

static void test_initialize_success(void)
{
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    TEST_ASSERT_EQUAL(VREQ_START, h_last_req()->type);
    TEST_ASSERT_EQUAL(VM_INIT, h_last_req()->kind);
    h_xfer("81 09 7E 04 4A FF", "90 50 02 00 00 FF");
    visca_motion_position(&V, 0x2000, true);
    h_xfer("81 09 7E 04 4A FF", "90 50 02 01 00 FF");
    visca_motion_position(&V, 0x0000, false);
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("90 51 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 03 00 00 FF");
    h_xfer("81 09 04 47 FF", "90 50 00 00 00 00 FF");
    h_xfer("81 09 7E 04 4C FF", "90 50 00 00 00 00 FF");
}

static void test_initialize_failure_then_retry(void)
{
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    visca_motion_position(&V, 0x0321, false);
    visca_motion_done(&V, h_last_req()->token, false, FR7_ERR_TELE_NOT_FOUND);
    h_expect("90 51 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 11 00 00 FF");             /* p=1 q=1 */
    h_xfer("81 09 04 47 FF", "90 50 00 00 00 00 FF");             /* fixed 0000h after failure */
    h_xfer("81 09 7E 04 4C FF", "90 50 00 01 00 02 FF");          /* 0102h */
    h_xfer("81 01 04 47 02 00 00 00 FF", "90 61 41 FF");          /* no motion */
    h_xfer("81 01 04 19 01 FF", "90 41 FF");                      /* INIT always accepted */
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("90 51 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 03 00 00 FF");
}

static void test_initialize_during_initialize_refused(void)
{
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    h_xfer("81 01 04 19 01 FF", "90 62 41 FF");                   /* DG 7.5.1.1: socket 2 */
}

static void test_local_init_button_has_no_socket(void)
{
    TEST_ASSERT_TRUE(visca_local_initialize(&V));
    h_expect("");
    TEST_ASSERT_FALSE(visca_local_initialize(&V));
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("");                                                 /* no Completion: camera never asked */
    TEST_ASSERT_EQUAL_UINT8(VISCA_Q_INITIALIZED, V.q);
}

/* ------------------------------------------------------------ speed zoom */

static void test_speed_zoom_variants(void)
{
    h_make_ready();
    h_xfer("81 01 04 07 25 FF", "90 41 FF | 90 51 FF");
    TEST_ASSERT_EQUAL(VM_MOVE, h_last_req()->kind);
    TEST_ASSERT_TRUE(h_last_req()->tele);
    TEST_ASSERT_EQUAL_UINT16(5, h_last_req()->speed);
    h_xfer("81 01 04 07 03 FF", "90 41 FF | 90 51 FF");           /* standard wide = p3 */
    TEST_ASSERT_FALSE(h_last_req()->tele);
    TEST_ASSERT_EQUAL_UINT16(3, h_last_req()->speed);
    h_xfer("81 01 04 07 37 FF", "90 41 FF | 90 51 FF");
    TEST_ASSERT_EQUAL_UINT16(7, h_last_req()->speed);
    h_xfer("81 01 7E 04 17 02 01 0F 0F 0F FF", "90 41 FF | 90 51 FF");
    TEST_ASSERT_EQUAL(VM_MOVE_HRS, h_last_req()->kind);
    TEST_ASSERT_EQUAL_UINT16(0x1FFF, h_last_req()->speed);
    h_xfer("81 01 7E 04 17 00 00 00 00 00 FF", "90 41 FF | 90 51 FF");
    TEST_ASSERT_EQUAL(VREQ_STOP, h_last_req()->type);
    TEST_ASSERT_EQUAL(VM_NONE, V.running);
}

static void test_speed_zoom_reaching_end_has_no_completion(void)
{
    h_make_ready();
    h_xfer("81 01 04 07 27 FF", "90 41 FF | 90 51 FF");
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("");
    TEST_ASSERT_EQUAL(VM_NONE, V.running);
}

/* ---------------------------------------------------------------- direct */

static void test_direct_holds_socket_until_arrival(void)
{
    h_make_ready();
    h_xfer("81 01 04 47 02 00 00 00 FF", "90 41 FF");
    TEST_ASSERT_EQUAL(VM_DIRECT, h_last_req()->kind);
    TEST_ASSERT_EQUAL_UINT16(0x2000, h_last_req()->pos);
    TEST_ASSERT_TRUE(V.sockets.busy[1]);
    h_xfer("81 09 7E 04 4A FF", "90 50 03 00 00 FF");             /* inquiries still answered */
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("90 51 FF");
    TEST_ASSERT_FALSE(V.sockets.busy[1]);
}

static void test_direct_hrs_and_move_time_parameters(void)
{
    h_make_ready();
    h_xfer("81 01 7E 04 48 04 00 00 00 01 00 00 00 FF", "90 41 FF");
    TEST_ASSERT_EQUAL(VM_DIRECT_HRS, h_last_req()->kind);
    TEST_ASSERT_EQUAL_UINT16(0x4000, h_last_req()->speed);
    TEST_ASSERT_EQUAL_UINT16(0x1000, h_last_req()->pos);
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("90 51 FF");
    h_xfer("81 01 7E 04 49 00 00 00 01 04 00 03 00 00 00 FF", "90 41 FF");
    TEST_ASSERT_EQUAL(VM_DIRECT_MT, h_last_req()->kind);
    TEST_ASSERT_EQUAL_UINT32(0x140, h_last_req()->time_10ms);
    TEST_ASSERT_EQUAL_UINT16(0x3000, h_last_req()->pos);
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("90 51 FF");
}

static void test_direct_failure_raises_rotation_error(void)
{
    h_make_ready();
    h_xfer("81 01 04 47 04 00 00 00 FF", "90 41 FF");
    visca_motion_done(&V, h_last_req()->token, false, FR7_ERR_DIVERGENCE);
    h_expect("90 51 FF");                                         /* socket still closed */
    h_xfer("81 09 7E 04 4A FF", "90 50 13 00 02 FF");
    h_xfer("81 09 7E 04 4C FF", "90 50 00 02 00 02 FF");
    h_xfer("81 01 04 47 01 00 00 00 FF", "90 61 41 FF");          /* unsafe: refuse motion */
    h_xfer("81 01 04 19 01 FF", "90 41 FF");                      /* INIT still accepted */
}

/* -------------------------------------------------------------- overtake */

static void test_direct_overtakes_direct(void)
{
    h_make_ready();
    h_xfer("81 01 04 47 04 00 00 00 FF", "90 41 FF");
    const uint32_t first = h_last_req()->token;
    h_xfer("81 01 04 47 01 00 00 00 FF", "90 42 FF | 90 51 FF");  /* DG 7.5.2.1 */
    const uint32_t second = h_last_req()->token;
    visca_motion_done(&V, first, true, 0);                        /* stale */
    h_expect("");
    visca_motion_done(&V, second, true, 0);
    h_expect("90 52 FF");
    TEST_ASSERT_FALSE(V.sockets.busy[1] || V.sockets.busy[2]);
}

static void test_direct_hrs_overtakes_direct_then_socket_reuse(void)
{
    h_make_ready();
    h_xfer("81 01 04 47 04 00 00 00 FF", "90 41 FF");
    h_xfer("81 01 7E 04 48 01 00 00 00 01 00 00 00 FF", "90 42 FF | 90 51 FF");
    h_xfer("81 01 04 47 02 00 00 00 FF", "90 41 FF | 90 52 FF");  /* socket 1 free again */
}

static void test_direct_over_speed_zoom_uses_socket_1(void)
{
    h_make_ready();
    h_xfer("81 01 04 07 22 FF", "90 41 FF | 90 51 FF");
    h_xfer("81 01 04 47 00 08 00 00 FF", "90 41 FF");             /* DG 7.5.2.2 */
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("90 51 FF");
}

/* ---------------------------------------------------------------- cancel */

static void test_cancel_running_direct(void)
{
    h_make_ready();
    h_xfer("81 01 04 47 04 00 00 00 FF", "90 41 FF");
    const uint32_t tok = h_last_req()->token;
    h_xfer("81 21 FF", "90 61 04 FF");
    TEST_ASSERT_EQUAL(VREQ_STOP, h_last_req()->type);
    visca_motion_done(&V, tok, true, 0);
    h_expect("");                                                 /* no Completion after Cancel */
    h_xfer("81 01 04 47 01 00 00 00 FF", "90 41 FF");             /* socket 1 reusable */
}

static void test_cancel_idle_and_invalid_socket(void)
{
    h_xfer("81 21 FF", "90 61 05 FF");
    h_xfer("81 22 FF", "90 62 05 FF");
    h_xfer("81 23 FF", "90 60 05 FF");
}

static void test_cancel_initialize_marks_failed(void)
{
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    h_xfer("81 21 FF", "90 61 04 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 11 00 00 FF");
    h_xfer("81 09 7E 04 4C FF", "90 50 00 01 00 05 FF");
}

/* -------------------------------------------------------------- IF_Clear */

static void test_if_clear_stops_direct_without_completion(void)
{
    h_make_ready();
    h_xfer("81 01 04 47 04 00 00 00 FF", "90 41 FF");
    const uint32_t tok = h_last_req()->token;
    h_xfer("81 01 00 01 FF", "90 50 FF");
    TEST_ASSERT_EQUAL(VREQ_STOP, h_last_req()->type);
    visca_motion_done(&V, tok, true, 0);
    h_expect("");
    TEST_ASSERT_FALSE(V.sockets.busy[1]);
}

static void test_if_clear_broadcast_aborts_initialize(void)
{
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    h_xfer("88 01 00 01 FF", "88 01 00 01 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 11 00 00 FF");
}

static void test_if_clear_does_not_stop_speed_zoom(void)
{
    h_make_ready();
    h_xfer("81 01 04 07 23 FF", "90 41 FF | 90 51 FF");
    const int reqs = H.nreqs;
    h_xfer("81 01 00 01 FF", "90 50 FF");
    TEST_ASSERT_EQUAL(reqs, H.nreqs);                             /* DG 4.3.1 */
    TEST_ASSERT_EQUAL(VM_MOVE, V.running);
}

/* ------------------------------------------------------------- buffer full */

static void test_buffer_full_when_both_sockets_busy(void)
{
    h_make_ready();
    visca_socket_hold(&V.sockets, 1, VM_DIRECT);
    visca_socket_hold(&V.sockets, 2, VM_DIRECT);
    h_xfer("81 01 7E 04 59 00 FF", "90 60 03 FF");
    h_xfer("81 09 7E 04 4A FF", "90 50 03 00 00 FF");             /* inquiries unaffected */
}

/* --------------------------------------------------------------- settings */

static void test_operation_mode(void)
{
    h_xfer("81 01 7E 04 59 01 FF", "90 41 FF | 90 51 FF");
    TEST_ASSERT_EQUAL(1, H.settings_calls);
    TEST_ASSERT_EQUAL_UINT8(1, H.last_settings.mode);
    h_xfer("81 09 7E 04 59 FF", "90 50 01 FF");
    h_xfer("81 01 7E 04 59 05 FF", "90 60 02 FF");                /* unsupported mode */
    h_xfer("81 01 7E 04 59 10 FF", "90 60 02 FF");                /* not a nibble */
    H.settings_calls = 0;
    h_xfer("81 01 7E 04 59 01 FF", "90 41 FF | 90 51 FF");
    TEST_ASSERT_EQUAL(0, H.settings_calls);                       /* unchanged: no write */
}

static void test_reverse_change_uninitializes(void)
{
    h_make_ready();
    h_xfer("81 01 7E 04 5A 03 FF", "90 41 FF | 90 51 FF");        /* same value: keeps q=3 */
    TEST_ASSERT_EQUAL_UINT8(VISCA_Q_INITIALIZED, V.q);
    h_xfer("81 01 7E 04 5A 02 FF", "90 41 FF | 90 51 FF");
    TEST_ASSERT_EQUAL_UINT8(VISCA_Q_UNINITIALIZED, V.q);
    h_xfer("81 09 7E 04 5A FF", "90 50 02 FF");
    h_xfer("81 01 7E 04 5A 04 FF", "90 60 02 FF");
}

static void test_indication_and_adjustment(void)
{
    h_xfer("81 01 7E 04 51 03 FF", "90 41 FF | 90 51 FF");
    h_xfer("81 09 7E 04 51 FF", "90 50 03 FF");
    h_xfer("81 01 7E 04 51 00 FF", "90 60 02 FF");
    h_xfer("81 01 7E 04 4D 00 00 0F 0F FF", "90 41 FF | 90 51 FF");
    h_xfer("81 09 7E 04 4D FF", "90 50 00 00 0F 0F FF");
    h_xfer("81 01 7E 04 4D 00 01 00 00 FF", "90 60 02 FF");       /* above maker range */
}

/* ------------------------------------------------------------------ misc */

static void test_external_fault_keeps_answering(void)
{
    h_make_ready();
    visca_set_fault(&V, VISCA_U_SYSTEM, FR7_ERR_DRIVER_FAULT);
    h_xfer("81 09 7E 04 4A FF", "90 50 13 00 01 FF");
    h_xfer("81 09 7E 04 4C FF", "90 50 00 03 00 01 FF");
    h_xfer("81 01 04 07 22 FF", "90 61 41 FF");
    h_xfer("81 01 7E 04 59 00 FF", "90 41 FF | 90 51 FF");        /* settings still work */
}

static void test_baud_window(void)
{
    TEST_ASSERT_FALSE(visca_baud_ok(38399));
    TEST_ASSERT_TRUE(visca_baud_ok(38400));
    TEST_ASSERT_TRUE(visca_baud_ok(38784));
    TEST_ASSERT_TRUE(visca_baud_ok(39936));
    TEST_ASSERT_FALSE(visca_baud_ok(39937));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_network_change_on_boot);
    RUN_TEST(test_address_set_passes_next_address);
    RUN_TEST(test_if_clear_addressed_and_broadcast);
    RUN_TEST(test_version_inquiry);
    RUN_TEST(test_foreign_header_ignored);
    RUN_TEST(test_overlong_packet_length_error);
    RUN_TEST(test_two_packets_in_one_buffer);
    RUN_TEST(test_boot_inquiries);
    RUN_TEST(test_position_hidden_until_initialized);
    RUN_TEST(test_status_moving_bit_follows_motion_layer);
    RUN_TEST(test_syntax_errors);
    RUN_TEST(test_motion_refused_before_init);
    RUN_TEST(test_zoom_stop_always_acknowledged);
    RUN_TEST(test_initialize_success);
    RUN_TEST(test_initialize_failure_then_retry);
    RUN_TEST(test_initialize_during_initialize_refused);
    RUN_TEST(test_local_init_button_has_no_socket);
    RUN_TEST(test_speed_zoom_variants);
    RUN_TEST(test_speed_zoom_reaching_end_has_no_completion);
    RUN_TEST(test_direct_holds_socket_until_arrival);
    RUN_TEST(test_direct_hrs_and_move_time_parameters);
    RUN_TEST(test_direct_failure_raises_rotation_error);
    RUN_TEST(test_direct_overtakes_direct);
    RUN_TEST(test_direct_hrs_overtakes_direct_then_socket_reuse);
    RUN_TEST(test_direct_over_speed_zoom_uses_socket_1);
    RUN_TEST(test_cancel_running_direct);
    RUN_TEST(test_cancel_idle_and_invalid_socket);
    RUN_TEST(test_cancel_initialize_marks_failed);
    RUN_TEST(test_if_clear_stops_direct_without_completion);
    RUN_TEST(test_if_clear_broadcast_aborts_initialize);
    RUN_TEST(test_if_clear_does_not_stop_speed_zoom);
    RUN_TEST(test_buffer_full_when_both_sockets_busy);
    RUN_TEST(test_operation_mode);
    RUN_TEST(test_reverse_change_uninitializes);
    RUN_TEST(test_indication_and_adjustment);
    RUN_TEST(test_external_fault_keeps_answering);
    RUN_TEST(test_baud_window);
    return UNITY_END();
}
