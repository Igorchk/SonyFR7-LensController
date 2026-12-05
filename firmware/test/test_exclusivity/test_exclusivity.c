/* DG 4.7 command exclusivity: every (incoming, running) cell, driven through the
 * real packet path. The expected table is an independent transcription of the DG
 * figure (references/visca-protocol-spec.md section 4), not the table in the code. */
#include "../support/visca_harness.h"

void setUp(void) { h_init(); }
void tearDown(void) {}

typedef struct {
    const char *name;
    const char *pkt;
    visca_motion_kind_t kind;
} cmd_t;

static const cmd_t CMDS[] = {
    {"INIT",       "81 01 04 19 01 FF", VM_INIT},
    {"MOVE",       "81 01 04 07 21 FF", VM_MOVE},
    {"MOVE_STD",   "81 01 04 07 02 FF", VM_MOVE},
    {"MOVE_HRS",   "81 01 7E 04 17 02 00 08 00 00 FF", VM_MOVE_HRS},
    {"DIRECT",     "81 01 04 47 03 00 00 00 FF", VM_DIRECT},
    {"DIRECT_HRS", "81 01 7E 04 48 00 08 00 00 03 00 00 00 FF", VM_DIRECT_HRS},
    {"DIRECT_MT",  "81 01 7E 04 49 00 00 00 01 00 00 03 00 00 00 FF", VM_DIRECT_MT},
};
#define NCMDS (sizeof CMDS / sizeof CMDS[0])

/* Y = executable, N = 41. Rows incoming, columns running:
 *                          idle INIT MOVE M_HRS DIR  D_HRS D_MT */
static const char *EXPECT[VM_KIND_COUNT] = {
    [VM_INIT]       = "YNNNNNN",
    [VM_MOVE]       = "YNYYNNN",
    [VM_MOVE_HRS]   = "YNYYNNN",
    [VM_DIRECT]     = "YNYYYYN",
    [VM_DIRECT_HRS] = "YNYYYYN",
    [VM_DIRECT_MT]  = "YNYYNNN",
};

/* Put the core into "running = kind" through real packets. */
static void start_running(visca_motion_kind_t kind)
{
    h_init();
    if (kind != VM_INIT) {
        h_make_ready();
    }
    if (kind == VM_NONE) {
        return;
    }
    for (size_t i = 0; i < NCMDS; i++) {
        if (CMDS[i].kind == kind) {
            h_xfer(CMDS[i].pkt, kind == VM_INIT || visca_kind_is_direct(kind) ? "90 41 FF" : "90 41 FF | 90 51 FF");
            TEST_ASSERT_EQUAL(kind, V.running);
            return;
        }
    }
    TEST_FAIL_MESSAGE("no command for kind");
}

static void test_matrix_all_cells(void)
{
    int cells = 0;
    for (int running = VM_NONE; running < VM_KIND_COUNT; running++) {
        for (size_t i = 0; i < NCMDS; i++) {
            start_running((visca_motion_kind_t)running);
            h_clear();
            h_send(CMDS[i].pkt);
            const bool want = EXPECT[CMDS[i].kind][running] == 'Y';
            char msg[96];
            snprintf(msg, sizeof msg, "incoming %s while running kind %d", CMDS[i].name, running);
            TEST_ASSERT_TRUE_MESSAGE(H.npkts >= 1, msg);
            /* replies look like "90 4z FF" (ACK) or "90 6z 41 FF" (not executable) */
            const bool acked = H.pkts[0][3] == '4';
            const bool refused = H.pkts[0][3] == '6' && strcmp(H.pkts[0] + 5, " 41 FF") == 0;
            TEST_ASSERT_TRUE_MESSAGE(acked || refused, msg);
            TEST_ASSERT_EQUAL_MESSAGE(want, acked, msg);
            cells++;
        }
    }
    TEST_ASSERT_EQUAL(7 * (int)NCMDS, cells);
}

static void test_settings_executable_in_every_state(void)
{
    for (int running = VM_NONE; running < VM_KIND_COUNT; running++) {
        start_running((visca_motion_kind_t)running);
        /* INIT / DIRECT* hold socket 1, so the setting takes socket 2 */
        h_xfer("81 01 7E 04 59 00 FF", V.sockets.busy[1] ? "90 42 FF | 90 52 FF" : "90 41 FF | 90 51 FF");
    }
}

/* With one socket held (INIT/DIRECT*), the next command uses socket 2; otherwise 1. */
static void test_refusal_uses_the_socket_it_would_take(void)
{
    start_running(VM_DIRECT);
    h_xfer("81 01 7E 04 17 02 00 08 00 00 FF", "90 62 41 FF");
    start_running(VM_MOVE);
    h_xfer("81 01 04 19 01 FF", "90 61 41 FF");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_matrix_all_cells);
    RUN_TEST(test_settings_executable_in_every_state);
    RUN_TEST(test_refusal_uses_the_socket_it_would_take);
    return UNITY_END();
}
