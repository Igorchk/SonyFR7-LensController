#include <string.h>
#include <unity.h>

#include "fram_store.h"

/* RAM-backed fake FRAM with fault injection. */
static uint8_t mem[256];
static bool fail_io;
static int tear_after;      /* >=0: next write stores only this many bytes */

static bool fake_read(void *u, uint16_t addr, uint8_t *buf, size_t len)
{
    (void)u;
    if (fail_io || addr + len > sizeof mem) return false;
    memcpy(buf, &mem[addr], len);
    return true;
}

static bool fake_write(void *u, uint16_t addr, const uint8_t *buf, size_t len)
{
    (void)u;
    if (fail_io || addr + len > sizeof mem) return false;
    if (tear_after >= 0) {
        memcpy(&mem[addr], buf, (size_t)tear_after);
        tear_after = -1;
        return true;            /* power died mid-write; the bus said OK */
    }
    memcpy(&mem[addr], buf, len);
    return true;
}

static const fram_io_t IO = {.read = fake_read, .write = fake_write, .user = NULL};
static fram_store_t st;

void setUp(void)
{
    memset(mem, 0xFF, sizeof mem);
    fail_io = false;
    tear_after = -1;
}
void tearDown(void) {}

static fram_payload_t sample(uint8_t mode)
{
    fram_payload_t p;
    fram_payload_defaults(&p);
    p.mode = mode;
    p.reverse = 2;
    p.indication = 3;
    p.adjustment = 0x0042;
    p.limits_valid = true;
    p.motor_dir_inverted = true;
    p.wide_count = -1234;
    p.tele_count = 98765;
    return p;
}

static void test_crc32_reference_vector(void)
{
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, fram_crc32((const uint8_t *)"123456789", 9));
}

static void test_blank_device_gives_defaults(void)
{
    fram_payload_t p;
    TEST_ASSERT_EQUAL(FRAM_BLANK, fram_store_load(&st, &IO, &p));
    TEST_ASSERT_EQUAL_UINT8(0, p.mode);
    TEST_ASSERT_EQUAL_UINT8(3, p.reverse);
    TEST_ASSERT_EQUAL_UINT8(2, p.indication);
    TEST_ASSERT_FALSE(p.limits_valid);
}

static void test_save_then_load_roundtrip(void)
{
    fram_payload_t p, q;
    fram_store_load(&st, &IO, &p);
    const fram_payload_t s = sample(1);
    TEST_ASSERT_TRUE(fram_store_save(&st, &s));
    TEST_ASSERT_EQUAL(FRAM_LOADED, fram_store_load(&st, &IO, &q));
    TEST_ASSERT_EQUAL_UINT8(1, q.mode);
    TEST_ASSERT_EQUAL_UINT8(2, q.reverse);
    TEST_ASSERT_EQUAL_UINT8(3, q.indication);
    TEST_ASSERT_EQUAL_HEX16(0x0042, q.adjustment);
    TEST_ASSERT_TRUE(q.limits_valid);
    TEST_ASSERT_TRUE(q.motor_dir_inverted);
    TEST_ASSERT_EQUAL_INT32(-1234, q.wide_count);
    TEST_ASSERT_EQUAL_INT32(98765, q.tele_count);
}

static void test_saves_alternate_slots_and_newest_wins(void)
{
    fram_payload_t p;
    fram_store_load(&st, &IO, &p);
    fram_payload_t a = sample(0), b = sample(1);
    TEST_ASSERT_TRUE(fram_store_save(&st, &a));
    TEST_ASSERT_EQUAL_UINT8(0, st.active);
    TEST_ASSERT_TRUE(fram_store_save(&st, &b));
    TEST_ASSERT_EQUAL_UINT8(1, st.active);
    TEST_ASSERT_EQUAL(FRAM_LOADED, fram_store_load(&st, &IO, &p));
    TEST_ASSERT_EQUAL_UINT8(1, p.mode);
    TEST_ASSERT_EQUAL_UINT32(2, st.seq);
}

static void test_torn_write_keeps_previous_record(void)
{
    fram_payload_t p;
    fram_store_load(&st, &IO, &p);
    fram_payload_t a = sample(1), b = sample(0);
    TEST_ASSERT_TRUE(fram_store_save(&st, &a));
    tear_after = 10;
    TEST_ASSERT_FALSE(fram_store_save(&st, &b));      /* read-back verify catches it */
    TEST_ASSERT_EQUAL(FRAM_LOADED, fram_store_load(&st, &IO, &p));
    TEST_ASSERT_EQUAL_UINT8(1, p.mode);
}

static void test_both_slots_corrupt(void)
{
    memset(mem, 0x5A, sizeof mem);
    fram_payload_t p;
    TEST_ASSERT_EQUAL(FRAM_CORRUPT, fram_store_load(&st, &IO, &p));
    TEST_ASSERT_EQUAL_UINT8(3, p.reverse);
}

static void test_io_error_disables_persistence(void)
{
    fail_io = true;
    fram_payload_t p;
    TEST_ASSERT_EQUAL(FRAM_IO_ERROR, fram_store_load(&st, &IO, &p));
    fail_io = false;
    const fram_payload_t s = sample(1);
    TEST_ASSERT_FALSE(fram_store_save(&st, &s));
}

static void test_valid_crc_but_out_of_range_rejected(void)
{
    fram_payload_t p = sample(1);
    uint8_t img[FRAM_RECORD_SIZE];
    p.reverse = 7;                                  /* impossible value */
    fram_encode(&p, 5, img);
    uint32_t seq;
    TEST_ASSERT_FALSE(fram_decode(img, &p, &seq));
}

static void test_sequence_wraparound(void)
{
    uint8_t img[FRAM_RECORD_SIZE];
    fram_payload_t a = sample(0), b = sample(1), p;
    fram_encode(&a, 0xFFFFFFFFu, img);
    memcpy(&mem[FRAM_SLOT_A], img, sizeof img);
    fram_encode(&b, 0x00000000u, img);              /* newer after wrap */
    memcpy(&mem[FRAM_SLOT_B], img, sizeof img);
    TEST_ASSERT_EQUAL(FRAM_LOADED, fram_store_load(&st, &IO, &p));
    TEST_ASSERT_EQUAL_UINT8(1, p.mode);
    TEST_ASSERT_EQUAL_UINT8(1, st.active);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_crc32_reference_vector);
    RUN_TEST(test_blank_device_gives_defaults);
    RUN_TEST(test_save_then_load_roundtrip);
    RUN_TEST(test_saves_alternate_slots_and_newest_wins);
    RUN_TEST(test_torn_write_keeps_previous_record);
    RUN_TEST(test_both_slots_corrupt);
    RUN_TEST(test_io_error_disables_persistence);
    RUN_TEST(test_valid_crc_but_out_of_range_rejected);
    RUN_TEST(test_sequence_wraparound);
    return UNITY_END();
}
