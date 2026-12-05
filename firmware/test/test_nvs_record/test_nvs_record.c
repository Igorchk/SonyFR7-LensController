#include <string.h>
#include <unity.h>

#include "nvs_store.h"

void setUp(void) {}
void tearDown(void) {}

static nvs_payload_t sample(void)
{
    nvs_payload_t p;
    nvs_payload_defaults(&p);
    p.mode = 1;
    p.reverse = 2;
    p.indication = 3;
    p.adjustment = 0xBEEF;
    p.limits_valid = true;
    p.motor_dir_inverted = true;
    p.wide_count = -12345;
    p.tele_count = 987654;
    return p;
}

static void test_defaults(void)
{
    nvs_payload_t p;
    nvs_payload_defaults(&p);
    TEST_ASSERT_EQUAL_UINT8(0, p.mode);
    TEST_ASSERT_EQUAL_UINT8(3, p.reverse);
    TEST_ASSERT_EQUAL_UINT8(2, p.indication);
    TEST_ASSERT_FALSE(p.limits_valid);
}

static void test_roundtrip(void)
{
    const nvs_payload_t a = sample();
    uint8_t buf[NVS_RECORD_SIZE];
    nvs_record_encode(&a, buf);
    nvs_payload_t b;
    TEST_ASSERT_TRUE(nvs_record_decode(buf, sizeof buf, &b));
    TEST_ASSERT_EQUAL_UINT8(1, b.mode);
    TEST_ASSERT_EQUAL_UINT8(2, b.reverse);
    TEST_ASSERT_EQUAL_UINT8(3, b.indication);
    TEST_ASSERT_EQUAL_HEX16(0xBEEF, b.adjustment);
    TEST_ASSERT_TRUE(b.limits_valid);
    TEST_ASSERT_TRUE(b.motor_dir_inverted);
    TEST_ASSERT_EQUAL_INT32(-12345, b.wide_count);
    TEST_ASSERT_EQUAL_INT32(987654, b.tele_count);
}

static void test_layout_is_stable(void)
{
    const nvs_payload_t a = sample();
    uint8_t buf[NVS_RECORD_SIZE];
    nvs_record_encode(&a, buf);
    const uint8_t want[NVS_RECORD_SIZE] = {
        0x01, 0x01, 0x02, 0x03, 0xEF, 0xBE, 0x03, 0x00,
        0xC7, 0xCF, 0xFF, 0xFF,  0x06, 0x12, 0x0F, 0x00,  0, 0, 0, 0,
    };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, buf, NVS_RECORD_SIZE);
}

static void test_rejects_bad_records(void)
{
    nvs_payload_t a = sample(), out;
    uint8_t buf[NVS_RECORD_SIZE];
    nvs_record_encode(&a, buf);
    TEST_ASSERT_FALSE(nvs_record_decode(buf, NVS_RECORD_SIZE - 1, &out));       /* size */
    buf[0] = 2;
    TEST_ASSERT_FALSE(nvs_record_decode(buf, sizeof buf, &out));                /* version */
    nvs_record_encode(&a, buf);
    buf[2] = 7;
    TEST_ASSERT_FALSE(nvs_record_decode(buf, sizeof buf, &out));                /* reverse range */
    nvs_record_encode(&a, buf);
    buf[1] = 16;
    TEST_ASSERT_FALSE(nvs_record_decode(buf, sizeof buf, &out));                /* mode range */
    a.wide_count = a.tele_count = 5;
    nvs_record_encode(&a, buf);
    TEST_ASSERT_FALSE(nvs_record_decode(buf, sizeof buf, &out));                /* empty span */
}

static void test_invalid_limits_are_fine_when_not_valid(void)
{
    nvs_payload_t a, out;
    nvs_payload_defaults(&a);
    uint8_t buf[NVS_RECORD_SIZE];
    nvs_record_encode(&a, buf);
    TEST_ASSERT_TRUE(nvs_record_decode(buf, sizeof buf, &out));
    TEST_ASSERT_FALSE(out.limits_valid);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults);
    RUN_TEST(test_roundtrip);
    RUN_TEST(test_layout_is_stable);
    RUN_TEST(test_rejects_bad_records);
    RUN_TEST(test_invalid_limits_are_fine_when_not_valid);
    return UNITY_END();
}
