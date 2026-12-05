#include <unity.h>

#include "tmc2209.h"

void setUp(void) {}
void tearDown(void) {}

static void test_crc_known_vectors(void)
{
    const uint8_t ioin[] = {0x05, 0x00, 0x06};
    TEST_ASSERT_EQUAL_HEX8(0x6F, tmc_crc8(ioin, 3));         /* widely published IOIN read */
    const uint8_t ifcnt[] = {0x05, 0x00, 0x02};
    TEST_ASSERT_EQUAL_HEX8(0x8F, tmc_crc8(ifcnt, 3));
}

static void test_write_datagram(void)
{
    uint8_t d[TMC_WRITE_LEN];
    tmc_build_write(0, TMC_REG_GCONF, 0x000001C0u, d);
    const uint8_t want[] = {0x05, 0x00, 0x80, 0x00, 0x00, 0x01, 0xC0, 0xF6};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, d, 8);
}

static void test_read_request_and_reply(void)
{
    uint8_t q[TMC_READ_REQ_LEN];
    tmc_build_read(0, TMC_REG_DRV_STATUS, q);
    const uint8_t want_q[] = {0x05, 0x00, 0x6F, 0x84};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want_q, q, 4);

    const uint8_t reply[] = {0x05, 0xFF, 0x6F, 0xC0, 0x0C, 0x00, 0x00, 0x1D};
    uint32_t v = 0;
    TEST_ASSERT_TRUE(tmc_parse_reply(reply, TMC_REG_DRV_STATUS, &v));
    TEST_ASSERT_EQUAL_HEX32(0xC00C0000u, v);

    uint8_t bad[8];
    for (int i = 0; i < 8; i++) bad[i] = reply[i];
    bad[7] ^= 1;
    TEST_ASSERT_FALSE(tmc_parse_reply(bad, TMC_REG_DRV_STATUS, &v));     /* CRC */
    TEST_ASSERT_FALSE(tmc_parse_reply(reply, TMC_REG_GCONF, &v));        /* wrong register */
}

static void test_mres(void)
{
    TEST_ASSERT_EQUAL(0, tmc_mres_from_microsteps(256));
    TEST_ASSERT_EQUAL(2, tmc_mres_from_microsteps(64));
    TEST_ASSERT_EQUAL(4, tmc_mres_from_microsteps(16));
    TEST_ASSERT_EQUAL(8, tmc_mres_from_microsteps(1));
    TEST_ASSERT_EQUAL(-1, tmc_mres_from_microsteps(48));
}

static void test_current_scaling(void)
{
    /* 110 mOhm: vsense=1 full scale ~ 979 mA, vsense=0 ~ 1768 mA */
    tmc_current_t c = tmc_current_from_ma(400, 110);
    TEST_ASSERT_TRUE(c.vsense);
    TEST_ASSERT_UINT16_WITHIN(25, 400, c.actual_ma);
    c = tmc_current_from_ma(1200, 110);
    TEST_ASSERT_FALSE(c.vsense);
    TEST_ASSERT_UINT16_WITHIN(40, 1200, c.actual_ma);
    c = tmc_current_from_ma(5000, 110);                            /* clamps */
    TEST_ASSERT_EQUAL_UINT8(31, c.cs);
    c = tmc_current_from_ma(1, 110);
    TEST_ASSERT_EQUAL_UINT8(0, c.cs);
}

static void test_register_values(void)
{
    TEST_ASSERT_EQUAL_HEX32(0x1C0u, tmc_gconf_value(false));
    TEST_ASSERT_EQUAL_HEX32(0x1C8u, tmc_gconf_value(true));
    TEST_ASSERT_EQUAL_HEX32(0x12020053u, tmc_chopconf_value(64, true));   /* MRES=2, vsense */
    TEST_ASSERT_EQUAL_HEX32(0x14000053u, tmc_chopconf_value(16, false));
    TEST_ASSERT_EQUAL_HEX32(0x00061003u, tmc_ihold_irun_value(3, 16, 6));
}

static void test_drv_status_faults(void)
{
    tmc_drv_status_t s = tmc_decode_drv_status(0x80000000u);
    TEST_ASSERT_TRUE(s.stst);
    TEST_ASSERT_FALSE(tmc_drv_status_fault(&s));
    s = tmc_decode_drv_status(0x00000002u);
    TEST_ASSERT_TRUE(tmc_drv_status_fault(&s));                     /* overtemperature */
    s = tmc_decode_drv_status(0x00000004u);
    TEST_ASSERT_TRUE(tmc_drv_status_fault(&s));                     /* short to GND A */
    s = tmc_decode_drv_status(0x00000001u);
    TEST_ASSERT_FALSE(tmc_drv_status_fault(&s));                    /* pre-warning only */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_crc_known_vectors);
    RUN_TEST(test_write_datagram);
    RUN_TEST(test_read_request_and_reply);
    RUN_TEST(test_mres);
    RUN_TEST(test_current_scaling);
    RUN_TEST(test_register_values);
    RUN_TEST(test_drv_status_faults);
    return UNITY_END();
}
