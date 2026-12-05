#include <string.h>
#include <unity.h>

#include "visca_frame.h"

static visca_framer_t F;

void setUp(void) { visca_framer_reset(&F); }
void tearDown(void) {}

static visca_frame_result_t feed_all(const uint8_t *b, size_t n)
{
    visca_frame_result_t r = VF_NONE;
    for (size_t i = 0; i < n; i++) {
        r = visca_framer_feed(&F, b[i]);
        if (r != VF_NONE && i != n - 1) {
            TEST_FAIL_MESSAGE("frame ended early");
        }
    }
    return r;
}

static void test_complete_frame(void)
{
    const uint8_t p[] = {0x81, 0x09, 0x04, 0x47, 0xFF};
    TEST_ASSERT_EQUAL(VF_FRAME, feed_all(p, sizeof p));
    TEST_ASSERT_EQUAL_UINT8(5, F.frame_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(p, F.frame, 5);
}

static void test_sixteen_byte_frame_is_ok(void)
{
    const uint8_t p[16] = {0x81, 0x01, 0x7E, 0x04, 0x49, 0, 0, 0, 1, 4, 0, 3, 0, 0, 0, 0xFF};
    TEST_ASSERT_EQUAL(VF_FRAME, feed_all(p, sizeof p));
    TEST_ASSERT_EQUAL_UINT8(16, F.frame_len);
}

static void test_seventeen_bytes_overflow(void)
{
    uint8_t p[17];
    memset(p, 0x01, sizeof p);
    p[0] = 0x81;
    p[16] = 0xFF;
    TEST_ASSERT_EQUAL(VF_OVERFLOW, feed_all(p, sizeof p));
}

static void test_long_garbage_then_valid(void)
{
    uint8_t junk[30];
    memset(junk, 0x05, sizeof junk);
    junk[0] = 0x81;
    junk[29] = 0xFF;
    TEST_ASSERT_EQUAL(VF_OVERFLOW, feed_all(junk, sizeof junk));
    const uint8_t p[] = {0x81, 0x21, 0xFF};
    TEST_ASSERT_EQUAL(VF_FRAME, feed_all(p, sizeof p));
}

static void test_resync_drops_non_header_bytes(void)
{
    const uint8_t noise[] = {0x00, 0x12, 0xFF, 0x50};
    TEST_ASSERT_EQUAL(VF_NONE, feed_all(noise, sizeof noise));
    TEST_ASSERT_EQUAL_UINT32(4, F.dropped);
    const uint8_t p[] = {0x88, 0x30, 0x01, 0xFF};
    TEST_ASSERT_EQUAL(VF_FRAME, feed_all(p, sizeof p));
}

static void test_byte_by_byte_split(void)
{
    TEST_ASSERT_EQUAL(VF_NONE, visca_framer_feed(&F, 0x81));
    TEST_ASSERT_EQUAL(VF_NONE, visca_framer_feed(&F, 0x2F));
    TEST_ASSERT_EQUAL(VF_FRAME, visca_framer_feed(&F, 0xFF));
    TEST_ASSERT_EQUAL(VF_NONE, visca_framer_feed(&F, 0x81));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_complete_frame);
    RUN_TEST(test_sixteen_byte_frame_is_ok);
    RUN_TEST(test_seventeen_bytes_overflow);
    RUN_TEST(test_long_garbage_then_valid);
    RUN_TEST(test_resync_drops_non_header_bytes);
    RUN_TEST(test_byte_by_byte_split);
    return UNITY_END();
}
