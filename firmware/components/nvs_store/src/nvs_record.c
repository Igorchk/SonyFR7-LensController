#include <string.h>

#include "nvs_store.h"

/* Layout (little-endian):
 *  0 u8 version   1 u8 mode   2 u8 reverse   3 u8 indication
 *  4 u16 adjustment   6 u8 flags (b0 limits_valid, b1 motor_dir_inverted)   7 u8 reserved
 *  8 i32 wide_count   12 i32 tele_count   16 u32 reserved (0) */

static void put32(uint8_t *b, uint32_t v)
{
    b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); b[2] = (uint8_t)(v >> 16); b[3] = (uint8_t)(v >> 24);
}

static uint32_t get32(const uint8_t *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

void nvs_payload_defaults(nvs_payload_t *p)
{
    memset(p, 0, sizeof(*p));
    p->mode = 0;
    p->reverse = 3;      /* Off */
    p->indication = 2;   /* On */
}

void nvs_record_encode(const nvs_payload_t *p, uint8_t out[NVS_RECORD_SIZE])
{
    memset(out, 0, NVS_RECORD_SIZE);
    out[0] = NVS_RECORD_VERSION;
    out[1] = p->mode;
    out[2] = p->reverse;
    out[3] = p->indication;
    out[4] = (uint8_t)p->adjustment;
    out[5] = (uint8_t)(p->adjustment >> 8);
    out[6] = (uint8_t)((p->limits_valid ? 1u : 0u) | (p->motor_dir_inverted ? 2u : 0u));
    put32(&out[8], (uint32_t)p->wide_count);
    put32(&out[12], (uint32_t)p->tele_count);
}

bool nvs_record_decode(const uint8_t *in, size_t len, nvs_payload_t *out)
{
    if (len != NVS_RECORD_SIZE || in[0] != NVS_RECORD_VERSION) {
        return false;
    }
    nvs_payload_t t;
    memset(&t, 0, sizeof t);
    t.mode = in[1];
    t.reverse = in[2];
    t.indication = in[3];
    t.adjustment = (uint16_t)(in[4] | (in[5] << 8));
    t.limits_valid = (in[6] & 1u) != 0;
    t.motor_dir_inverted = (in[6] & 2u) != 0;
    t.wide_count = (int32_t)get32(&in[8]);
    t.tele_count = (int32_t)get32(&in[12]);
    if (t.mode > 15u || (t.reverse != 2u && t.reverse != 3u) || (t.indication != 2u && t.indication != 3u)) {
        return false;
    }
    if (t.limits_valid && t.wide_count == t.tele_count) {
        return false;
    }
    *out = t;
    return true;
}
