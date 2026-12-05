#include "fram_store.h"

#include <string.h>

/* Slot layout (little-endian):
 *  0  u32 magic   4  u16 version   6  u16 payload length (16)   8  u32 seq
 * 12  u8 mode  13 u8 reverse  14 u8 indication  15 u8 flags (b0 limits_valid, b1 motor_dir_inverted)
 * 16  u16 adjustment  18 u16 reserved (0)  20 i32 wide_count  24 i32 tele_count
 * 28  u32 crc32 over bytes 0..27 */

#define PAYLOAD_LEN 16u
static const uint16_t k_slot_addr[2] = {FRAM_SLOT_A, FRAM_SLOT_B};

static void put16(uint8_t *b, uint16_t v) { b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *b, uint32_t v) { put16(b, (uint16_t)v); put16(b + 2, (uint16_t)(v >> 16)); }
static uint16_t get16(const uint8_t *b) { return (uint16_t)(b[0] | (b[1] << 8)); }
static uint32_t get32(const uint8_t *b) { return (uint32_t)get16(b) | ((uint32_t)get16(b + 2) << 16); }

void fram_payload_defaults(fram_payload_t *p)
{
    memset(p, 0, sizeof(*p));
    p->mode = 0;
    p->reverse = 3;        /* Off */
    p->indication = 2;     /* On */
    p->adjustment = 0;
    p->limits_valid = false;
}

uint32_t fram_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

void fram_encode(const fram_payload_t *p, uint32_t seq, uint8_t out[FRAM_RECORD_SIZE])
{
    memset(out, 0, FRAM_RECORD_SIZE);
    put32(&out[0], FRAM_MAGIC);
    put16(&out[4], FRAM_VERSION);
    put16(&out[6], PAYLOAD_LEN);
    put32(&out[8], seq);
    out[12] = p->mode;
    out[13] = p->reverse;
    out[14] = p->indication;
    out[15] = (uint8_t)((p->limits_valid ? 1u : 0u) | (p->motor_dir_inverted ? 2u : 0u));
    put16(&out[16], p->adjustment);
    put32(&out[20], (uint32_t)p->wide_count);
    put32(&out[24], (uint32_t)p->tele_count);
    put32(&out[28], fram_crc32(out, 28));
}

bool fram_decode(const uint8_t in[FRAM_RECORD_SIZE], fram_payload_t *p, uint32_t *seq)
{
    if (get32(&in[0]) != FRAM_MAGIC || get16(&in[4]) != FRAM_VERSION || get16(&in[6]) != PAYLOAD_LEN) {
        return false;
    }
    if (get32(&in[28]) != fram_crc32(in, 28)) {
        return false;
    }
    fram_payload_t t;
    memset(&t, 0, sizeof t);
    t.mode = in[12];
    t.reverse = in[13];
    t.indication = in[14];
    t.limits_valid = (in[15] & 1u) != 0;
    t.motor_dir_inverted = (in[15] & 2u) != 0;
    t.adjustment = get16(&in[16]);
    t.wide_count = (int32_t)get32(&in[20]);
    t.tele_count = (int32_t)get32(&in[24]);
    /* range checks: a CRC-valid record with impossible values is still rejected */
    if (t.mode > 15u || (t.reverse != 2u && t.reverse != 3u) || (t.indication != 2u && t.indication != 3u)) {
        return false;
    }
    *p = t;
    *seq = get32(&in[8]);
    return true;
}

static bool all_same(const uint8_t *b, size_t n, uint8_t v)
{
    for (size_t i = 0; i < n; i++) {
        if (b[i] != v) return false;
    }
    return true;
}

fram_load_result_t fram_store_load(fram_store_t *st, const fram_io_t *io, fram_payload_t *out)
{
    memset(st, 0, sizeof(*st));
    st->io = *io;
    st->active = 1;                  /* so the first save goes to slot A */
    fram_payload_defaults(out);

    uint8_t img[2][FRAM_RECORD_SIZE];
    for (int i = 0; i < 2; i++) {
        if (!io->read(io->user, k_slot_addr[i], img[i], FRAM_RECORD_SIZE)) {
            st->present = false;
            return FRAM_IO_ERROR;
        }
    }
    st->present = true;

    fram_payload_t pl[2];
    uint32_t seq[2] = {0, 0};
    bool ok[2];
    for (int i = 0; i < 2; i++) {
        ok[i] = fram_decode(img[i], &pl[i], &seq[i]);
    }
    if (!ok[0] && !ok[1]) {
        const bool blank = (all_same(img[0], FRAM_RECORD_SIZE, 0xFF) || all_same(img[0], FRAM_RECORD_SIZE, 0x00)) &&
                           (all_same(img[1], FRAM_RECORD_SIZE, 0xFF) || all_same(img[1], FRAM_RECORD_SIZE, 0x00));
        return blank ? FRAM_BLANK : FRAM_CORRUPT;
    }
    int pick;
    if (ok[0] && ok[1]) {
        pick = ((int32_t)(seq[1] - seq[0]) > 0) ? 1 : 0;      /* wrap-safe newest */
    } else {
        pick = ok[0] ? 0 : 1;
    }
    *out = pl[pick];
    st->seq = seq[pick];
    st->active = (uint8_t)pick;
    return FRAM_LOADED;
}

bool fram_store_save(fram_store_t *st, const fram_payload_t *p)
{
    if (!st->present) {
        return false;
    }
    const uint8_t next = (uint8_t)(st->active ^ 1u);
    const uint32_t seq = st->seq + 1u;
    uint8_t img[FRAM_RECORD_SIZE], back[FRAM_RECORD_SIZE];
    fram_encode(p, seq, img);
    st->writes++;
    if (!st->io.write(st->io.user, k_slot_addr[next], img, sizeof img) ||
        !st->io.read(st->io.user, k_slot_addr[next], back, sizeof back) ||
        memcmp(img, back, sizeof img) != 0) {
        st->write_errors++;
        return false;
    }
    st->active = next;
    st->seq = seq;
    return true;
}
