/* Byte-stream framer: FF-terminated VISCA packets, 16-byte maximum.
 *  - A byte that cannot start a packet (high nibble != 8) is dropped (resync).
 *  - A packet longer than 16 bytes is reported as VF_OVERFLOW once its FF arrives,
 *    so the dispatcher can answer 90 60 01 FF. */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "visca_defs.h"

typedef enum {
    VF_NONE = 0,      /* need more bytes */
    VF_FRAME,         /* complete packet in framer->frame[0..frame_len) */
    VF_OVERFLOW,      /* a >16-byte packet ended */
} visca_frame_result_t;

typedef struct {
    uint8_t buf[VISCA_MAX_PKT];
    uint8_t len;
    uint8_t frame[VISCA_MAX_PKT];
    uint8_t frame_len;
    uint8_t overflow;
    uint32_t dropped;       /* bytes discarded while resyncing */
} visca_framer_t;

void visca_framer_reset(visca_framer_t *f);
visca_frame_result_t visca_framer_feed(visca_framer_t *f, uint8_t byte);
