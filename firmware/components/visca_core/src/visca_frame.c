#include "visca_frame.h"

#include <string.h>

void visca_framer_reset(visca_framer_t *f)
{
    memset(f, 0, sizeof(*f));
}

visca_frame_result_t visca_framer_feed(visca_framer_t *f, uint8_t byte)
{
    if (f->overflow) {
        if (byte == VISCA_TERMINATOR) {
            f->overflow = 0;
            f->len = 0;
            return VF_OVERFLOW;
        }
        return VF_NONE;
    }
    if (f->len == 0 && (byte & 0xF0u) != 0x80u) {
        f->dropped++;                 /* not a packet start: resync */
        return VF_NONE;
    }
    if (f->len >= VISCA_MAX_PKT) {   /* 17th byte without FF */
        f->overflow = 1;
        f->len = 0;
        if (byte == VISCA_TERMINATOR) {
            f->overflow = 0;
            return VF_OVERFLOW;
        }
        return VF_NONE;
    }
    f->buf[f->len++] = byte;
    if (byte == VISCA_TERMINATOR) {
        memcpy(f->frame, f->buf, f->len);
        f->frame_len = f->len;
        f->len = 0;
        return VF_FRAME;
    }
    return VF_NONE;
}
