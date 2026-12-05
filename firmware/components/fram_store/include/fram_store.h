/* Non-volatile settings + calibration record on an I2C FRAM (MB85RC256V).
 *
 * Two 32-byte slots (A at 0x0000, B at 0x0040), each a versioned record with a
 * sequence number and CRC32. Saves alternate slots, so a write torn by a power
 * loss leaves the previous record intact. Load picks the valid slot with the
 * newest sequence number, else defaults.
 *
 * Pure C: the platform supplies read/write callbacks (I2C on the target, RAM in tests).
 * Writes are fast on FRAM (~1 ms at 400 kHz) and never touch the MCU flash, so they
 * cannot stall the VISCA reply path. Callers debounce (>= 500 ms) and write from a
 * low-priority task. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FRAM_SLOT_A        0x0000u
#define FRAM_SLOT_B        0x0040u
#define FRAM_RECORD_SIZE   32u
#define FRAM_MAGIC         0x4C375246u   /* "FR7L" little-endian */
#define FRAM_VERSION       1u

typedef struct {
    bool (*read)(void *user, uint16_t addr, uint8_t *buf, size_t len);
    bool (*write)(void *user, uint16_t addr, const uint8_t *buf, size_t len);
    void *user;
} fram_io_t;

/* What is persisted (DG 5.1: Mode, Reverse, Indication; plus Adjustment and limits). */
typedef struct {
    uint8_t mode;            /* 0..15 */
    uint8_t reverse;         /* 2 On / 3 Off */
    uint8_t indication;      /* 2 On / 3 Off */
    uint16_t adjustment;
    bool limits_valid;
    bool motor_dir_inverted;
    int32_t wide_count;      /* encoder/step counts at the calibrated soft limits */
    int32_t tele_count;
} fram_payload_t;

typedef enum {
    FRAM_LOADED = 0,         /* a valid record was found */
    FRAM_BLANK,              /* never written: defaults */
    FRAM_CORRUPT,            /* both slots invalid: defaults */
    FRAM_IO_ERROR,           /* device did not answer: defaults, persistence disabled */
} fram_load_result_t;

typedef struct {
    fram_io_t io;
    uint32_t seq;            /* sequence number of the active record */
    uint8_t active;          /* 0 = slot A, 1 = slot B */
    bool present;            /* device answered at load */
    uint32_t writes, write_errors;
} fram_store_t;

void fram_payload_defaults(fram_payload_t *p);
uint32_t fram_crc32(const uint8_t *data, size_t len);

/* Encode/decode one slot image (exposed for tests). decode returns false if invalid. */
void fram_encode(const fram_payload_t *p, uint32_t seq, uint8_t out[FRAM_RECORD_SIZE]);
bool fram_decode(const uint8_t in[FRAM_RECORD_SIZE], fram_payload_t *p, uint32_t *seq);

fram_load_result_t fram_store_load(fram_store_t *st, const fram_io_t *io, fram_payload_t *out);
/* Write to the inactive slot and verify by reading back. */
bool fram_store_save(fram_store_t *st, const fram_payload_t *p);
