/* Persistent settings + calibration in the ESP32-S3 onboard NVS flash.
 *
 * Stored as one versioned blob ("fr7"/"cfg"). NVS wear-levels across its pages
 * and keeps a CRC per entry; the record codec adds a version and range checks.
 *
 * Timing: on the ESP32-S3 an internal-flash write pauses the cache on BOTH cores
 * (ESP-IDF 5.1 has no flash auto-suspend for this chip/flash), so a write can
 * delay a VISCA reply. Writes therefore happen only on change, debounced 500 ms,
 * from a core-0 task, and only inside a "safe window" supplied by the caller
 * (right after a reply went out, or while the link is idle).
 *
 * The record codec is pure C (host-tested); the NVS backend compiles only for ESP-IDF. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NVS_RECORD_VERSION 1u
#define NVS_RECORD_SIZE    20u

typedef struct {
    uint8_t mode;              /* OPERATION MODE 0..15 */
    uint8_t reverse;           /* 2 On / 3 Off */
    uint8_t indication;        /* 2 On / 3 Off */
    uint16_t adjustment;
    bool limits_valid;
    bool motor_dir_inverted;
    int32_t wide_count;        /* calibrated soft limits, motor steps */
    int32_t tele_count;
} nvs_payload_t;

void nvs_payload_defaults(nvs_payload_t *p);
void nvs_record_encode(const nvs_payload_t *p, uint8_t out[NVS_RECORD_SIZE]);
/* false: wrong size, unknown version or out-of-range values */
bool nvs_record_decode(const uint8_t *in, size_t len, nvs_payload_t *out);

/* ---------------- ESP-IDF backend ---------------- */
typedef enum {
    NVSS_LOADED = 0,     /* valid record found */
    NVSS_DEFAULTS,       /* nothing stored yet */
    NVSS_INVALID,        /* stored record rejected: defaults */
    NVSS_ERROR,          /* NVS unusable: defaults, persistence disabled */
} nvs_store_result_t;

typedef struct {
    uint32_t writes;
    uint32_t errors;
    uint32_t forced;           /* written without a safe window after the 5 s cap */
    uint32_t last_write_us;    /* duration of the last flash write (= reply stall) */
    uint32_t max_write_us;
} nvs_store_stats_t;

nvs_store_result_t nvs_store_init(nvs_payload_t *out);
/* Start the core-0 writer. safe_window() is polled every millisecond before a write. */
void nvs_store_start(bool (*safe_window)(void));
void nvs_store_set_settings(uint8_t mode, uint8_t reverse, uint8_t indication, uint16_t adjustment);
void nvs_store_set_limits(int32_t wide, int32_t tele, bool motor_dir_inverted);
void nvs_store_get_stats(nvs_store_stats_t *out);
bool nvs_store_enabled(void);
