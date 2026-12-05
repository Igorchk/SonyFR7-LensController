/* VISCA constants for the Sony ILME-FR7 3rd-party lens controller protocol.
 * Source: Sony "Developer Guide for 3rd Party Lens Controller" V1.00 (DG), as
 * summarised in the sony-fr7-lens-controller skill (references/visca-protocol-spec.md).
 * Pure C, no platform dependencies. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define VISCA_MAX_PKT        16u      /* longest DG packet: DIRECT MOVE TIME */
#define VISCA_TERMINATOR     0xFFu
#define VISCA_HDR_CAMERA     0x81u    /* camera -> controller, address 1 */
#define VISCA_HDR_REPLY      0x90u    /* controller -> camera */
#define VISCA_HDR_BROADCAST  0x88u

#define VISCA_POS_WIDE       0x0000u
#define VISCA_POS_TELE       0x4000u
#define VISCA_HRS_SPEED_MAX  0x7FFEu
#define VISCA_SOCKETS        2u

/* Error codes in 90 6z ee FF */
#define VISCA_ERR_LENGTH          0x01u
#define VISCA_ERR_SYNTAX          0x02u
#define VISCA_ERR_BUFFER_FULL     0x03u
#define VISCA_ERR_CANCELED        0x04u
#define VISCA_ERR_NO_SOCKET       0x05u
#define VISCA_ERR_NOT_EXECUTABLE  0x41u

/* Status nibbles (OPTION UNIT STATUS 90 50 pq rs tu FF) */
#define VISCA_Q_UNINITIALIZED  0u
#define VISCA_Q_FAILED         1u
#define VISCA_Q_INITIALIZING   2u
#define VISCA_Q_INITIALIZED    3u
#define VISCA_U_NONE           0u
#define VISCA_U_SYSTEM         1u
#define VISCA_U_ROTATION       2u

/* Setting values */
#define VISCA_ON   2u
#define VISCA_OFF  3u

/* Maker-defined ERROR CODE values (PLAN.md Phase 2.3) */
#define FR7_ERR_NONE              0x0000u
#define FR7_ERR_WIDE_NOT_FOUND    0x0101u
#define FR7_ERR_TELE_NOT_FOUND    0x0102u
#define FR7_ERR_SPAN_TOO_SMALL    0x0103u
#define FR7_ERR_INIT_TIMEOUT      0x0104u
#define FR7_ERR_INIT_ABORTED      0x0105u
#define FR7_ERR_ENCODER           0x0201u
#define FR7_ERR_DIVERGENCE        0x0202u
#define FR7_ERR_MOVE_TIMEOUT      0x0203u
#define FR7_ERR_DRIVER_FAULT      0x0301u
#define FR7_ERR_DRIVER_UART       0x0302u
#define FR7_ERR_BAUD              0x0401u

/* Motion kinds: the columns/rows of the DG 4.7 exclusivity matrix. */
typedef enum {
    VM_NONE = 0,       /* idle */
    VM_INIT,           /* OPTION UNIT INITIALIZE */
    VM_MOVE,           /* STANDARD / VARIABLE speed zoom */
    VM_MOVE_HRS,       /* HIGH RESOLUTION SPEED zoom */
    VM_DIRECT,         /* DIRECT */
    VM_DIRECT_HRS,     /* DIRECT (HIGH RESOLUTION SPEED) */
    VM_DIRECT_MT,      /* DIRECT (MOVE TIME) */
    VM_KIND_COUNT
} visca_motion_kind_t;

static inline bool visca_kind_is_direct(visca_motion_kind_t k)
{
    return k == VM_DIRECT || k == VM_DIRECT_HRS || k == VM_DIRECT_MT;
}

static inline bool visca_kind_is_speed(visca_motion_kind_t k)
{
    return k == VM_MOVE || k == VM_MOVE_HRS;
}

/* DG: our baud must be nominal +0 .. +4 %, never slow. */
static inline bool visca_baud_ok(uint32_t actual)
{
    return actual >= 38400u && actual <= 39936u;
}
