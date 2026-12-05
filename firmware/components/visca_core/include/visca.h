/* VISCA responder for the FR7 OPTION-port lens controller.
 *
 * Threading model: every function here must be called from ONE task (the VISCA
 * task). Other tasks (motion, buttons) post events to that task, which then calls
 * visca_motion_*() / visca_local_initialize(). The core never blocks, never touches
 * hardware and never allocates; replies go out through hooks.tx().
 *
 * Status lives here: p (anomaly), q (init state), u (abnormal sub-state), error
 * code, last known position and the motor-moving flag. The motion layer reports
 * position and completion; the core owns sockets, ACK/Completion and exclusivity. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "visca_defs.h"
#include "visca_frame.h"
#include "visca_sockets.h"

typedef enum {
    VREQ_START = 0,   /* start `kind` with the given parameters */
    VREQ_STOP,        /* stop whatever is moving (Zoom Stop, Cancel, IF_Clear) */
} visca_req_type_t;

typedef struct {
    visca_req_type_t type;
    visca_motion_kind_t kind;   /* VREQ_START only */
    uint32_t token;             /* echo in visca_motion_done(); stale tokens are ignored */
    bool tele;                  /* speed zoom direction */
    uint16_t speed;             /* MOVE: p 0..7, MOVE_HRS / DIRECT_HRS: 0000..7FFE */
    uint16_t pos;               /* DIRECT*: target 0000..4000 (camera scale, before REVERSE) */
    uint32_t time_10ms;         /* DIRECT_MT */
} visca_motion_req_t;

typedef struct {
    uint8_t mode;          /* OPERATION MODE 0..15 */
    uint8_t reverse;       /* 2 On / 3 Off */
    uint8_t indication;    /* 2 On / 3 Off */
    uint16_t adjustment;   /* maker range */
} visca_settings_t;

typedef struct {
    uint16_t supported_modes;      /* bit n = OPERATION MODE n supported (bit 0 mandatory) */
    uint16_t adjust_min, adjust_max;
    uint16_t vendor_id, model_id, rom_version;
    bool reverse_change_uninitializes;  /* changing REVERSE drops q to 0 (calibration invalid) */
    bool stop_completes_direct;         /* ZOOM STOP during DIRECT*: stop + Complete its socket */
} visca_config_t;

typedef struct {
    void (*tx)(void *user, const uint8_t *pkt, size_t len);
    void (*motion)(void *user, const visca_motion_req_t *req);
    void (*settings_changed)(void *user, const visca_settings_t *s);  /* persist (debounced by caller) */
    void *user;
} visca_hooks_t;

typedef struct {
    uint32_t frames, overflows, syntax_errors, ignored, not_executable;
} visca_counters_t;

typedef struct {
    visca_hooks_t hooks;
    visca_config_t cfg;
    visca_settings_t settings;
    visca_framer_t framer;
    visca_sockets_t sockets;
    visca_counters_t counters;
    /* status */
    uint8_t p, q, u;
    uint16_t err;
    uint16_t pos;
    bool moving;
    /* motion bookkeeping */
    visca_motion_kind_t running;
    uint8_t running_socket;    /* 0: none (speed zoom, local init) */
    uint32_t token;
} visca_t;

void visca_default_config(visca_config_t *cfg);
void visca_default_settings(visca_settings_t *s);

void visca_init(visca_t *v, const visca_config_t *cfg, const visca_settings_t *settings,
                const visca_hooks_t *hooks);

/* Power-on processing finished: send Network Change 90 38 FF (DG 4.3.1). */
void visca_boot(visca_t *v);

/* Feed received bytes; complete packets are dispatched and answered immediately. */
void visca_rx_bytes(visca_t *v, const uint8_t *data, size_t len);

/* Dispatch one complete packet (including the FF). */
void visca_handle_packet(visca_t *v, const uint8_t *pkt, size_t len);

/* --- motion layer feedback --- */
void visca_motion_position(visca_t *v, uint16_t pos, bool moving);
/* The motion started with `token` ended. ok=false carries a maker error code:
 * INIT -> q=1, p=1; DIRECT* -> p=1, u=2 (rotation error). Speed zoom reaching an
 * end is ok=true. */
void visca_motion_done(visca_t *v, uint32_t token, bool ok, uint16_t err);

/* Raise an anomaly from outside the protocol (driver fault, baud check, encoder). */
void visca_set_fault(visca_t *v, uint8_t u, uint16_t err);

/* Local INIT button (vendor extra, SKILL rule 2). Starts INITIALIZE without a
 * socket. Returns false if something is running. */
bool visca_local_initialize(visca_t *v);

/* Values the camera sees. */
uint16_t visca_reported_position(const visca_t *v);
