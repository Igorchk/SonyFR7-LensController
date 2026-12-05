/* VISCA dispatcher: parser, reply builder, socket handling and DG 4.7 exclusivity.
 * See visca.h for the threading model. */
#include "visca.h"

#include <string.h>

/* ------------------------------------------------------------------ helpers */

static void send(visca_t *v, const uint8_t *pkt, size_t len)
{
    if (v->hooks.tx) {
        v->hooks.tx(v->hooks.user, pkt, len);
    }
}

static void reply_ack(visca_t *v, uint8_t z)
{
    const uint8_t p[] = {VISCA_HDR_REPLY, (uint8_t)(0x40u | z), VISCA_TERMINATOR};
    send(v, p, sizeof p);
}

static void reply_completion(visca_t *v, uint8_t z)
{
    const uint8_t p[] = {VISCA_HDR_REPLY, (uint8_t)(0x50u | z), VISCA_TERMINATOR};
    send(v, p, sizeof p);
}

static void reply_error(visca_t *v, uint8_t z, uint8_t code)
{
    const uint8_t p[] = {VISCA_HDR_REPLY, (uint8_t)(0x60u | (z & 0x0Fu)), code, VISCA_TERMINATOR};
    if (code == VISCA_ERR_SYNTAX) {
        v->counters.syntax_errors++;
    } else if (code == VISCA_ERR_NOT_EXECUTABLE) {
        v->counters.not_executable++;
    }
    send(v, p, sizeof p);
}

static void reply_inquiry(visca_t *v, const uint8_t *data, size_t n)
{
    uint8_t p[VISCA_MAX_PKT];
    p[0] = VISCA_HDR_REPLY;
    p[1] = 0x50u;
    memcpy(&p[2], data, n);
    p[2 + n] = VISCA_TERMINATOR;
    send(v, p, n + 3);
}

static void reply_nibbles16(visca_t *v, uint16_t value)
{
    const uint8_t d[4] = {(uint8_t)((value >> 12) & 0xFu), (uint8_t)((value >> 8) & 0xFu),
                          (uint8_t)((value >> 4) & 0xFu), (uint8_t)(value & 0xFu)};
    reply_inquiry(v, d, 4);
}

/* Parse `count` nibble bytes (0n) MS first. Returns false on any byte > 0x0F. */
static bool parse_nibbles(const uint8_t *b, size_t count, uint32_t *out)
{
    uint32_t value = 0;
    for (size_t i = 0; i < count; i++) {
        if (b[i] > 0x0Fu) {
            return false;
        }
        value = (value << 4) | b[i];
    }
    *out = value;
    return true;
}

static void request(visca_t *v, const visca_motion_req_t *r)
{
    if (v->hooks.motion) {
        v->hooks.motion(v->hooks.user, r);
    }
}

static void request_stop(visca_t *v)
{
    visca_motion_req_t r = {.type = VREQ_STOP, .kind = VM_NONE, .token = ++v->token};
    request(v, &r);
}

static void settings_changed(visca_t *v)
{
    if (v->hooks.settings_changed) {
        v->hooks.settings_changed(v->hooks.user, &v->settings);
    }
}

/* Stop DIRECT* / INITIALIZE (IF_Clear). Speed zoom that already completed keeps
 * running (DG 4.3.1). */
static void abort_long_motion(visca_t *v)
{
    if (v->running == VM_INIT || visca_kind_is_direct(v->running)) {
        if (v->running == VM_INIT) {
            v->q = VISCA_Q_FAILED;
            v->p = 1;
            v->err = FR7_ERR_INIT_ABORTED;
        }
        v->running = VM_NONE;
        v->running_socket = 0;
        request_stop(v);
    }
}

/* ----------------------------------------------------------------- public */

void visca_default_config(visca_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->supported_modes = 0x0003u;     /* mode 0 (linear) and 1 (fine low speed) */
    cfg->adjust_min = 0x0000u;
    cfg->adjust_max = 0x00FFu;
    cfg->vendor_id = 0x0000u;           /* Decision 8: watch whether the camera rejects it */
    cfg->model_id = 0x0001u;
    cfg->rom_version = 0x0001u;
    cfg->reverse_change_uninitializes = true;
    cfg->stop_completes_direct = true;
}

void visca_default_settings(visca_settings_t *s)
{
    s->mode = 0;
    s->reverse = VISCA_OFF;
    s->indication = VISCA_ON;
    s->adjustment = 0;
}

void visca_init(visca_t *v, const visca_config_t *cfg, const visca_settings_t *settings,
                const visca_hooks_t *hooks)
{
    memset(v, 0, sizeof(*v));
    v->cfg = *cfg;
    v->settings = *settings;
    v->hooks = *hooks;
    visca_framer_reset(&v->framer);
    visca_sockets_clear(&v->sockets);
    v->q = VISCA_Q_UNINITIALIZED;       /* never self-initialize (SKILL rule 2) */
}

void visca_boot(visca_t *v)
{
    const uint8_t nc[] = {VISCA_HDR_REPLY, 0x38u, VISCA_TERMINATOR};
    send(v, nc, sizeof nc);
}

uint16_t visca_reported_position(const visca_t *v)
{
    if (v->q == VISCA_Q_UNINITIALIZED || v->q == VISCA_Q_FAILED) {
        return VISCA_POS_WIDE;          /* DG 4.6.13: 0000h until initialized / on failed init */
    }
    return v->pos;
}

void visca_rx_bytes(visca_t *v, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        switch (visca_framer_feed(&v->framer, data[i])) {
        case VF_FRAME:
            visca_handle_packet(v, v->framer.frame, v->framer.frame_len);
            break;
        case VF_OVERFLOW:
            v->counters.overflows++;
            reply_error(v, 0, VISCA_ERR_LENGTH);
            break;
        default:
            break;
        }
    }
}

void visca_motion_position(visca_t *v, uint16_t pos, bool moving)
{
    v->pos = pos > VISCA_POS_TELE ? VISCA_POS_TELE : pos;
    v->moving = moving;
}

void visca_set_fault(visca_t *v, uint8_t u, uint16_t err)
{
    v->p = 1;
    v->u = u;
    v->err = err;
}

void visca_motion_done(visca_t *v, uint32_t token, bool ok, uint16_t err)
{
    if (token != v->token || v->running == VM_NONE) {
        return;                         /* stale: canceled, cleared or overtaken */
    }
    const visca_motion_kind_t kind = v->running;
    const uint8_t z = v->running_socket;
    v->running = VM_NONE;
    v->running_socket = 0;

    if (kind == VM_INIT) {
        if (ok) {
            v->q = VISCA_Q_INITIALIZED;
            v->p = 0;
            v->u = VISCA_U_NONE;
            v->err = FR7_ERR_NONE;
            v->pos = VISCA_POS_WIDE;    /* initialization ends at Wide */
        } else {
            v->q = VISCA_Q_FAILED;
            v->p = 1;
            v->err = err ? err : FR7_ERR_INIT_TIMEOUT;
        }
    } else if (visca_kind_is_direct(kind) && !ok) {
        visca_set_fault(v, VISCA_U_ROTATION, err ? err : FR7_ERR_MOVE_TIMEOUT);
    } else if (visca_kind_is_speed(kind) && !ok) {
        visca_set_fault(v, VISCA_U_ROTATION, err ? err : FR7_ERR_DIVERGENCE);
    }

    if (z) {                            /* close the held socket (also after a failure) */
        visca_socket_release(&v->sockets, z);
        reply_completion(v, z);
    }
}

bool visca_local_initialize(visca_t *v)
{
    if (v->running != VM_NONE) {
        return false;
    }
    v->q = VISCA_Q_INITIALIZING;
    v->p = 0;
    v->u = VISCA_U_NONE;
    v->err = FR7_ERR_NONE;
    v->running = VM_INIT;
    v->running_socket = 0;
    visca_motion_req_t r = {.type = VREQ_START, .kind = VM_INIT, .token = ++v->token};
    request(v, &r);
    return true;
}

/* -------------------------------------------------------------- inquiries */

static void handle_inquiry(visca_t *v, const uint8_t *b, size_t n)
{
    if (n == 3 && b[1] == 0x00u && b[2] == 0x02u) {                 /* CAM_VersionInq */
        const uint8_t d[7] = {(uint8_t)(v->cfg.vendor_id >> 8), (uint8_t)v->cfg.vendor_id,
                              (uint8_t)(v->cfg.model_id >> 8), (uint8_t)v->cfg.model_id,
                              (uint8_t)(v->cfg.rom_version >> 8), (uint8_t)v->cfg.rom_version,
                              VISCA_SOCKETS};
        reply_inquiry(v, d, sizeof d);
        return;
    }
    if (n == 3 && b[1] == 0x04u && b[2] == 0x47u) {                 /* ZOOM POSITION */
        reply_nibbles16(v, visca_reported_position(v));
        return;
    }
    if (n == 4 && b[1] == 0x7Eu && b[2] == 0x04u) {
        switch (b[3]) {
        case 0x4Au: {                                               /* OPTION UNIT STATUS */
            const uint8_t d[3] = {(uint8_t)((v->p << 4) | v->q), (uint8_t)(v->moving ? 1u : 0u), v->u};
            reply_inquiry(v, d, sizeof d);
            return;
        }
        case 0x4Cu:                                                 /* ERROR CODE */
            reply_nibbles16(v, v->err);
            return;
        case 0x59u: reply_inquiry(v, &v->settings.mode, 1); return;
        case 0x5Au: reply_inquiry(v, &v->settings.reverse, 1); return;
        case 0x51u: reply_inquiry(v, &v->settings.indication, 1); return;
        case 0x4Du: reply_nibbles16(v, v->settings.adjustment); return;
        default: break;
        }
    }
    reply_error(v, 0, VISCA_ERR_SYNTAX);
}

/* ---------------------------------------------------------------- commands */

typedef struct {
    visca_motion_kind_t kind;   /* VM_NONE for stop/settings */
    enum { C_MOTION, C_STOP, C_SET_MODE, C_SET_REVERSE, C_SET_LED, C_SET_ADJUST } what;
    bool tele;
    uint16_t speed;
    uint16_t pos;
    uint32_t time_10ms;
    uint16_t value;
} parsed_cmd_t;

/* Returns false on a syntax error. */
static bool parse_command(const uint8_t *b, size_t n, parsed_cmd_t *c)
{
    uint32_t x = 0, y = 0;
    memset(c, 0, sizeof(*c));

    if (n >= 3 && b[0] == 0x01u && b[1] == 0x04u) {
        if (n == 4 && b[2] == 0x19u && b[3] == 0x01u) {
            c->what = C_MOTION;
            c->kind = VM_INIT;
            return true;
        }
        if (n == 4 && b[2] == 0x07u) {
            const uint8_t p = b[3];
            if (p == 0x00u) { c->what = C_STOP; return true; }
            if (p == 0x02u || p == 0x03u) {                     /* STANDARD = variable p 3 */
                c->what = C_MOTION; c->kind = VM_MOVE; c->tele = (p == 0x02u); c->speed = 3;
                return true;
            }
            if (((p & 0xF0u) == 0x20u || (p & 0xF0u) == 0x30u) && (p & 0x0Fu) <= 7u) {
                c->what = C_MOTION; c->kind = VM_MOVE; c->tele = ((p & 0xF0u) == 0x20u);
                c->speed = p & 0x0Fu;
                return true;
            }
            return false;
        }
        if (n == 7 && b[2] == 0x47u) {
            if (!parse_nibbles(&b[3], 4, &x) || x > VISCA_POS_TELE) return false;
            c->what = C_MOTION; c->kind = VM_DIRECT; c->pos = (uint16_t)x;
            return true;
        }
        return false;
    }

    if (n >= 4 && b[0] == 0x01u && b[1] == 0x7Eu && b[2] == 0x04u) {
        switch (b[3]) {
        case 0x17u:                                             /* HIGH RES SPEED zoom */
            if (n != 9 || !parse_nibbles(&b[5], 4, &x)) return false;
            if (b[4] == 0x00u) {
                if (x != 0) return false;
                c->what = C_STOP;
                return true;
            }
            if ((b[4] != 0x02u && b[4] != 0x03u) || x > VISCA_HRS_SPEED_MAX) return false;
            c->what = C_MOTION; c->kind = VM_MOVE_HRS; c->tele = (b[4] == 0x02u); c->speed = (uint16_t)x;
            return true;
        case 0x48u:                                             /* DIRECT HRS */
            if (n != 12 || !parse_nibbles(&b[4], 4, &x) || !parse_nibbles(&b[8], 4, &y)) return false;
            if (x > VISCA_HRS_SPEED_MAX || y > VISCA_POS_TELE) return false;
            c->what = C_MOTION; c->kind = VM_DIRECT_HRS; c->speed = (uint16_t)x; c->pos = (uint16_t)y;
            return true;
        case 0x49u:                                             /* DIRECT MOVE TIME */
            if (n != 14 || !parse_nibbles(&b[4], 6, &x) || !parse_nibbles(&b[10], 4, &y)) return false;
            if (y > VISCA_POS_TELE) return false;
            c->what = C_MOTION; c->kind = VM_DIRECT_MT; c->time_10ms = x; c->pos = (uint16_t)y;
            return true;
        case 0x59u: case 0x5Au: case 0x51u:
            if (n != 5 || b[4] > 0x0Fu) return false;
            c->what = (b[3] == 0x59u) ? C_SET_MODE : (b[3] == 0x5Au) ? C_SET_REVERSE : C_SET_LED;
            c->value = b[4];
            return true;
        case 0x4Du:
            if (n != 8 || !parse_nibbles(&b[4], 4, &x)) return false;
            c->what = C_SET_ADJUST; c->value = (uint16_t)x;
            return true;
        default:
            return false;
        }
    }
    return false;
}

/* Setting commands: validate, apply, persist. Returns 0 or an error code. */
static uint8_t apply_setting(visca_t *v, const parsed_cmd_t *c)
{
    visca_settings_t s = v->settings;
    switch (c->what) {
    case C_SET_MODE:
        if (c->value > 15u || !(v->cfg.supported_modes & (1u << c->value))) return VISCA_ERR_SYNTAX;
        s.mode = (uint8_t)c->value;
        break;
    case C_SET_REVERSE:
        if (c->value != VISCA_ON && c->value != VISCA_OFF) return VISCA_ERR_SYNTAX;
        s.reverse = (uint8_t)c->value;
        break;
    case C_SET_LED:
        if (c->value != VISCA_ON && c->value != VISCA_OFF) return VISCA_ERR_SYNTAX;
        s.indication = (uint8_t)c->value;
        break;
    case C_SET_ADJUST:
        if (c->value < v->cfg.adjust_min || c->value > v->cfg.adjust_max) return VISCA_ERR_SYNTAX;
        s.adjustment = c->value;
        break;
    default:
        return VISCA_ERR_SYNTAX;
    }
    if (memcmp(&s, &v->settings, sizeof s) != 0) {
        const bool reverse_changed = s.reverse != v->settings.reverse;
        v->settings = s;
        if (reverse_changed && v->cfg.reverse_change_uninitializes && v->q == VISCA_Q_INITIALIZED) {
            v->q = VISCA_Q_UNINITIALIZED;   /* direction flipped: calibration no longer valid */
        }
        settings_changed(v);
    }
    return 0;
}

static void handle_stop(visca_t *v, uint8_t z)
{
    if (visca_kind_is_speed(v->running)) {
        v->running = VM_NONE;
        request_stop(v);
        reply_ack(v, z);
        reply_completion(v, z);
        return;
    }
    if (visca_kind_is_direct(v->running) && v->cfg.stop_completes_direct) {
        const uint8_t old = v->running_socket;
        v->running = VM_NONE;
        v->running_socket = 0;
        request_stop(v);
        reply_ack(v, z);
        reply_completion(v, z);
        if (old) {
            visca_socket_release(&v->sockets, old);
            reply_completion(v, old);
        }
        return;
    }
    /* idle, or INITIALIZE running (camera sends Zoom Stop before INIT, DG 5.4): no effect */
    reply_ack(v, z);
    reply_completion(v, z);
}

static void handle_motion(visca_t *v, uint8_t z, const parsed_cmd_t *c)
{
    if (c->kind != VM_INIT) {
        /* Only an initialized, fault-free controller moves; INITIALIZE is always allowed. */
        if (v->q != VISCA_Q_INITIALIZED || v->p != 0) {
            reply_error(v, z, VISCA_ERR_NOT_EXECUTABLE);
            return;
        }
    }
    if (!visca_exclusive_allows(c->kind, v->running)) {
        reply_error(v, z, VISCA_ERR_NOT_EXECUTABLE);
        return;
    }

    visca_motion_req_t r = {
        .type = VREQ_START, .kind = c->kind, .tele = c->tele, .speed = c->speed,
        .pos = c->pos, .time_10ms = c->time_10ms,
    };

    if (c->kind == VM_INIT) {
        v->q = VISCA_Q_INITIALIZING;
        v->p = 0;
        v->u = VISCA_U_NONE;
        v->err = FR7_ERR_NONE;
        v->running = VM_INIT;
        v->running_socket = z;
        visca_socket_hold(&v->sockets, z, VM_INIT);
        r.token = ++v->token;
        request(v, &r);
        reply_ack(v, z);
        return;
    }

    if (visca_kind_is_speed(c->kind)) {
        /* Speed zoom: Completion immediately, motor keeps running (DG 7.2.1). */
        v->running = c->kind;
        v->running_socket = 0;
        r.token = ++v->token;
        request(v, &r);
        reply_ack(v, z);
        reply_completion(v, z);
        return;
    }

    /* DIRECT family: hold the socket until arrival. Overtaking a running DIRECT*
     * closes the old socket with Completion right after the new ACK (DG 7.5.2.1). */
    const uint8_t old = visca_kind_is_direct(v->running) ? v->running_socket : 0;
    v->running = c->kind;
    v->running_socket = z;
    visca_socket_hold(&v->sockets, z, c->kind);
    r.token = ++v->token;
    request(v, &r);
    reply_ack(v, z);
    if (old) {
        visca_socket_release(&v->sockets, old);
        reply_completion(v, old);
    }
}

static void handle_cancel(visca_t *v, uint8_t z)
{
    if (!visca_socket_is_busy(&v->sockets, z)) {
        reply_error(v, (z >= 1 && z <= VISCA_SOCKETS) ? z : 0, VISCA_ERR_NO_SOCKET);
        return;
    }
    if (v->running_socket == z) {
        if (v->running == VM_INIT) {
            v->q = VISCA_Q_FAILED;
            v->p = 1;
            v->err = FR7_ERR_INIT_ABORTED;
        }
        v->running = VM_NONE;
        v->running_socket = 0;
        request_stop(v);
    }
    visca_socket_release(&v->sockets, z);
    reply_error(v, z, VISCA_ERR_CANCELED);      /* no Completion follows (DG 7.4.3) */
}

void visca_handle_packet(visca_t *v, const uint8_t *pkt, size_t len)
{
    if (len < 3 || pkt[len - 1] != VISCA_TERMINATOR) {
        return;
    }
    v->counters.frames++;
    const uint8_t hdr = pkt[0];
    const uint8_t *b = &pkt[1];                 /* body without header and FF */
    const size_t n = len - 2;

    if (hdr == VISCA_HDR_BROADCAST) {
        if (n == 2 && b[0] == 0x30u) {          /* Address Set: take b[1], pass b[1]+1 on */
            const uint8_t r[] = {VISCA_HDR_BROADCAST, 0x30u, (uint8_t)(b[1] + 1u), VISCA_TERMINATOR};
            send(v, r, sizeof r);
            return;
        }
        if (n == 3 && b[0] == 0x01u && b[1] == 0x00u && b[2] == 0x01u) {   /* IF_Clear broadcast */
            abort_long_motion(v);
            visca_sockets_clear(&v->sockets);
            send(v, pkt, len);                  /* pass it on unchanged */
            return;
        }
        v->counters.ignored++;
        return;
    }
    if (hdr != VISCA_HDR_CAMERA) {
        v->counters.ignored++;                  /* not addressed to us */
        return;
    }

    if (n == 1 && (b[0] & 0xF0u) == 0x20u) {    /* Cancel 8x 2z FF */
        handle_cancel(v, b[0] & 0x0Fu);
        return;
    }
    if (n == 3 && b[0] == 0x01u && b[1] == 0x00u && b[2] == 0x01u) {        /* IF_Clear */
        abort_long_motion(v);
        visca_sockets_clear(&v->sockets);
        const uint8_t r[] = {VISCA_HDR_REPLY, 0x50u, VISCA_TERMINATOR};
        send(v, r, sizeof r);
        return;
    }
    if (n >= 1 && b[0] == 0x09u) {
        handle_inquiry(v, b, n);
        return;
    }

    parsed_cmd_t c;
    if (!parse_command(b, n, &c)) {
        reply_error(v, 0, VISCA_ERR_SYNTAX);
        return;
    }
    const uint8_t z = visca_socket_lowest_free(&v->sockets);
    if (z == 0) {
        reply_error(v, 0, VISCA_ERR_BUFFER_FULL);
        return;
    }

    switch (c.what) {
    case C_STOP:
        handle_stop(v, z);
        break;
    case C_MOTION:
        handle_motion(v, z, &c);
        break;
    default: {
        const uint8_t err = apply_setting(v, &c);
        if (err) {
            reply_error(v, 0, err);         /* SKILL rule 11: unsupported value -> 90 60 02 FF */
        } else {
            reply_ack(v, z);
            reply_completion(v, z);
        }
        break;
    }
    }
}
