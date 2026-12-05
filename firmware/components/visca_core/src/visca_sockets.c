#include "visca_sockets.h"

#include <string.h>

void visca_sockets_clear(visca_sockets_t *s)
{
    memset(s, 0, sizeof(*s));
}

uint8_t visca_socket_lowest_free(const visca_sockets_t *s)
{
    for (uint8_t z = 1; z <= VISCA_SOCKETS; z++) {
        if (!s->busy[z]) {
            return z;
        }
    }
    return 0;
}

void visca_socket_hold(visca_sockets_t *s, uint8_t z, visca_motion_kind_t kind)
{
    if (z >= 1 && z <= VISCA_SOCKETS) {
        s->busy[z] = true;
        s->kind[z] = kind;
    }
}

void visca_socket_release(visca_sockets_t *s, uint8_t z)
{
    if (z >= 1 && z <= VISCA_SOCKETS) {
        s->busy[z] = false;
        s->kind[z] = VM_NONE;
    }
}

bool visca_socket_is_busy(const visca_sockets_t *s, uint8_t z)
{
    return z >= 1 && z <= VISCA_SOCKETS && s->busy[z];
}

/* DG 4.7 "Command exclusive relationship of Zoom Category".
 * Rows: incoming command. Columns: running command, in visca_motion_kind_t order
 *        NONE  INIT   MOVE   M_HRS  DIRECT D_HRS  D_MT */
static const bool k_matrix[VM_KIND_COUNT][VM_KIND_COUNT] = {
    [VM_NONE]       = {true, true,  true,  true,  true,  true,  true },  /* unused row */
    [VM_INIT]       = {true, false, false, false, false, false, false},
    [VM_MOVE]       = {true, false, true,  true,  false, false, false},
    [VM_MOVE_HRS]   = {true, false, true,  true,  false, false, false},
    [VM_DIRECT]     = {true, false, true,  true,  true,  true,  false},
    [VM_DIRECT_HRS] = {true, false, true,  true,  true,  true,  false},
    [VM_DIRECT_MT]  = {true, false, true,  true,  false, false, false},
};

bool visca_exclusive_allows(visca_motion_kind_t incoming, visca_motion_kind_t running)
{
    if (incoming >= VM_KIND_COUNT || running >= VM_KIND_COUNT) {
        return false;
    }
    return k_matrix[incoming][running];
}
