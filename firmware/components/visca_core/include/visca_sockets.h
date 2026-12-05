/* Two command sockets (DG 4.2.6) and the DG 4.7 command exclusivity matrix. */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "visca_defs.h"

typedef struct {
    bool busy[VISCA_SOCKETS + 1];                 /* index 1..2; 0 unused */
    visca_motion_kind_t kind[VISCA_SOCKETS + 1];  /* command holding the socket */
} visca_sockets_t;

void visca_sockets_clear(visca_sockets_t *s);
/* Lowest free socket (1 or 2), or 0 if both are busy. Does not reserve it. */
uint8_t visca_socket_lowest_free(const visca_sockets_t *s);
void visca_socket_hold(visca_sockets_t *s, uint8_t z, visca_motion_kind_t kind);
void visca_socket_release(visca_sockets_t *s, uint8_t z);
bool visca_socket_is_busy(const visca_sockets_t *s, uint8_t z);

/* DG 4.7: may `incoming` start while `running` is in progress?
 * true  = execute (overtake; "Yes" or "Yes*" in the DG table)
 * false = reply 90 6z 41 FF (command not executable) */
bool visca_exclusive_allows(visca_motion_kind_t incoming, visca_motion_kind_t running);
