/* Shared host-test harness: records every reply and motion request from the core. */
#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unity.h>

#include "visca.h"

#define H_MAX_PKTS 64
#define H_MAX_REQS 32

typedef struct {
    char pkts[H_MAX_PKTS][64];       /* replies as "90 41 FF" */
    int npkts;
    visca_motion_req_t reqs[H_MAX_REQS];
    int nreqs;
    int settings_calls;
    visca_settings_t last_settings;
} harness_t;

static harness_t H;
static visca_t V;

static inline void h_tx(void *user, const uint8_t *pkt, size_t len)
{
    (void)user;
    TEST_ASSERT_TRUE_MESSAGE(H.npkts < H_MAX_PKTS, "too many replies");
    TEST_ASSERT_TRUE_MESSAGE(len <= VISCA_MAX_PKT, "reply longer than 16 bytes");
    char *s = H.pkts[H.npkts++];
    s[0] = '\0';
    for (size_t i = 0; i < len; i++) {
        char b[4];
        snprintf(b, sizeof b, i ? " %02X" : "%02X", pkt[i]);
        strcat(s, b);
    }
}

static inline void h_motion(void *user, const visca_motion_req_t *r)
{
    (void)user;
    TEST_ASSERT_TRUE(H.nreqs < H_MAX_REQS);
    H.reqs[H.nreqs++] = *r;
}

static inline void h_settings(void *user, const visca_settings_t *s)
{
    (void)user;
    H.settings_calls++;
    H.last_settings = *s;
}

/* Clears recorded replies only; motion requests and settings calls accumulate. */
static inline void h_clear(void)
{
    H.npkts = 0;
}

static inline void h_init_with(const visca_config_t *cfg)
{
    memset(&H, 0, sizeof H);
    visca_settings_t s;
    visca_default_settings(&s);
    const visca_hooks_t hooks = {.tx = h_tx, .motion = h_motion, .settings_changed = h_settings, .user = NULL};
    visca_init(&V, cfg, &s, &hooks);
}

static inline void h_init(void)
{
    visca_config_t cfg;
    visca_default_config(&cfg);
    h_init_with(&cfg);
}

/* Send a packet written as hex text, e.g. "81 09 04 47 FF". */
static inline void h_send(const char *hex)
{
    uint8_t buf[64];
    size_t n = 0;
    const char *p = hex;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        buf[n++] = (uint8_t)strtoul(p, (char **)&p, 16);
    }
    visca_rx_bytes(&V, buf, n);
}

/* Assert the replies since the last h_clear(), separated by " | ". */
static inline void h_expect(const char *expected)
{
    char got[1024] = "";
    for (int i = 0; i < H.npkts; i++) {
        if (i) strcat(got, " | ");
        strcat(got, H.pkts[i]);
    }
    TEST_ASSERT_EQUAL_STRING(expected, got);
    h_clear();
}

/* Send and check in one go. */
static inline void h_xfer(const char *send, const char *expected)
{
    h_clear();
    h_send(send);
    h_expect(expected);
}

static inline const visca_motion_req_t *h_last_req(void)
{
    TEST_ASSERT_TRUE_MESSAGE(H.nreqs > 0, "no motion request");
    return &H.reqs[H.nreqs - 1];
}

/* Bring the core to "initialized, idle, at Wide". */
static inline void h_make_ready(void)
{
    h_xfer("81 01 04 19 01 FF", "90 41 FF");
    visca_motion_done(&V, h_last_req()->token, true, 0);
    h_expect("90 51 FF");
    TEST_ASSERT_EQUAL_UINT8(VISCA_Q_INITIALIZED, V.q);
    h_clear();
}
