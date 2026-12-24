#ifndef D131_SACCH9_H
#define D131_SACCH9_H

#include <stdint.h>
#include <stdio.h>

#define D131_SACCH9_FRAGMENTS 20u
#define D131_SACCH9_SOFTBITS 10u
#define D131_SACCH9_INFORMATION_BITS 76u

/* Soft-bit convention: +127 = strong 0, -127 = strong 1. */
enum d131_cipher_state {
    D131_CIPHER_UNKNOWN = 0,
    D131_CIPHER_CLEAR_CONFIRMED = 1,
    D131_CIPHER_KC_CONFIRMED_AND_APPLIED = 2
};

enum d131_sacch9_event {
    D131_EVT_PARTIAL = 1,
    D131_EVT_COMPLETE_CRC_OK,
    D131_EVT_COMPLETE_CRC_FAIL,
    D131_EVT_DUPLICATE,
    D131_EVT_CONFLICT,
    D131_EVT_STALE,
    D131_EVT_OUT_OF_ORDER,
    D131_EVT_DEMOD_REJECTED,
    D131_EVT_CIPHER_UNKNOWN,
    D131_EVT_SESSION_END_PARTIAL,
    D131_EVT_PERIOD_CHANGE_PARTIAL,
    D131_EVT_PERIOD_END_PARTIAL,
    D131_EVT_INVALID
};

struct d131_sacch9_result {
    enum d131_sacch9_event event;
    uint32_t start_fn;
    uint32_t end_fn;
    uint32_t fn;
    uint16_t arfcn;
    uint8_t tn;
    uint8_t sapi; /* Set by downstream LAPSat only, 255 means not parsed. */
    unsigned fragments;
    unsigned duplicates;
    unsigned out_of_order;
    uint32_t seen_mask;
    int viterbi_cost;
    uint8_t l2_bits[D131_SACCH9_INFORMATION_BITS];
};

struct d131_sacch9_session {
    uint64_t session_id;
    uint16_t arfcn;
    uint8_t tn;
    uint32_t fn_modulus; /* 0 means non-wrapping 32-bit FN. Nonzero must be multiple of 20. */
    uint32_t period;
    uint32_t last_closed_period;
    int have_last_closed;
    uint32_t last_fn;
    uint32_t first_fn;
    uint32_t seen_mask;
    int have_last;
    unsigned duplicate_count;
    unsigned ordering_count;
    int8_t soft[20][10];
    uint32_t fn_positions[20];
    enum d131_cipher_state cipher;
};

void d131_sacch9_begin(struct d131_sacch9_session *s, uint64_t session_id,
                       uint16_t arfcn, uint8_t tn, uint32_t fn_modulus,
                       enum d131_cipher_state cipher);
int d131_sacch9_feed(struct d131_sacch9_session *s, uint64_t session_id,
                     uint16_t arfcn, uint8_t tn, uint32_t fn,
                     const int8_t soft10[10], int demod_valid,
                     struct d131_sacch9_result *out);
int d131_sacch9_flush_period(struct d131_sacch9_session *s,
                              struct d131_sacch9_result *out);
int d131_sacch9_finish(struct d131_sacch9_session *s,
                        struct d131_sacch9_result *out);
int d131_sacch9_decode20(const int8_t fragments[20][10],
                          uint8_t info_bits[76], int *cost);
const char *d131_sacch9_event_name(enum d131_sacch9_event event);
void d131_sacch9_csv_header(FILE *f);
void d131_sacch9_csv_event(FILE *f, uint64_t session_id,
                           const struct d131_sacch9_result *event);
#endif
